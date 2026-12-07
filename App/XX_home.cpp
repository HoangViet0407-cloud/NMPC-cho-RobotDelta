#include "device.h"
#include "Libs/LimitSwitch.h"
#include "Libs/HomeCalibration.h"
#include "Libs/ArmTravel.h"
#include <stdio.h>

// COMPONENTS: state is owned by the 1 ms tick. Foreground accesses it only
// under IrqGuard, never prints or reads encoder seqlocks inside that guard.
enum class Phase : uint8_t { Idle, Release, ClearInitial, Seek, Backoff, Clear, Slow, Done, Fault };
enum class HomeError : uint8_t { None, Stopped, Start, Travel, Timeout, Switch, Following, Stall, Spread, ContactDrift };
// Table reference of a HOME (GROUP_HOME v4): Pending until the final contact, then Used or why not.
enum class TableRef : uint8_t { None, Pending, Used, NoLatch, Moved, Window };
struct HomeAxis {
  volatile Phase phase=Phase::Idle;
  volatile bool active=false, homed=false, toward=false, hit=false, stopped=false;
  volatile uint32_t budget=0, epoch=0, startMs=0, timeoutMs=0, stopMs=0, stableMs=0;
  volatile uint32_t progressMs=0, progressSteps=0;
  volatile int32_t cycleOrigin=0, startCount=0, progressCount=0, edgeCount=0;
  volatile int8_t expectedSign=1;
  // Encoder standstill after a stop (final origin waits for it), see HOME_STILL_MS.
  volatile uint32_t stillMs=0;
  volatile int32_t stillCount=0;
  // Reached its switch in SEEK during this cycle: its switch angle now explains the spread.
  volatile bool reached=false;
  // One-time allowance to leave a verified upper contact on the next commanded move.
  volatile bool leavingContact=false;
  volatile uint32_t departurePulses=0;
  // Table reference (GROUP_HOME v4): result, count latched by e, CNT moved before h and travelled
  // up to the final contact, and the CTHT angle this HOME set.
  volatile TableRef table=TableRef::None;
  volatile int32_t tableCount=0, tableMoved=0, tableTravel=0, edgeSet=0;
};
static HomeAxis home[3];
// Table reference (GROUP_HOME v4, 04/12/2026). The arms rest on the fixed table at known angles
// (ArmTravelLimits::tableContact: 52.3/53.8/54.8 deg, phone on the arms, base level within 0.3 deg).
// e latches each newly armed arm's count there, before ENA LOW: the driver then snaps the rotor up
// to 30 CNT inside the gear backlash while the arm stays on the table. A HOME started from that pose
// sets the CTHT angle to the table angle minus the CNT travelled up to the final contact, so a switch
// that trips a little higher or lower on another day does not shift the angles. An arm dropped onto
// the table overruns into the backlash (30 CNT = 0.27 deg on M1, robot 04/12/2026): lower the arms
// gently. Without a latch (z, d, a STOP or a HOME since e), after moving more than
// HOME_TABLE_SETTLE_COUNTS since e, or with a travel off the nominal one by more than
// HOME_TABLE_WINDOW_COUNTS, the HOME uses the nominal angle (params or '%') and says why.
struct TableLatch { bool valid=false; uint32_t epoch=0; int32_t count=0; };
static TableLatch tableLatch[3];
static int32_t clamp32(int64_t v) { return v>INT32_MAX?INT32_MAX:v<INT32_MIN?INT32_MIN:static_cast<int32_t>(v); }
static volatile uint8_t homeMask=0; // Selected axes share one phase and completion barrier.
static volatile bool groupHomed=false;
static volatile uint8_t jogMask=0, jogLimitAxis=0;
static GPIO_TypeDef *const ports[3]={HOME1_GPIO_Port,HOME2_GPIO_Port,HOME3_GPIO_Port};
static const uint16_t pins[3]={HOME1_Pin,HOME2_Pin,HOME3_Pin};
static constexpr int8_t signs[3]={ENCODER_SIGN_AXIS1,ENCODER_SIGN_AXIS2,ENCODER_SIGN_AXIS3};
static volatile uint32_t observedEpoch=0;
static volatile uint8_t doneNotice=0;
static volatile HomeError errorNotice=HomeError::None;
static volatile uint8_t errorAxis=0;
static volatile uint8_t contactAtFault=0;
struct HeldFaultSample {
  const char *reason;
  bool pressed;
  int32_t count;
  uint32_t departurePulses;
};
static HeldFaultSample heldAtFault{}; // Copied by foreground under IrqGuard.
static volatile bool initialized=false;
static constexpr bool defaultActiveHigh[3]={HOME_ACTIVE_HIGH_AXIS1,HOME_ACTIVE_HIGH_AXIS2,HOME_ACTIVE_HIGH_AXIS3};
static LimitSwitch inputs[3];
static HomeCalibration::Log calibration; // Foreground only; no Flash writes in the tick.
static volatile uint8_t inputNotice=0;
static bool watchInputs=false; // Foreground only.
static uint32_t lastWatchMs=0;
static bool raw(uint8_t i) { return HAL_GPIO_ReadPin(ports[i],pins[i])==GPIO_PIN_SET; }
// Homing stops on the first sampled edge, then validates it while stopped.
// Do not wait for the diagnostic debounce before stopping a moving axis.
static bool active(uint8_t i) { return raw(i)==inputs[i].snapshot().activeHigh; }
// Debounced level (HOME_DEBOUNCE_MS). Used once an arm works away from its contact:
// switch bounce or a short glitch while leaving must not look like a new contact.
static bool pressedStable(uint8_t i) {
  const auto s=inputs[i].snapshot();
  return s.ready && s.stable==s.activeHigh;
}
static bool seeksSwitch(Phase p) {
  return p==Phase::Release || p==Phase::Seek || p==Phase::Backoff || p==Phase::Slow;
}
static bool targetActive(Phase p) { return p==Phase::Seek || p==Phase::Slow; }
static int64_t magnitude(int64_t v) { return v<0?-v:v; }
// Group HOME travels all arms together, but each arm has its own distance to its switch: from the
// table (the start the README asks for) an arm whose table angle minus switch angle is larger keeps
// travelling after another arm has stopped. Until 30/11/2026 M2's switch sat at 22 deg against 14 deg
// for M1/M3: 889 CNT more, above the 800 CNT spread limit alone (robot 28/11/2026). Allow that
// difference once the stopped arm reached its switch; an arm travelling beyond a stopped arm with a
// shorter table travel still trips at 800 CNT. Since GROUP_HOME v4 (04/12/2026) the table angles
// differ (52.3/53.8/54.8 deg), so the allowance compares table travels, not switch angles (equal
// tables give the old formula). From the table (4472/4766/4639 CNT measured 01/12/2026) M1 stops first,
// then M3 (+167 CNT) and M2 (+294 CNT), as before.
static int64_t switchAllowance(uint8_t stopped,uint8_t moving) {
  const HomeAxis &s=home[stopped], &m=home[moving];
  if(!s.reached || s.toward || m.toward) return 0; // upper switches only (b = up toward CTHT)
  const int64_t d=(static_cast<int64_t>(ArmTravel::tableContact(moving))-ArmTravel::edgeAngle[moving])-
                  (static_cast<int64_t>(ArmTravel::tableContact(stopped))-ArmTravel::edgeAngle[stopped]);
  return d>0?d*ArmTravel::countsPerTurn/36000:0;
}
// travel: CNT toward each arm's switch since the HOME start.
static bool spreadExceeded(uint8_t a,uint8_t b,const int64_t travel[3]) {
  const int64_t ahead=travel[a]-travel[b];
  return ahead>HOME_GROUP_MAX_SPREAD_COUNTS+switchAllowance(b,a) ||
         -ahead>HOME_GROUP_MAX_SPREAD_COUNTS+switchAllowance(a,b);
}

static void fail(uint8_t axis,HomeError why,HeldFaultSample held={}) {
  heldAtFault=held;
  contactAtFault=0;
  for(uint8_t i=0;i<3;++i) {
    const bool pressed=(i==axis && held.reason)?held.pressed:active(i);
    if(pressed) contactAtFault|=1U<<i;
  }
  XX_stopMotorISR(false); // Hold current ENA levels; no UART in this path.
  observedEpoch=dev.stopEpoch;
  for(auto &h:home) { h.active=false; h.homed=false; h.phase=Phase::Fault; }
  homeMask=0; doneNotice=0; errorAxis=axis; errorNotice=why;
}
// Caller is SysTick, or foreground with IRQs masked. No delays or allocation.
static bool beginPhase(uint8_t mask,Phase phase,const int32_t counts[3],uint32_t now) {
  const bool toward=targetActive(phase);
  const bool seek=seeksSwitch(phase);
  uint32_t hz=HOME_FAST_HZ;
  if(phase==Phase::Seek) hz=HOME_SEEK_HZ;
  if(phase==Phase::Slow) hz=HOME_SLOW_HZ;
  StepJob jobs[3]{};
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    HomeAxis &h=home[i];
    if(h.epoch!=dev.stopEpoch) return false;
    uint32_t pulses=seek?h.budget:HOME_CLEARANCE_PULSES;
    if(mask==7 && seek && phase!=Phase::Seek && pulses>HOME_GROUP_LOCAL_SEARCH_PULSES)
      pulses=HOME_GROUP_LOCAL_SEARCH_PULSES;
    const bool forward=toward?h.toward:!h.toward;
    jobs[i]={pulses,hz,forward};
    h.phase=phase; h.hit=false; h.stopped=false;
    h.startMs=now; h.timeoutMs=pulses*1000U/hz+2000U;
    h.startCount=counts[i]; h.progressCount=counts[i]; h.progressMs=now; h.progressSteps=0;
    h.expectedSign=forward?signs[i]:-signs[i];
  }
  return dev.motor->start(mask,jobs);
}
void XX_initHome() {
  const auto saved=calibration.load();
  IrqGuard lock;
  initialized=false;
  for(auto &h:home) h=HomeAxis{};
  for(uint8_t i=0;i<3;++i) {
    const bool verified=(saved.verified&(1U<<i))!=0;
    const bool polarity=verified?((saved.activeHigh&(1U<<i))!=0):defaultActiveHigh[i];
    inputs[i].init(raw(i),HAL_GetTick(),HOME_DEBOUNCE_MS,polarity,verified);
  }
  homeMask=0; groupHomed=false; doneNotice=0; errorNotice=HomeError::None;
  jogMask=0; jogLimitAxis=0;
  for(auto &t:tableLatch) t=TableLatch{};
  watchInputs=false; inputNotice=0; lastWatchMs=0;
  observedEpoch=dev.stopEpoch; initialized=true;
}
void XX_homeInputTickISR() {
  if(!initialized) return;
  const uint32_t now=HAL_GetTick();
  for(uint8_t i=0;i<3;++i) if(inputs[i].sample(raw(i),now)) inputNotice|=1U<<i;
}
void XX_reportHomeInputs(uint8_t mask) {
  static const char *const names[]={"PC10","PC11","PC12"};
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    LimitSwitch::State s; bool settled;
    { IrqGuard lock; s=inputs[i].snapshot(); settled=inputs[i].settled(HAL_GetTick()); }
    const char *pressed=!s.verified || !s.ready?"?":(s.stable==s.activeHigh?"1":"0");
    char line[180];
    snprintf(line,sizeof(line),"CTHT%u %s raw=%u stable=%u settled=%u pressed=%s active_HIGH=%u verified=%u teach=%u changes=%lu\r\n",
      i+1,names[i],s.raw,s.stable,settled,pressed,s.activeHigh,s.verified,s.teachStage,
      static_cast<unsigned long>(s.transitions));
    XX_write(line);
  }
}
void XX_toggleHomeWatch() {
  watchInputs=!watchInputs;
  { IrqGuard lock; inputNotice=0; }
  lastWatchMs=HAL_GetTick();
  XX_write(watchInputs?"CTHT WATCH ON: stable changes; w again to stop reports. No motion.\r\n":
                       "CTHT WATCH OFF; input sampling continues.\r\n");
  if(watchInputs) XX_reportHomeInputs();
}
void XX_teachHomeInput(uint8_t mask,uint32_t step) {
  bool ok=false;
  HomeCalibration::Profile profile;
  {
    IrqGuard lock;
    ok=initialized && mask && !(mask&~7U) && step<=2 &&
       dev.commandEpoch==dev.stopEpoch && !XX_homeBusy();
    if(ok && dev.motorReady) {
      for(uint8_t i=0;i<3;++i) {
        const StepState s=dev.motor->snapshot(i);
        if(s.busy || s.armed) ok=false;
      }
    }
    const uint32_t now=HAL_GetTick();
    // All selected inputs must pass before any teaching state is changed.
    if(ok) for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
      if(inputs[i].sample(raw(i),now)) inputNotice|=1U<<i;
      if(!inputs[i].canTeach(step,now)) ok=false;
    }
    if(ok) {
      for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) (void)inputs[i].teach(step,now);
      for(uint8_t i=0;i<3;++i) {
        const auto s=inputs[i].snapshot();
        if(s.verified) {
          profile.verified|=1U<<i;
          if(s.activeHigh) profile.activeHigh|=1U<<i;
        }
      }
      inputNotice|=mask;
      XX_invalidateHome(mask);
    }
  }
  if(!ok) {
    XX_write("CTHT teach rejected: all axes must be IDLE/DISARMED (!); wait stable 10 ms; use l0 released, l1 pressed, l2 released.\r\n");
    return;
  }
  // l0 durably revokes the previous verification before acknowledging re-teach.
  // l2 publishes only the completed sequence. Commands cannot arm during this foreground call.
  if(step!=1 && !calibration.save(profile)) {
    {
      IrqGuard lock;
      for(uint8_t i=0;i<3;++i) if(mask&(1U<<i))
        inputs[i].init(raw(i),HAL_GetTick(),HOME_DEBOUNCE_MS,defaultActiveHigh[i]);
    }
    XX_write("CTHT FLASH SAVE FAILED: selected inputs unverified in RAM. Old Flash data may remain; check storage and repeat l0/l1/l2.\r\n");
    return;
  }
  static const char *const messages[]={
    "CTHT: RELEASED saved. Hold the selected switch PRESSED, send l1 + Enter.\r\n",
    "CTHT: PRESSED saved. RELEASE the selected switch, send l2 + Enter.\r\n",
    "CTHT: VERIFIED; polarity saved in FLASH.\r\n"
  };
  XX_write(messages[step]);
  XX_reportHomeInputs(mask);
}
bool XX_homeBusy() {
  IrqGuard lock;
  return home[0].active || home[1].active || home[2].active;
}
// A pressed switch is expected only until this axis first leaves its verified HOME.
// After leaving, a contact counts only once it is stable for HOME_DEBOUNCE_MS; the
// encoder travel guard (1 ms) still catches any real move above the upper edge first.
bool XX_homeReferences(int32_t edges[3]) {
  IrqGuard lock;
  if(!groupHomed) return false;
  for(uint8_t i=0;i<3;++i) {
    if(!home[i].homed || home[i].epoch!=dev.stopEpoch || home[i].toward ||
       !inputs[i].snapshot().verified || (pressedStable(i) && !home[i].leavingContact)) return false;
    if(edges) edges[i]=home[i].edgeCount;
  }
  return true;
}
static bool hasUpperEdge(uint8_t i) {
  return home[i].homed && home[i].epoch==dev.stopEpoch && !home[i].toward;
}
static bool heldUpperJitter(uint8_t i,int64_t down) {
  return down<0 && down>=-HOME_HELD_UP_TOLERANCE_COUNTS &&
         home[i].leavingContact && active(i);
}
// Shared commit for manual and NMPC moves. The initial contact allowance is
// cumulative across batches, and is never granted by an operator command.
bool XX_startWorkSteps(uint8_t mask,const StepJob jobs[3]) {
  IrqGuard lock;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    if(home[i].leavingContact) {
      if(!hasUpperEdge(i) || !jobs[i].forward ||
         jobs[i].pulses>HOME_CLEARANCE_PULSES-home[i].departurePulses) return false;
    } else if(pressedStable(i)) return false;   // manual jog keeps its raw 1 ms stop in the tick
  }
  if(!dev.motor->start(mask,jobs)) return false;
  for(uint8_t i=0;i<3;++i) if((mask&(1U<<i)) && home[i].leavingContact)
    home[i].departurePulses+=jobs[i].pulses;
  return true;
}
bool XX_startGuardedJog(uint8_t mask,const StepJob jobs[3],const int32_t counts[3]) {
  IrqGuard lock;
  if(!mask || (mask&~7U) || homeMask || !dev.motorReady || dev.commandEpoch!=dev.stopEpoch) return false;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    if(!inputs[i].snapshot().verified) return false;
    if(!hasUpperEdge(i)) {
      if(jobs[i].forward) return false; // Without absolute q only upward jogging is possible.
      continue;
    }
    int64_t down=static_cast<int64_t>(home[i].edgeCount)-counts[i];
    if(heldUpperJitter(i,down)) down=0;
    const int64_t span=ArmTravel::stepsToCounts(jobs[i].pulses);
    if(!ArmTravel::within(i,down) || !ArmTravel::within(i,down+(jobs[i].forward?span:-span))) return false;
  }
  if(!XX_startWorkSteps(mask,jobs)) return false;
  jogMask|=mask;
  return true;
}
void XX_invalidateHome(uint8_t mask) {
  IrqGuard lock;
  if(mask) groupHomed=false;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) { home[i].homed=false; home[i].leavingContact=false; }
  doneNotice&=static_cast<uint8_t>(~mask);
  jogMask&=static_cast<uint8_t>(~mask);
}
// e: counts of newly armed arms read before ENA LOW, where they rest (on the table before a HOME).
void XX_homeLatchTable(uint8_t mask,const int32_t counts[3]) {
  IrqGuard lock;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) tableLatch[i]={true,dev.stopEpoch,counts[i]};
}
// z: the latched counts belong to the old relative origin.
void XX_homeForgetTable(uint8_t mask) {
  IrqGuard lock;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) tableLatch[i].valid=false;
}
void XX_startHome(uint8_t mask) {
  if(!dev.motorReady || !XX_encodersAvailable(mask)) { XX_write("HOME rejected: encoder/init not ready.\r\n"); return; }
  int32_t counts[3];
  for(uint8_t i=0;i<3;++i) counts[i]=dev.encoder[i]->snapshot().count;
  bool ok=true, mixed=false;
  uint8_t pressed=0;
  {
    IrqGuard lock;
    if(dev.commandEpoch!=dev.stopEpoch || dev.motor->anyBusy() || XX_homeBusy() || dev.motor->fault()) ok=false;
    if(!mask || (mask&~7U)) ok=false;
    for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
      const uint32_t now=HAL_GetTick();
      if(inputs[i].sample(raw(i),now)) inputNotice|=1U<<i;
      const auto sensor=inputs[i].snapshot();
      if(sensor.stable==sensor.activeHigh) pressed|=1U<<i;
      if(!sensor.verified || !inputs[i].settled(now) ||
         !dev.motor->snapshot(i).armed || dev.command[i].homeBudget==0) ok=false;
    }
    mixed=ok && pressed!=0 && pressed!=mask;
    if(mixed) ok=false; // Some arms would need to reverse while others seek.
    if(ok) {
      // Discard old references after a stop even if foreground had not serviced it.
      jogMask=0; groupHomed=false; // Invalidate the previous group pose before starting any new HOME.
      if(observedEpoch!=dev.stopEpoch) for(auto &h:home) h.homed=false;
      observedEpoch=dev.stopEpoch; errorNotice=HomeError::None; doneNotice=0;
      for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
        home[i]=HomeAxis{};
        home[i].active=true; home[i].toward=dev.command[i].homeForward;
        home[i].budget=dev.command[i].homeBudget; home[i].epoch=dev.stopEpoch;
        home[i].cycleOrigin=counts[i];
        // Table reference: the count e latched on the table, if the arm is still there (one HOME per latch).
        const TableLatch t=tableLatch[i];
        const int64_t moved=static_cast<int64_t>(counts[i])-t.count;
        home[i].tableCount=t.count; home[i].tableMoved=clamp32(moved);
        home[i].table=home[i].toward?TableRef::None:
                      (!t.valid || t.epoch!=dev.stopEpoch)?TableRef::NoLatch:
                      magnitude(moved)>HOME_TABLE_SETTLE_COUNTS?TableRef::Moved:TableRef::Pending;
        tableLatch[i].valid=false;
      }
      homeMask=mask;
      if(!beginPhase(mask,pressed?Phase::Release:Phase::Seek,counts,HAL_GetTick())) {
        fail(255,HomeError::Start); ok=false;
      }
    }
  }
  if(mixed) { XX_write("HOME rejected: mixed switch states. Check u and starting pose. No STEP sent.\r\n"); return; }
  XX_write(ok?"HOME started. Verified CTHT polarity; ! stops all.\r\n":
              "HOME rejected: verify CTHT with l0/l1/l2 first; e; direction f/b then j<budget>; all axes IDLE and inputs stable.\r\n");
}
// Final SLOW contact of arm i, the new origin (count = this sample): CTHT angle from the table
// travel when the HOME started from a valid latch and travelled within the window, else nominal.
static void setEdgeAngle(uint8_t i,int32_t count) {
  HomeAxis &h=home[i];
  if(h.toward) return;
  int32_t edge=ArmTravel::nominalEdge[i];
  if(h.table==TableRef::Pending) {
    const int64_t travel=static_cast<int64_t>(count)-h.tableCount;
    h.tableTravel=clamp32(travel);
    if(magnitude(travel-ArmTravel::tableTravelCounts(i))>HOME_TABLE_WINDOW_COUNTS) h.table=TableRef::Window;
    else { edge=ArmTravel::tableContact(i)-ArmTravel::centiDegFromCounts(travel); h.table=TableRef::Used; }
  }
  ArmTravel::edgeAngle[i]=edge; h.edgeSet=edge;
}
void XX_homeTickISR(int32_t counts[3]) {
  if(!initialized || !dev.motorReady) return;
  const uint32_t now=HAL_GetTick();
  if(observedEpoch!=dev.stopEpoch) {
    bool wasActive=false;
    for(auto &h:home) {
      wasActive|=h.active; h.active=false; h.homed=false;
      if(h.phase!=Phase::Idle) h.phase=Phase::Fault;
    }
    observedEpoch=dev.stopEpoch; homeMask=0; doneNotice=0;
    if(wasActive) { errorNotice=HomeError::Stopped; errorAxis=255; }
    return;
  }
  const uint8_t mask=homeMask;
  if(!mask) {
    for(uint8_t i=0;i<3;++i) if(home[i].leavingContact) {
      IrqGuard lock;
      const int64_t down=-static_cast<int64_t>(counts[i]);
      const bool pressed=active(i); // raw level, reported with a fault
      // Judge the contact only on a level unchanged for HOME_DEBOUNCE_MS. A release
      // that bounces (seen on the robot 26/11/2026) or a short glitch while holding
      // HOME is neither a departure nor a new contact.
      const bool settled=inputs[i].settled(now);
      const bool released=settled && !pressedStable(i);
      const bool held=settled && pressedStable(i);
      const uint32_t pulses=home[i].departurePulses;
      const char *reason=nullptr;
      if(released) {
        if(!pulses) reason="release without command";
        else if(down<=0) reason="release without downward travel";
        else { home[i].leavingContact=false; continue; }
      } else if(down < -HOME_HELD_UP_TOLERANCE_COUNTS) reason="upper tolerance exceeded";
      else if(held && down>ArmTravel::stepsToCounts(HOME_CLEARANCE_PULSES)) reason="switch held beyond clearance";
      else if(held && pulses>=HOME_CLEARANCE_PULSES && !dev.motor->snapshot(i).busy) reason="switch held after departure budget";
      if(reason) {
        fail(i,HomeError::Switch,{reason,pressed,counts[i],pulses}); return;
      }
      // Project only the working sample for jog/NMPC at this verified contact.
      // The encoder origin and UART's raw position remain available for diagnosis.
      if(down<0) counts[i]=home[i].edgeCount;
    }
    for(uint8_t i=0;jogMask && i<3;++i) if(jogMask&(1U<<i)) {
      IrqGuard lock;
      const int64_t down=static_cast<int64_t>(home[i].edgeCount)-counts[i];
      if((active(i) && !home[i].leavingContact) || (hasUpperEdge(i) && !ArmTravel::within(i,down))) {
        XX_stopMotorISR(false);
        jogLimitAxis=i+1;
        return;
      }
      if(!dev.motor->snapshot(i).busy) jogMask&=static_cast<uint8_t>(~(1U<<i));
    }
    return;
  }
  int64_t travel[3]{};
  bool travelled[3]{};
  uint8_t ready=0;
  Phase phase=Phase::Idle;
  for(uint8_t i=0;i<3;++i) {
    // UART (higher priority) can interrupt this tick and STOP. Check before
    // any state-machine action; beginPhase also checks epoch under IrqGuard.
    IrqGuard lock;
    HomeAxis &h=home[i];
    if(!h.active || h.epoch!=dev.stopEpoch) continue;
    if(dev.motor->fault()) { fail(i,HomeError::Start); return; }
    if(mask==7) {
      const int64_t delta=static_cast<int64_t>(counts[i])-h.cycleOrigin;
      travel[i]=delta*(h.toward?signs[i]:-signs[i]); travelled[i]=true;
      for(uint8_t j=0;j<i;++j)
        if(travelled[j] && spreadExceeded(i,j,travel)) { fail(255,HomeError::Spread); return; }
    }
    StepState s=dev.motor->snapshot(i);
    const bool seek=seeksSwitch(h.phase);
    if(seek && !h.hit && active(i)==targetActive(h.phase)) {
      h.hit=true;
      if(h.phase==Phase::Seek) h.reached=true;
      if(h.phase==Phase::Slow) h.edgeCount=counts[i]; // 1 ms sampled contact reference.
      dev.motor->stop(i); // Finish the current OPM shot; do not rearm.
    }
    const int64_t measured=static_cast<int64_t>(counts[i])-h.startCount;
    const int64_t expected=ArmTravel::stepsToCounts(s.rising)*h.expectedSign;  // 2.5 CNT per STEP
    if(magnitude(measured-expected)>HOME_FOLLOW_ERROR_COUNTS) {
      fail(i,HomeError::Following); return;
    }
    if(now-h.startMs>h.timeoutMs) { fail(i,HomeError::Timeout); return; }
    if(s.busy) {
      if(now-h.progressMs>=HOME_STALL_MS) {
        if(s.rising-h.progressSteps>=HOME_PROGRESS_MIN_PULSES &&
           magnitude(static_cast<int64_t>(counts[i])-h.progressCount)<2) {
          fail(i,HomeError::Stall); return;
        }
        h.progressMs=now; h.progressSteps=s.rising; h.progressCount=counts[i];
      }
      continue;
    }
    if(seek && !h.hit) { fail(i,HomeError::Travel); return; }
    if(!h.stopped) { h.stopped=true; h.stopMs=now; h.stableMs=now; h.stillMs=now; h.stillCount=counts[i]; }
    // Standstill window restarts whenever the encoder leaves +-HOME_STILL_COUNTS.
    if(magnitude(static_cast<int64_t>(counts[i])-h.stillCount)>HOME_STILL_COUNTS) {
      h.stillCount=counts[i]; h.stillMs=now;
    }
    const bool required=seek?targetActive(h.phase):false;
    if(active(i)!=required) {
      h.stableMs=now;
      if(now-h.stopMs>1000U) { fail(i,HomeError::Switch); return; }
      continue;
    }
    if(now-h.stableMs<HOME_DEBOUNCE_MS || now-h.stopMs<HOME_SETTLE_MS) continue;
    // The origin is set at the final SLOW contact: wait until the driver has finished its lag.
    if(h.phase==Phase::Slow && now-h.stillMs<HOME_STILL_MS && now-h.stopMs<HOME_STILL_TIMEOUT_MS) continue;
    // Catch disconnected encoders on short completed moves, too.
    if(s.rising>=HOME_PROGRESS_MIN_PULSES && magnitude(measured)<2) {
      fail(i,HomeError::Stall); return;
    }
    ready|=1U<<i;
    phase=h.phase;
  }
  if(ready!=mask) return;
  // Recheck STOP after the last per-axis guard, before arming the next group job.
  IrqGuard lock;
  if(observedEpoch!=dev.stopEpoch) return;
  if(dev.motor->fault()) { fail(255,HomeError::Start); return; }
  Phase next=Phase::Idle;
  switch(phase) {
      case Phase::Release: next=Phase::ClearInitial; break;
      case Phase::ClearInitial: next=Phase::Seek; break;
      case Phase::Seek: next=Phase::Backoff; break;
      case Phase::Backoff: next=Phase::Clear; break;
      case Phase::Clear: next=Phase::Slow; break;
      case Phase::Slow:
        // Read all switches again before atomically committing any origin.
        for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
          if(!home[i].hit || !active(i) || !inputs[i].settled(now)) { fail(i,HomeError::Switch); return; }
          if(magnitude(static_cast<int64_t>(counts[i])-home[i].edgeCount)>HOME_CONTACT_DRIFT_COUNTS) {
            fail(i,HomeError::ContactDrift); return;
          }
        }
        for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
          setEdgeAngle(i,counts[i]);
          home[i].edgeCount=0;
          dev.encoder[i]->zeroAtLastSampleISR();
          counts[i]=0;
          home[i].active=false; home[i].homed=true; home[i].phase=Phase::Done;
          home[i].leavingContact=!home[i].toward;
        }
        groupHomed=mask==7 && !home[0].toward && !home[1].toward && !home[2].toward;
        doneNotice|=mask; homeMask=0; return;
      default: fail(255,HomeError::Start); return;
  }
  if(!beginPhase(mask,next,counts,now)) fail(255,HomeError::Start);
}
void XX_serviceHome() {
  if(watchInputs && HAL_GetTick()-lastWatchMs>=HOME_WATCH_PERIOD_MS) {
    uint8_t changed;
    { IrqGuard lock; changed=inputNotice; inputNotice=0; }
    lastWatchMs=HAL_GetTick();
    if(changed) XX_reportHomeInputs(changed);
  }
  uint8_t done,axis,jogAxis,contacts; HomeError error;
  HeldFaultSample held{};
  {
    IrqGuard lock;
    done=doneNotice; doneNotice=0; error=errorNotice; errorNotice=HomeError::None; axis=errorAxis;
    jogAxis=jogLimitAxis; jogLimitAxis=0;
    contacts=contactAtFault;
    held=heldAtFault;
    heldAtFault={};
  }
  if(jogAxis) {
    char line[80]; snprintf(line,sizeof(line),"JOG stopped: M%u CTHT or measured travel limit. HOME invalid.\r\n",jogAxis);
    XX_write(line);
  }
  if(error!=HomeError::None) {
    static const char *const reason[]={"none","STOP/reset permission","start/timer fault","travel limit",
      "phase timeout","switch failed to settle/release","encoder following/sign error","encoder stalled",
      "group encoder travel spread exceeded","final contact drift exceeded"};
    char line[150];
    snprintf(line,sizeof(line),"HOME aborted axis=%u: %s. All references invalid; STEP stopped, check before e.\r\n",
      axis==255?0:axis+1,reason[static_cast<uint8_t>(error)]);
    XX_write(line);
    if(error!=HomeError::Stopped) {
      if(held.reason) {
        const int64_t down=-static_cast<int64_t>(held.count);
        snprintf(line,sizeof(line),"HOME HOLD M%u: %s. CTHT=%u CNT=%ld down=%s%lu departure_pulses=%lu\r\n",
          axis+1,held.reason,static_cast<unsigned>(held.pressed),static_cast<long>(held.count),
          down<0?"-":"",static_cast<unsigned long>(magnitude(down)),static_cast<unsigned long>(held.departurePulses));
        XX_write(line);
      }
      snprintf(line,sizeof(line),"CTHT active at fault M1/M2/M3=%u,%u,%u\r\n",contacts&1U,(contacts>>1)&1U,(contacts>>2)&1U);
      XX_write(line);
    }
  }
  if(done) { XX_write("HOME completed for axis mask (bit0..2): "); char line[20]; snprintf(line,sizeof(line),"%u\r\n",done); XX_write(line); XX_reportHome(); }
}
// Where the CTHT angle of the last HOME came from (GROUP_HOME v4).
static void reportTable(uint8_t i,const HomeAxis &h) {
  char line[170];
  const long edge=ArmTravel::edgeAngle[i];
  if(edge!=h.edgeSet) snprintf(line,sizeof(line),"M%u CTHT angle %ld (0.01 deg) set by %%.\r\n",i+1,edge);
  else if(h.table==TableRef::Used)
    snprintf(line,sizeof(line),"M%u CTHT angle %ld (0.01 deg) = table %ld - %ld CNT travelled up (nominal %ld, %ld CNT).\r\n",
      i+1,edge,static_cast<long>(ArmTravel::tableContact(i)),static_cast<long>(h.tableTravel),
      static_cast<long>(ArmTravel::nominalEdge[i]),static_cast<long>(ArmTravel::tableTravelCounts(i)));
  else if(h.table==TableRef::Window)
    snprintf(line,sizeof(line),"M%u CTHT angle %ld (0.01 deg) nominal: %ld CNT from e to the switch, expected %ld +-%ld from the table.\r\n",
      i+1,edge,static_cast<long>(h.tableTravel),static_cast<long>(ArmTravel::tableTravelCounts(i)),
      static_cast<long>(HOME_TABLE_WINDOW_COUNTS));
  else if(h.table==TableRef::Moved)
    snprintf(line,sizeof(line),"M%u CTHT angle %ld (0.01 deg) nominal: the arm moved %ld CNT between e and h.\r\n",
      i+1,edge,static_cast<long>(h.tableMoved));
  else snprintf(line,sizeof(line),"M%u CTHT angle %ld (0.01 deg) nominal: no table count (d, lower the arms gently onto the table, e, h).\r\n",
    i+1,edge);
  XX_write(line);
}
void XX_reportHome() {
  static const char *const names[]={"IDLE","RELEASE","CLEAR_INITIAL","SEEK","BACKOFF","CLEAR","SLOW","DONE","FAULT"};
  char line[170];
  for(uint8_t i=0;i<3;++i) {
    HomeAxis h; bool input; uint32_t epoch; LimitSwitch::State sensor;
    { IrqGuard lock; h=home[i]; input=raw(i); epoch=dev.stopEpoch; sensor=inputs[i].snapshot(); }
    const int32_t count=dev.encoderReady?dev.encoder[i]->snapshot().count:0;
    const int64_t relative=static_cast<int64_t>(count)-h.edgeCount;
    const bool rangeOk=relative>=INT32_MIN && relative<=INT32_MAX;
    snprintf(line,sizeof(line),"HOME%u raw=%u active=%s active_HIGH=%u verified=%u %s homed=%u CNT=%ld edge_CNT=%ld relative_CNT=%ld\r\n",
      i+1,input,sensor.verified?(input==sensor.activeHigh?"1":"0"):"?",sensor.activeHigh,sensor.verified,
      names[static_cast<uint8_t>(h.phase)],h.homed && h.epoch==epoch,
      static_cast<long>(count),static_cast<long>(h.edgeCount),static_cast<long>(rangeOk?relative:0));
    XX_write(line);
    if(h.homed && h.epoch==epoch && !h.toward && rangeOk) {
      snprintf(line,sizeof(line),"M%u angles (0.01 deg): edge=%ld home=%ld current=%ld\r\n",i+1,
        static_cast<long>(ArmTravel::edgeAngle[i]),static_cast<long>(ArmTravel::angleCentiDeg(i,h.edgeCount)),
        static_cast<long>(ArmTravel::angleCentiDeg(i,-relative)));
      XX_write(line);
      reportTable(i,h);
    }
    if(!rangeOk) XX_write("Relative count exceeds int32 print range; reference must be renewed.\r\n");
  }
}
