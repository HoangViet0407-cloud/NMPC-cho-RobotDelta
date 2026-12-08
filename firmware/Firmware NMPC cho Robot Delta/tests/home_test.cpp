#include <cassert>
#include <iostream>
#include <string>
#include <cstdio>
#include "systemConfig.h"
#include "Libs/LimitSwitch.h"
#include <algorithm>

constexpr int HAL_OK=0, FLASH_TYPEPROGRAM_WORD=2;
static bool failFlashWrite=false;
static unsigned flashWrites=0;
static int HAL_FLASH_Unlock() { return HAL_OK; }
static int HAL_FLASH_Lock() { return HAL_OK; }
static void FLASH_FlushCaches() {}
static int HAL_FLASH_Program(uint32_t type,uintptr_t address,uint64_t value) {
  auto slot=reinterpret_cast<volatile uint32_t *>(address);
  assert(type==FLASH_TYPEPROGRAM_WORD && *slot==UINT32_MAX);
  ++flashWrites;
  if(failFlashWrite) return 1;
  *slot=static_cast<uint32_t>(value);
  return HAL_OK;
}
#include "Libs/HomeCalibration.h"
extern "C" { volatile uint32_t ctht_flash_words[homeCalibrationWords]; }

// Compile the actual XX_home.cpp with fake GPIO/motor/UART only.
#define ENCODER_TXS_DEVICE_H
class IrqGuard {};
struct StepJob { uint32_t pulses=0,hz=0; bool forward=false; };
struct StepState { bool armed=false,busy=false; uint32_t rising=0; };
struct EncoderState { int32_t count=0; };
struct FakeEncoder {
  EncoderState s;
  unsigned rebases=0;
  EncoderState snapshot() const { return s; }
  void zeroAtLastSampleISR() { s.count=0; ++rebases; }
};
struct FakeMotor {
  StepState states[3]{};
  StepJob jobs[3]{};
  uint32_t starts=0,stops=0;
  uint8_t lastMask=0;
  bool faulted=false;
  bool anyBusy() { return states[0].busy || states[1].busy || states[2].busy; }
  bool fault() { return faulted; }
  StepState snapshot(uint8_t i) { return states[i]; }
  bool start(uint8_t mask,const StepJob job[3]) {
    ++starts; lastMask=mask;
    for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) { states[i].busy=true; states[i].rising=0; jobs[i]=job[i]; }
    return true;
  }
  void stop(uint8_t i) { ++stops; states[i].busy=false; }
};
struct AxisCommand { uint32_t homeBudget=100; bool homeForward=true; };
inline FakeMotor motor;
inline FakeEncoder encoders[3];
struct Device {
  bool motorReady=true,encoderReady=true;
  uint32_t stopEpoch=0,commandEpoch=0;
  FakeMotor *motor=::std::addressof(::motor);
  FakeEncoder *encoder[3]={&encoders[0],&encoders[1],&encoders[2]};
  AxisCommand command[3]{};
};
inline Device dev;
inline std::string output;
bool XX_encodersAvailable(uint8_t) { return dev.encoderReady; }
void XX_write(const char *s) { output+=s; }
void XX_stopMotorISR(bool=false);
void XX_reportHome();
bool XX_homeBusy();
void XX_invalidateHome(uint8_t);
void XX_reportHomeInputs(uint8_t mask=7U);
#include "../App/XX_home.cpp"
void XX_stopMotorISR(bool) {
  for(auto &s:motor.states) { s.busy=false; s.armed=false; }
  ++dev.stopEpoch; XX_invalidateHome(7);
}
// One STEP is 2.5 CNT at 1600 STEP/rev: the encoder shows the nearest whole CNT of the total.
static int64_t pulseTally[3];
static void emitPulse(uint8_t i,bool forward) {
  const int64_t before=ArmTravel::stepsToCounts(pulseTally[i]);
  pulseTally[i]+=forward?-1:1; // DIR HIGH (f): CNT decreases
  encoders[i].s.count+=static_cast<int32_t>(ArmTravel::stepsToCounts(pulseTally[i])-before);
}
// Fewest STEP that cover a CNT distance.
static uint32_t stepsFor(int64_t counts) {
  return static_cast<uint32_t>((counts*ArmTravel::stepCountsDen+ArmTravel::stepCountsNum-1)/ArmTravel::stepCountsNum);
}
static void ticks(uint32_t n,bool runHome=false) {
  while(n--) {
    ++testMs; XX_homeInputTickISR();
    if(runHome) { int32_t counts[3]={encoders[0].s.count,encoders[1].s.count,encoders[2].s.count}; XX_homeTickISR(counts); }
  }
}
static void reset(bool a=false,bool b=false,bool c=false) {
  std::fill_n(ctht_flash_words,homeCalibrationWords,UINT32_MAX);
  flashWrites=0; failFlashWrite=false;
  testMs=0; gpio[0]=a; gpio[1]=b; gpio[2]=c;
  motor=FakeMotor{}; dev=Device{};
  for(auto &e:encoders) e=FakeEncoder{};
  for(auto &t:pulseTally) t=0;
  output.clear(); XX_initHome(); ticks(11);
}
static bool verified(uint8_t i) { return inputs[i].snapshot().verified; }
static void teach(uint8_t i) {
  const bool released=gpio[i];
  XX_teachHomeInput(static_cast<uint8_t>(1U<<i),0);
  gpio[i]=!released; ticks(11);
  XX_teachHomeInput(static_cast<uint8_t>(1U<<i),1);
  gpio[i]=released; ticks(11);
  XX_teachHomeInput(static_cast<uint8_t>(1U<<i),2);
  assert(verified(i));
}
// Default to upper switches (b). The mixed fixture also exercises per-axis DIR.
static void prepareGroup(uint8_t pressed=0,bool mixedDirections=false,uint32_t seekBudget=150) {
  reset();
  for(uint8_t i=0;i<3;++i) teach(i);
  for(uint8_t i=0;i<3;++i) {
    dev.command[i].homeForward=mixedDirections && i!=1;
    encoders[i].s.count=(i+1)*1000;
    motor.states[i].armed=true;
    dev.command[i].homeBudget=seekBudget;
    gpio[i]=(pressed&(1U<<i))!=0;
  }
  ticks(11);
  XX_startHome(7);
}
// Creep: after its final SLOW contact M3's encoder keeps rising 1 CNT per 20 ms for 10 CNT, like
// the CZ880 finishing its lag (robot 28/11/2026). Dither: it never stands still (0/+2 CNT).
enum class FinalProbe { Normal, Stop, MissingM2, Creep, Dither };
static unsigned creepSteps=0;
constexpr unsigned creepTotal=10;
// Steps fake motors, encoders and switches (switch i pressed from position edge[i] in STEP toward
// it) until the group HOME ends or maxMs. Returns false for the STOP probe, which ends it itself.
static bool simulateGroup(const int edge[3],FinalProbe probe,int finalDrift,unsigned maxMs,bool &sawWaiting) {
  int position[3]={0,0,0};
  sawWaiting=false; creepSteps=0;
  for(unsigned ms=0;ms<maxMs && XX_homeBusy();++ms) {
    for(uint8_t i=0;i<3;++i) {
      assert(home[i].phase==home[0].phase && !home[i].homed);
      auto &s=motor.states[i];
      const auto &job=motor.jobs[i];
      if(home[i].phase==Phase::Seek) assert(job.hz==HOME_SEEK_HZ);
      if(home[i].phase==Phase::Slow) assert(job.hz==HOME_SLOW_HZ);
      if(s.busy && ms%(1000/job.hz)==0) {
        position[i]+=job.forward==dev.command[i].homeForward?1:-1;
        emitPulse(i,job.forward);
        if(++s.rising==job.pulses) s.busy=false;
      }
      gpio[i]=position[i]>=edge[i];
      if(i==1 && probe==FinalProbe::MissingM2 && home[i].phase==Phase::Slow) gpio[i]=false;
      if(i==2 && home[i].phase==Phase::Slow && home[i].hit) {
        if(probe==FinalProbe::Creep) {
          if(creepSteps<creepTotal && ms%20==0) { ++encoders[i].s.count; ++creepSteps; }
        } else if(probe==FinalProbe::Dither) encoders[i].s.count=home[i].edgeCount+((ms/20)%2?2:0);
        else encoders[i].s.count=home[i].edgeCount+finalDrift;
      }
    }
    if(probe==FinalProbe::Stop && home[0].phase==Phase::Slow && !motor.anyBusy()) {
      XX_stopMotorISR(); ticks(1,true);
      for(unsigned i=0;i<3;++i) assert(!encoders[i].rebases && !home[i].homed);
      assert(!doneNotice && !XX_homeReferences(nullptr));
      return false;
    }
    ticks(1,true);
    if(home[0].phase==Phase::Seek && !motor.states[0].busy && motor.states[2].busy)
      sawWaiting=true;
    if(home[0].phase==Phase::Release && motor.states[0].busy && !motor.states[2].busy)
      sawWaiting=true;
  }
  return true;
}
static void runGroup(bool startPressed,FinalProbe probe=FinalProbe::Normal,int finalDrift=0) {
  prepareGroup(startPressed?7:0,startPressed);
  assert(motor.starts==1 && motor.lastMask==7);
  assert(home[0].phase==(startPressed?Phase::Release:Phase::Seek));
  // The last switch in a released start is 55 pulses (137 CNT at 2.5 CNT per STEP) past the first.
  const int releasedM2=probe==FinalProbe::MissingM2?32:85; // Keep this missed edge inside the group-spread limit.
  const int edge[3]={startPressed?-21:30,startPressed?-11:releasedM2,startPressed?-1:75};
  bool sawWaiting=false;
  if(!simulateGroup(edge,probe,finalDrift,10000,sawWaiting)) return;
  // Creep the origin would miss: whatever the driver still moves after the origin shows up as CNT.
  if(probe==FinalProbe::Creep) for(;creepSteps<creepTotal;++creepSteps) ++encoders[2].s.count;
  if(probe==FinalProbe::MissingM2) {
    assert(!XX_homeBusy() && !doneNotice && errorNotice==HomeError::Travel && errorAxis==1);
    assert(!XX_homeReferences(nullptr) && !motor.anyBusy());
    for(unsigned i=0;i<3;++i) assert(!home[i].homed && !encoders[i].rebases);
    return;
  }
  if(finalDrift>HOME_CONTACT_DRIFT_COUNTS || finalDrift < -HOME_CONTACT_DRIFT_COUNTS) {
    assert(errorNotice==HomeError::ContactDrift && errorAxis==2 && !doneNotice);
    assert(!XX_homeReferences(nullptr) && !motor.anyBusy());
    for(unsigned i=0;i<3;++i) assert(!home[i].homed && !encoders[i].rebases);
    return;
  }
  assert(sawWaiting && !XX_homeBusy() && doneNotice==7);
  assert(motor.starts==(startPressed?6U:4U));
  for(uint8_t i=0;i<3;++i) {
    assert(home[i].homed && home[i].phase==Phase::Done && gpio[i]);
    assert(encoders[i].s.count==0 && encoders[i].rebases==1);
    assert(home[i].edgeCount==0);
  }
  assert(XX_homeReferences(nullptr)==!startPressed);
  if(!startPressed) {
    XX_reportHome();
    assert(output.find("homed=1 CNT=0 edge_CNT=0 relative_CNT=0")!=std::string::npos);
    const long e2=ArmTravelLimits::upperSwitch[1];
    char want[160];
    snprintf(want,sizeof want,"M2 angles (0.01 deg): edge=%ld home=%ld current=%ld",e2,e2,e2);
    assert(output.find(want)!=std::string::npos);
    encoders[1].s.count=-100; XX_reportHome();   // 100 CNT down = 0.90 deg
    snprintf(want,sizeof want,"M2 angles (0.01 deg): edge=%ld home=%ld current=%ld",e2,e2,e2+90);
    assert(output.find(want)!=std::string::npos);
    encoders[1].s.count=0;
    // No e on the table before this HOME (GROUP_HOME v4): nominal CTHT angle, and why.
    snprintf(want,sizeof want,"M2 CTHT angle %ld (0.01 deg) nominal: no table count (d, lower the arms gently onto the table, e, h).",e2);
    assert(output.find(want)!=std::string::npos && home[1].table==TableRef::NoLatch);
  }
}
// Switch angles for a test case: the angles in use and the nominal ones, which a HOME without a table
// count restores (GROUP_HOME v4). A travel is the table angle minus the switch angle (0.01 deg).
static void setAngles(const int32_t angle[3]) {
  std::copy(angle,angle+3,ArmTravel::edgeAngle);
  std::copy(angle,angle+3,ArmTravel::nominalEdge);
}
static void setTravels(const int32_t travel[3]) {
  int32_t angle[3];
  for(uint8_t i=0;i<3;++i) angle[i]=ArmTravel::tableContact(i)-travel[i];
  setAngles(angle);
}
// Upper switches at different distances from the table, as on the robot until 30/11/2026 (M2 at 22 deg,
// M1/M3 at 14 deg, table 54 deg: 32 against 40 deg; a '%' calibration can still set such angles). From the
// table M2 stops 889 CNT earlier; the robot (28/11/2026) then tripped the 800 CNT spread just before M1/M3
// reached their switches. That travel is allowed now. M2 travelling 800 CNT beyond the stopped M1/M3 is
// not explained by the switches (robot: M2 coupling slip, repaired 30/11/2026) and still trips. With equal
// travels no extra travel is allowed; the nominal angles (defaults: 11.65/11.00/13.15 deg against the
// tables 52.3/53.8/54.8 deg, 04/12/2026) let M3 and M2 travel their longer distance after M1 stops.
static void checkSwitchAngleSpread() {
  const int32_t travels[3]={4000,3200,4000};
  setTravels(travels);
  const uint32_t budget=2200;
  const int level[3]={1790,1460,1800};   // STEP to each switch, as HOME from the table on the robot
  prepareGroup(0,false,budget);
  bool sawWaiting=false;
  assert(simulateGroup(level,FinalProbe::Normal,0,20000,sawWaiting));
  assert(!XX_homeBusy() && doneNotice==7 && errorNotice==HomeError::None);
  for(uint8_t i=0;i<3;++i) assert(home[i].homed && encoders[i].s.count==0);
  const int slipped[3]={1790,2400,1800};
  prepareGroup(0,false,budget);
  assert(simulateGroup(slipped,FinalProbe::Normal,0,20000,sawWaiting));
  assert(errorNotice==HomeError::Spread && !XX_homeBusy() && !doneNotice);
  // M1 stopped at 1790 STEP; the trip comes 321 STEP (802.5 CNT) later, as on the robot (1793/2114).
  assert(motor.states[1].rising>=2110 && motor.states[1].rising<=2112);
  for(uint8_t i=0;i<3;++i) assert(!home[i].homed);
  // Equal travels: a level start reaches the three switches together and homes; M2 stopping
  // 330 STEP (825 CNT) before M1/M3 is no longer explained by a switch angle and trips.
  const int32_t equalTravels[3]={4000,4000,4000};
  setTravels(equalTravels);
  const int together[3]={1790,1785,1800};
  prepareGroup(0,false,budget);
  assert(simulateGroup(together,FinalProbe::Normal,0,20000,sawWaiting));
  assert(!XX_homeBusy() && doneNotice==7 && errorNotice==HomeError::None);
  prepareGroup(0,false,budget);
  assert(simulateGroup(level,FinalProbe::Normal,0,20000,sawWaiting));
  assert(errorNotice==HomeError::Spread && !XX_homeBusy() && !doneNotice);
  // Nominal angles, the defaults (11.65/11.00/13.15 deg, 04/12/2026): from the table 4517/4756/4628 CNT.
  // The robot logged 4473/4769/4640 CNT = 1789/1908/1856 STEP (01/12/2026): M1 stops first, M3 travels
  // 100 more 0.01 deg (111 CNT allowed) and M2 215 more (238 CNT allowed): homes. M2 slipping 330 STEP
  // past its switch trips 800 CNT beyond that allowance: M1 stopped at 1789 STEP (4473 CNT), M2 trips
  // above 4473 + 1038 = 5511 CNT -> 2205 STEP, before its switch (2238).
  setAngles(ArmTravelLimits::upperSwitch);
  const uint32_t longer=2600;
  const int measured[3]={1789,1908,1856};
  prepareGroup(0,false,longer);
  assert(simulateGroup(measured,FinalProbe::Normal,0,20000,sawWaiting));
  assert(!XX_homeBusy() && doneNotice==7 && errorNotice==HomeError::None);
  for(uint8_t i=0;i<3;++i) assert(home[i].homed && encoders[i].s.count==0);
  const int measuredSlip[3]={1789,2238,1856};
  prepareGroup(0,false,longer);
  assert(simulateGroup(measuredSlip,FinalProbe::Normal,0,20000,sawWaiting));
  assert(errorNotice==HomeError::Spread && !XX_homeBusy() && !doneNotice);
  assert(motor.states[1].rising>=2203 && motor.states[1].rising<=2207);
  for(uint8_t i=0;i<3;++i) assert(!home[i].homed);
}
static void checkJogEnvelope() {
  runGroup(false);
  StepJob jobs[3]{};
  jobs[1]={1,100,true};
  int32_t counts[3]={0,encoders[1].s.count,0};
  assert(XX_startGuardedJog(2,jobs,counts));
  motor.states[1].busy=false; encoders[1].s.count=-5; gpio[1]=false; ticks(1,true);
  assert(home[1].leavingContact && XX_homeReferences(nullptr)); // release not yet stable
  ticks(HOME_DEBOUNCE_MS,true);
  assert(!home[1].leavingContact && XX_homeReferences(nullptr));
  const unsigned before=motor.starts;
  // M2: switch angle + maxDownCounts = lower limit (nominal 11.00 deg to 49.8 = table 53.8 - 4, 04/12/2026:
  // 3880 x 40000 / 36000 = 4311 CNT; 11.11 to 50 deg gave 4321, 14 deg 4000). A 1-STEP jog spans 2.5 CNT,
  // checked as 3.
  const int32_t span=static_cast<int32_t>(ArmTravel::stepsToCounts(1));
  const int32_t down=ArmTravel::maxDownCounts(1);
  assert(down==(ArmTravelLimits::lowerLimit[1]-ArmTravelLimits::upperSwitch[1])*ArmTravel::countsPerTurn/36000);
  counts[1]=home[1].edgeCount-(down-span+1);
  assert(!XX_startGuardedJog(2,jobs,counts) && motor.starts==before);
  counts[1]=home[1].edgeCount-(down-span);
  assert(XX_startGuardedJog(2,jobs,counts));
  encoders[1].s.count=home[1].edgeCount-(down+1);
  ticks(1,true);
  assert(!motor.anyBusy() && !home[1].homed && jogLimitAxis==2);
  assert(!XX_homeReferences(nullptr));
}
static void checkFinalContactGuards() {
  runGroup(false);
  encoders[2].s.count=20;
  int32_t heldCounts[]={0,0,20};
  XX_homeTickISR(heldCounts);
  assert(XX_homeReferences(nullptr) && heldCounts[2]==0 && encoders[2].s.count==20);
  heldCounts[2]=20;
  StepJob away[3]{}; away[2]={1,HOME_SLOW_HZ,true};
  assert(XX_startGuardedJog(4,away,heldCounts));
  ticks(1,true); assert(XX_homeReferences(nullptr));
  encoders[2].s.count=21;
  ticks(1,true);
  assert(!XX_homeReferences(nullptr) && errorNotice==HomeError::Switch && errorAxis==2);
  encoders[2].s.count=4; // Later status cannot overwrite the triggering sample.
  XX_serviceHome();
  assert(output.find("HOME HOLD M3: upper tolerance exceeded. CTHT=1 CNT=21 down=-21 departure_pulses=1")!=std::string::npos);
  runGroup(false);
  StepJob jobs[3]{};
  int32_t counts[3]{};
  jobs[1]={1,HOME_SLOW_HZ,false};
  assert(!XX_startWorkSteps(2,jobs)); // Motion into the verified contact.
  jobs[1]={HOME_CLEARANCE_PULSES+1,HOME_SLOW_HZ,true};
  assert(!XX_startWorkSteps(2,jobs));
  jobs[1].pulses=HOME_CLEARANCE_PULSES/2;
  assert(XX_startWorkSteps(2,jobs)); motor.states[1].busy=false; encoders[1].s.count=-50; ticks(1,true);
  assert(XX_startWorkSteps(2,jobs)); motor.states[1].busy=false; encoders[1].s.count=-100; ticks(1,true);
  assert(!XX_homeReferences(nullptr) && errorNotice==HomeError::Switch && errorAxis==1);
  runGroup(false);
  // A glitch shorter than the debounce while holding HOME keeps the references.
  gpio[1]=false; ticks(HOME_DEBOUNCE_MS-1,true); gpio[1]=true; ticks(HOME_DEBOUNCE_MS+1,true);
  assert(groupHomed && XX_homeReferences(nullptr) && errorNotice==HomeError::None);
  gpio[1]=false; ticks(HOME_DEBOUNCE_MS+1,true); // Contact lost without an order away.
  assert(!groupHomed && errorAxis==1);
  gpio[1]=true;
  XX_serviceHome();
  assert(output.find("HOME HOLD M2: release without command. CTHT=0 CNT=0 down=0 departure_pulses=0")!=std::string::npos);
  assert(output.find("CTHT active at fault M1/M2/M3=1,0,1")!=std::string::npos);
  runGroup(false);
  jobs[1].pulses=5;
  assert(XX_startGuardedJog(2,jobs,counts)); encoders[1].s.count=-5;
  // A release that bounces (open 1 ms, closed 2 ms, open) is still leaving, not a new contact.
  gpio[1]=false; ticks(1,true); gpio[1]=true; ticks(2,true); gpio[1]=false; ticks(3,true);
  assert(home[1].leavingContact && XX_homeReferences(nullptr) && errorNotice==HomeError::None);
  ticks(HOME_DEBOUNCE_MS,true);
  assert(!home[1].leavingContact && XX_homeReferences(nullptr));
  motor.states[1].busy=false; ticks(1,true); assert(!jogMask);
  // After the confirmed departure a short glitch is ignored, also by an NMPC commit...
  gpio[1]=true; ticks(HOME_DEBOUNCE_MS-1,true);
  StepJob more[3]{}; more[1]={1,HOME_SLOW_HZ,true};
  assert(XX_homeReferences(nullptr) && XX_startWorkSteps(2,more));
  motor.states[1].busy=false; gpio[1]=false; ticks(1,true);
  assert(XX_homeReferences(nullptr));
  // ...but a contact that stays stable invalidates the work references.
  gpio[1]=true; ticks(HOME_DEBOUNCE_MS+1,true);
  assert(!XX_homeReferences(nullptr) && !XX_startWorkSteps(2,more));
  prepareGroup();
  gpio[0]=gpio[2]=true;
  motor.states[1].busy=false; ticks(1,true);
  assert(!doneNotice && !groupHomed && !XX_homeReferences(nullptr));
  for(auto &e:encoders) assert(e.rebases==0);
  XX_serviceHome();
  assert(output.find("CTHT active at fault M1/M2/M3=1,0,1")!=std::string::npos);
}
static void checkMeasuredUpwardMove() {
  prepareGroup();
  const int measuredDelta[3]={99,105,105};
  const uint32_t rising=stepsFor(105); // 105 CNT up: 42 STEP at 2.5 CNT per STEP
  assert(ArmTravel::stepsToCounts(rising)==105);
  for(uint8_t i=0;i<3;++i) {
    assert(!motor.jobs[i].forward);
    motor.states[i].rising=rising;
    encoders[i].s.count+=measuredDelta[i];
  }
  ticks(1,true);
  assert(XX_homeBusy() && errorNotice==HomeError::None);

  // Same command with all encoders actually counting down must still abort.
  prepareGroup();
  for(uint8_t i=0;i<3;++i) {
    motor.states[i].rising=rising;
    encoders[i].s.count-=105;
  }
  ticks(1,true);
  assert(errorNotice==HomeError::Following && !motor.anyBusy() && !XX_homeBusy());
}
static void groupFaults() {
  prepareGroup(1);
  assert(motor.starts==0 && !XX_homeBusy() && output.find("mixed")!=std::string::npos);

  prepareGroup();
  gpio[0]=gpio[1]=true; ticks(150,true);
  assert(motor.starts==1 && !motor.states[0].busy && !motor.states[1].busy && motor.states[2].busy);
  XX_stopMotorISR(); ticks(300,true);
  assert(motor.starts==1 && !XX_homeBusy() && doneNotice==0);
  for(const auto &h:home) assert(!h.homed);

  const uint32_t beyond=stepsFor(HOME_GROUP_MAX_SPREAD_COUNTS+1); // 321 STEP = 803 CNT
  prepareGroup(0,false,beyond+20);
  // A motor that really moved farther than its peers: local following is good.
  motor.states[2].rising=beyond;
  encoders[2].s.count+=static_cast<int32_t>(ArmTravel::stepsToCounts(beyond));
  ticks(1,true);
  assert(errorNotice==HomeError::Spread && !motor.anyBusy() && !XX_homeBusy());

  prepareGroup();
  for(unsigned step=0;step<150;++step) {
    for(uint8_t i=0;i<3;++i) {
      emitPulse(i,dev.command[i].homeForward);
      if(++motor.states[i].rising==motor.jobs[i].pulses) motor.states[i].busy=false;
    }
    ticks(10,true);
  }
  assert(errorNotice==HomeError::Travel && doneNotice==0 && !motor.anyBusy());

  prepareGroup(7);
  assert(motor.jobs[0].pulses==HOME_GROUP_LOCAL_SEARCH_PULSES);
  ticks(1,true);
  motor.faulted=true;
  ticks(1,true);
  assert(errorNotice==HomeError::Start && !motor.anyBusy());
}
static void checkSpreadWhileFirstArmWaits() {
  // The exact 800 CNT boundary needs equal travels from the table (no switch allowance); the nominal
  // angles are restored at the end (checkSwitchAngleSpread covers them).
  const int32_t equalTravels[3]={4000,4000,4000};
  setTravels(equalTravels);
  constexpr int firstTravel=4515;
  constexpr int maxTravel=firstTravel+HOME_GROUP_MAX_SPREAD_COUNTS;
  prepareGroup(0,false,stepsFor(maxTravel+1)+20);
  for(uint8_t i=0;i<3;++i) {
    motor.states[i].rising=stepsFor(4520);
    encoders[i].s.count+=i==0?4515:4520;
  }
  gpio[0]=true;
  ticks(1,true);
  assert(!motor.states[0].busy && home[0].phase==Phase::Seek);

  // Replay the observed 205-count spread, then exercise the exact trip boundary.
  for(int delta:{4720,maxTravel,maxTravel+1}) {
    for(uint8_t i=1;i<3;++i) {
      encoders[i].s.count=home[i].cycleOrigin+delta;
      motor.states[i].rising=stepsFor(delta);
    }
    ticks(1,true);
    if(delta<=maxTravel) {
      assert(errorNotice==HomeError::None && XX_homeBusy());
      assert(!motor.states[0].busy && motor.states[1].busy && motor.states[2].busy);
    }
  }
  assert(errorNotice==HomeError::Spread && !motor.anyBusy() && !XX_homeBusy());
  assert(!home[0].homed && !home[1].homed && !home[2].homed);
  setAngles(ArmTravelLimits::upperSwitch);
}
// GROUP_HOME v4 (04/12/2026): e latches each arm's count where it rests on the table, before ENA LOW; a
// HOME from there sets the CTHT angle to the table angle (52.3/53.8/54.8 deg) minus the CNT travelled up
// to the final contact, if that is within 1 deg (111 CNT, 05/12/2026) of the nominal travel (11.65/11.00/13.15 deg:
// 4517/4756/4628 CNT). The robot logged 4473/4770/4640 CNT from the table (1789/1908/1856 STEP, 01/12/2026).
// afterLatch: CNT each encoder moves between e and h (the driver snaps the rotor on ENA LOW).
static void tableHome(const int edge[3],const int32_t afterLatch[3],uint8_t latch=7,bool stopAfterE=false) {
  reset();
  for(uint8_t i=0;i<3;++i) teach(i);
  int32_t counts[3];
  for(uint8_t i=0;i<3;++i) {
    counts[i]=encoders[i].s.count=(i+1)*1000;
    dev.command[i].homeForward=false; dev.command[i].homeBudget=2600;
  }
  XX_homeLatchTable(latch,counts);
  if(stopAfterE) { ++dev.stopEpoch; dev.commandEpoch=dev.stopEpoch; }
  for(uint8_t i=0;i<3;++i) { motor.states[i].armed=true; encoders[i].s.count+=afterLatch[i]; }
  ticks(11);
  XX_startHome(7);
  for(uint8_t i=0;i<3;++i) assert(!tableLatch[i].valid);   // one HOME per e
  bool sawWaiting=false;
  assert(simulateGroup(edge,FinalProbe::Normal,0,20000,sawWaiting));
  assert(!XX_homeBusy() && doneNotice==7 && errorNotice==HomeError::None);
  for(uint8_t i=0;i<3;++i) assert(home[i].homed && encoders[i].s.count==0 && home[i].edgeSet==ArmTravel::edgeAngle[i]);
  output.clear(); XX_reportHome();
}
static bool reported(const char *text) { return output.find(text)!=std::string::npos; }
static void checkTableReference() {
  setAngles(ArmTravelLimits::upperSwitch);
  assert(ArmTravel::tableTravelCounts(0)==4517 && ArmTravel::tableTravelCounts(1)==4756 &&
         ArmTravel::tableTravelCounts(2)==4628);
  const int32_t still[3]={0,0,0};
  // The robot's travels: CTHT 12.04/10.87/13.04 deg, the angle the switches really sit at today.
  const int robot[3]={1789,1908,1856};
  tableHome(robot,still);
  for(uint8_t i=0;i<3;++i) assert(home[i].table==TableRef::Used);
  assert(ArmTravel::edgeAngle[0]==1204 && ArmTravel::edgeAngle[1]==1087 && ArmTravel::edgeAngle[2]==1304);
  assert(reported("M1 CTHT angle 1204 (0.01 deg) = table 5230 - 4473 CNT travelled up (nominal 1165, 4517 CNT)."));
  assert(reported("M2 CTHT angle 1087 (0.01 deg) = table 5380 - 4770 CNT travelled up (nominal 1100, 4756 CNT)."));
  assert(reported("M3 CTHT angle 1304 (0.01 deg) = table 5480 - 4640 CNT travelled up (nominal 1315, 4628 CNT)."));
  assert(reported("M1 angles (0.01 deg): edge=1204 home=1204 current=1204"));
  // The lower limit stays 4 deg above the table: 48.3 deg is 4028 CNT below a 12.04 deg CTHT, and
  // 4473 - 4028 = 445 CNT = 4.0 deg above the table (nominal 11.65 deg would allow 4072 CNT).
  assert(ArmTravel::maxDownCounts(0)==4028 && ArmTravel::lowerAngle(0)==ArmTravelLimits::lowerLimit[0]);
  // A switch that trips 18 STEP (45 CNT) higher on M1: the CTHT angle follows it (11.64 deg).
  const int later[3]={1807,1908,1856};
  tableHome(later,still);
  assert(home[0].table==TableRef::Used && home[0].tableTravel==4518 && ArmTravel::edgeAngle[0]==1164);
  // ENA LOW snaps the rotors -30/-13/-3 CNT inside the gear backlash (robot 04/12/2026) while the arms
  // stay on the table: the HOME takes the backlash up again (12/5/1 STEP more), same angles.
  const int32_t snap[3]={-30,-13,-3};
  const int snapped[3]={1801,1913,1857};
  tableHome(snapped,snap);
  for(uint8_t i=0;i<3;++i) assert(home[i].table==TableRef::Used && home[i].tableMoved==snap[i]);
  assert(ArmTravel::edgeAngle[0]==1204 && ArmTravel::edgeAngle[1]==1087 && ArmTravel::edgeAngle[2]==1304);
  // The shortest M1 travel logged (4460 CNT, 04/12/2026) was outside the old 0.5 deg window: now used.
  const int shortest[3]={1784,1908,1856};
  tableHome(shortest,still);
  assert(home[0].table==TableRef::Used && home[0].tableTravel==4460 && ArmTravel::edgeAngle[0]==1216);
  // Window, both edges: M1 -111 CNT (4406) used, M2 +112 CNT (4868) nominal; then M1 -112 nominal, M2 +111 used.
  const int edges[3]={1762,1946,1856};
  const int32_t lowIn[3]={1,3,0};
  tableHome(edges,lowIn);
  assert(home[0].table==TableRef::Used && home[0].tableTravel==4406 && ArmTravel::edgeAngle[0]==1265);
  assert(home[1].table==TableRef::Window && home[1].tableTravel==4868 && ArmTravel::edgeAngle[1]==1100);
  assert(reported("M2 CTHT angle 1100 (0.01 deg) nominal: 4868 CNT from e to the switch, expected 4756 +-111 from the table."));
  const int32_t highIn[3]={0,2,0};
  tableHome(edges,highIn);
  assert(home[0].table==TableRef::Window && home[0].tableTravel==4405 && ArmTravel::edgeAngle[0]==1165);
  assert(home[1].table==TableRef::Used && home[1].tableTravel==4867 && ArmTravel::edgeAngle[1]==1000);
  // An arm moved more than 60 CNT between e and h is no longer known to rest on the table: nominal.
  const int32_t moved[3]={60,61,-61};
  const int shifted[3]={1765,1884,1881};
  tableHome(shifted,moved);
  assert(home[0].table==TableRef::Used && home[0].tableTravel==4473 && ArmTravel::edgeAngle[0]==1204);
  assert(home[1].table==TableRef::Moved && ArmTravel::edgeAngle[1]==1100 && home[2].table==TableRef::Moved);
  assert(reported("M2 CTHT angle 1100 (0.01 deg) nominal: the arm moved 61 CNT between e and h."));
  assert(reported("M3 CTHT angle 1315 (0.01 deg) nominal: the arm moved -61 CNT between e and h."));
  // A STOP after e, or z (XX_homeForgetTable), leaves no table count: nominal angles.
  tableHome(robot,still,7,true);
  for(uint8_t i=0;i<3;++i) assert(home[i].table==TableRef::NoLatch && ArmTravel::edgeAngle[i]==ArmTravelLimits::upperSwitch[i]);
  assert(reported("M1 CTHT angle 1165 (0.01 deg) nominal: no table count (d, lower the arms gently onto the table, e, h)."));
  tableHome(robot,still,5);
  assert(home[0].table==TableRef::Used && home[1].table==TableRef::NoLatch && home[2].table==TableRef::Used);
  assert(ArmTravel::edgeAngle[1]==1100);
  int32_t counts[3]={0,0,0};
  XX_homeLatchTable(7,counts); XX_homeForgetTable(2);
  assert(tableLatch[0].valid && !tableLatch[1].valid && tableLatch[2].valid);
  // '%' after the HOME replaces the angle in use (and the nominal one): the report says so.
  tableHome(robot,still);
  const int32_t calibrated[3]={1190,1087,1304};
  setAngles(calibrated);
  output.clear(); XX_reportHome();
  assert(reported("M1 CTHT angle 1190 (0.01 deg) set by %."));
  assert(reported("M2 CTHT angle 1087 (0.01 deg) = table 5380 - 4770 CNT travelled up (nominal 1087, 4770 CNT)."));
  setAngles(ArmTravelLimits::upperSwitch);
}
static void checkCalibrationPersistence() {
  reset(true,false,true);
  teach(0); teach(1); teach(2);
  assert(flashWrites==3 && output.find("polarity saved in FLASH")!=std::string::npos);
  gpio[0]=false;  // Switch 1 is physically held at reboot (active LOW).
  XX_initHome();
  assert(verified(0) && verified(1) && verified(2));
  assert(!inputs[0].settled(testMs));
  ticks(11);
  assert(active(0) && !active(1) && !active(2));
  assert(inputs[1].snapshot().activeHigh && !inputs[2].snapshot().activeHigh);
  XX_reportHomeInputs(); XX_reportHome();
  assert(flashWrites==3 && motor.starts==0 && !home[0].homed && !home[1].homed && !home[2].homed);

  XX_teachHomeInput(2,0); // Changing the wiring must revoke this axis across power loss.
  XX_initHome(); ticks(11);
  assert(verified(0) && !verified(1) && verified(2));
  motor.states[1].armed=true; XX_startHome(2); assert(!XX_homeBusy());
  motor.states[1].armed=false;
  XX_teachHomeInput(2,0);
  gpio[1]=true; ticks(11); XX_teachHomeInput(2,1);
  gpio[1]=false; ticks(11); failFlashWrite=true; XX_teachHomeInput(2,2);
  assert(!verified(1) && output.find("FLASH SAVE FAILED")!=std::string::npos);
  failFlashWrite=false;
  XX_initHome(); ticks(11); assert(verified(0) && !verified(1) && verified(2));
  teach(1);

  // After the three initial records, revocation and successful re-teach,
  // the latest slot is 4; a torn slot 5 must not resurrect an older profile.
  ctht_flash_words[5]=0xc77fffffU;
  XX_initHome(); ticks(11);
  assert(!verified(0) && !verified(1) && !verified(2));
  teach(2);
  XX_initHome(); ticks(11); assert(!verified(0) && !verified(1) && verified(2));

  std::fill_n(ctht_flash_words,homeCalibrationWords,HomeCalibration::encode({7,0}));
  XX_initHome(); ticks(11); XX_teachHomeInput(1,0);
  assert(!verified(0) && inputs[0].snapshot().teachStage==0);
  assert(output.find("FLASH SAVE FAILED")!=std::string::npos && !motor.anyBusy());
}
int main() {
  // Debounce and wraparound, both polarities, no accepting an unchanged pin.
  LimitSwitch s;
  s.init(true,UINT32_MAX-5U,10,false);
  assert(!s.canTeach(0,UINT32_MAX));
  s.sample(true,4); assert(s.settled(4));
  assert(s.teach(0,4)); assert(!s.teach(1,4));
  s.sample(false,5); s.sample(true,8); s.sample(false,10);
  s.sample(false,19); assert(!s.canTeach(1,19));
  s.sample(false,20); assert(s.teach(1,20));
  assert(!s.teach(2,20));
  s.sample(true,21); s.sample(true,31); assert(s.teach(2,31));
  assert(s.snapshot().verified && !s.snapshot().activeHigh && s.snapshot().transitions==2);
  s.init(true,0,10,false); assert(!s.snapshot().verified);

  reset(); // Unverified h never starts a motor, even with arm/budget.
  motor.states[0].armed=true; XX_startHome(1); assert(motor.starts==0);
  XX_teachHomeInput(1,0); assert(inputs[0].snapshot().teachStage==0); // armed blocks teach
  motor.states[0].armed=false;
  XX_teachHomeInput(1,1); assert(inputs[0].snapshot().teachStage==0);
  XX_teachHomeInput(1,0); XX_teachHomeInput(1,1); assert(!verified(0)); // stuck
  gpio[0]=true; ticks(1); XX_teachHomeInput(1,1); assert(inputs[0].snapshot().teachStage==1);
  ticks(10); XX_teachHomeInput(1,1); assert(inputs[0].snapshot().teachStage==2);
  gpio[0]=false; ticks(11); XX_teachHomeInput(1,2); assert(verified(0));
  assert(!verified(1) && !verified(2) && motor.starts==0);
  assert(output.find("VERIFIED")!=std::string::npos);

  reset(true,false,true); teach(0); teach(1); teach(2);
  assert(!inputs[0].snapshot().activeHigh && inputs[1].snapshot().activeHigh && !inputs[2].snapshot().activeHigh);
  XX_reportHomeInputs(); assert(output.find("pressed=0")!=std::string::npos);
  XX_toggleHomeWatch(); gpio[1]=true; ticks(110); XX_serviceHome();
  assert(output.find("pressed=1")!=std::string::npos);
  assert(motor.starts==0 && motor.stops==0); // diagnostics never move a motor

  reset(); XX_teachHomeInput(7,0);
  gpio[0]=true; ticks(11); XX_teachHomeInput(7,1); // group failure is all-or-none
  for(auto &input:inputs) assert(input.snapshot().teachStage==1);
  gpio[1]=gpio[2]=true; ticks(11); XX_teachHomeInput(7,1);
  gpio[0]=gpio[1]=gpio[2]=false; ticks(11); XX_teachHomeInput(7,2);
  assert(verified(0) && verified(1) && verified(2));
  ++dev.stopEpoch; XX_teachHomeInput(1,0); assert(verified(0)); // stale command rejected
  dev.commandEpoch=dev.stopEpoch;
  motor.states[2].busy=true; XX_teachHomeInput(1,0); assert(verified(0));

  reset(); teach(0);
  motor.states[0].armed=true; XX_startHome(1);
  assert(motor.starts==1 && XX_homeBusy() && motor.jobs[0].forward);
  gpio[0]=true; ticks(1,true); // raw hit stops on first sample; not after 10 ms
  assert(motor.stops==1 && !motor.states[0].busy);
  XX_stopMotorISR(); ticks(1,true);
  assert(!XX_homeBusy() && motor.starts==1 && verified(0)); // STOP never auto restarts
  XX_teachHomeInput(1,0); // stale command again leaves calibration unchanged
  assert(verified(0));
  XX_initHome(); assert(verified(0) && !home[0].homed);
  checkCalibrationPersistence();
  checkMeasuredUpwardMove();
  checkSpreadWhileFirstArmWaits();
  checkJogEnvelope();
  checkFinalContactGuards();
  runGroup(false,FinalProbe::Stop);
  runGroup(false,FinalProbe::MissingM2);
  for(int drift:{-51,-50,50,51}) runGroup(false,FinalProbe::Normal,drift);
  // The origin waits until the encoder stands still (creep) or for HOME_STILL_TIMEOUT_MS (dither).
  runGroup(false,FinalProbe::Creep);
  runGroup(false,FinalProbe::Dither);
  checkSwitchAngleSpread();
  checkTableReference();
  runGroup(false);
  runGroup(true);
  groupFaults();
  std::cout << "PASS: switch teach/debounce, single-axis STOP, group HOME released/pressed, staggered edge references, mixed inputs, STOP while waiting, travel, skew and timer faults, origin at standstill, switch-angle spread,"
               " CTHT angle from the table travel (GROUP_HOME v4: snap, window, moved, no count, %).\n";
}
