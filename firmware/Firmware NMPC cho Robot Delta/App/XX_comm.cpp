#include "device.h"
#include <stdio.h>
#include <string.h>

// COMPONENTS: RX ISR queues bytes; foreground parses text and prints.
extern "C" UART_HandleTypeDef huart2;
static uint8_t rxByte;
static volatile uint8_t rxBuffer[COMM_RX_BUFFER_BYTES];
static volatile uint32_t rxHead=0,rxTail=0,rxNotice=0; // 1=hold stop, 2=UART fault, 4=disable
// Keys dropped while NMPC runs (only ! and d act then) or queued when a run starts. Reported
// after the run: a y typed during an 8 s BENCH path used to vanish silently (30/11/2026).
static volatile uint32_t rxIgnored=0;
static volatile bool rxListening=false;
static char entry=0;
static bool invalid=false;
static uint8_t digits=0;
static uint32_t number=0,inputEpoch=0;
static char triple[52];
static unsigned tripleLength=0;
void XX_dropQueuedCommands() {
  IrqGuard lock;
  for(;rxTail!=rxHead;rxTail=(rxTail+1U)%COMM_RX_BUFFER_BYTES) if(rxBuffer[rxTail]>' ') ++rxIgnored;
}
// count (2 or 3) signed decimal integers, bounded before conversion. No dynamic allocation.
static bool parseValues(int32_t values[3],unsigned count) {
  const char *p=triple;
  for(unsigned i=0;i<count;++i) {
    while(*p==' ') ++p;
    const bool negative=*p=='-';
    if(negative || *p=='+') ++p;
    if(*p<'0' || *p>'9') return false;
    int32_t n=0;
    while(*p>='0' && *p<='9') {
      n=n*10+(*p++-'0');
      if(n>100000) return false;
    }
    values[i]=negative?-n:n;
    while(*p==' ') ++p;
    if(i+1<count && *p++!=',') return false;
  }
  return *p==0;
}
// Entries of signed integers ended by Enter: @ target, % contact angles, # CAD order, q4 < A, > B and =T,H.
static bool isValueList(uint8_t c) { return c=='@' || c=='%' || c=='#' || c=='<' || c=='>' || c=='='; }
static void resetEntry() { entry=0; invalid=false; digits=0; number=0; }
static void stopFromRx(uint32_t reason,bool disable=false) {
  XX_stopMotorISR(disable);
  rxNotice|=reason;
  rxHead=rxTail=0;
}
static void startRx() {
  HAL_StatusTypeDef result=HAL_UART_Receive_IT(dev.uart,&rxByte,1);
  if(result!=HAL_OK) {
    (void)HAL_UART_AbortReceive(dev.uart);
    result=HAL_UART_Receive_IT(dev.uart,&rxByte,1);
  }
  rxListening=result==HAL_OK;
  if(!rxListening) stopFromRx(2);
}
void XX_initComm() {
  dev.uart=&huart2;
  dev.streamEnabled=false;
  startRx();
}
static bool readByte(uint8_t &ch) {
  IrqGuard lock;
  if(rxNotice || rxHead==rxTail) return false;
  ch=rxBuffer[rxTail]; rxTail=(rxTail+1U)%COMM_RX_BUFFER_BYTES;
  dev.commandEpoch=dev.stopEpoch;
  return true;
}
bool XX_readCommand(uint8_t &command,uint32_t &argument) {
  argument=0;
  uint8_t ch;
  for(uint32_t n=0;n<COMM_RX_BUFFER_BYTES && readByte(ch);++n) {
    if(inputEpoch!=dev.commandEpoch) { resetEntry(); inputEpoch=dev.commandEpoch; }
    if(isValueList(entry)) {
      if(ch==27) resetEntry();
      else if(ch=='\r' || ch=='\n') {
        triple[tripleLength]=0;
        const unsigned count=entry=='='?2U:3U;
        int32_t values[3]{};
        if(!invalid && parseValues(values,count)) XX_nmpcGeometry(entry,values);
        else XX_write(count==2U?"q4 =T,H: expected two integers, e.g. =2000,40 (ms per A-B-A, lift mm).\r\n":
                                "NMPC: expected three signed integers separated by commas.\r\n");
        resetEntry();
      } else if(ch=='\b' || ch==127) { if(tripleLength) --tripleLength; }
      else if(tripleLength+1<sizeof triple) triple[tripleLength++]=static_cast<char>(ch);
      else invalid=true;
      continue;
    }
    if(entry) {
      if(ch==27) { resetEntry(); XX_write("Input cancelled.\r\n"); }
      else if(ch=='\r' || ch=='\n') {
        const bool valid=!invalid && digits;
        const char prefix=entry;
        const uint32_t value=number;
        resetEntry();
        if(valid) { command=prefix; argument=value; return true; }
        XX_write("Invalid numeric input. Previous setting retained.\r\n");
      } else if(ch=='\b' || ch==127) {
        if(!invalid && digits) { number/=10; --digits; }
      } else if(ch>='0' && ch<='9') {
        const uint32_t digit=ch-'0';
        if(!invalid) {
          if(digits>=10 || number>(UINT32_MAX-digit)/10U) invalid=true;
          else { number=number*10U+digit; ++digits; }
        }
      } else if(ch!=' ' && ch!='\t') invalid=true;
      continue;
    }
    if(ch>='A' && ch<='Z') ch+='a'-'A';
    if(isValueList(ch)) {
      resetEntry(); entry=ch; tripleLength=0;
      XX_nmpcGeometry(entry,nullptr);
    } else if(ch && strchr("antjlqxo/^",ch)) {
      resetEntry(); entry=ch;
      XX_write("Value + Enter (Esc cancels, ! stops):\r\n");
    } else if(ch && strchr("zsprefbghemckuwvyi?10+-*",ch)) {
      command=ch; return true;
    }
  }
  return false;
}
void XX_serviceComm() {
  uint32_t notice;
  {
    IrqGuard lock;
    if(!rxListening) startRx();
    notice=rxNotice;
    if(rxListening) rxNotice=0;
  }
  if(notice) { resetEntry(); XX_invalidateHome(7); }
  if(notice&1U) XX_write("STOP: all STEP LOW, DISARMED; ENA unchanged (hold). Send e before motion.\r\n");
  if(notice&4U) XX_write("DISABLE: all STEP LOW, DISARMED, ENA HIGH. Holding torque may be lost.\r\n");
  if(notice&2U) XX_write("UART/ring fault: all STEP stopped, ENA unchanged; RX recovery attempted.\r\n");
  uint32_t ignored;
  { IrqGuard lock; ignored=rxIgnored; rxIgnored=0; }
  if(ignored) {
    char line[112];
    snprintf(line,sizeof(line),"Ignored %lu key(s) typed during the NMPC run (only ! and d act then). Type it again.\r\n",
             static_cast<unsigned long>(ignored));
    XX_write(line);
  }
}
void XX_write(const char *text) {
  // Foreground only. Interrupts remain enabled during UART transmission.
  (void)HAL_UART_Transmit(dev.uart,reinterpret_cast<const uint8_t *>(text),
    static_cast<uint16_t>(strlen(text)),COMM_TX_TIMEOUT_MS);
}
static void formatMilli(int64_t value,char out[32]) {
  char digitsBuffer[24]; unsigned n=0,cursor=0;
  const uint64_t absolute=value<0?static_cast<uint64_t>(-(value+1))+1U:static_cast<uint64_t>(value);
  uint64_t whole=absolute/1000U; const uint32_t fraction=absolute%1000U;
  if(value<0) out[cursor++]='-';
  do { digitsBuffer[n++]=static_cast<char>('0'+whole%10U); whole/=10U; } while(whole);
  while(n) out[cursor++]=digitsBuffer[--n];
  out[cursor++]='.'; out[cursor++]=static_cast<char>('0'+fraction/100U);
  out[cursor++]=static_cast<char>('0'+(fraction/10U)%10U);
  out[cursor++]=static_cast<char>('0'+fraction%10U); out[cursor]=0;
}
void XX_printHelp() {
  XX_write("\r\nFirmware NMPC cho Robot Delta THREE_TIMER_OPM v7 + ENC_DIAG v1 + CTHT_3WIRE v1 + GROUP_HOME v4 + NMPC_CMD v14. Boot DISARMED; selected axis=1 after reset.\r\n");
  XX_write("STEP: TIM2_CH1 PA0 / TIM5_CH2 PA1 / TIM4_CH1 PB6; PWM2 + OPM + Update IRQ; NMPC STEP timed per edge (DWT).\r\n");
  char line[128];
#if MOTOR_STEPS_PER_REV==1600U
  const char *dip="SW1 ON, SW2 OFF, SW3 ON, SW4 ON";
#elif MOTOR_STEPS_PER_REV==800U
  const char *dip="SW1 OFF, SW2 ON, SW3 ON, SW4 ON";
#else
  const char *dip="see the CZ880 label";
#endif
  snprintf(line,sizeof(line),"DRIVER: %u STEP/rev; set every CZ880 DIP to %s before arming.\r\n",
           static_cast<unsigned>(MOTOR_STEPS_PER_REV),dip);
  XX_write(line);
  XX_write("Encoders: TIM1/3/8 unchanged. CTHT: PC10/PC11/PC12, VCC 3.3V, common GND, sample 1 ms.\r\n");
  XX_write("a1/a2/a3 + Enter: select axis; a0 + Enter: all. Settings are per-axis.\r\n");
  snprintf(line,sizeof(line),"n<N> + Enter: pulses 1..%lu | t<Hz> + Enter: %u..%u | +/-: next speed.\r\n",
           static_cast<unsigned long>(MOTOR_MAX_MOVE_PULSES),static_cast<unsigned>(MOTOR_MIN_HZ),static_cast<unsigned>(MOTOR_MAX_HZ));
  XX_write(line);
  XX_write("Set DIR: f = down (CNT decreases), b = up (CNT increases) | e: arm selected | g: start selected.\r\n");
  snprintf(line,sizeof(line),"j<N> + Enter: home travel budget 1..%u STEP per phase AND save current DIR toward home.\r\n",
           static_cast<unsigned>(HOME_MAX_SEARCH_PULSES));
  XX_write(line);
  XX_write("u: read all CTHT | w: toggle CTHT change reports (no motion). Debounce 10 ms.\r\n");
  XX_write("l0 + Enter: save RELEASED | l1: save PRESSED | l2: verify RELEASED again. Select axis first.\r\n");
  XX_write("CTHT FLASH: l2 saves polarity across reset; u reads live inputs. Teach while IDLE and DISARMED (!).\r\n");
  XX_write("h: home selected; a0 = coordinated Delta HOME. Verify CTHT, set DIR/j, then e. ! stops all.\r\n");
  XX_write("HOME from the table: d, lower the arms gently onto it, e, h; CTHT angle = table angle - CNT travelled.\r\n");
  char homeLimits[128];
  snprintf(homeLimits,sizeof(homeLimits),"HOME limits: group spread=%ld CNT, axis following error=%ld CNT, final contact drift=%ld CNT.\r\n",
           HOME_GROUP_MAX_SPREAD_COUNTS,HOME_FOLLOW_ERROR_COUNTS,HOME_CONTACT_DRIFT_COUNTS);
  XX_write(homeLimits);
  char heldTolerance[64];
  snprintf(heldTolerance,sizeof(heldTolerance),"HOME held upper tolerance=%ld CNT.\r\n",HOME_HELD_UP_TOLERANCE_COUNTS);
  XX_write(heldTolerance);
  XX_write("HOME HOLD diagnostics: trigger sample on fault.\r\n");
  XX_write("!: immediate all-axis STEP stop, ENA UNCHANGED | d: stop + ENA HIGH (may release load).\r\n");
  XX_write("c: acknowledge timer fault while disarmed | m: motor/home status | r: read encoders.\r\n");
  XX_write("k: encoder raw/config diagnostic (all IDLE, at rest); OVF means int32 overflow only.\r\n");
  XX_write("z: relative zero selected at rest (invalidates HOME) | s/p: stream ON/OFF | ?: help.\r\n");
  snprintf(line,sizeof(line),"1/0: LED | %u STEP = %ld counts = 1 motor rev; gearbox %ld:1.\r\n",
           static_cast<unsigned>(MOTOR_STEPS_PER_REV),static_cast<long>(ENC_COUNTS_PER_MOTOR_REV),static_cast<long>(ENC_GEAR_RATIO));
  XX_write(line);
  XX_write("NMPC: y = run the selected move (q) on the robot | v = solver benchmark, no STEP: the robot stays still | i = timing/status.\r\n");
  XX_write("During a v or y run only ! and d act; other keys are ignored (counted after the report).\r\n");
  XX_write("CAD order preconfigured at boot; i shows M1/M2/M3 legs. #c1,c2,c3 is an optional RAM override.\r\n");
  XX_write("%a1,a2,a3: measured SLOW contact angles in motor order (0.01 deg, down positive); valid for this session.\r\n");
  XX_write("Group HOME: verified final contacts set CNT=0; hold at switches. m = HOME/current angles; i = limits.\r\n");
  XX_write("@x,y,z: target in CAD mm. End each triple with Enter. Live: home all, armed, measured calibration.\r\n");
  XX_write("q0/q1/q2 + Enter: point (@ target) / circle / pick-place at z=-420 mm, the paths of the simulation; x<N> + Enter: 1..10 turns or cycles.\r\n");
  XX_write("q3 + Enter: draw UET 50 mm high centred on the @ target, pen on the paper at its z (@x,y,z first, then q3, then y).\r\n");
  XX_write("q4 + Enter: pick-place between <x,y,z (A, pick) and >x,y,z (B, place), CAD mm, z may differ; =T,H sets T ms per A-B-A\r\n");
  XX_write("  and the lift H mm above the higher point (default 2000,40); joints <= 150 deg/s. Every entry is checked at once.\r\n");
  XX_write("q5 + Enter: calibration dots 5x5, 25 mm apart, centred on the @ target, pen on the paper at its z (@x,y,z, q5, y).\r\n");
  XX_write("A path starts with a 2 s joint approach to its start; y runs it LIVE, v as BENCH (no STEP). @ selects point mode again.\r\n");
  XX_write("Experiments: o0/o1/o2 + Enter: command from the solver (default) / the reference itself / the reference rate-limited\r\n");
  XX_write("  to the cap; /<deg/s> + Enter: joint speed cap of the solver and that limiter only, /0 = none (checks keep 337.5 deg/s).\r\n");
  XX_write("^<0.01 N*m> + Enter: model torque cap of the solver only, e.g. ^85 = 0.85 N*m, ^0 = none (checks keep 8.18 N*m).\r\n");
  XX_write("*: print the last y/v run frame by frame as CSV (LOG begin ... LOG end; capture with the PuTTY log; ! aborts).\r\n");
}
void XX_resetReportWindow() {
  if(!dev.encoderReady) return;
  for(uint8_t i=0;i<3;++i) {
    const auto s=dev.encoder[i]->snapshot();
    dev.lastReport_ms[i]=s.ms; dev.lastReport_count[i]=s.count;
    dev.lastReportOrigin[i]=s.originVersion;
  }
  dev.lastPrint_ms=HAL_GetTick();
}
void XX_reportEncoder() {
  if(!dev.encoderReady) { XX_write("Encoder init error.\r\n"); return; }
  for(uint8_t i=0;i<3;++i) {
    if(dev.zeroPending[i] || dev.encoder[i]->zeroPending()) { XX_write("ZERO pending.\r\n"); continue; }
    const auto s=dev.encoder[i]->snapshot();
    const uint32_t elapsed=s.originVersion==dev.lastReportOrigin[i]?s.ms-dev.lastReport_ms[i]:0;
    const int64_t delta=static_cast<int64_t>(s.count)-dev.lastReport_count[i];
    const int64_t motorAngle=static_cast<int64_t>(s.count)*360000L/ENC_COUNTS_PER_MOTOR_REV;
    const int64_t gearAngle=motorAngle/ENC_GEAR_RATIO;
    const int64_t speed=elapsed?delta*60000000LL/(static_cast<int64_t>(ENC_COUNTS_PER_MOTOR_REV)*elapsed):0;
    char motor[32],gear[32],rpm[32],line[200];
    formatMilli(motorAngle,motor); formatMilli(gearAngle,gear); formatMilli(speed,rpm);
    snprintf(line,sizeof(line),"ENC%u t=%lu CNT=%ld motor_deg=%s gear_deg=%s rpm=%s AB=%u%u OVF=%u\r\n",
      i+1,static_cast<unsigned long>(s.ms),static_cast<long>(s.count),motor,gear,rpm,s.a,s.b,s.overflow);
    XX_write(line);
    dev.lastReport_ms[i]=s.ms; dev.lastReport_count[i]=s.count;
    dev.lastReportOrigin[i]=s.originVersion;
  }
  dev.lastPrint_ms=HAL_GetTick();
}
// CALLBACKS: unique UART owners; no formatting, waiting or encoder snapshots.
extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) {
  if(uart->Instance!=USART2) return;
  const uint8_t ch=rxByte; rxListening=false;
  if(uart->ErrorCode!=HAL_UART_ERROR_NONE) stopFromRx(2);
  else if(ch=='!') stopFromRx(1);
  else if(ch=='d' || ch=='D') stopFromRx(4,true);
  else if(!rxNotice && XX_nmpcBusy()) { if(ch>' ' && ch<=126) ++rxIgnored; }
  else if(!rxNotice && ((ch>=32 && ch<=126) || ch=='\r' || ch=='\n' || ch=='\t' || ch=='\b' || ch==127 || ch==27)) {
    const uint32_t next=(rxHead+1U)%COMM_RX_BUFFER_BYTES;
    if(next==rxTail) stopFromRx(2);
    else { rxBuffer[rxHead]=ch; rxHead=next; }
  }
  startRx();
}
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart) {
  if(uart->Instance!=USART2) return;
  stopFromRx(2); rxListening=false;
  (void)HAL_UART_AbortReceive(uart); startRx();
}
