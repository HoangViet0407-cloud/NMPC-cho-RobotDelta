#include "app.h"
#include "device.h"
#include <stdio.h>

// SETUP: CubeMX owns clocks/pins/timer configuration; App owns behaviour.
void setup(void) {
  const bool motorOk=XX_initMotor();
  const bool encoderOk=XX_initEncoder();
  XX_initHome();
  XX_initComm();
  if(!motorOk) XX_write("ERROR: TIM2/5/4 init; expected PWM2, active HIGH, 1 MHz counters.\r\n");
  if(!encoderOk) XX_write("ERROR: TIM1/TIM3/TIM8 encoder init.\r\n");
  if(encoderOk) XX_resetReportWindow();
  XX_printHelp();
}
static void configure(uint8_t cmd,uint32_t value) {
  if(XX_homeBusy() || (dev.motorReady && dev.motor->anyBusy())) {
    XX_write("SETTING rejected: wait until all axes IDLE.\r\n"); return;
  }
  if(cmd=='a') {
    if(value>3) { XX_write("AXIS: a1/a2/a3 or a0 for all, then Enter.\r\n"); return; }
    dev.selected=value==0?7U:static_cast<uint8_t>(1U<<(value-1U));
  } else {
    if((cmd=='n' && (value<1 || value>MOTOR_MAX_MOVE_PULSES)) ||
       (cmd=='t' && (value<MOTOR_MIN_HZ || value>MOTOR_MAX_HZ)) ||
       (cmd=='j' && (value<1 || value>HOME_MAX_SEARCH_PULSES))) {
      XX_write("SETTING out of range; see ?. Previous value retained.\r\n"); return;
    }
    for(uint8_t i=0;i<3;++i) if(dev.selected&(1U<<i)) {
      AxisCommand &c=dev.command[i];
      if(cmd=='n') c.pulses=value;
      else if(cmd=='t') c.hz=value;
      else if(cmd=='f' || cmd=='b') c.forward=cmd=='f';
      else if(cmd=='j') { c.homeBudget=value; c.homeForward=c.forward; }
      else if(cmd=='+') c.hz=c.hz+MOTOR_FREQUENCY_STEP_HZ>MOTOR_MAX_HZ?MOTOR_MAX_HZ:c.hz+MOTOR_FREQUENCY_STEP_HZ;
      else if(cmd=='-') c.hz=c.hz<MOTOR_MIN_HZ+MOTOR_FREQUENCY_STEP_HZ?MOTOR_MIN_HZ:c.hz-MOTOR_FREQUENCY_STEP_HZ;
    }
  }
  char line[48]; snprintf(line,sizeof(line),"SETTING saved; selected mask=%u.\r\n",dev.selected); XX_write(line);
}
// LOOP: dispatch commands; timing-critical edges and home sampling use interrupts.
void loop(void) {
  if(XX_nmpcBusy()) { XX_serviceNMPC(); return; }
  XX_serviceComm();
  XX_serviceEncoder();
  XX_serviceMotor();
  XX_serviceHome();
  uint8_t cmd; uint32_t value;
  if(XX_readCommand(cmd,value)) {
    if(cmd>='A' && cmd<='Z') cmd+=('a'-'A');
    switch(cmd) {
      case 'a': case 'n': case 't': case 'j': case 'f': case 'b': case '+': case '-':
        configure(cmd,value); break;
      case 'e': XX_armSelected(); break;
      case 'g': XX_moveMotor(); break;
      case 'h': XX_startHome(dev.selected); break;
      case 'v': XX_startNMPC(false); break;
      case 'y': XX_startNMPC(true); break;
      case 'q': case 'x': XX_nmpcSelectPath(static_cast<char>(cmd),value); break;
      case 'o': case '/': case '^': XX_nmpcExperiment(static_cast<char>(cmd),value); break;
      case 'i': XX_reportNMPC(); break;
      case '*': XX_dumpNMPCLog(); break;
      case 'u': XX_reportHomeInputs(); break;
      case 'w': XX_toggleHomeWatch(); break;
      case 'l': XX_teachHomeInput(dev.selected,value); break;
      case 'z': XX_zeroSelected(); break;
      case 's': dev.streamEnabled=true; XX_resetReportWindow(); XX_write("STREAM ON\r\n"); break;
      case 'p': dev.streamEnabled=false; XX_write("STREAM OFF; motion/counting unchanged.\r\n"); break;
      case 'r': if(dev.encoderReady) XX_reportEncoder(); break;
      case 'k': XX_reportEncoderDiagnostics(); break;
      case 'm': XX_reportMotor(); XX_reportHome(); break;
      case 'c':
        XX_write(dev.motorReady && dev.motor->clearFault()?"Timer fault acknowledged. Send e to arm.\r\n":"Clear rejected: stop and disarm first.\r\n");
        break;
      case '?': XX_printHelp(); break;
      case '1': BSP_LED_On(LED2); break;
      case '0': BSP_LED_Off(LED2); break;
      default: break;
    }
  }
  if(!XX_nmpcBusy() && dev.encoderReady && dev.streamEnabled && HAL_GetTick()-dev.lastPrint_ms>=COMM_REPORT_PERIOD_MS)
    XX_reportEncoder();
}
