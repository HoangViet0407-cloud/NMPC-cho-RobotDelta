#include "device.h"
#include <stdio.h>
extern "C" { extern TIM_HandleTypeDef htim2,htim4,htim5; }
static const StepTimer outputs[3]={
  {&htim2,TIM_CHANNEL_1}, // PA0: preserve the original single-axis output.
  {&htim5,TIM_CHANNEL_2}, // PA1: separate timer, preserve axis 2 wiring.
  {&htim4,TIM_CHANNEL_1}  // PB6: replaces PB10 from the OC implementation.
};
static const StepPins pins[3]={
  {MOTOR_DIR_GPIO_Port,MOTOR_DIR_Pin,MOTOR_ENA_GPIO_Port,MOTOR_ENA_Pin},
  {DIR2_GPIO_Port,DIR2_Pin,ENA2_GPIO_Port,ENA2_Pin},
  {DIR3_GPIO_Port,DIR3_Pin,ENA3_GPIO_Port,ENA3_Pin}
};
static MultiAxisStep motor(outputs,pins);
static uint32_t cycleCount() { return DWT->CYCCNT; }
static uint8_t reportedBusy=0;
static bool reportedFault=false;
bool XX_initMotor() {
  dev.motor=&motor;
  __HAL_DBGMCU_FREEZE_TIM2(); __HAL_DBGMCU_FREEZE_TIM4(); __HAL_DBGMCU_FREEZE_TIM5();
  uint32_t hz=HAL_RCC_GetPCLK1Freq();
  if((RCC->CFGR&RCC_CFGR_PPRE1)!=0) hz*=2U;
  if((RCC->DCKCFGR&RCC_DCKCFGR_TIMPRE)!=0) return false;
  for(const auto &output:outputs) {
    const uint32_t div=output.handle->Instance->PSC+1U;
    if(hz%div!=0 || hz/div!=MOTOR_COUNTER_HZ) return false;
  }
  const uint32_t startTicks=static_cast<uint64_t>(MOTOR_COUNTER_HZ)*MOTOR_START_DELAY_US/1000000U;
  dev.motorReady=motor.init(MOTOR_COUNTER_HZ,MOTOR_MIN_HZ,MOTOR_MAX_HZ,MOTOR_MAX_MOVE_PULSES,startTicks);
  // Scheduled NMPC STEP are timed from the DWT cycle counter (core clock, 160 cycles per tick).
  CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
  if(dev.motorReady && SystemCoreClock%MOTOR_COUNTER_HZ==0U)
    motor.setClock(cycleCount,SystemCoreClock/MOTOR_COUNTER_HZ);
  return dev.motorReady;
}
void XX_armSelected() {
  const bool encOk=XX_encodersAvailable(dev.selected); // No snapshot with IRQ masked.
  // Counts before ENA LOW: where the arms rest, on the table before a HOME (GROUP_HOME v4).
  int32_t counts[3]{};
  if(encOk) for(uint8_t i=0;i<3;++i) counts[i]=dev.encoder[i]->snapshot().count;
  bool ok=false;
  uint8_t newlyArmed=0;
  if(encOk && !XX_homeBusy()) {
    IrqGuard lock;
    for(uint8_t i=0;i<3;++i) if((dev.selected&(1U<<i)) && !motor.snapshot(i).armed) newlyArmed|=1U<<i;
    if(dev.commandEpoch==dev.stopEpoch && dev.motorReady) ok=motor.arm(dev.selected);
  }
  if(ok && newlyArmed) XX_homeLatchTable(newlyArmed,counts);
  XX_write(ok?"ARMED: selected axes, ENA LOW. No motion.\r\n":"ARM rejected: encoder/init/fault/busy/STOP.\r\n");
}
void XX_moveMotor() {
  if(XX_homeBusy() || !XX_encodersAvailable(dev.selected)) { XX_write("MOVE rejected: HOME/encoder busy.\r\n"); return; }
  StepJob jobs[3]{};
  int32_t counts[3]{};
  for(uint8_t i=0;i<3;++i) if(dev.selected&(1U<<i)) {
    jobs[i]={dev.command[i].pulses,dev.command[i].hz,dev.command[i].forward};
    counts[i]=dev.encoder[i]->snapshot().count;
  }
  const bool ok=XX_startGuardedJog(dev.selected,jobs,counts);
  XX_write(ok?"MOVE started.\r\n":"MOVE rejected: check arm, IDLE, CTHT and travel. Down needs valid upper HOME.\r\n");
}
void XX_stopMotorISR(bool disable) {
  IrqGuard lock;
  if(dev.motorReady) motor.abort(disable);
  ++dev.stopEpoch;
  XX_invalidateHome(7);
}
void XX_serviceMotor() {
  if(!dev.motorReady) return;
  const bool fault=motor.fault();
  if(fault && !reportedFault) {
    XX_stopMotorISR(false);
    XX_write("FAULT: invalid OPM timer state. STEP LOW, ENA unchanged. c to acknowledge.\r\n");
  }
  reportedFault=fault;
  uint8_t busy=0;
  for(uint8_t i=0;i<3;++i) if(motor.snapshot(i).busy) busy|=1U<<i;
  if((reportedBusy&~busy)!=0 && !XX_homeBusy()) XX_reportMotor();
  reportedBusy=busy;
}
void XX_reportMotor() {
  if(!dev.motorReady) { XX_write("MOTOR INIT ERROR\r\n"); return; }
  char line[210];
  for(uint8_t i=0;i<3;++i) {
    const StepState s=motor.snapshot(i);
    const AxisCommand &c=dev.command[i];
    snprintf(line,sizeof(line),"M%u %s armed=%u DIR=%c emitted=%lu done=%lu/%lu Hz=%lu next_N=%lu next_Hz=%lu next_DIR=%c home_N=%lu home_DIR=%c fault=%u\r\n",
      i+1,s.busy?"RUN":"IDLE",s.armed,s.forward?'+':'-',(unsigned long)s.rising,
      (unsigned long)s.completed,(unsigned long)s.requested,(unsigned long)s.hz,
      (unsigned long)c.pulses,(unsigned long)c.hz,c.forward?'+':'-',
      (unsigned long)c.homeBudget,c.homeForward?'+':'-',motor.fault());
    XX_write(line);
  }
}
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if(!dev.motorReady) return;
  if(htim->Instance==TIM2) motor.onUpdateISR(0);
  else if(htim->Instance==TIM5) motor.onUpdateISR(1);
  else if(htim->Instance==TIM4) motor.onUpdateISR(2);
}
