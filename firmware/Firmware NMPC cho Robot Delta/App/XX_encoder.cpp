#include "app.h"
#include "device.h"
#include <stdio.h>
extern "C" { extern TIM_HandleTypeDef htim1,htim3,htim8; }
static QuadratureEncoder encoders[3]={
  {&htim1,ENC_A_GPIO_Port,ENC_A_Pin,ENC_B_GPIO_Port,ENC_B_Pin},
  {&htim3,ENC2_A_GPIO_Port,ENC2_A_Pin,ENC2_B_GPIO_Port,ENC2_B_Pin},
  {&htim8,ENC3_A_GPIO_Port,ENC3_A_Pin,ENC3_B_GPIO_Port,ENC3_B_Pin}
};
bool XX_initEncoder() {
  dev.encoderReady.store(false,std::memory_order_release);
  __HAL_DBGMCU_FREEZE_TIM1(); __HAL_DBGMCU_FREEZE_TIM3(); __HAL_DBGMCU_FREEZE_TIM8();
  bool ok=true;
  for(uint8_t i=0;i<3;++i) { dev.encoder[i]=&encoders[i]; ok=(encoders[i].init()==HAL_OK)&&ok; }
  dev.encoderReady.store(ok,std::memory_order_release);
  return ok;
}
bool XX_encodersAvailable(uint8_t mask) {
  if(!dev.encoderReady.load(std::memory_order_acquire)) return false;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i))
    if(dev.zeroPending[i] || encoders[i].zeroPending() || encoders[i].snapshot().overflow) return false;
  return true;
}
void XX_zeroSelected() {
  bool pending=false;
  for(uint8_t i=0;i<3;++i) if(dev.selected&(1U<<i))
    pending|=dev.zeroPending[i] || encoders[i].zeroPending();
  if(!dev.encoderReady || pending || XX_homeBusy() || (dev.motorReady && dev.motor->anyBusy())) {
    XX_write("ZERO rejected: stop motion/home and wait pending zero.\r\n"); return;
  }
  XX_invalidateHome(dev.selected);
  XX_homeForgetTable(dev.selected);   // the table counts e latched belong to the old origin
  for(uint8_t i=0;i<3;++i) if(dev.selected&(1U<<i)) { encoders[i].zero(); dev.zeroPending[i]=true; }
}
void XX_serviceEncoder() {
  for(uint8_t i=0;i<3;++i) if(dev.zeroPending[i] && !encoders[i].zeroPending()) {
    dev.zeroPending[i]=false;
    XX_write("ZERO: relative origin acknowledged; home reference invalidated.\r\n");
    XX_resetReportWindow();
  }
}

// Foreground-only diagnostics. Never resets/reconfigures timers or clips counts.
// Print after mechanical settling: all raw/count values share one ISR snapshot.
void XX_reportEncoderDiagnostics() {
  if(!dev.encoderReady.load(std::memory_order_acquire)) {
    XX_write("ENC_DIAG unavailable: encoder initialization failed.\r\n"); return;
  }
  if(XX_homeBusy() || (dev.motorReady && dev.motor->anyBusy())) {
    XX_write("ENC_DIAG: wait until all axes IDLE and mechanically at rest.\r\n"); return;
  }
  for(uint8_t i=0;i<3;++i) if(dev.zeroPending[i] || encoders[i].zeroPending()) {
    XX_write("ENC_DIAG: wait until ZERO is acknowledged.\r\n"); return;
  }
  struct Wiring {
    TIM_HandleTypeDef *timer;
    GPIO_TypeDef *port;
    uint8_t a, b, af;
    const char *name;
  };
  static const Wiring wiring[3]={
    {&htim1,GPIOA,8,9,1,"TIM1 PA8/PA9"},
    {&htim3,GPIOA,6,7,2,"TIM3 PA6/PA7"},
    {&htim8,GPIOC,6,7,3,"TIM8 PC6/PC7"}
  };
  XX_write("ENC_DIAG v1: raw snapshot + software count. MOD=OK is NOT a signal-quality test.\r\n");
  for(uint8_t i=0;i<3;++i) {
    const auto s=encoders[i].snapshot();
    const auto &w=wiring[i];
    const TIM_TypeDef *t=w.timer->Instance;
    const uint32_t cr1=t->CR1, smcr=t->SMCR, ccmr=t->CCMR1, ccer=t->CCER;
    const uint32_t psc=t->PSC, arr=t->ARR;
    const uint32_t modeA=(w.port->MODER>>(2U*w.a))&3U;
    const uint32_t modeB=(w.port->MODER>>(2U*w.b))&3U;
    const uint32_t afA=(w.port->AFR[w.a/8U]>>(4U*(w.a%8U)))&15U;
    const uint32_t afB=(w.port->AFR[w.b/8U]>>(4U*(w.b%8U)))&15U;
    const uint32_t ccMask=TIM_CCER_CC1E|TIM_CCER_CC2E|TIM_CCER_CC1P|
      TIM_CCER_CC2P|TIM_CCER_CC1NP|TIM_CCER_CC2NP;
    const uint32_t inputMask=TIM_CCMR1_CC1S|TIM_CCMR1_CC2S|
      TIM_CCMR1_IC1PSC|TIM_CCMR1_IC2PSC;
    const bool configOk=psc==0 && arr==65535U &&
      (smcr&(TIM_SMCR_SMS|TIM_SMCR_ECE))==TIM_ENCODERMODE_TI12 &&
      (cr1&(TIM_CR1_CEN|TIM_CR1_OPM|TIM_CR1_CMS))==TIM_CR1_CEN &&
      (ccmr&inputMask)==(TIM_CCMR1_CC1S_0|TIM_CCMR1_CC2S_0) &&
      (ccer&ccMask)==(TIM_CCER_CC1E|TIM_CCER_CC2E) &&
      modeA==2 && modeB==2 && afA==w.af && afB==w.af;
    const bool moduloOk=static_cast<uint16_t>(s.count)==
      static_cast<uint16_t>(static_cast<int32_t>(s.raw)-s.zeroRaw);
    char line[192];
    snprintf(line,sizeof(line),"ENC%u %s t=%lu CNT=%ld RAW=%u ZERO_RAW=%u MOD=%s\r\n",
      static_cast<unsigned>(i+1),w.name,static_cast<unsigned long>(s.ms),
      static_cast<long>(s.count),static_cast<unsigned>(s.raw),static_cast<unsigned>(s.zeroRaw),
      s.overflow?"SKIP_OVF32":(moduloOk?"OK":"FAIL"));
    XX_write(line);
    snprintf(line,sizeof(line),"  dCNT=%ld max_abs_dCNT=%u OVF32=%u CFG=%s\r\n",
      static_cast<long>(s.delta),static_cast<unsigned>(s.maxAbsDelta),
      static_cast<unsigned>(s.overflow),configOk?"OK":"CHECK");
    XX_write(line);
    snprintf(line,sizeof(line),"  PSC=%lu ARR=%lu SMS=%lu CEN=%u ECE=%u CKD=%lu F=%lu/%lu\r\n",
      static_cast<unsigned long>(psc),static_cast<unsigned long>(arr),
      static_cast<unsigned long>(smcr&TIM_SMCR_SMS),static_cast<unsigned>((cr1&TIM_CR1_CEN)!=0),
      static_cast<unsigned>((smcr&TIM_SMCR_ECE)!=0),static_cast<unsigned long>((cr1&TIM_CR1_CKD)>>8U),
      static_cast<unsigned long>((ccmr>>4U)&15U),static_cast<unsigned long>((ccmr>>12U)&15U));
    XX_write(line);
    snprintf(line,sizeof(line),"  CCMR1=0x%04lX CCER=0x%04lX GPIO_MODE=%lu/%lu GPIO_AF=%lu/%lu\r\n",
      static_cast<unsigned long>(ccmr),static_cast<unsigned long>(ccer),
      static_cast<unsigned long>(modeA),static_cast<unsigned long>(modeB),
      static_cast<unsigned long>(afA),static_cast<unsigned long>(afB));
    XX_write(line);
  }
}
extern "C" void appTick1ms(void) {
  const uint32_t sampleCycles=DWT->CYCCNT;
  XX_homeInputTickISR(); // CTHT diagnostics also work if encoder init failed.
  if(!dev.encoderReady.load(std::memory_order_acquire)) { XX_nmpcTickISR(nullptr,sampleCycles); return; }
  int32_t counts[3];
  for(uint8_t i=0;i<3;++i) {
    encoders[i].updateISR();
    counts[i]=encoders[i].writerPositionISR();
    if(dev.motorReady && encoders[i].writerOverflowISR() && dev.motor->snapshot(i).armed)
      XX_stopMotorISR(false);
  }
  XX_homeTickISR(counts);
  XX_nmpcTickISR(counts,sampleCycles);
}
