#include "MultiAxisStep.h"
#include "IrqGuard.h"
#include <cstring>

uint32_t MultiAxisStep::compareFlag(uint8_t i) const {
  return outputs_[i].channel==TIM_CHANNEL_1?TIM_SR_CC1IF:TIM_SR_CC2IF;
}
volatile uint32_t &MultiAxisStep::ccr(uint8_t i) {
  return outputs_[i].channel==TIM_CHANNEL_1?timer(i)->CCR1:timer(i)->CCR2;
}
void MultiAxisStep::mode(uint8_t i,uint32_t value) {
  const uint32_t shift=outputs_[i].channel==TIM_CHANNEL_1?0U:8U;
  MODIFY_REG(timer(i)->CCMR1,TIM_CCMR1_OC1M<<shift,value<<shift);
}
bool MultiAxisStep::init(uint32_t hz,uint32_t minHz,uint32_t maxHz,uint32_t maxPulses,uint32_t start) {
  if(!outputs_ || !pins_ || !hz || !minHz || maxHz<minHz || !maxPulses ||
     hz/maxHz<2 || start>=65536U) return false;
  const uint32_t longest=(hz+minHz-1U)/minHz;
  // TIM4 is 16-bit. Keep all three axes within the same supported period range.
  if(longest>65536U || (start>longest/2U && start+longest-longest/2U>65536U)) return false;
  for(uint8_t i=0;i<3;++i) {
    if(!outputs_[i].handle || !outputs_[i].handle->Instance ||
       !pins_[i].dir || !pins_[i].ena || !pins_[i].dirPin || !pins_[i].enaPin) return false;
    TIM_TypeDef *t=timer(i);
    if(t!=TIM2 && t!=TIM4 && t!=TIM5) return false;
    for(uint8_t j=0;j<i;++j) if(t==timer(j)) return false;
    const uint32_t channel=outputs_[i].channel;
    if(channel!=TIM_CHANNEL_1 && channel!=TIM_CHANNEL_2) return false;
    const uint32_t shift=channel==TIM_CHANNEL_1?0U:8U;
    const uint32_t polarity=channel==TIM_CHANNEL_1?TIM_CCER_CC1P:TIM_CCER_CC2P;
    if((t->CCMR1&((TIM_CCMR1_CC1S|TIM_CCMR1_OC1M)<<shift))!=(TIM_OCMODE_PWM2<<shift) ||
       (t->CCER&polarity) || (t->CR1&(TIM_CR1_DIR|TIM_CR1_CMS))) return false;
  }
  IrqGuard lock;
  counterHz_=hz; minHz_=minHz; maxHz_=maxHz; maxPulses_=maxPulses; startTicks_=start;
  // Scheduled STEP: rising edges at least one period at maxHz apart, HIGH as in an even job.
  minPeriod_=(hz+maxHz-1U)/maxHz; high_=minPeriod_-minPeriod_/2U;
  for(uint8_t i=0;i<3;++i) {
    TIM_TypeDef *t=timer(i);
    CLEAR_BIT(t->CR1,TIM_CR1_CEN|TIM_CR1_UDIS);
    t->DIER=0; t->CCER=0;
    SET_BIT(t->CR1,TIM_CR1_OPM|TIM_CR1_URS|TIM_CR1_ARPE);
    mode(i,TIM_OCMODE_FORCED_INACTIVE);
    SET_BIT(t->CCMR1,outputs_[i].channel==TIM_CHANNEL_1?TIM_CCMR1_OC1PE:TIM_CCMR1_OC2PE);
    t->CNT=0; t->EGR=TIM_EGR_UG; t->SR=0;
    SET_BIT(t->CCER,outputs_[i].channel==TIM_CHANNEL_1?TIM_CCER_CC1E:TIM_CCER_CC2E);
    state_[i].armed=state_[i].busy=state_[i].high=state_[i].stopping=false;
    state_[i].forward=true; setup_[i]=true; scheduled_[i]=false;
    state_[i].requested=state_[i].rising=state_[i].completed=state_[i].hz=0;
    HAL_GPIO_WritePin(pins_[i].ena,pins_[i].enaPin,GPIO_PIN_SET); // Active LOW.
    HAL_GPIO_WritePin(pins_[i].dir,pins_[i].dirPin,GPIO_PIN_SET);
  }
  configurationFault_=false; ready_=true;
  return true;
}
bool MultiAxisStep::arm(uint8_t mask) {
  IrqGuard lock;
  if(!ready_ || configurationFault_ || !mask || (mask&~7U)) return false;
  for(uint8_t i=0;i<3;++i) if((mask&(1U<<i)) && state_[i].busy) return false;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    state_[i].armed=true; setup_[i]=true; // ENA just enabled: next shot waits startTicks.
    HAL_GPIO_WritePin(pins_[i].ena,pins_[i].enaPin,GPIO_PIN_RESET);
  }
  return true;
}
bool MultiAxisStep::needsSetup(uint8_t i,bool forward) const {
  if(i>=3) return true;
  IrqGuard lock;
  return setup_[i] || state_[i].forward!=forward;
}
// Edge n >= edge n-1 + minPeriod; the first edge waits the DIR/ENA setup when it is owed.
bool MultiAxisStep::scheduleOk(const StepJob &job,bool settle) const {
  if(job.pulses>MOTOR_SCHEDULE_PULSES) return false;
  const uint16_t *edge=job.edges;
  if(edge[0]<(settle?startTicks_:1U)) return false;
  for(uint32_t n=1;n<job.pulses;++n)
    if(static_cast<uint32_t>(edge[n])<static_cast<uint32_t>(edge[n-1])+minPeriod_) return false;
  return edge[job.pulses-1]+high_<=65536U; // TIM4 is 16-bit
}
bool MultiAxisStep::start(uint8_t mask,const StepJob jobs[3]) {
  if(!ready_ || !jobs || !mask || (mask&~7U)) return false;
  uint32_t periods[3]{};
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    if(!jobs[i].pulses || jobs[i].pulses>maxPulses_ ||
       jobs[i].hz<minHz_ || jobs[i].hz>maxHz_) return false;
    if(jobs[i].edges) continue; // checked below, together with the DIR/ENA setup state
    periods[i]=(counterHz_+jobs[i].hz-1U)/jobs[i].hz;
    if(periods[i]<2 || periods[i]>65536U) return false;
  }
  IrqGuard lock;
  if(configurationFault_) return false;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    if(!state_[i].armed || state_[i].busy) return false;
    if(jobs[i].edges && !scheduleOk(jobs[i],setup_[i] || state_[i].forward!=jobs[i].forward)) return false;
  }
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    TIM_TypeDef *t=timer(i);
    CLEAR_BIT(t->CR1,TIM_CR1_CEN);
    t->DIER=0; mode(i,TIM_OCMODE_FORCED_INACTIVE);
    // DIR/ENA setup is needed only after arm or when DIR changes. A same-direction batch
    // keeps the regular spacing, so consecutive batches form one even STEP stream.
    const bool settle=setup_[i] || state_[i].forward!=jobs[i].forward;
    HAL_GPIO_WritePin(pins_[i].dir,pins_[i].dirPin,jobs[i].forward?GPIO_PIN_SET:GPIO_PIN_RESET);
    setup_[i]=false;
    scheduled_[i]=jobs[i].edges!=nullptr;
    if(scheduled_[i]) {
      // First shot ends HIGH at the first planned edge; the Update ISR loads every later shot.
      memcpy(schedule_[i],jobs[i].edges,jobs[i].pulses*sizeof schedule_[i][0]);
      const uint32_t low=schedule_[i][0];
      t->CNT=0; t->ARR=low+high_-1U; ccr(i)=low;
      t->EGR=TIM_EGR_UG; t->SR=0;
      lastEdge_[i]=low;
    } else {
      const uint32_t period=periods[i],low=period/2U,high=period-low;
      const uint32_t firstLow=settle && startTicks_>low?startTicks_:low;
      // Load first shot with >= DIR/ENA setup time when needed, without delaying in software.
      t->CNT=0; t->ARR=firstLow+high-1U; ccr(i)=firstLow;
      t->EGR=TIM_EGR_UG; t->SR=0;
      // Preload steady timing. Hardware transfers it on the first real overflow.
      t->ARR=period-1U; ccr(i)=low;
    }
    state_[i].busy=true; state_[i].high=false; state_[i].stopping=false;
    state_[i].forward=jobs[i].forward;
    state_[i].requested=jobs[i].pulses; state_[i].rising=state_[i].completed=0;
    state_[i].hz=jobs[i].hz;
    mode(i,TIM_OCMODE_PWM2);
    SET_BIT(t->DIER,TIM_DIER_UIE); // Update ONLY, no compare IRQ.
  }
  // Independent CEN writes: small software start skew, not hardware sync.
  const uint32_t begin=clock_?clock_():0U;
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) {
    startCycles_[i]=begin;
    SET_BIT(timer(i)->CR1,TIM_CR1_CEN);
  }
  return true;
}
void MultiAxisStep::finish(uint8_t i) {
  TIM_TypeDef *t=timer(i);
  CLEAR_BIT(t->CR1,TIM_CR1_CEN); t->DIER=0;
  mode(i,TIM_OCMODE_FORCED_INACTIVE);
  t->CNT=0; t->SR=0;
  state_[i].busy=state_[i].high=state_[i].stopping=false;
  scheduled_[i]=false;
}
void MultiAxisStep::stop(uint8_t i) {
  if(i>=3) return;
  IrqGuard lock;
  if(ready_ && state_[i].busy) state_[i].stopping=true;
}
StepState MultiAxisStep::snapshotLocked(uint8_t i) const {
  const volatile StepState &s=state_[i];
  uint32_t completed=s.completed,rising=s.rising;
  bool high=false;
  if(s.busy) {
    // OPM allows at most one unhandled overflow. CCxIF records the rising
    // edge even if Update has not been serviced yet (or LOW follows it).
    const uint32_t flags=timer(i)->SR;
    if((flags&TIM_SR_UIF) && completed<s.requested) ++completed;
    high=(flags&compareFlag(i)) && !(flags&TIM_SR_UIF);
    rising=completed+(high && completed<s.requested?1U:0U);
  }
  return {s.armed,s.busy,high,s.stopping,s.forward,s.requested,rising,completed,s.hz};
}
void MultiAxisStep::abortLocked(bool disable) {
  // Freeze every counter before inspecting flags. No new edge after this loop.
  for(uint8_t i=0;i<3;++i) CLEAR_BIT(timer(i)->CR1,TIM_CR1_CEN);
  for(uint8_t i=0;i<3;++i) {
    const StepState last=snapshotLocked(i);
    state_[i].rising=last.rising; state_[i].completed=last.completed;
    finish(i); state_[i].armed=false;
    if(disable) HAL_GPIO_WritePin(pins_[i].ena,pins_[i].enaPin,GPIO_PIN_SET);
  }
}
void MultiAxisStep::abort(bool disable) { IrqGuard lock; if(ready_) abortLocked(disable); }
bool MultiAxisStep::clearFault() {
  IrqGuard lock;
  for(uint8_t i=0;i<3;++i) if(state_[i].busy || state_[i].armed) return false;
  configurationFault_=false; return true;
}
void MultiAxisStep::onUpdateISR(uint8_t i) {
  IrqGuard lock;
  if(i>=3 || !ready_ || !state_[i].busy) return;
  TIM_TypeDef *t=timer(i);
  // HAL cleared UIF. OPM must already have cleared CEN at the overflow.
  if(!(t->CR1&TIM_CR1_OPM) || (t->CR1&TIM_CR1_CEN)) {
    configurationFault_=true; abortLocked(false); return;
  }
  ++state_[i].completed; state_[i].rising=state_[i].completed;
  if(state_[i].stopping || !state_[i].armed || state_[i].completed>=state_[i].requested) {
    finish(i); return;
  }
  if(scheduled_[i]) {
    // Next planned edge, never closer than one period at maxHz to the previous edge.
    uint32_t at=schedule_[i][state_[i].completed];
    if(at<lastEdge_[i]+minPeriod_) at=lastEdge_[i]+minPeriod_;
    uint32_t low;
    if(clock_) {
      // Ticks since the job started: a late ISR shortens this LOW, the stream keeps its timing.
      const uint32_t now=(clock_()-startCycles_[i])/cyclesPerTick_;
      low=at>now?at-now:1U;
      lastEdge_[i]=now+low;
    } else {
      low=at-lastEdge_[i]-high_; // spacing only: ISR latency adds up over the job
      lastEdge_[i]=at;
    }
    if(low>65536U-high_) low=65536U-high_;
    t->ARR=low+high_-1U; ccr(i)=low;
    t->EGR=TIM_EGR_UG; // URS=1: loads ARR/CCR now (counter stopped), no Update interrupt
  }
  t->SR=0; // Clear old compare flag before the next single pulse.
  SET_BIT(t->CR1,TIM_CR1_CEN);
}
bool MultiAxisStep::anyBusy() const {
  IrqGuard lock;
  return state_[0].busy || state_[1].busy || state_[2].busy;
}
StepState MultiAxisStep::snapshot(uint8_t i) const {
  if(i>=3 || !ready_) return {};
  IrqGuard lock;
  return snapshotLocked(i);
}
