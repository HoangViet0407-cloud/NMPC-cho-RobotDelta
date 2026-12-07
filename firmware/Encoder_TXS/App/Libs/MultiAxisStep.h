#ifndef MULTI_AXIS_STEP_H
#define MULTI_AXIS_STEP_H
#include "stm32f4xx_hal.h"
#include "systemConfig.h"

struct StepPins { GPIO_TypeDef *dir; uint16_t dirPin; GPIO_TypeDef *ena; uint16_t enaPin; };
struct StepTimer { TIM_HandleTypeDef *handle; uint32_t channel; };
// edges == nullptr: pulses spaced evenly at hz (HOME, jog). Otherwise a scheduled job: the
// rising edge of STEP n comes edges[n] counter ticks after start(), strictly increasing by at
// least minPeriodTicks(); hz is only reported. The array is copied by start().
struct StepJob { uint32_t pulses; uint32_t hz; bool forward; const uint16_t *edges=nullptr; };
struct StepState {
  bool armed, busy, high, stopping, forward;
  uint32_t requested, rising, completed, hz;
};

/* Three independent general-purpose timers, one PWM2 output per timer.
 * OPM stops at each overflow. Update ISR counts one completed pulse and
 * starts the next single shot. A late ISR lengthens LOW, not the pulse count.
 * The first LOW lasts >= startTicks only after arm or a DIR change (DIR/ENA
 * setup); otherwise a job keeps its regular spacing from the first pulse.
 * Scheduled jobs load every shot in the Update ISR (HIGH = scheduledHighTicks()). With
 * setClock() each edge is placed relative to the job start, so ISR latency does not add up.
 * HAL handles/pins are injected; no UART, encoder, heap or blocking waits.
 */
class MultiAxisStep {
public:
  MultiAxisStep(const StepTimer *outputs,const StepPins *pins) : outputs_(outputs),pins_(pins) {}
  bool init(uint32_t counterHz,uint32_t minHz,uint32_t maxHz,uint32_t maxPulses,uint32_t startTicks);
  // Free-running cycle counter (DWT CYCCNT) and its cycles per counter tick.
  void setClock(uint32_t (*cycles)(),uint32_t cyclesPerTick) {
    if(cycles && cyclesPerTick) { cyclesPerTick_=cyclesPerTick; clock_=cycles; }
  }
  uint32_t minPeriodTicks() const { return minPeriod_; }
  uint32_t scheduledHighTicks() const { return high_; }
  bool arm(uint8_t mask);
  bool start(uint8_t mask,const StepJob jobs[3]);
  // True when the next start() of this axis in this direction adds the startTicks setup LOW.
  bool needsSetup(uint8_t axis,bool forward) const;
  void stop(uint8_t axis); // Finish the current single shot; never rearm it.
  void abort(bool disableDrivers); // Immediate all-axis stop; may truncate HIGH.
  bool clearFault();
  bool fault() const { return configurationFault_; }
  bool anyBusy() const;
  StepState snapshot(uint8_t axis) const;
  void onUpdateISR(uint8_t axis);
private:
  TIM_TypeDef *timer(uint8_t axis) const { return outputs_[axis].handle->Instance; }
  uint32_t compareFlag(uint8_t axis) const;
  void mode(uint8_t axis,uint32_t value);
  volatile uint32_t &ccr(uint8_t axis);
  bool scheduleOk(const StepJob &job,bool settle) const;
  void finish(uint8_t axis);
  void abortLocked(bool disableDrivers);
  StepState snapshotLocked(uint8_t axis) const;
  const StepTimer *outputs_;
  const StepPins *pins_;
  volatile StepState state_[3]{};
  volatile bool setup_[3]{};   // DIR/ENA setup still owed before the next first pulse
  volatile bool scheduled_[3]{};
  uint16_t schedule_[3][MOTOR_SCHEDULE_PULSES]{};
  uint32_t startCycles_[3]{}, lastEdge_[3]{};   // job start (cycles); last rising edge (ticks)
  uint32_t (*clock_)()=nullptr;
  uint32_t cyclesPerTick_=0, minPeriod_=0, high_=0;
  uint32_t counterHz_=0,minHz_=0,maxHz_=0,maxPulses_=0,startTicks_=0;
  volatile bool ready_=false,configurationFault_=false;
};
#endif
