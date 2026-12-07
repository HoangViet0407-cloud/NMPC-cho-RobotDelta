#ifndef APP_LIMIT_SWITCH_H
#define APP_LIMIT_SWITCH_H
#include <stdint.h>

// Logic only: the caller supplies GPIO level and monotonic milliseconds.
// Owned by the 1 ms task; foreground copies/teaches under a short IrqGuard.
// No HAL, UART, allocation, blocking wait or motor side effects.
class LimitSwitch {
public:
  struct State {
    bool raw=false, stable=false, ready=false, activeHigh=true, verified=false;
    uint8_t teachStage=0; // 0=unknown, 1=released saved, 2=pressed saved, 3=verified
    uint32_t transitions=0;
  };
  void init(bool level,uint32_t now,uint32_t debounceMs,bool initialActiveHigh,bool verified=false) {
    state_=State{};
    state_.raw=state_.stable=level;
    state_.activeHigh=initialActiveHigh;
    state_.verified=verified;
    state_.teachStage=verified?3:0;
    changedAt_=now; debounceMs_=debounceMs; released_=false;
  }
  bool sample(bool level,uint32_t now) {
    if(level!=state_.raw) { state_.raw=level; changedAt_=now; }
    if(static_cast<uint32_t>(now-changedAt_)<debounceMs_) return false;
    if(!state_.ready) { state_.ready=true; state_.stable=level; return true; }
    if(level==state_.stable) return false;
    state_.stable=level; ++state_.transitions; return true;
  }
  State snapshot() const { return state_; }
  bool settled(uint32_t now) const {
    return state_.ready && state_.raw==state_.stable &&
           static_cast<uint32_t>(now-changedAt_)>=debounceMs_;
  }
  bool canTeach(uint32_t step,uint32_t now) const {
    if(!settled(now)) return false;
    if(step==0) return true;
    if(step==1) return state_.teachStage==1 && state_.stable!=released_;
    if(step==2) return state_.teachStage==2 && state_.stable==released_;
    return false;
  }
  bool teach(uint32_t step,uint32_t now) {
    if(!canTeach(step,now)) return false;
    if(step==0) {
      released_=state_.stable; state_.verified=false; state_.teachStage=1;
    } else if(step==1) {
      state_.activeHigh=state_.stable; state_.teachStage=2;
    } else {
      state_.verified=true; state_.teachStage=3;
    }
    return true;
  }
private:
  State state_{};
  uint32_t changedAt_=0,debounceMs_=10;
  bool released_=false;
};
#endif
