#ifndef APP_IRQ_GUARD_H
#define APP_IRQ_GUARD_H
#include "stm32f4xx_hal.h"
// Short commands/register copies only. Never call encoder.snapshot() or UART here.
class IrqGuard {
  uint32_t saved_;
public:
  IrqGuard() : saved_(__get_PRIMASK()) { __disable_irq(); }
  ~IrqGuard() { __set_PRIMASK(saved_); }
  IrqGuard(const IrqGuard&)=delete;
  IrqGuard& operator=(const IrqGuard&)=delete;
};
#endif
