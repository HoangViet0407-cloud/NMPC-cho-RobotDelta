#ifndef QUADRATURE_ENCODER_H
#define QUADRATURE_ENCODER_H

#include "stm32f4xx_hal.h"
#include <atomic>

static_assert(std::atomic<uint32_t>::is_always_lock_free &&
              std::atomic<int32_t>::is_always_lock_free &&
              std::atomic<bool>::is_always_lock_free,
              "Encoder needs native lock-free 32-bit/bool atomics");

struct EncoderSnapshot
{
  int32_t count;
  uint32_t originVersion; // Counts from different origins cannot be used for a velocity difference.
  uint32_t ms;
  uint8_t a;
  uint8_t b;
  bool overflow;
  // Diagnostic values from the SAME writer sample as count (not live rereads).
  uint16_t raw;
  uint16_t zeroRaw;
  int32_t delta;          // Net raw-count change since the preceding ISR sample.
  uint16_t maxAbsDelta;   // Largest |delta| since init/acknowledged zero.
};

/* Driver doc timer quadrature modulo 65536. Khong phu thuoc App/config/UART.
 * CubeMX phai cau hinh encoder TI12, ARR=65535 truoc init().
 * updateISR(): goi deu, <32768 count giua hai lan goi.
 * init(): mot lan trong setup, truoc khi cho phep updateISR().
 * SysTick la writer duy nhat sau init. zero() gui yeu cau, khong cho.
 * snapshot()/zero()/zeroPending(): chi goi tu main/setup/loop, KHONG tu ISR.
 * snapshot() co the doc lai neu SysTick chen giua; khong khoa ngat.
 * Khong cap phat heap, khong dung atomic 64-bit hay mutex.
 */
class QuadratureEncoder
{
public:
  constexpr QuadratureEncoder(TIM_HandleTypeDef *timer,
      GPIO_TypeDef *portA, uint16_t pinA, GPIO_TypeDef *portB, uint16_t pinB)
    : timer_(timer), portA_(portA), portB_(portB), pinA_(pinA), pinB_(pinB) {}

  HAL_StatusTypeDef init();
  void updateISR();
  // Rebase at the sample just acquired by updateISR(), preserving hardware timer continuity.
  void zeroAtLastSampleISR();
  // Only from the single writer, immediately after updateISR() in SysTick.
  int32_t writerPositionISR() const { return position_; }
  bool writerOverflowISR() const { return overflow_; }
  void zero();
  bool zeroPending() const;
  EncoderSnapshot snapshot() const;

private:
  void publishSample(); // Only init (before sampling) and the single writer ISR.

  TIM_HandleTypeDef *timer_;
  GPIO_TypeDef *portA_;
  GPIO_TypeDef *portB_;
  uint16_t pinA_;
  uint16_t pinB_;
  std::atomic<bool> ready_{false};
  std::atomic<bool> zeroRequested_{false};

  // Private writer state: main must never reset/read these after init.
  uint16_t previousRaw_ = 0;
  uint16_t zeroRaw_ = 0;
  int32_t lastDelta_ = 0;
  uint16_t maxAbsDelta_ = 0;
  int32_t position_ = 0;
  bool overflow_ = false;

  // Even sequence = complete sample; odd = writer is publishing.
  // Payloads are atomic too: no C++ data race while the reader retries.
  std::atomic<uint32_t> sequence_{0};
  std::atomic<uint32_t> sampleOrigin_{0};
  uint32_t originVersion_ = 0;
  std::atomic<int32_t> sampleCount_{0};
  std::atomic<uint32_t> sampleMs_{0};
  std::atomic<uint32_t> sampleFlags_{0}; // bit 0=A, 1=B, 2=overflow.
  std::atomic<uint32_t> sampleRaw_{0};   // low 16=raw, high 16=zeroRaw.
  std::atomic<uint32_t> sampleDelta_{0}; // low 16=signed delta, high 16=max |delta|.
};

#endif
