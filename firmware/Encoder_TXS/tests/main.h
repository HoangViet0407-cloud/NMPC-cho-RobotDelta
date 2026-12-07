#pragma once
#include <stdint.h>
struct GPIO_TypeDef {};
inline GPIO_TypeDef portC;
enum GPIO_PinState { GPIO_PIN_RESET=0,GPIO_PIN_SET=1 };
#define HOME1_GPIO_Port (&portC)
#define HOME2_GPIO_Port (&portC)
#define HOME3_GPIO_Port (&portC)
#define HOME1_Pin (1U<<10)
#define HOME2_Pin (1U<<11)
#define HOME3_Pin (1U<<12)
inline uint32_t testMs=0;
inline bool gpio[3]={false,false,false};
inline uint32_t HAL_GetTick() { return testMs; }
inline GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *,uint16_t pin) {
  return gpio[pin==HOME1_Pin?0:pin==HOME2_Pin?1:2]?GPIO_PIN_SET:GPIO_PIN_RESET;
}
