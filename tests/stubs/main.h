#ifndef TEST_STUB_MAIN_H
#define TEST_STUB_MAIN_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

#ifndef Fan_Pin
#define Fan_Pin 9U
#endif
#ifndef Fan_GPIO_Port
#define Fan_GPIO_Port ((GPIO_TypeDef *)0x40020800U)
#endif

#endif
