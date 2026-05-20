#ifndef TEST_STUB_STM32H7XX_HAL_H
#define TEST_STUB_STM32H7XX_HAL_H

#include <stdint.h>

typedef enum {
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
} HAL_StatusTypeDef;

typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET,
} GPIO_PinState;

typedef struct {
    uint32_t started_mask;
    uint32_t compare[5];
    void *Instance;
} TIM_HandleTypeDef;

typedef void GPIO_TypeDef;
typedef struct {
    int unused;
} I2C_HandleTypeDef;

#define GPIO_PIN_9 9U
#define GPIOC ((GPIO_TypeDef *)0x40020800U)

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);

#endif
