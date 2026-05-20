#ifndef TEST_STUB_TIM_H
#define TEST_STUB_TIM_H

#include "main.h"

#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_2 2U
#define TIM_CHANNEL_3 3U
#define TIM_CHANNEL_4 4U

extern TIM_HandleTypeDef htim8;

#define __HAL_TIM_SET_COMPARE(htim, channel, value) \
    do {                                            \
        (htim)->compare[(channel)] = (value);       \
    } while (0)

#endif
