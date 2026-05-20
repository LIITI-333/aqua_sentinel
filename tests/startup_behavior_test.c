#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "auto_fish_ctrl.h"
#include "device_ctrl.h"
#include "param_sync.h"
#include "tim.h"

TIM_HandleTypeDef htim8;
osMutexId_t mutex_printfHandle = NULL;
osMutexId_t mutex_lvglHandle = NULL;

static SyncParams_t eeprom_params;
static uint8_t eeprom_magic;
static GPIO_PinState fan_pin_state = GPIO_PIN_SET;
static uint8_t light_state;

static int assert_true(const char *name, int condition)
{
    if (!condition) {
        fprintf(stderr, "%s failed\n", name);
        return 1;
    }
    return 0;
}

static int assert_u8_equal(const char *name, uint8_t actual, uint8_t expected)
{
    if (actual != expected) {
        fprintf(stderr, "%s failed: expected %u, got %u\n",
                name, (unsigned)expected, (unsigned)actual);
        return 1;
    }
    return 0;
}

static int assert_float_equal(const char *name, float actual, float expected)
{
    if (fabsf(actual - expected) > 0.001f) {
        fprintf(stderr, "%s failed: expected %.3f, got %.3f\n",
                name, expected, actual);
        return 1;
    }
    return 0;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    htim->started_mask |= (1U << channel);
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    (void)GPIOx;
    (void)GPIO_Pin;
    fan_pin_state = PinState;
}

HAL_StatusTypeDef AT24C_ReadArray(uint16_t add, uint8_t *dst_array, uint16_t len)
{
    if (add == PARAM_EEPROM_ADDR && len == 1U) {
        *dst_array = eeprom_magic;
        return HAL_OK;
    }
    if (add == PARAM_EEPROM_ADDR + 1U && len == sizeof(eeprom_params)) {
        memcpy(dst_array, &eeprom_params, sizeof(eeprom_params));
        return HAL_OK;
    }
    return HAL_ERROR;
}

HAL_StatusTypeDef AT24C_WriteArray(uint16_t add, uint8_t *src_array, uint16_t len)
{
    if (add == PARAM_EEPROM_ADDR && len == 1U) {
        eeprom_magic = *src_array;
        return HAL_OK;
    }
    if (add == PARAM_EEPROM_ADDR + 1U && len == sizeof(eeprom_params)) {
        memcpy(&eeprom_params, src_array, sizeof(eeprom_params));
        return HAL_OK;
    }
    return HAL_ERROR;
}

void aquarium_light_on(void)
{
    light_state = 1U;
}

void aquarium_light_off(void)
{
    light_state = 0U;
}

uint8_t aquarium_light_is_on(void)
{
    return light_state;
}

static SyncParams_t valid_saved_params(uint8_t boot_mode)
{
    SyncParams_t p = {
        .temp_upper_limit = 28.0f,
        .temp_lower_limit = 21.0f,
        .turbidity_on_thresh = 77.0f,
        .turbidity_off_thresh = 33.0f,
        .tds_high_thresh = 620.0f,
        .ph_low_thresh = 6.2f,
        .ph_high_thresh = 8.1f,
        .pressure_low_thresh_pa = 98500.0f,
        .aeration_on_ms = 111U,
        .aeration_off_ms = 222U,
        .led_hour_on = 9U,
        .led_hour_off = 19U,
        .device_operating_state = boot_mode,
    };
    return p;
}

static int test_boot_forces_auto_but_keeps_saved_thresholds(void)
{
    int failures = 0;
    eeprom_magic = PARAM_EEPROM_MAGIC;
    eeprom_params = valid_saved_params(0U);
    g_auto_ctrl_enabled = 0U;

    ParamSync_Init();

    SyncParams_t loaded;
    ParamSync_Read(&loaded);

    failures += assert_u8_equal("Boot mode is forced to auto",
                                loaded.device_operating_state, 1U);
    failures += assert_u8_equal("Global auto flag follows boot policy",
                                g_auto_ctrl_enabled, 1U);
    failures += assert_float_equal("Saved lower temperature threshold is kept",
                                   loaded.temp_lower_limit, 21.0f);
    failures += assert_float_equal("Saved turbidity threshold is kept",
                                   loaded.turbidity_on_thresh, 77.0f);
    failures += assert_float_equal("Saved pH high threshold is kept",
                                   loaded.ph_high_thresh, 8.1f);
    return failures;
}

static int test_device_safe_state_drives_outputs_off(void)
{
    int failures = 0;
    htim8 = (TIM_HandleTypeDef){0};
    g_heater_state = 1U;
    g_oxygenpump_state = 1U;
    g_submersiblepump_state = 1U;
    g_fan_state = 1U;
    fan_pin_state = GPIO_PIN_SET;

    DeviceCtrl_InitSafeState();

    failures += assert_true("TIM8 CH1 starts at 0 duty",
                            (htim8.started_mask & (1U << TIM_CHANNEL_1)) != 0U &&
                            htim8.compare[TIM_CHANNEL_1] == 0U);
    failures += assert_true("TIM8 CH2 starts at 0 duty",
                            (htim8.started_mask & (1U << TIM_CHANNEL_2)) != 0U &&
                            htim8.compare[TIM_CHANNEL_2] == 0U);
    failures += assert_true("TIM8 CH3 starts at 0 duty",
                            (htim8.started_mask & (1U << TIM_CHANNEL_3)) != 0U &&
                            htim8.compare[TIM_CHANNEL_3] == 0U);
    failures += assert_u8_equal("Heater state is off", g_heater_state, 0U);
    failures += assert_u8_equal("Aeration state is off", g_oxygenpump_state, 0U);
    failures += assert_u8_equal("Filter state is off", g_submersiblepump_state, 0U);
    failures += assert_u8_equal("Fan state is off", g_fan_state, 0U);
    failures += assert_true("Fan GPIO is reset", fan_pin_state == GPIO_PIN_RESET);
    return failures;
}

int main(void)
{
    int failures = 0;
    failures += test_boot_forces_auto_but_keeps_saved_thresholds();
    failures += test_device_safe_state_drives_outputs_off();

    if (failures != 0) {
        return 1;
    }

    puts("startup behavior tests passed");
    return 0;
}
