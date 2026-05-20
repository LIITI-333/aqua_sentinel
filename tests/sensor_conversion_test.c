#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "adc_config.h"
#include "ph_sensor.h"
#include "turbidity.h"

uint16_t adc_dma_buffer[ADC_TOTAL_BUF_SIZE];

static uint16_t voltage_to_raw(float voltage)
{
    float scaled = voltage / ADC_VREF * ADC_RESOLUTION;
    if (scaled < 0.0f) {
        scaled = 0.0f;
    }
    if (scaled > (ADC_RESOLUTION - 1.0f)) {
        scaled = ADC_RESOLUTION - 1.0f;
    }
    return (uint16_t)lroundf(scaled);
}

static void fill_adc_buffer(float turbidity_adc_v, float ph_adc_v, float tds_adc_v)
{
    const uint16_t raw_turb = voltage_to_raw(turbidity_adc_v);
    const uint16_t raw_ph = voltage_to_raw(ph_adc_v);
    const uint16_t raw_tds = voltage_to_raw(tds_adc_v);

    for (uint32_t i = 0; i < ADC_TOTAL_BUF_SIZE; i += ADC_CHANNEL_COUNT) {
        adc_dma_buffer[i + ADC_CH_TURBIDITY] = raw_turb;
        adc_dma_buffer[i + ADC_CH_PH] = raw_ph;
        adc_dma_buffer[i + ADC_CH_TDS] = raw_tds;
    }
}

static int assert_near(const char *name, float actual, float expected, float tolerance)
{
    float delta = fabsf(actual - expected);
    if (delta > tolerance) {
        fprintf(stderr, "%s failed: expected %.3f, got %.3f (delta %.3f)\n",
                name, expected, actual, delta);
        return 1;
    }
    return 0;
}

static int assert_less_equal(const char *name, float actual, float limit)
{
    if (actual > limit) {
        fprintf(stderr, "%s failed: expected <= %.3f, got %.3f\n",
                name, limit, actual);
        return 1;
    }
    return 0;
}

static int assert_bool_equal(const char *name, int actual, int expected)
{
    if (actual != expected) {
        fprintf(stderr, "%s failed: expected %d, got %d\n",
                name, expected, actual);
        return 1;
    }
    return 0;
}

int main(void)
{
    int failures = 0;

    PH_Init();

    /* pH board neutral output is about 2.50 V, which becomes 1.25 V after the
       10k/10k divider on PC4. */
    fill_adc_buffer(0.0f, 1.25f, 0.0f);
    failures += assert_near("PH_ReadVoltage restores divider",
                            PH_ReadVoltage(), 2.50f, 0.02f);
    failures += assert_near("PH neutral voltage maps near pH 7",
                            PH_ReadValue(), 7.0f, 0.2f);

    /* Measured clear water (drinking-fountain water) drives the module AO to
       about 3.51 V on this unit, well below the 3.3 V ADC rail. That measured
       value is the calibrated 0-NTU baseline, NOT the theoretical 4.52 V
       front-end ceiling (using the ceiling mis-reads clear water as ~390 NTU). */
    fill_adc_buffer(3.51f * (27.0f / 37.0f), 0.0f, 0.0f);
    failures += assert_near("Turbidity voltage restores divider",
                            Turbidity_Get_Voltage_DMA(), 3.51f, 0.02f);
    failures += assert_bool_equal("Turbidity ADC reports unsaturated",
                                  Turbidity_Is_AdcSaturated(), 0);
    failures += assert_less_equal("Clear water turbidity stays low",
                                  Turbidity_Get_NTU_DMA(), 5.0f);

    /* Half-turbid: AO 3.00 V -> (3.51-3.00)*1000/(3.51-2.50) ~= 505 NTU. */
    fill_adc_buffer(3.00f * (27.0f / 37.0f), 0.0f, 0.0f);
    failures += assert_near("Turbidity maps linearly from calibrated baseline",
                            Turbidity_Get_NTU_DMA(), 505.0f, 3.0f);
    failures += assert_bool_equal("Turbidity ADC stays unsaturated below rail",
                                  Turbidity_Is_AdcSaturated(), 0);

    fill_adc_buffer(ADC_VREF, 0.0f, 0.0f);
    failures += assert_less_equal("Saturated turbidity is treated as clear water",
                                  Turbidity_Get_NTU_DMA(), 0.0f);
    failures += assert_bool_equal("Turbidity ADC reports saturation",
                                  Turbidity_Is_AdcSaturated(), 1);

    if (failures != 0) {
        return 1;
    }

    puts("sensor conversion tests passed");
    return 0;
}
