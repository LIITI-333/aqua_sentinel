/**
 * @file   turbidity.c
 * @brief  光学浊度传感器驱动
 *
 * 传感器规格：光学透射式，模拟量输出 0~4.5 V，测量范围 0~1000±30 NTU。
 * 电压越高 → 透光率越高 → NTU 越低。
 * 硬件分压电路将 0~4.5 V 映射到 0~3.3 V 后接入 ADC。
 */

#include "turbidity.h"
#include <stdint.h>

volatile bool g_turbidity_adc_saturated = false;

/**
  * @brief  基于DMA缓冲区的截尾均值滤波获取 ADC 引脚电压
  * @return 滤波后的 ADC 电压值 (V)
  */
float Turbidity_Get_AdcVoltage_DMA(void)
{
    uint32_t total_len = SAMPLES_PER_CHANNEL * ADC_CHANNEL_COUNT;
    float filter_buf[SAMPLES_PER_CHANNEL];
    int count = 0;
    int saturated_count = 0;

    /* D-Cache 失效已由 TaskReadSensorData 统一执行，此处不再重复 */

    for (uint32_t i = 0; i < total_len; i += ADC_CHANNEL_COUNT)
    {
        uint16_t raw = adc_dma_buffer[i + TURBIDITY_RANK_OFFSET];
        if (raw >= TURBIDITY_ADC_SATURATION_THRESHOLD)
        {
            saturated_count++;
        }
        filter_buf[count++] = (float)raw * ADC_VREF / ADC_RESOLUTION;
    }

    g_turbidity_adc_saturated = (saturated_count * 2 > count);

    for (int j = 1; j < count; j++)
    {
        float key = filter_buf[j];
        int i = j - 1;
        while (i >= 0 && filter_buf[i] > key)
        {
            filter_buf[i + 1] = filter_buf[i];
            i--;
        }
        filter_buf[i + 1] = key;
    }

    float sum_voltage = 0.0f;
    int start_idx = count / 4;
    int end_idx = count - start_idx;

    for (int i = start_idx; i < end_idx; i++)
    {
        sum_voltage += filter_buf[i];
    }

    return sum_voltage / (float)(end_idx - start_idx);
}

/**
 * @brief  获取浊度模块 AO 实际输出电压
 * @note   返回值已按原理图中的 10k/27k 分压还原
 *         若 Turbidity_Is_AdcSaturated() 为 true，该电压只是 ADC 钳位后的下限。
 */
float Turbidity_Get_Voltage_DMA(void)
{
    return Turbidity_Get_AdcVoltage_DMA() * TURBIDITY_ADC_TO_SENSOR_SCALE;
}

/**
 * @brief  将电压转换为浊度值 (NTU)
 * @note   采用清水/高浊两点线性近似：
 *         clear water AO ≈ TURBIDITY_CLEAR_WATER_VOLTAGE(实测标定值) -> 0 NTU
 *         dirty water AO ≈ 2.50V -> 1000 NTU
 *         该值仍属于近似值，最终应按现场标液或基准样水校准。
 * @return 浊度值 (NTU)
 */
float Turbidity_Get_NTU_DMA(void)
{
    float sensor_voltage = Turbidity_Get_Voltage_DMA();
    float ntu_val;
    const float clear_water_floor =
        TURBIDITY_CLEAR_WATER_VOLTAGE - TURBIDITY_CLEAR_WATER_TOLERANCE;

    if (g_turbidity_adc_saturated || sensor_voltage >= clear_water_floor)
    {
        ntu_val = 0.0f;
    }
    else
    {
        ntu_val = (TURBIDITY_CLEAR_WATER_VOLTAGE - sensor_voltage) *
                  (TURBIDITY_MAX_NTU /
                   (TURBIDITY_CLEAR_WATER_VOLTAGE - TURBIDITY_DIRTY_WATER_VOLTAGE));
    }

    /* 钳位到有效范围 */
    if (ntu_val < 0.0f)    ntu_val = 0.0f;
    if (ntu_val > TURBIDITY_MAX_NTU) ntu_val = TURBIDITY_MAX_NTU;

    return ntu_val;
}

bool Turbidity_Is_AdcSaturated(void)
{
    return g_turbidity_adc_saturated;
}
