#ifndef __TURBIDITY_H
#define __TURBIDITY_H

#include "main.h"
#include "adc_config.h"
#include <stdbool.h>
#include <stdint.h>

/* 清水基线电压 (0 NTU 参考点)。
 * ⚠ 不能用 ADC 满量程 (ADC_VREF * 比例 ≈ 4.52 V) 当基线：实测本传感器在
 *   清水(饮水机纯净水)中 AO 还原电压只有约 3.51 V，根本顶不到 ADC 的 3.3 V。
 *   若沿用 4.52 V 基线，清水会被误算成数百 NTU(本次 bug 的根因)。
 * 标定方法：把探头放进已知清水里，读串口打印的 “AO x.xxx V”，把该电压填到
 *   这里即可。不同传感器/不同水样需重新标定。
 */
#define TURBIDITY_CLEAR_WATER_VOLTAGE  3.51f
/* 容差(死区)：清水读数有 ±0.02 V 抖动，留够死区让清水稳定显示 0 NTU。 */
#define TURBIDITY_CLEAR_WATER_TOLERANCE 0.10f
#define TURBIDITY_DIRTY_WATER_VOLTAGE  2.50f
#define TURBIDITY_MAX_NTU              1000.0f
#define TURBIDITY_RANK_OFFSET          ADC_CH_TURBIDITY
#define TURBIDITY_ADC_SATURATION_MARGIN_COUNTS 5U
#define TURBIDITY_ADC_SATURATION_THRESHOLD \
    ((uint16_t)(ADC_RESOLUTION - 1.0f - (float)TURBIDITY_ADC_SATURATION_MARGIN_COUNTS))

extern volatile bool g_turbidity_adc_saturated;

float Turbidity_Get_AdcVoltage_DMA(void);
float Turbidity_Get_Voltage_DMA(void);
float Turbidity_Get_NTU_DMA(void);
bool Turbidity_Is_AdcSaturated(void);

#endif
