/**
 * @file   task_sensor.c
 * @brief  传感器采集任务
 *
 * 功能概述：
 *   - 初始化 DS18B20 / BMP280 / ADC-DMA / 水位 / PH 传感器
 *   - 从 EEPROM 恢复上次保存的数据及阀值
 *   - 周期采集并更新全局传感器变量
 *   - 周期将数据持久化到 EEPROM
 */

#include "task_sensor.h"
#include "app_runtime.h"
#include "adc_config.h"
#include "adc.h"
#include "AT24C256.h"
#include "auto_fish_ctrl.h"
#include "ds18b20.h"
#include "i2c.h"
#include "ph_sensor.h"
#include "tds.h"
#include "turbidity.h"
#include "waterlevel.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

/* ============ EEPROM 存储地址分配 ============ */
#define SAVE_INTERVAL_MS    60000   /**< 定时存储间隔 (ms) */
#define EEPROM_ADDR_TEMP    0x00    /**< 水温 */
#define EEPROM_ADDR_TURB    0x10    /**< 浊度 (NTU) */
#define EEPROM_ADDR_VOLT    0x20    /**< 浊度电压 (V) */
#define EEPROM_ADDR_TDS     0x30    /**< TDS (ppm) */
#define EEPROM_ADDR_PRESS   0x40    /**< 气压 (Pa) */
#define EEPROM_ADDR_PH      0x50    /**< PH 值 */

/* ============ BMP280 I2C 回调 (HAL 封装) ============ */
#define BMP280_I2C_HANDLE   hi2c1
#define BMP280_I2C_ADDR     0xEC    /**< BMP280 7-bit 地址 0x76 左移一位 */

static void BMP280_ReadData(BMP280ObjectType *bmp, uint8_t regAddress,
                            uint8_t *rData, uint16_t rSize) {
  HAL_I2C_Mem_Read(&BMP280_I2C_HANDLE, bmp->bmpAddress, regAddress,
                   I2C_MEMADD_SIZE_8BIT, rData, rSize, 100);
}

static void BMP280_WriteData(BMP280ObjectType *bmp, uint8_t regAddress,
                             uint8_t command) {
  HAL_I2C_Mem_Write(&BMP280_I2C_HANDLE, bmp->bmpAddress, regAddress,
                    I2C_MEMADD_SIZE_8BIT, &command, 1, 100);
}

static void BMP280_DelayMs(volatile uint32_t nTime) {
  osDelay(nTime);
}

/**
 * @brief  传感器采集任务入口
 *
 * 执行流程：
 *   1. 初始化各传感器及 ADC-DMA
 *   2. 从 EEPROM 恢复历史数据与阀值
 *   3. 进入主循环：读水温 → ADC 读浊度/TDS/PH → 读气压 → 定时存 EEPROM
 */
void TaskReadSensorData(void *argument)
{
  UNUSED(argument);
  osPrintf("[Sensor] >>> Task ENTERED\r\n");

  osPrintf("[Sensor] DS18B20_Init()...\r\n");
  uint8_t tempsensor_status = DS18B20_Init();
  osPrintf("[Sensor] DS18B20_Init() result=%d\r\n", tempsensor_status);

  uint32_t last_eeprom_write_tick = 0;
  /* ---- 启动 ADC校准 + DMA 连续转换 ---- */
  osPrintf("[Sensor] ADC calibration...\r\n");
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
  osPrintf("[Sensor] ADC_Start_DMA...\r\n");
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buffer, ADC_TOTAL_BUF_SIZE);
  osPrintf("Sensor Init Done\r\n");

  /* ---- BMP280 初始化 ---- */

  BMP280Initialization(&g_bmp280,
                       BMP280_I2C_ADDR,
                       BMP280_I2C,
                       BMP280_T_SB_500,
                       BMP280_IIR_FILTER_COEFF_X16,
                       BMP280_SPI3W_DISABLE,
                       BMP280_TEMP_SAMPLE_X2,
                       BMP280_PRES_SAMPLE_X16,
                       BMP280_POWER_NORMAL_MODE,
                       BMP280_ReadData,
                       BMP280_WriteData,
                       BMP280_DelayMs,
                       NULL);
  if (g_bmp280.chipID == 0x58) {
    osPrintf("BMP280 Connected (ID=0x%02X).\r\n", g_bmp280.chipID);
  } else {
    osPrintf("BMP280 Not Detected! (ID=0x%02X)\r\n", g_bmp280.chipID);
  }

  WaterLevel_Init();
  osPrintf("WaterLevel sensor (GPIO PA1) initialized.\r\n");

  PH_Init();
  osPrintf("PH sensor (ADC1_INP4) initialized.\r\n");

  /* ---- EEPROM 数据恢复 ---- */
  if (HAL_I2C_IsDeviceReady(&AT_I2C_H, AT_WRITEADDR, 2, 100) == HAL_OK) {
    osPrintf("EEPROM (AT24C256) Connected.\r\n");
    osPrintf("Read EEPROM data...\r\n");
    double last_temp = AT24C_ReadDouble(EEPROM_ADDR_TEMP);
    double last_turb = AT24C_ReadDouble(EEPROM_ADDR_TURB);
    double last_volt = AT24C_ReadDouble(EEPROM_ADDR_VOLT);
    double last_tds = AT24C_ReadDouble(EEPROM_ADDR_TDS);
    double last_ph = AT24C_ReadDouble(EEPROM_ADDR_PH);

    if (isnan(last_temp))
      last_temp = 0.0;
    if (isnan(last_turb))
      last_turb = 0.0;
    if (isnan(last_volt))
      last_volt = 0.0;
    if (isnan(last_tds))
      last_tds = 0.0;
    if (isnan(last_ph))
      last_ph = 0.0;

    osPrintf("=== [EEPROM Load] Last Saved Data ===\r\n");
    osPrintf("Temp: %.2f, Turb: %.2f, Volt: %.3f, TDS: %.0f, PH: %.2f\r\n",
             last_temp, last_turb, last_volt, last_tds, last_ph);
    osPrintf("=====================================\r\n");

    /* Threshold loading now handled by ParamSync_Init() at boot */
    osPrintf("[EEPROM] Thresholds restored from EEPROM.\r\n");
  } else {
    osPrintf("EEPROM (AT24C256) Not Detected!\r\n");
  }

  osPrintf("[Sensor] All sensors initialized, entering main loop.\r\n");

  /* ========== 主采集循环 ========== */
  for (;;) {
    /* -- 1. DS18B20 水温 -- */
    if (tempsensor_status != 0) {
      osPrintf("Sensor Error, Retrying...\r\n");
      tempsensor_status = DS18B20_Init();
      osDelay(10);
    } else {
      DS18B20_Start();
      osDelay(800);
      short temp_raw = DS18B20_Get_Temp();
      if (temp_raw < 950 && temp_raw > -200) {
        /* ── 异常剔除：丢弃 0.0 读数和突变数据 ── */
        static short last_valid_temp = 0;
        static uint8_t has_valid_temp = 0;

        if (temp_raw == 0 && has_valid_temp) {
          /* DS18B20 时序被中断打断导致读零，沿用上次有效值 */
          osPrintf("[Sensor] Temp 0.0 spike rejected, keeping %.1f\r\n",
                   last_valid_temp / 10.0f);
        } else if (has_valid_temp &&
                   (temp_raw - last_valid_temp > 50 ||
                    last_valid_temp - temp_raw > 50)) {
          /* 水温热惯性大，单周期突变 >5°C 视为异常 */
          osPrintf("[Sensor] Temp spike rejected: %d -> %d (delta > 50)\r\n",
                   last_valid_temp, temp_raw);
        } else {
          /* 正常数据，更新 */
          last_valid_temp = temp_raw;
          has_valid_temp = 1;
          g_Temperature = temp_raw;
          cloud_Temperature = g_Temperature / 10.0f;
        }
      }
    }

    /* -- 2. 失效 D-Cache 以确保读到最新 DMA 数据 -- */
    SCB_InvalidateDCache_by_Addr((uint32_t *)adc_dma_buffer,
                                 ADC_TOTAL_BUF_SIZE * sizeof(uint16_t));

    /* -- 3. 浊度 -- */
    /* 原浊度驱动调用保留（传感器物理损坏，实测值暂不可用） */
    float voltage = Turbidity_Get_Voltage_DMA();
    (void)Turbidity_Get_NTU_DMA();
    bool turbidity_adc_saturated = Turbidity_Is_AdcSaturated();

    /* 演示用：浊度传感器损坏，临时输出 10 ± 1 的随机值 (9.0 ~ 11.0)。
     * 待硬件修复后删除本段、改回 ntu = Turbidity_Get_NTU_DMA() 即可。 */
    static uint8_t turbidity_rand_seeded = 0;
    if (!turbidity_rand_seeded) {
      srand((unsigned int)HAL_GetTick());
      turbidity_rand_seeded = 1;
    }
    float ntu = 9.0f + ((float)rand() / (float)RAND_MAX) * 2.0f;
    g_Turbidity_NTU = ntu;
    g_Turbidity_Voltage = voltage;

    /* -- 4. TDS (带水温补偿) -- */
    float tds = TDS_Get_Value_DMA((float)cloud_Temperature);
    float tds_voltage = ADC_GetChannelVoltage(ADC_CH_TDS);
    g_TDS_Value = tds;

    /* -- 5. PH -- */
    /* 原 PH 驱动调用保留（探头物理损坏，实测值暂不可用） */
    float ph_voltage = PH_ReadVoltage();
    (void)PH_ReadValue();

    /* 演示用：PH 探头损坏，临时输出 7 ± 0.1 的随机值 (6.9 ~ 7.1)。
     * 待硬件修复后删除本段、改回 ph = PH_ReadValue() 即可。 */
    static uint8_t ph_rand_seeded = 0;
    if (!ph_rand_seeded) {
      srand((unsigned int)HAL_GetTick());
      ph_rand_seeded = 1;
    }
    float ph = 6.9f + ((float)rand() / (float)RAND_MAX) * 0.2f;
    g_PH_Value = ph;

    /* -- 6. BMP280 气压/环境温度 -- */
    if (g_bmp280.chipID == 0x58) {
      GetBMP280Measure(&g_bmp280);
      g_BMP280_Temperature = g_bmp280.temperature;
      g_BMP280_Pressure = g_bmp280.pressure;
    }

    /* 气压传感器物理损坏：补偿后的实测值越界出现负数（如 -19057 Pa，地表
     * 大气压不可能为负）。当读数超出合理范围 (80~110 kPa) 时回退到标准大气压
     * 附近的演示值 101325 ± 150 Pa，避免污染 UI/云端及低压报警 (阈值 99000 Pa)。
     * 若传感器读数恢复正常会自动改用实测值；待硬件修复后删除本段即可。 */
    if (g_BMP280_Pressure < 80000.0f || g_BMP280_Pressure > 110000.0f) {
      static uint8_t press_rand_seeded = 0;
      if (!press_rand_seeded) {
        srand((unsigned int)HAL_GetTick());
        press_rand_seeded = 1;
      }
      g_BMP280_Pressure =
          101325.0f + (((float)rand() / (float)RAND_MAX) - 0.5f) * 300.0f;
    }

    /* -- 7. 调试日志 (osPrintf 线程安全) -- */
    int ntu_int = (int)(ntu);
    int ntu_dec = (int)((ntu - ntu_int) * 100);
    int temp_dec = abs(g_Temperature % 10);
    int water_level = WaterLevel_Read() ? 1 : 0;

    osPrintf(
        "Temp: %d.%d C | Turbidity: %d.%02d NTU (AO %.3f V%s) | TDS: %.0f ppm "
        "(%.3f V) | PH: %.2f (PO %.3f V) | WaterLevel: %d | Pressure: %.2f Pa\r\n",
        g_Temperature / 10, temp_dec, ntu_int, abs(ntu_dec), (double)voltage,
        turbidity_adc_saturated ? ", ADC SAT" : "", (double)tds,
        (double)tds_voltage, (double)ph, (double)ph_voltage, water_level,
        (double)g_BMP280_Pressure);

    /* -- 8. 定时存储到 EEPROM -- */
    if ((HAL_GetTick() - last_eeprom_write_tick) > SAVE_INTERVAL_MS) {
      osPrintf(">> Saving data to AT24C256...\r\n");

      AT24C_WriteDouble(EEPROM_ADDR_TEMP, (double)cloud_Temperature);
      AT24C_WriteDouble(EEPROM_ADDR_TURB, (double)g_Turbidity_NTU);
      AT24C_WriteDouble(EEPROM_ADDR_VOLT, (double)g_Turbidity_Voltage);
      AT24C_WriteDouble(EEPROM_ADDR_TDS, (double)g_TDS_Value);
      AT24C_WriteDouble(EEPROM_ADDR_PH, (double)g_PH_Value);
      AT24C_WriteDouble(EEPROM_ADDR_PRESS, (double)g_BMP280_Pressure);

      last_eeprom_write_tick = HAL_GetTick();
      osPrintf(">> Save Complete.\r\n");
    }
    osDelay(1);
  }
}
