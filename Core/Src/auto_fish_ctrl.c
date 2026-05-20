/**
 * @file   auto_fish_ctrl.c
 * @brief  自动鱼缸控制 —— 设备状态变量及报警标志定义
 *
 * Threshold management has been migrated to param_sync.c (Tasks 1–4).
 * This file now only defines global device-state and alarm variables.
 */

#include "auto_fish_ctrl.h"

/* ============ 自动控制总开关 (1=自动, 0=手动; 上电默认自动) ============ */
volatile uint8_t g_auto_ctrl_enabled     = 1;

/* ============ 全局设备运行状态变量定义 ============ */
volatile uint8_t g_led_state             = 0;
volatile uint8_t g_heater_state          = 0;
volatile uint8_t g_fan_state             = 0;
volatile uint8_t g_oxygenpump_state      = 0;
volatile uint8_t g_submersiblepump_state = 0;

/* ============ 屏幕报警标志变量定义 ============ */
volatile uint8_t g_alarm_tds_high = 0;
volatile uint8_t g_alarm_ph_high  = 0;
volatile uint8_t g_alarm_ph_low   = 0;
