/**
 * @file   auto_fish_ctrl.h
 * @brief  自动鱼缸控制——设备状态、报警标志声明
 */

#ifndef __AUTO_FISH_CTRL_H__
#define __AUTO_FISH_CTRL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ============ 自动控制总开关 (1=自动, 0=手动) ============ */
extern volatile uint8_t g_auto_ctrl_enabled;

/* ============ 全局设备运行状态 (0=未运行, 1=正在运行) ============ */
extern volatile uint8_t g_led_state;
extern volatile uint8_t g_heater_state;
extern volatile uint8_t g_fan_state;
extern volatile uint8_t g_oxygenpump_state;
extern volatile uint8_t g_submersiblepump_state;

/* ============ 屏幕报警标志 (0=正常, 1=报警) ============ */
extern volatile uint8_t g_alarm_tds_high;
extern volatile uint8_t g_alarm_ph_high;
extern volatile uint8_t g_alarm_ph_low;

/* ── Backward-compat shims (removed in Tasks 9/11) ─────────── */
#include "param_sync.h"
typedef SyncParams_t FishCtrl_Thresholds_t;
#define FishCtrl_CopyThresholds(dst)       ParamSync_Read(dst)
#define FishCtrl_UpdateThresholds(src)     ParamSync_Write((src), PARAM_SRC_LOCAL)
#define FishCtrl_InitDefaultThresholds()   /* no-op: ParamSync_Init handles it */
#define FishCtrl_LoadFromEEPROM()          /* no-op: ParamSync_Init handles it */

#ifdef __cplusplus
}
#endif

#endif /* __AUTO_FISH_CTRL_H__ */
