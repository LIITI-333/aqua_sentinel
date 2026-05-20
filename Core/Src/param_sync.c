/**
 * @file   param_sync.c
 * @brief  Unified parameter sync — EEPROM persistence + EventGroup notifications
 */
#include "param_sync.h"
#include "AT24C256.h"
#include "device_ctrl.h"
#include "aquarium_light.h"
#include "auto_fish_ctrl.h"   /* for g_xxx_state externs, g_auto_ctrl_enabled */
#include "app_runtime.h"      /* for osPrintf */
#include <string.h>
#include <math.h>

/* ── Internal state ───────────────────────────────────────────── */
static SyncParams_t       s_params;
static osMutexId_t        s_mutex = NULL;
static EventGroupHandle_t s_evt   = NULL;
static bool               s_needs_deferred_save = false; /* 延迟写入标记 */

static const osMutexAttr_t s_mutex_attr = {
    .name      = "paramSyncMtx",
    .attr_bits = osMutexRecursive | osMutexPrioInherit,
};

/* ── Compiled defaults ────────────────────────────────────────── */
static const SyncParams_t s_defaults = {
    .temp_upper_limit       = 23.0f,
    .temp_lower_limit       = 20.0f,
    .turbidity_on_thresh    = 50.0f,
    .turbidity_off_thresh   = 20.0f,
    .tds_high_thresh        = 500.0f,
    .ph_low_thresh          = 6.5f,
    .ph_high_thresh         = 8.5f,
    .pressure_low_thresh_pa = 99000.0f,
    .aeration_on_ms         = 300000U,
    .aeration_off_ms        = 1800000U,
    .led_hour_on            = 8,
    .led_hour_off           = 20,
    .device_operating_state = 1,   /* auto */
};

/* ── EEPROM helpers ───────────────────────────────────────────── */
static bool eeprom_save(const SyncParams_t *data)
{
    HAL_StatusTypeDef st;
    /* Write data first, magic last (power-safe pattern) */
    st = AT24C_WriteArray(PARAM_EEPROM_ADDR + 1,
                          (uint8_t *)data, sizeof(SyncParams_t));
    if (st != HAL_OK) {
        osPrintf("[SYNC] EEPROM write data failed (%d)\r\n", st);
        return false;
    }
    uint8_t magic = PARAM_EEPROM_MAGIC;
    st = AT24C_WriteArray(PARAM_EEPROM_ADDR, &magic, 1);
    if (st != HAL_OK) {
        osPrintf("[SYNC] EEPROM write magic failed (%d)\r\n", st);
        return false;
    }
    return true;
}

static bool eeprom_load(void)
{
    uint8_t magic = 0;
    if (AT24C_ReadArray(PARAM_EEPROM_ADDR, &magic, 1) != HAL_OK)
        return false;
    if (magic != PARAM_EEPROM_MAGIC)
        return false;

    SyncParams_t tmp;
    if (AT24C_ReadArray(PARAM_EEPROM_ADDR + 1,
                        (uint8_t *)&tmp, sizeof(tmp)) != HAL_OK)
        return false;

    /* NaN / range sanity checks */
    if (isnan(tmp.temp_upper_limit)   || isnan(tmp.temp_lower_limit)   ||
        isnan(tmp.turbidity_on_thresh)|| isnan(tmp.turbidity_off_thresh)||
        isnan(tmp.tds_high_thresh)    || isnan(tmp.ph_low_thresh)      ||
        isnan(tmp.ph_high_thresh)     || isnan(tmp.pressure_low_thresh_pa))
        return false;

    if (tmp.temp_upper_limit < 10.0f || tmp.temp_upper_limit > 40.0f)
        return false;
    if (tmp.temp_lower_limit < 5.0f  || tmp.temp_lower_limit > 35.0f)
        return false;
    if (tmp.device_operating_state > 1)
        return false;

    memcpy(&s_params, &tmp, sizeof(s_params));
    return true;
}

/* ── Public API ───────────────────────────────────────────────── */

void ParamSync_Init(void)
{
    s_mutex = osMutexNew(&s_mutex_attr);
    configASSERT(s_mutex != NULL);

    s_evt = xEventGroupCreate();
    configASSERT(s_evt != NULL);

    if (!eeprom_load()) {
        osPrintf("[SYNC] EEPROM invalid/empty, using defaults\r\n");
        memcpy(&s_params, &s_defaults, sizeof(s_params));
        /* 注意: 不在此处写回 EEPROM
         * ParamSync_Init() 在 osKernelStart() 之前调用，
         * AT24C_WriteArray -> HAL_Delay 在此阶段可能导致死锁或超长阻塞。
         * 默认值将在传感器任务的首次 EEPROM 定时存储时自然持久化，
         * 或者在首次 ParamSync_Write() 时写入。 */
        printf("[SYNC] (skipped eeprom_save during pre-scheduler init)\r\n");
        s_needs_deferred_save = true;
    } else {
        osPrintf("[SYNC] Loaded params from EEPROM (magic=0x%02X)\r\n",
                 PARAM_EEPROM_MAGIC);
    }

    /* 阈值从 EEPROM 恢复，但每次上电都从自动模式开始。 */
    s_params.device_operating_state = 1U;

    /* Apply device_operating_state to the global that auto_fish_ctrl reads */
    g_auto_ctrl_enabled = s_params.device_operating_state;
}

void ParamSync_Read(SyncParams_t *dst)
{
    configASSERT(dst != NULL);

    /* 延迟写入: 首次在调度器运行后被任务调用时，将默认值写入 EEPROM */
    if (s_needs_deferred_save) {
        s_needs_deferred_save = false;
        osPrintf("[SYNC] Deferred EEPROM save (defaults)...\r\n");
        osMutexAcquire(s_mutex, osWaitForever);
        SyncParams_t snap;
        memcpy(&snap, &s_params, sizeof(snap));
        osMutexRelease(s_mutex);
        eeprom_save(&snap);
        osPrintf("[SYNC] Deferred EEPROM save done\r\n");
    }

    osMutexAcquire(s_mutex, osWaitForever);
    memcpy(dst, &s_params, sizeof(SyncParams_t));
    osMutexRelease(s_mutex);
}

void ParamSync_Write(const SyncParams_t *src, ParamSource_e from)
{
    configASSERT(src != NULL);
    SyncParams_t snap; /* stack copy for EEPROM write outside mutex */
    osMutexAcquire(s_mutex, osWaitForever);
    memcpy(&s_params, src, sizeof(SyncParams_t));
    /* Keep g_auto_ctrl_enabled in sync */
    g_auto_ctrl_enabled = s_params.device_operating_state;
    memcpy(&snap, &s_params, sizeof(SyncParams_t));
    osMutexRelease(s_mutex);

    /* EEPROM write OUTSIDE mutex to avoid blocking readers during I2C (~10-50ms).
     * Uses the stack snapshot so concurrent writes don't corrupt. */
    eeprom_save(&snap);

    switch (from) {
    case PARAM_SRC_LOCAL:
        xEventGroupSetBits(s_evt, EVT_LOCAL_PARAM_CHANGED);
        break;
    case PARAM_SRC_CLOUD:
        xEventGroupSetBits(s_evt, EVT_CLOUD_PARAM_CHANGED);
        break;
    case PARAM_SRC_BOOT:
    default:
        break; /* silent */
    }
}

void DeviceSync_Write(DeviceId_e dev, uint8_t state, ParamSource_e from)
{
    if (dev >= DEV_COUNT) return;
    if (state > 1) return;

    /* Cloud cannot control devices when auto mode is active */
    if (from == PARAM_SRC_CLOUD) {
        SyncParams_t snap;
        ParamSync_Read(&snap);
        if (snap.device_operating_state == 1) {
            osPrintf("[SYNC] Rejected cloud device cmd: auto mode active\r\n");
            return;
        }
    }

    switch (dev) {
    case DEV_LED:
        if (state) aquarium_light_on(); else aquarium_light_off();
        g_led_state = state;
        break;
    case DEV_HEATER:
        Heater_Ctrl(state);
        break;
    case DEV_FAN:
        Fan_Ctrl(state);
        break;
    case DEV_OXYGENPUMP:
        OxygenPump_Ctrl(state);
        break;
    case DEV_SUBMERSIBLEPUMP:
        SubmersiblePump_Ctrl(state);
        break;
    default:
        return;
    }

    switch (from) {
    case PARAM_SRC_LOCAL:
        xEventGroupSetBits(s_evt, EVT_LOCAL_DEVICE_CHANGED);
        break;
    case PARAM_SRC_CLOUD:
        xEventGroupSetBits(s_evt, EVT_CLOUD_DEVICE_CHANGED);
        break;
    default:
        break;
    }
}

void ParamSync_RestoreDefaults(void)
{
    ParamSync_Write(&s_defaults, PARAM_SRC_LOCAL);
    osPrintf("[SYNC] Restored factory defaults\r\n");
}

EventGroupHandle_t ParamSync_GetEventGroup(void)
{
    return s_evt;
}
