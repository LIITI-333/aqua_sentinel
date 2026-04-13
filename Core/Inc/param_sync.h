/**
 * @file   param_sync.h
 * @brief  Unified parameter synchronization module — single source of truth
 *
 * All threshold/mode modifications (LCD or cloud) MUST go through
 * ParamSync_Write() or DeviceSync_Write(). Direct manipulation of
 * the old FishCtrl_Thresholds_t or g_xxx_state globals is forbidden
 * for threshold parameters.
 */
#ifndef PARAM_SYNC_H
#define PARAM_SYNC_H

#include "main.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "event_groups.h"
#include <stdint.h>
#include <stdbool.h>

/* ── Event flags (bits in the sync EventGroup) ────────────────── */
#define EVT_LOCAL_PARAM_CHANGED    (1 << 0)
#define EVT_LOCAL_DEVICE_CHANGED   (1 << 1)
#define EVT_CLOUD_PARAM_CHANGED    (1 << 2)
#define EVT_CLOUD_DEVICE_CHANGED   (1 << 3)

/* ── EEPROM layout ────────────────────────────────────────────── */
#define PARAM_EEPROM_ADDR          0x0100
#define PARAM_EEPROM_MAGIC         0xA6   /* bumped from 0xA5 for migration */

/* ── Enumerations ─────────────────────────────────────────────── */
typedef enum {
    PARAM_SRC_LOCAL,   /* LCD local edit */
    PARAM_SRC_CLOUD,   /* Cloud properties/set */
    PARAM_SRC_BOOT     /* Boot-time EEPROM restore (no event fired) */
} ParamSource_e;

typedef enum {
    DEV_LED = 0,
    DEV_HEATER,
    DEV_FAN,
    DEV_OXYGENPUMP,
    DEV_SUBMERSIBLEPUMP,
    DEV_COUNT
} DeviceId_e;

/* ── Unified parameter structure (EEPROM-persisted) ───────────── */
typedef struct {
    /* Cloud-synced threshold parameters */
    float    temp_upper_limit;        /* default 23.0  °C        */
    float    temp_lower_limit;        /* default 20.0  °C        */
    float    turbidity_on_thresh;     /* default 50.0  NTU       */
    float    turbidity_off_thresh;    /* default 20.0  NTU       */
    float    tds_high_thresh;         /* default 500.0 ppm       */
    float    ph_low_thresh;           /* default 6.5             */
    float    ph_high_thresh;          /* default 8.5             */
    float    pressure_low_thresh_pa;  /* default 99000.0 Pa      */

    /* Internal timing (local-only, NOT cloud-synced) */
    uint32_t aeration_on_ms;          /* default 300000  (5 min) */
    uint32_t aeration_off_ms;         /* default 1800000 (30 min)*/
    uint8_t  led_hour_on;             /* default 8  (24h)        */
    uint8_t  led_hour_off;            /* default 20 (24h)        */

    /* Operating mode (cloud-synced, internal: 1=auto 0=manual)  */
    uint8_t  device_operating_state;  /* default 1 (auto)        */
} __attribute__((packed)) SyncParams_t;

_Static_assert(sizeof(SyncParams_t) == 43,
               "SyncParams_t size changed — update EEPROM layout");

/* ── Public API ───────────────────────────────────────────────── */

/** Initialize module: create mutex + EventGroup, load from EEPROM */
void ParamSync_Init(void);

/** Thread-safe snapshot of current parameters */
void ParamSync_Read(SyncParams_t *dst);

/** Unified write: RAM → EEPROM → event notification */
void ParamSync_Write(const SyncParams_t *src, ParamSource_e from);

/** Device actuator + global + event. Rejects cloud commands in auto mode. */
void DeviceSync_Write(DeviceId_e dev, uint8_t state, ParamSource_e from);

/** Reset all params to compiled defaults, save to EEPROM */
void ParamSync_RestoreDefaults(void);

/** Get EventGroup handle for external tasks */
EventGroupHandle_t ParamSync_GetEventGroup(void);

#endif /* PARAM_SYNC_H */
