/**
 * @file   task_mqtt.c
 * @brief  MQTT 任务 —— WiFi/MQTT 调试模式
 *
 * 当 APP_WIFI_MQTT_DEBUG_ONLY == 1 时：
 *   - 仅执行 WiFi 连接 + MQTT 连接调试
 *   - 不上报传感器数据、不处理云端命令
 *   - 添加详细串口日志用于诊断 WiFi 连接不稳定问题
 *
 * 当 APP_WIFI_MQTT_DEBUG_ONLY == 0 时：
 *   - 正常模式（完整传感器上报 + 命令解析）
 */

#include "task_mqtt.h"
#include "app_runtime.h"
#include "AT_MQTT_OS.h"
#include "mqtt_secrets.h"
#include "auto_fish_ctrl.h"
#include "param_sync.h"
#include "event_groups.h"
#include "aquarium_light.h"
#include "device_ctrl.h"
#include "waterlevel.h"
#include "cJSON.h"
#include "queue.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================
 * WiFi/MQTT 调试开关 — 与 freertos.c 中保持一致
 * ============================================================ */
#ifndef APP_WIFI_MQTT_DEBUG_ONLY
#define APP_WIFI_MQTT_DEBUG_ONLY  0
#endif

#if APP_WIFI_MQTT_DEBUG_ONLY
/* ==============================================================
 *                   WiFi / MQTT 调试模式
 * ==============================================================
 * 目标：
 *   1. 先确保 WiFi 能稳定连接并保持在线
 *   2. WiFi 稳定后再进行 MQTT 初始化和连接
 *   3. 全程输出详细日志，便于串口调试
 * ============================================================== */

/**
 * @brief  查询并打印 WiFi 信号强度 (RSSI)
 *         旧版安信可固件: AT+CWJAP? 返回 +CWJAP:"<ssid>","<bssid>",<channel>,<rssi>
 */
static void Debug_PrintWiFiRSSI(void)
{
    HAL_StatusTypeDef status;
    status = MQTT_SendRetCmd("AT+CWJAP?\r\n", "+CWJAP:", 3000);
    if (status == HAL_OK) {
        extern char TempBuff[];
        MQTT_SafePrintf("[DBG-WIFI] AP Info: %s\r\n", TempBuff);
    } else {
        /* 旧版固件如果没连接WiFi, AT+CWJAP? 可能不返回 +CWJAP: */
        MQTT_SafePrintf("[DBG-WIFI] CWJAP? failed (status=%d), WiFi may not be connected\r\n", status);
    }
}

/**
 * @brief  查询并打印 WiFi 连接状态详情
 *         AT+CWSTATE? 返回 +CWSTATE:<state>,<"ssid">
 *         state: 0=未开始, 1=已连接未获取IP, 2=已连接已获取IP, 3=正在连接, 4=断开
 */
static void Debug_PrintWiFiState(void)
{
    HAL_StatusTypeDef status;
    status = MQTT_SendRetCmd("AT+CWSTATE?\r\n", "+CWSTATE:", 2000);
    if (status == HAL_OK) {
        extern char TempBuff[];
        char *state_pos = strstr(TempBuff, "+CWSTATE:");
        if (state_pos) {
            char state_ch = *(state_pos + 9);
            const char *state_desc;
            switch (state_ch) {
                case '0': state_desc = "NOT_STARTED"; break;
                case '1': state_desc = "CONNECTED_NO_IP"; break;
                case '2': state_desc = "CONNECTED_GOT_IP"; break;
                case '3': state_desc = "CONNECTING"; break;
                case '4': state_desc = "DISCONNECTED"; break;
                default:  state_desc = "UNKNOWN"; break;
            }
            MQTT_SafePrintf("[DBG-WIFI] CWSTATE: %c (%s)\r\n", state_ch, state_desc);
        }
        MQTT_SafePrintf("[DBG-WIFI] Raw: %s\r\n", TempBuff);
    } else {
        MQTT_SafePrintf("[DBG-WIFI] CWSTATE? query failed (status=%d)\r\n", status);
    }
}

/**
 * @brief  查询并打印 ESP01S 的 IP 地址信息
 */
static void Debug_PrintIPInfo(void)
{
    HAL_StatusTypeDef status;
    status = MQTT_SendRetCmd("AT+CIPSTA?\r\n", "OK", 3000);
    if (status == HAL_OK) {
        extern char TempBuff[];
        MQTT_SafePrintf("[DBG-WIFI] IP Info: %s\r\n", TempBuff);
    } else {
        MQTT_SafePrintf("[DBG-WIFI] CIPSTA? query failed\r\n");
    }
}

/**
 * @brief  查询并打印 ESP01S 版本信息 (用于确认固件版本)
 */
static void Debug_PrintESPVersion(void)
{
    HAL_StatusTypeDef status;
    status = MQTT_SendRetCmd("AT+GMR\r\n", "OK", 3000);
    if (status == HAL_OK) {
        extern char TempBuff[];
        MQTT_SafePrintf("[DBG-ESP] Firmware: %s\r\n", TempBuff);
    } else {
        MQTT_SafePrintf("[DBG-ESP] GMR query failed\r\n");
    }
}

/**
 * @brief  WiFi/MQTT 调试模式主任务入口
 *
 * 阶段流程：
 *   Phase 1: ESP01S AT 同步
 *   Phase 2: WiFi 连接 (带详细日志)
 *   Phase 3: WiFi 稳定性监控 (持续检测10次心跳)
 *   Phase 4: MQTT 连接 (仅在WiFi稳定后执行)
 *   Phase 5: MQTT 保活监控
 */
void Start_MQTT(void *argument)
{
    UNUSED(argument);
    HAL_StatusTypeDef status;
    uint32_t wifi_connect_count = 0;      /* WiFi 连接成功次数 */
    uint32_t wifi_disconnect_count = 0;   /* WiFi 断线次数 */
    uint32_t mqtt_connect_count = 0;      /* MQTT 连接成功次数 */
    uint32_t mqtt_disconnect_count = 0;   /* MQTT 断线次数 */
    uint32_t heartbeat_ok_count = 0;      /* 连续心跳成功次数 */
    uint32_t total_heartbeat_count = 0;   /* 总心跳次数 */
    uint32_t boot_tick = HAL_GetTick();

    MQTT_SafePrintf("\r\n");
    MQTT_SafePrintf("============================================================\r\n");
    MQTT_SafePrintf("   AquaSentinel WiFi/MQTT Debug Mode\r\n");
    MQTT_SafePrintf("   SSID: %s\r\n", MQTT_WIFI_SSID);
    MQTT_SafePrintf("   MQTT Host: %s\r\n", MQTT_HOST_NAME);
    MQTT_SafePrintf("   Heartbeat Interval: 10s (debug accelerated)\r\n");
    MQTT_SafePrintf("============================================================\r\n");
    MQTT_SafePrintf("\r\n");

    /* 等待 ESP01S 上电稳定 */
    MQTT_SafePrintf("[Phase 0] Waiting 3s for ESP01S boot...\r\n");
    osDelay(3000);

    /* === 外层重连循环 === */
    for (;;) {
        g_MQTT_Status = -1;
        g_WiFi_Connected = 0;
        heartbeat_ok_count = 0;

        uint32_t cycle_start = HAL_GetTick();

        /* ========================================
         * Phase 1: ESP01S AT 同步
         * ======================================== */
        MQTT_SafePrintf("\r\n--- Phase 1: ESP01S AT Sync ---\r\n");
        MQTT_SafePrintf("[Phase 1] Tick=%lu, Uptime=%lu ms\r\n",
            (unsigned long)HAL_GetTick(),
            (unsigned long)(HAL_GetTick() - boot_tick));

        /* 创建队列（仅首次） */
        if (queueMqttMsg == NULL) {
            queueMqttMsg = xQueueCreate(MQTT_QUEUE_LEN, MQTT_QUEUE_SIZE);
            if (queueMqttMsg == NULL) {
                MQTT_SafePrintf("[Phase 1] FATAL: queueMqttMsg create failed!\r\n");
                osDelay(5000);
                continue;
            }
        }
        if (queueCloudCmd == NULL) {
            queueCloudCmd = xQueueCreate(MQTT_QUEUE_LEN, MQTT_QUEUE_SIZE);
            if (queueCloudCmd == NULL) {
                MQTT_SafePrintf("[Phase 1] FATAL: queueCloudCmd create failed!\r\n");
                osDelay(5000);
                continue;
            }
        }
        MQTT_SafePrintf("[Phase 1] Queues OK (MqttMsg=%p, CloudCmd=%p)\r\n",
            (void*)queueMqttMsg, (void*)queueCloudCmd);

        /* AT同步 + 软件复位 */
        MQTT_SafePrintf("[Phase 1] Recovering UART...\r\n");
        MQTT_RecoverUART();
        osDelay(200);

        /* 先尝试直接AT同步 */
        uint8_t at_synced = 0;
        for (int i = 0; i < 3; i++) {
            MQTT_SafePrintf("[Phase 1] AT sync try %d/3...\r\n", i + 1);
            if (MQTT_SendRetCmd("AT\r\n", "OK\r\n", 2000) == HAL_OK) {
                MQTT_SafePrintf("[Phase 1] AT sync OK (no RST needed)\r\n");
                at_synced = 1;
                break;
            }
            MQTT_RecoverUART();
            osDelay(300);
        }

        if (!at_synced) {
            MQTT_SafePrintf("[Phase 1] Direct AT failed, doing AT+RST...\r\n");
            MQTT_RecoverUART();
            MQTT_SendNoRetCmd("AT+RST\r\n");
            MQTT_SafePrintf("[Phase 1] RST sent, waiting 8s for reboot...\r\n");
            osDelay(8000);
            MQTT_RecoverUART();

            for (int i = 0; i < 10; i++) {
                MQTT_SafePrintf("[Phase 1] Post-RST AT sync try %d/10...\r\n", i + 1);
                if (MQTT_SendRetCmd("AT\r\n", "OK\r\n", 1000) == HAL_OK) {
                    MQTT_SafePrintf("[Phase 1] AT sync OK after RST\r\n");
                    at_synced = 1;
                    break;
                }
                MQTT_RecoverUART();
                osDelay(500);
            }
        }

        if (!at_synced) {
            MQTT_SafePrintf("[Phase 1] FAILED: Cannot sync with ESP01S after RST!\r\n");
            MQTT_SafePrintf("[Phase 1] Check: UART2 wiring, ESP01S power, baud rate\r\n");
            osDelay(10000);
            continue;
        }

        /* 关闭回显 */
        status = MQTT_SendRetCmd("ATE0\r\n", "OK\r\n", 2000);
        MQTT_SafePrintf("[Phase 1] ATE0: %s\r\n", (status == HAL_OK) ? "OK" : "FAIL");

        /* 设置Station模式 */
        status = MQTT_SendRetCmd("AT+CWMODE=1\r\n", "OK\r\n", 2000);
        MQTT_SafePrintf("[Phase 1] CWMODE=1 (STA): %s\r\n", (status == HAL_OK) ? "OK" : "FAIL");

        /* 打印ESP固件版本 */
        Debug_PrintESPVersion();

        /* 设置WiFi自动重连（间隔1s，最多100次） */
        status = MQTT_SendRetCmd("AT+CWRECONNCFG=1,100\r\n", "OK", 2000);
        MQTT_SafePrintf("[Phase 1] CWRECONNCFG (auto-reconnect): %s\r\n",
            (status == HAL_OK) ? "OK" : "FAIL");

        MQTT_SafePrintf("[Phase 1] Duration: %lu ms\r\n",
            (unsigned long)(HAL_GetTick() - cycle_start));

        /* ========================================
         * Phase 2: WiFi 连接
         * ======================================== */
        MQTT_SafePrintf("\r\n--- Phase 2: WiFi Connect ---\r\n");
        uint32_t wifi_start = HAL_GetTick();

        /* 先检查是否已经连接 (ESP可能记住了上次的AP) */
        Debug_PrintWiFiState();
        status = MQTT_GetWiFiState(1000);

        if (status == HAL_OK) {
            MQTT_SafePrintf("[Phase 2] WiFi already connected (cached AP)!\r\n");
            Debug_PrintWiFiRSSI();
            Debug_PrintIPInfo();
        } else {
            MQTT_SafePrintf("[Phase 2] WiFi not connected, joining AP...\r\n");
            MQTT_SafePrintf("[Phase 2] SSID=\"%s\"\r\n", MQTT_WIFI_SSID);

            /* 先断开旧连接 */
            MQTT_SendRetCmd("AT+CWQAP\r\n", "OK", 3000);
            osDelay(1000);

            uint8_t wifi_ok = 0;
            for (int retry = 0; retry < 5; retry++) {
                MQTT_SafePrintf("[Phase 2] WiFi connect attempt %d/5...\r\n", retry + 1);
                uint32_t attempt_start = HAL_GetTick();

                status = MQTT_ConnectWiFi(MQTT_WIFI_SSID, MQTT_WIFI_PSWD, 30000);

                uint32_t attempt_duration = HAL_GetTick() - attempt_start;
                MQTT_SafePrintf("[Phase 2] Attempt %d result: %s (took %lu ms)\r\n",
                    retry + 1,
                    (status == HAL_OK) ? "SUCCESS" : "FAILED",
                    (unsigned long)attempt_duration);

                if (status == HAL_OK) {
                    wifi_ok = 1;
                    break;
                }

                /* 连接失败，打印详细诊断 */
                Debug_PrintWiFiState();
                MQTT_SafePrintf("[Phase 2] Disconnecting before retry...\r\n");
                MQTT_SendRetCmd("AT+CWQAP\r\n", "OK", 3000);
                osDelay(3000);
            }

            if (!wifi_ok) {
                MQTT_SafePrintf("[Phase 2] FAILED: Cannot connect to WiFi after 5 attempts!\r\n");
                MQTT_SafePrintf("[Phase 2] Check: SSID spelling, password, AP range, 2.4GHz band\r\n");
                wifi_disconnect_count++;
                osDelay(10000);
                continue;
            }

            Debug_PrintWiFiRSSI();
            Debug_PrintIPInfo();
        }

        g_WiFi_Connected = 1;
        wifi_connect_count++;
        MQTT_SafePrintf("[Phase 2] WiFi CONNECTED! (total connects=%lu, disconnects=%lu)\r\n",
            (unsigned long)wifi_connect_count, (unsigned long)wifi_disconnect_count);
        MQTT_SafePrintf("[Phase 2] Duration: %lu ms\r\n",
            (unsigned long)(HAL_GetTick() - wifi_start));

        /* ========================================
         * Phase 3: WiFi 稳定性监控
         * 连续检测10次心跳(每5秒一次)，确认WiFi稳定
         * ======================================== */
        MQTT_SafePrintf("\r\n--- Phase 3: WiFi Stability Check (10 heartbeats @ 5s) ---\r\n");
        uint32_t stability_start = HAL_GetTick();
        uint8_t stability_ok = 1;
        uint32_t consecutive_ok = 0;

        for (int hb = 0; hb < 10; hb++) {
            osDelay(5000);

            /* AT同步检查 */
            status = MQTT_SendRetCmd("AT\r\n", "OK\r\n", 2000);
            if (status != HAL_OK) {
                MQTT_SafePrintf("[Phase 3] HB %d/10: AT sync FAILED!\r\n", hb + 1);
                stability_ok = 0;
                break;
            }

            /* WiFi状态检查 */
            status = MQTT_GetWiFiState(2000);
            if (status != HAL_OK) {
                MQTT_SafePrintf("[Phase 3] HB %d/10: WiFi LOST!\r\n", hb + 1);
                Debug_PrintWiFiState();
                stability_ok = 0;
                break;
            }

            consecutive_ok++;

            /* 每隔3次打印一次RSSI */
            if ((hb % 3) == 0) {
                Debug_PrintWiFiRSSI();
            }

            MQTT_SafePrintf("[Phase 3] HB %d/10: OK (consecutive=%lu, tick=%lu)\r\n",
                hb + 1, (unsigned long)consecutive_ok, (unsigned long)HAL_GetTick());
        }

        if (!stability_ok) {
            MQTT_SafePrintf("[Phase 3] WiFi UNSTABLE! Only %lu/10 heartbeats passed.\r\n",
                (unsigned long)consecutive_ok);
            MQTT_SafePrintf("[Phase 3] Restarting from Phase 1...\r\n");
            g_WiFi_Connected = 0;
            wifi_disconnect_count++;
            MQTT_RecoverUART();
            osDelay(5000);
            continue;
        }

        MQTT_SafePrintf("[Phase 3] WiFi STABLE! 10/10 heartbeats passed. (took %lu ms)\r\n",
            (unsigned long)(HAL_GetTick() - stability_start));

        /* ========================================
         * Phase 4: MQTT 连接
         * ======================================== */
        MQTT_SafePrintf("\r\n--- Phase 4: MQTT Connect ---\r\n");
        uint32_t mqtt_start = HAL_GetTick();

        /* 清理残留MQTT会话 */
        MQTT_SafePrintf("[Phase 4] Cleaning old MQTT session...\r\n");
        MQTT_SendRetCmd("AT+MQTTCLEAN=0\r\n", "OK", 3000);
        osDelay(500);

        /* 配置MQTT用户 */
        MQTT_SafePrintf("[Phase 4] Setting MQTT user config...\r\n");
        status = MQTT_SendRetCmd(
            "AT+MQTTUSERCFG=0,1,\"NULL\",\""MQTT_USERNAME"\",\""MQTT_USERPWSD"\",0,0,\"\"\r\n",
            "OK", 10000);
        if (status != HAL_OK) {
            MQTT_SafePrintf("[Phase 4] MQTTUSERCFG FAILED! (status=%d)\r\n", status);
            osDelay(5000);
            continue;
        }
        MQTT_SafePrintf("[Phase 4] MQTTUSERCFG OK\r\n");

        /* 配置ClientID */
        MQTT_SafePrintf("[Phase 4] Setting MQTT client ID...\r\n");
        status = MQTT_SendRetCmd(
            "AT+MQTTCLIENTID=0,\""MQTT_CLIENTID"\"\r\n",
            "OK", 10000);
        if (status != HAL_OK) {
            MQTT_SafePrintf("[Phase 4] MQTTCLIENTID FAILED! (status=%d)\r\n", status);
            osDelay(5000);
            continue;
        }
        MQTT_SafePrintf("[Phase 4] MQTTCLIENTID OK\r\n");

        /* 连接MQTT服务器 */
        MQTT_SafePrintf("[Phase 4] Connecting to MQTT broker: %s:1883...\r\n", MQTT_HOST_NAME);
        status = MQTT_SendRetCmd(
            "AT+MQTTCONN=0,\""MQTT_HOST_NAME"\",1883,1\r\n",
            "OK", 30000);
        if (status != HAL_OK) {
            MQTT_SafePrintf("[Phase 4] MQTTCONN FAILED! (status=%d)\r\n", status);
            MQTT_SafePrintf("[Phase 4] Check: MQTT credentials, server reachability, port 1883\r\n");

            /* 检查WiFi是否还在 */
            if (MQTT_GetWiFiState(2000) != HAL_OK) {
                MQTT_SafePrintf("[Phase 4] WiFi also lost during MQTT connect!\r\n");
                g_WiFi_Connected = 0;
                wifi_disconnect_count++;
            }
            osDelay(8000);
            continue;
        }
        MQTT_SafePrintf("[Phase 4] MQTT CONNECTED!\r\n");

        /* 订阅Topic */
        MQTT_SafePrintf("[Phase 4] Subscribing topics...\r\n");
        status = MQTT_SendRetCmd(MQTT_SUB_TOPIC_REPORT, "OK", 10000);
        MQTT_SafePrintf("[Phase 4] SUB Report: %s\r\n", (status == HAL_OK) ? "OK" : "FAIL");

        status = MQTT_SendRetCmd(MQTT_SUB_TOPIC_COMMAND, "OK", 10000);
        MQTT_SafePrintf("[Phase 4] SUB Command: %s\r\n", (status == HAL_OK) ? "OK" : "FAIL");

        /* 配置NTP */
        status = MQTT_SendRetCmd("AT+CIPSNTPCFG=1,8\r\n", "OK", 10000);
        MQTT_SafePrintf("[Phase 4] NTP timezone: %s\r\n", (status == HAL_OK) ? "OK" : "FAIL");

        g_MQTT_Status = 0;
        mqtt_connect_count++;
        MQTT_SafePrintf("[Phase 4] MQTT fully initialized! (took %lu ms)\r\n",
            (unsigned long)(HAL_GetTick() - mqtt_start));
        MQTT_SafePrintf("[Phase 4] Stats: MQTT connects=%lu, disconnects=%lu\r\n",
            (unsigned long)mqtt_connect_count, (unsigned long)mqtt_disconnect_count);

        /* ========================================
         * Phase 5: WiFi + MQTT 持续监控
         * 每10秒进行心跳检测 (调试模式加速)
         * 不执行任何业务逻辑（不上报数据、不处理命令）
         * ======================================== */
        MQTT_SafePrintf("\r\n--- Phase 5: Continuous WiFi+MQTT Monitoring (10s interval) ---\r\n");
        heartbeat_ok_count = 0;
        total_heartbeat_count = 0;

        /* 清空旧命令 */
        if (queueCloudCmd != NULL) {
            static char discard_buf[MQTT_QUEUE_SIZE];
            while (xQueueReceive(queueCloudCmd, discard_buf, 0) == pdTRUE) {
                MQTT_SafePrintf("[Phase 5] Discarded cached cloud cmd\r\n");
            }
        }

        for (;;) {
            osDelay(10000);  /* 10秒心跳间隔 (调试模式，正常是30秒) */
            total_heartbeat_count++;

            /* ISR队列丢帧统计 */
            extern volatile uint32_t g_mqtt_drop_count;
            extern volatile uint32_t g_cloud_drop_count;

            MQTT_SafePrintf("\r\n[Phase 5] === Heartbeat #%lu (uptime=%lu ms) ===\r\n",
                (unsigned long)total_heartbeat_count,
                (unsigned long)(HAL_GetTick() - boot_tick));
            MQTT_SafePrintf("[Phase 5] ISR drops: mqtt=%lu, cloud=%lu\r\n",
                (unsigned long)g_mqtt_drop_count, (unsigned long)g_cloud_drop_count);

            /* (1) AT 同步检查 */
            status = MQTT_SendRetCmd("AT\r\n", "OK\r\n", 2000);
            if (status != HAL_OK) {
                MQTT_SafePrintf("[Phase 5] AT sync FAILED! ESP01S may be frozen.\r\n");
                g_MQTT_Status = -1;
                g_WiFi_Connected = 0;
                mqtt_disconnect_count++;
                MQTT_RecoverUART();
                osDelay(5000);
                break;
            }
            MQTT_SafePrintf("[Phase 5] AT sync: OK\r\n");

            /* (2) WiFi 状态检查 */
            status = MQTT_GetWiFiState(2000);
            if (status != HAL_OK) {
                MQTT_SafePrintf("[Phase 5] WiFi LOST!\r\n");
                Debug_PrintWiFiState();
                g_WiFi_Connected = 0;
                g_MQTT_Status = -1;
                wifi_disconnect_count++;
                mqtt_disconnect_count++;
                MQTT_SafePrintf("[Phase 5] Stats: WiFi connects=%lu disconnects=%lu\r\n",
                    (unsigned long)wifi_connect_count, (unsigned long)wifi_disconnect_count);
                MQTT_RecoverUART();
                osDelay(5000);
                break;  /* 回到外层重连循环 */
            }
            MQTT_SafePrintf("[Phase 5] WiFi: OK\r\n");

            /* (3) 每5次心跳打印详细WiFi信息 */
            if ((total_heartbeat_count % 5) == 0) {
                Debug_PrintWiFiRSSI();
                Debug_PrintWiFiState();
            }

            /* (4) MQTT连接状态检查 - 尝试发一条轻量数据 */
            status = MQTT_SendRetCmd(
                "AT+MQTTPUB=0,\""MQTT_TOPIC_REPORT"\","
                "\"{\\\"services\\\":[{\\\"service_id\\\":\\\"data\\\"\\,"
                "\\\"properties\\\":{\\\"heartbeat\\\":1}}]}\",0,0\r\n",
                "OK", 10000);
            if (status != HAL_OK) {
                MQTT_SafePrintf("[Phase 5] MQTT publish FAILED! MQTT session may be dead.\r\n");
                g_MQTT_Status = 1;
                mqtt_disconnect_count++;

                /* 确认WiFi是否还在 */
                if (MQTT_GetWiFiState(2000) != HAL_OK) {
                    MQTT_SafePrintf("[Phase 5] WiFi also lost!\r\n");
                    g_WiFi_Connected = 0;
                    wifi_disconnect_count++;
                } else {
                    MQTT_SafePrintf("[Phase 5] WiFi still OK, only MQTT session died.\r\n");
                }
                MQTT_RecoverUART();
                osDelay(5000);
                break;
            }
            MQTT_SafePrintf("[Phase 5] MQTT publish: OK\r\n");

            heartbeat_ok_count++;

            /* (5) 统计摘要 */
            MQTT_SafePrintf("[Phase 5] Consecutive OK: %lu/%lu | "
                "WiFi(conn=%lu/disc=%lu) MQTT(conn=%lu/disc=%lu)\r\n",
                (unsigned long)heartbeat_ok_count,
                (unsigned long)total_heartbeat_count,
                (unsigned long)wifi_connect_count,
                (unsigned long)wifi_disconnect_count,
                (unsigned long)mqtt_connect_count,
                (unsigned long)mqtt_disconnect_count);

            /* (6) 消费并丢弃云端命令（调试模式不处理） */
            {
                static char discard_buf2[MQTT_QUEUE_SIZE];
                while (xQueueReceive(queueCloudCmd, discard_buf2, 0) == pdTRUE) {
                    MQTT_SafePrintf("[Phase 5] Discarded cloud cmd (debug mode)\r\n");
                }
            }
        } /* end: Phase 5 monitoring loop */

        MQTT_SafePrintf("[Phase 5] Exited monitoring loop, restarting from Phase 1...\r\n");
    } /* end: outer reconnect loop */
}

#else /* !APP_WIFI_MQTT_DEBUG_ONLY */

/* ==============================================================
 *                   正常模式（完整功能）
 * ============================================================== */

/* ---------- 时间常量 & 缓冲区大小 ---------- */
#define MQTT_SENSOR_UPLOAD_INTERVAL_MS    3000U    /**< 传感器数据上报间隔 */
#define MQTT_THRESHOLD_UPLOAD_INTERVAL_MS 30000U   /**< 阈值配置上报间隔 */
#define MQTT_HEARTBEAT_INTERVAL_MS        30000U   /**< 心跳间隔 */
#define MQTT_FULL_PAYLOAD_BUF_SIZE        600U

/**
 * @brief  构建并上报传感器数据（每3秒）
 */
static HAL_StatusTypeDef App_ReportSensorPayload(void)
{
    int wl = WaterLevel_Read() ? 1 : 0;
    static const char *fmt =
        "{\"temp\":%.1f"
        ",\"turbidity\":%.2f"
        ",\"tds\":%.1f"
        ",\"PH\":%.2f"
        ",\"Atmospheric_pressure\":%.2f"
        ",\"water_level\":%d"
        ",\"led_state\":%d"
        ",\"heater_state\":%d"
        ",\"fan_state\":%d"
        ",\"oxygenpump_state\":%d"
        ",\"submersiblepump_state\":%d}";

    char buf[384] = "";
    int len = snprintf(buf, sizeof(buf), fmt,
                       (double)cloud_Temperature,
                       (double)g_Turbidity_NTU,
                       (double)g_TDS_Value,
                       (double)g_PH_Value,
                       (double)g_BMP280_Pressure,
                       wl,
                       (int)g_led_state,
                       (int)g_heater_state,
                       (int)g_fan_state,
                       (int)g_oxygenpump_state,
                       (int)g_submersiblepump_state);
    if (len < 0 || len >= (int)sizeof(buf)) return HAL_ERROR;
    return MQTT_ReportCustomJSONPayload(buf);
}

/**
 * @brief  构建并上报阈值+运行模式（每30秒）
 */
static HAL_StatusTypeDef App_ReportThresholdPayload(void)
{
    SyncParams_t p;
    ParamSync_Read(&p);
    /* cloud convention: 0=auto, 1=manual (inverted from internal) */
    int cloud_op_state = (p.device_operating_state == 1) ? 0 : 1;

    static const char *fmt =
        "{\"temp_upper_limit\":%.1f"
        ",\"temp_lower_limit\":%.1f"
        ",\"turbidity_on_thresh\":%.1f"
        ",\"turbidity_off_thresh\":%.1f"
        ",\"tds_high_thresh\":%.1f"
        ",\"ph_low_thresh\":%.1f"
        ",\"ph_high_thresh\":%.1f"
        ",\"pressure_low_thresh_pa\":%.1f"
        ",\"device_operating_state\":%d}";

    char buf[320] = "";
    int len = snprintf(buf, sizeof(buf), fmt,
                       (double)p.temp_upper_limit,
                       (double)p.temp_lower_limit,
                       (double)p.turbidity_on_thresh,
                       (double)p.turbidity_off_thresh,
                       (double)p.tds_high_thresh,
                       (double)p.ph_low_thresh,
                       (double)p.ph_high_thresh,
                       (double)p.pressure_low_thresh_pa,
                       cloud_op_state);
    if (len < 0 || len >= (int)sizeof(buf)) return HAL_ERROR;
    return MQTT_ReportCustomJSONPayload(buf);
}

/**
 * @brief  全量上报（传感器+阈值+设备状态+运行模式）— 事件触发时使用
 */
static HAL_StatusTypeDef App_ReportFullPayload(void)
{
    SyncParams_t p;
    ParamSync_Read(&p);
    int wl = WaterLevel_Read() ? 1 : 0;
    int cloud_op_state = (p.device_operating_state == 1) ? 0 : 1;

    static const char *fmt =
        "{\"temp\":%.1f"
        ",\"turbidity\":%.2f"
        ",\"tds\":%.1f"
        ",\"PH\":%.2f"
        ",\"Atmospheric_pressure\":%.2f"
        ",\"water_level\":%d"
        ",\"led_state\":%d"
        ",\"heater_state\":%d"
        ",\"fan_state\":%d"
        ",\"oxygenpump_state\":%d"
        ",\"submersiblepump_state\":%d"
        ",\"temp_upper_limit\":%.1f"
        ",\"temp_lower_limit\":%.1f"
        ",\"turbidity_on_thresh\":%.1f"
        ",\"turbidity_off_thresh\":%.1f"
        ",\"tds_high_thresh\":%.1f"
        ",\"ph_low_thresh\":%.1f"
        ",\"ph_high_thresh\":%.1f"
        ",\"pressure_low_thresh_pa\":%.1f"
        ",\"device_operating_state\":%d}";

    char buf[MQTT_FULL_PAYLOAD_BUF_SIZE] = "";
    int len = snprintf(buf, sizeof(buf), fmt,
                       (double)cloud_Temperature,
                       (double)g_Turbidity_NTU,
                       (double)g_TDS_Value,
                       (double)g_PH_Value,
                       (double)g_BMP280_Pressure,
                       wl,
                       (int)g_led_state,
                       (int)g_heater_state,
                       (int)g_fan_state,
                       (int)g_oxygenpump_state,
                       (int)g_submersiblepump_state,
                       (double)p.temp_upper_limit,
                       (double)p.temp_lower_limit,
                       (double)p.turbidity_on_thresh,
                       (double)p.turbidity_off_thresh,
                       (double)p.tds_high_thresh,
                       (double)p.ph_low_thresh,
                       (double)p.ph_high_thresh,
                       (double)p.pressure_low_thresh_pa,
                       cloud_op_state);
    if (len < 0 || len >= (int)sizeof(buf)) return HAL_ERROR;
    return MQTT_ReportCustomJSONPayload(buf);
}

/**
 * @brief  Helper: clamp float to [lo, hi]
 */
static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/**
 * @brief  解析 properties/set 下发的JSON，执行阈值/设备/模式同步
 * @param  topic_str  MQTTSUBRECV 原始 topic 字符串（含 request_id）
 * @param  json_str   JSON body（以 '{' 开头）
 */
static void MQTT_HandlePropertiesSet(const char *topic_str, const char *json_str)
{
    int result_code = 0; /* 0=success, 1=parse error */

    /* ── 0. 提取 request_id ──────────────────────────────── */
    char request_id[64] = "";
    const char *rid_pos = strstr(topic_str, "request_id=");
    if (rid_pos) {
        rid_pos += 11; /* skip "request_id=" */
        size_t i = 0;
        while (rid_pos[i] && rid_pos[i] != '\"' && rid_pos[i] != ',' &&
               rid_pos[i] != '\r' && i < sizeof(request_id) - 1) {
            request_id[i] = rid_pos[i];
            i++;
        }
        request_id[i] = '\0';
    }
    osPrintf("[MQTT] PropertiesSet request_id=%s\r\n", request_id);

    /* ── 1. 解析 JSON ────────────────────────────────────── */
    cJSON *root = cJSON_Parse(json_str);
    if (!root) {
        osPrintf("[MQTT] PropertiesSet JSON parse failed\r\n");
        result_code = 1;
        goto send_response;
    }

    /* 华为IoTDA properties/set 格式:
     * {"services":[{"service_id":"data","properties":{...}}]}
     * 也可能直接是 {"command_name":...} 的旧格式 — 我们只处理新格式 */
    cJSON *services = cJSON_GetObjectItem(root, "services");
    cJSON *props = NULL;
    if (cJSON_IsArray(services) && cJSON_GetArraySize(services) > 0) {
        cJSON *svc0 = cJSON_GetArrayItem(services, 0);
        props = cJSON_GetObjectItem(svc0, "properties");
    }
    if (!cJSON_IsObject(props)) {
        osPrintf("[MQTT] PropertiesSet: no valid 'properties' object\r\n");
        cJSON_Delete(root);
        result_code = 1;
        goto send_response;
    }

    /* ── 2. 读取当前参数快照 ─────────────────────────────── */
    SyncParams_t snap;
    ParamSync_Read(&snap);
    bool params_changed = false;

    /* ── 3. 逐字段解析阈值参数 ───────────────────────────── */
    cJSON *item;

    item = cJSON_GetObjectItem(props, "temp_upper_limit");
    if (cJSON_IsNumber(item)) {
        snap.temp_upper_limit = clampf((float)item->valuedouble, 15.0f, 35.0f);
        params_changed = true;
    }
    item = cJSON_GetObjectItem(props, "temp_lower_limit");
    if (cJSON_IsNumber(item)) {
        snap.temp_lower_limit = clampf((float)item->valuedouble, 10.0f, 30.0f);
        params_changed = true;
    }
    item = cJSON_GetObjectItem(props, "turbidity_on_thresh");
    if (cJSON_IsNumber(item)) {
        snap.turbidity_on_thresh = clampf((float)item->valuedouble, 10.0f, 500.0f);
        params_changed = true;
    }
    item = cJSON_GetObjectItem(props, "turbidity_off_thresh");
    if (cJSON_IsNumber(item)) {
        snap.turbidity_off_thresh = clampf((float)item->valuedouble, 5.0f, 400.0f);
        params_changed = true;
    }
    item = cJSON_GetObjectItem(props, "tds_high_thresh");
    if (cJSON_IsNumber(item)) {
        snap.tds_high_thresh = clampf((float)item->valuedouble, 100.0f, 2000.0f);
        params_changed = true;
    }
    item = cJSON_GetObjectItem(props, "ph_low_thresh");
    if (cJSON_IsNumber(item)) {
        snap.ph_low_thresh = clampf((float)item->valuedouble, 0.0f, 14.0f);
        params_changed = true;
    }
    item = cJSON_GetObjectItem(props, "ph_high_thresh");
    if (cJSON_IsNumber(item)) {
        snap.ph_high_thresh = clampf((float)item->valuedouble, 0.0f, 14.0f);
        params_changed = true;
    }
    item = cJSON_GetObjectItem(props, "pressure_low_thresh_pa");
    if (cJSON_IsNumber(item)) {
        snap.pressure_low_thresh_pa = clampf((float)item->valuedouble, 80000.0f, 110000.0f);
        params_changed = true;
    }

    /* ── 4. 逻辑约束校验 ────────────────────────────────── */
    if (snap.temp_lower_limit >= snap.temp_upper_limit) {
        osPrintf("[MQTT] Constraint fail: temp_lower >= temp_upper, reverting pair\r\n");
        SyncParams_t old;
        ParamSync_Read(&old);
        snap.temp_lower_limit = old.temp_lower_limit;
        snap.temp_upper_limit = old.temp_upper_limit;
    }
    if (snap.turbidity_off_thresh >= snap.turbidity_on_thresh) {
        osPrintf("[MQTT] Constraint fail: turb_off >= turb_on, reverting pair\r\n");
        SyncParams_t old;
        ParamSync_Read(&old);
        snap.turbidity_off_thresh = old.turbidity_off_thresh;
        snap.turbidity_on_thresh = old.turbidity_on_thresh;
    }
    if (snap.ph_low_thresh >= snap.ph_high_thresh) {
        osPrintf("[MQTT] Constraint fail: ph_low >= ph_high, reverting pair\r\n");
        SyncParams_t old;
        ParamSync_Read(&old);
        snap.ph_low_thresh = old.ph_low_thresh;
        snap.ph_high_thresh = old.ph_high_thresh;
    }

    /* ── 5. device_operating_state（反转语义） ───────────── */
    item = cJSON_GetObjectItem(props, "device_operating_state");
    if (cJSON_IsNumber(item)) {
        int cloud_val = item->valueint;
        if (cloud_val == 0 || cloud_val == 1) {
            /* cloud: 0=auto, 1=manual → internal: 1=auto, 0=manual */
            snap.device_operating_state = (cloud_val == 0) ? 1 : 0;
            params_changed = true;
        }
    }

    /* ── 6. 写入参数（如果有变更） ───────────────────────── */
    if (params_changed) {
        ParamSync_Write(&snap, PARAM_SRC_CLOUD);
        osPrintf("[MQTT] PropertiesSet: params updated\r\n");
    }

    /* ── 7. 设备状态字段 ─────────────────────────────────── */
    struct { const char *key; DeviceId_e dev; } dev_map[] = {
        {"led_state",              DEV_LED},
        {"heater_state",           DEV_HEATER},
        {"fan_state",              DEV_FAN},
        {"oxygenpump_state",       DEV_OXYGENPUMP},
        {"submersiblepump_state",  DEV_SUBMERSIBLEPUMP},
    };
    for (size_t i = 0; i < sizeof(dev_map)/sizeof(dev_map[0]); i++) {
        item = cJSON_GetObjectItem(props, dev_map[i].key);
        if (cJSON_IsNumber(item) && (item->valueint == 0 || item->valueint == 1)) {
            DeviceSync_Write(dev_map[i].dev, (uint8_t)item->valueint, PARAM_SRC_CLOUD);
        }
    }

    cJSON_Delete(root);

send_response:
    /* ── 8. 发送确认响应 ─────────────────────────────────── */
    if (request_id[0] != '\0') {
        char resp_topic[200];
        char resp_body[80];
        snprintf(resp_topic, sizeof(resp_topic),
                 MQTT_TOPIC_PROP_SET_RESP_F, request_id);
        snprintf(resp_body, sizeof(resp_body),
                 "{\"result_code\":%d,\"result_desc\":\"%s\"}",
                 result_code, result_code == 0 ? "success" : "parse error");
        MQTT_PublishRaw(resp_topic, resp_body, (uint16_t)strlen(resp_body), 5000);
    }
}

/**
 * @brief  MQTT 主任务入口（正常模式）
 */
void Start_MQTT(void *argument)
{
  UNUSED(argument);
  HAL_StatusTypeDef status = HAL_OK;
  char subrecv_text[MQTT_QUEUE_SIZE] = "";
  uint32_t last_upload_time = 0;
  uint32_t last_threshold_upload_time = 0;

  uint32_t last_heartbeat_time = 0;

  cJSON_Hooks hooks;
  hooks.malloc_fn = pvPortMalloc;
  hooks.free_fn = vPortFree;
  cJSON_InitHooks(&hooks);

  osPrintf("[MQTT] Waiting for ESP01 to boot...\r\n");
  osDelay(3000);

  uint8_t state = 0;
  char *json_text = NULL, *command_name = NULL;
  cJSON *root = NULL, *paras = NULL, *j_cmd = NULL;

  /* === 外层重连循环：初始化 WiFi + MQTT，心跳失败时回到此处重新初始化 === */
  for (;;) {
    g_MQTT_Status = -1;
    g_WiFi_Connected = 0;

    status = MQTT_Init();
    if (status != HAL_OK) {
      g_MQTT_Status = 1;
      osPrintf("MQTT Init Failed, retrying in 8 seconds...\r\n");
      osDelay(8000);
      continue;
    }

    g_MQTT_Status = 0;
    osPrintf("MQTT Init Success!\r\n");

  osPrintf("MQTT Init Status:%d\r\n", status);

  /* 启动后清空缓存的旧命令，避免重连后误执行 */
  if (queueCloudCmd != NULL) {
    char discard_buf[MQTT_QUEUE_SIZE];
    while (xQueueReceive(queueCloudCmd, discard_buf, 0) == pdTRUE) {
      osPrintf("[MQTT] Discarded cached cloud command on startup\r\n");
    }
  }

  if (App_ReportThresholdPayload() == HAL_OK) {
    last_threshold_upload_time = HAL_GetTick();
    osPrintf("[MQTT] Threshold properties uploaded.\r\n");
  } else {
    osPrintf("[MQTT] Initial threshold upload failed, will retry later.\r\n");
  }


  /* ---- 内层主循环：周期上报 + 心跳检测 + 云端命令解析 ---- */
  last_heartbeat_time = HAL_GetTick();
  for (;;) {
    /* -- 心跳检测 (30s 周期)：AT 同步 + WiFi 状态检查 -- */
    if (HAL_GetTick() - last_heartbeat_time > 30000) {
      last_heartbeat_time = HAL_GetTick();
      if (MQTT_SendRetCmd("AT\r\n", "OK\r\n", 2000) != HAL_OK) {
        osPrintf("[MQTT] Heartbeat FAILED! ESP01 not responding\r\n");
        g_MQTT_Status = -1;
        g_WiFi_Connected = 0;
        status = HAL_ERROR;

        MQTT_RecoverUART();
        osDelay(3000);
        break;
      }

      if (MQTT_GetWiFiState(2000) != HAL_OK) {
        osPrintf("[MQTT] WiFi lost! Full MQTT reinit required.\r\n");
        g_WiFi_Connected = 0;
        g_MQTT_Status = -1;
        MQTT_RecoverUART();
        osDelay(3000);
        break;  /* 跳回外层重连循环，重建 WiFi + MQTT 会话 */
      }
    }

    /* -- 周期上报传感器数据 -- */
    if (status == HAL_OK &&
        (HAL_GetTick() - last_upload_time >= MQTT_SENSOR_UPLOAD_INTERVAL_MS)) {
      int wl = WaterLevel_Read() ? 1 : 0;

      static const char *payload_fmt =
          "{\"temp\":%.1f"
          ",\"humi\":%.1f"
          ",\"turbidity\":%.2f"
          ",\"dity_voltage\":%.3f"
          ",\"tds\":%.1f"
          ",\"PH\":%.2f"
          ",\"Atmospheric_pressure\":%.2f"
          ",\"water_level\":%d"
          ",\"led_state\":%d"
          ",\"heater_state\":%d"
          ",\"fan_state\":%d"
          ",\"oxygenpump_state\":%d"
          ",\"submersiblepump_state\":%d}";

      char payload_buf[384] = "";
      int payload_len = snprintf(payload_buf, sizeof(payload_buf), payload_fmt,
                                 (double)cloud_Temperature,
                                 (double)g_BMP280_Temperature,
                                 (double)g_Turbidity_NTU,
                                 (double)g_Turbidity_Voltage,
                                 (double)g_TDS_Value,
                                 (double)g_PH_Value,
                                 (double)g_BMP280_Pressure,
                                 wl,
                                 (int)g_led_state,
                                 (int)g_heater_state,
                                 (int)g_fan_state,
                                 (int)g_oxygenpump_state,
                                 (int)g_submersiblepump_state);

      if (payload_len < 0 || payload_len >= (int)sizeof(payload_buf)) {
        osPrintf("[MQTT] Sensor payload formatting overflow (%d)\r\n", payload_len);
      } else {
        MQTT_ReportCustomJSONPayload(payload_buf);
        last_upload_time = HAL_GetTick();
      }
    }

    /* -- 周期上报阀值配置 -- */
    if (status == HAL_OK &&
        (HAL_GetTick() - last_threshold_upload_time >=
         MQTT_THRESHOLD_UPLOAD_INTERVAL_MS)) {
      if (App_ReportThresholdPayload() != HAL_OK) {
        osPrintf("[MQTT] Threshold property upload failed.\r\n");
      }
      last_threshold_upload_time = HAL_GetTick();
    }

    /* -- 处理云端下发命令 (Queue 接收, 100ms 超时) -- */
    if (xQueueReceive(queueCloudCmd, subrecv_text, 100) == pdTRUE) {
      if (strstr(subrecv_text, MQTT_SUBRECV_KEYWORD))
      {
        MQTT_HandleRequestID(subrecv_text);

        char *json_start = strstr(subrecv_text, ",{");
        if (!json_start) {
          osPrintf("[MQTT] Malformed frame: missing ',{'\r\n");
          continue;
        }
        json_text = json_start + 1;

        char *json_end = strstr(json_text, "\r\n");
        if (!json_end) {
          osPrintf("[MQTT] Malformed frame: missing '\\r\\n' terminator\r\n");
          continue;
        }
        *json_end = 0;

        root = cJSON_Parse(json_text);
        if (!root) {
          osPrintf("Failed to Parse JSON text:%s\r\n", json_text);
          goto mqtt_msg_cleanup;
        }
        paras = cJSON_GetObjectItem(root, "paras");
        if (!cJSON_IsObject(paras))
          goto mqtt_msg_cleanup;

        cJSON *j_param = cJSON_GetObjectItem(paras, "state");
        if (!cJSON_IsNumber(j_param))
          goto mqtt_msg_cleanup;
        state = j_param->valueint;

        j_cmd = cJSON_GetObjectItem(root, "command_name");
        if (!cJSON_IsString(j_cmd))
          goto mqtt_msg_cleanup;
        command_name = j_cmd->valuestring;

        osPrintf("command:%s state:%d\r\n", command_name, state);

        /* -- 设备控制命令：自动模式下拒绝执行 -- */
        if (!strcmp(command_name, "led_ctrl") ||
            !strcmp(command_name, "fan_ctrl") ||
            !strcmp(command_name, "res_ctrl") ||
            !strcmp(command_name, "aeration_pump_ctrl") ||
            !strcmp(command_name, "submersible_pump_ctrl")) {
          if (g_auto_ctrl_enabled) {
            osPrintf("[MQTT] Rejected cloud cmd '%s': auto mode active\r\n", command_name);
            goto mqtt_msg_cleanup;
          }
        }

        if (!strcmp(command_name, "led_ctrl")) {
          if (state == 0) {
            aquarium_light_off();
            osPrintf("Aquarium Light OFF\r\n");
          } else if (state == 1) {
            aquarium_light_on();
            osPrintf("Aquarium Light ON\r\n");
          } else {
            osPrintf("Invalid state value: %d (only 0 or 1 allowed)\r\n",
                     state);
          }
        } else if (!strcmp(command_name, "submersible_pump_ctrl")) {
          if (state == 0) {
            SubmersiblePump_Ctrl(0);
            osPrintf("Submersible Pump OFF\r\n");
          } else if (state == 1) {
            SubmersiblePump_Ctrl(1);
            osPrintf("Submersible Pump ON\r\n");
          } else {
            osPrintf("Invalid state value: %d (only 0 or 1 allowed)\r\n",
                     state);
          }
        } else if (!strcmp(command_name, "aeration_pump_ctrl")) {
          if (state == 0) {
            OxygenPump_Ctrl(0);
            osPrintf("Aeration Pump OFF\r\n");
          } else if (state == 1) {
            OxygenPump_Ctrl(1);
            osPrintf("Aeration Pump ON\r\n");
          } else {
            osPrintf("Invalid state value: %d (only 0 or 1 allowed)\r\n",
                     state);
          }
        } else if (!strcmp(command_name, "res_ctrl")) {
          if (state == 0) {
            Heater_Ctrl(0);
            osPrintf("Cement Resistor OFF\r\n");
          } else if (state == 1) {
            Heater_Ctrl(1);
            osPrintf("Cement Resistor ON\r\n");
          } else {
            osPrintf("Invalid state value: %d (only 0 or 1 allowed)\r\n",
                     state);
          }
        } else if (!strcmp(command_name, "fan_ctrl")) {
          if (state == 0) {
            Fan_Ctrl(0);
            osPrintf("Cooling Fan OFF\r\n");
          } else if (state == 1) {
            Fan_Ctrl(1);
            osPrintf("Cooling Fan ON\r\n");
          } else {
            osPrintf("Invalid state value: %d (only 0 or 1 allowed)\r\n",
                     state);
          }
        }

mqtt_msg_cleanup:
        cJSON_Delete(root);
        root = NULL;
      }
    }
    osDelay(1);
  } /* end: 内层主循环 */
  } /* end: 外层重连循环 */
}

#endif /* APP_WIFI_MQTT_DEBUG_ONLY */
