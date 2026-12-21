/**
 * @file   AT_MQTT_OS.c
 * @brief  ESP01S AT 指令封装 —— WiFi 连接 / MQTT 会话管理 / NTP 时间同步
 *
 * 架构说明：
 *   - 所有 AT 指令通过 USART2 发送给 ESP01S
 *   - ISR 中通过关键字匹配将云端下发命令路由到 queueCloudCmd，
 *     其他 AT 响应路由到 queueMqttMsg
 *   - 解耦了 FreeRTOS 队列消费者 (task_mqtt.c) 与硬件中断层
 */

#include "AT_MQTT_OS.h"
#include "rtc.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "cJSON.h"
#include <cmsis_os2.h>
#include "stm32h7xx_hal.h"
#include <stdarg.h>

/* WiFi/MQTT 调试开关 — 与 freertos.c / task_mqtt.c 保持一致 */
#ifndef APP_WIFI_MQTT_DEBUG_ONLY
#define APP_WIFI_MQTT_DEBUG_ONLY  0
#endif

/* 外部 mutex 用于线程安全打印 (在 freertos.c 中创建) */
extern osMutexId_t mutex_printfHandle;

/* 线程安全的调试打印封装 */
void MQTT_SafePrintf(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    if (mutex_printfHandle != NULL) osMutexAcquire(mutex_printfHandle, osWaitForever);
    vprintf(fmt, args);
    if (mutex_printfHandle != NULL) osMutexRelease(mutex_printfHandle);
    va_end(args);
}

/* ---------- AT 指令定义 ---------- */
#define MSG_SUCCESS                     "OK\r\n"
#define MSG_FAILED                      "ERROR\r\n"

#define CMD_ECHO_OFF                    "ATE0\r\n"
#define CMD_SET_STA                     "AT+CWMODE=1\r\n"
#define CMD_GET_CWSTATE                 "AT+CWSTATE?\r\n"
#define CMD_CONNECT_WIFI_F              "AT+CWJAP=\"%s\",\"%s\"\r\n"
#define CMD_SET_MQTTUSERCFG				"AT+MQTTUSERCFG=0,1,\"NULL\",\""MQTT_USERNAME"\",\""MQTT_USERPWSD"\",0,0,\"\"\r\n"
#define CMD_SET_CLIENTID				"AT+MQTTCLIENTID=0,\""MQTT_CLIENTID"\"\r\n"
#define CMD_SET_MQTTCONN				"AT+MQTTCONN=0,\""MQTT_HOST_NAME"\",1883,1\r\n"
#define CMD_SET_TIME_ZONE				"AT+CIPSNTPCFG=1,8\r\n"
#define CMD_GET_TIME					"AT+CIPSNTPTIME?\r\n"

/* ---------- 内部常量 ---------- */
#define TEMP_BUFF_SIZE                  MQTT_QUEUE_SIZE
#define MQTT_REQUEST_ID_LEN             36
#define MQTT_NTP_SYNC_RETRY_COUNT       6U
#define MQTT_NTP_SYNC_RETRY_DELAY_MS    2000U
#define MQTT_NTP_MIN_VALID_YEAR         2024U

/* ---------- 全局状态变量 ---------- */
uint8_t g_WiFi_Connected = 0;   /**< WiFi 连接状态: 0=未连接, 1=已连接 */
int g_MQTT_Status = -1;         /**< MQTT 状态: -1=初始化中, 0=OK, 1=失败 */

/* ---------- 队列 & 接收缓冲 ---------- */
QueueHandle_t queueMqttMsg;
QueueHandle_t queueCloudCmd;
char RecvCh;
char RecvBuff[MQTT_QUEUE_SIZE];
size_t RecvLen = 0;
char TempBuff[TEMP_BUFF_SIZE];

/* ISR 丢帧计数器（调试用） */
volatile uint32_t g_mqtt_drop_count  = 0;
volatile uint32_t g_cloud_drop_count = 0;

const char MONTH_LIST[12][4] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};

static int8_t MQTT_FindMonthIndex(const char *month_str);
static int8_t MQTT_FindWeekdayIndex(const char *weekday_str);
static uint8_t MQTT_TmWdayToRTCWeekday(int tm_wday);
static uint8_t MQTT_IsTmCalendarValid(const struct tm *p_tm);
static uint8_t MQTT_IsRTCAlreadyValid(void);
static HAL_StatusTypeDef MQTT_SetRTCFromTm(const struct tm *p_tm);

#if MQTT_QUEUE_SIZE < 200
#error "MQTT_QUEUE_SIZE 应当大于200"
#endif

/**
 * @brief 恢复UART接收：清除所有错误标志、清空缓冲区、重启IT接收
 */
void MQTT_RecoverUART(void)
{
    __HAL_UART_CLEAR_OREFLAG(&MQTT_UART);
    __HAL_UART_CLEAR_NEFLAG(&MQTT_UART);
    __HAL_UART_CLEAR_FEFLAG(&MQTT_UART);
    volatile uint32_t dummy;
    dummy = MQTT_UART.Instance->ISR;
    dummy = MQTT_UART.Instance->RDR;
    (void)dummy;
    memset(RecvBuff, 0, MQTT_QUEUE_SIZE);
    RecvLen = 0;
    if (queueMqttMsg != NULL) xQueueReset(queueMqttMsg);
    HAL_UART_AbortReceive(&MQTT_UART);
    HAL_UART_Receive_IT(&MQTT_UART, (uint8_t*)&RecvCh, 1);
}

/**
 * @brief 对ESP01执行软件复位并等待其就绪
 * @retval HAL_OK=AT同步成功  HAL_ERROR=始终无响应
 */
static HAL_StatusTypeDef MQTT_SoftResetAndSync(void)
{
    // 先尝试直接AT同步，如果ESP已经在线就不需要RST
    MQTT_RecoverUART();
    MQTT_DELAY(200);
    for (int i = 0; i < 3; i++) {
        if (MQTT_SendRetCmd("AT\r\n", MSG_SUCCESS, 1000) == HAL_OK) {
            MQTT_SafePrintf("[MQTT] AT Sync OK (no RST needed, attempt %d)\r\n", i + 1);
            return HAL_OK;
        }
        MQTT_RecoverUART();
        MQTT_DELAY(200);
    }

    // 直接同步失败，执行RST
    MQTT_SafePrintf("[MQTT] Direct AT failed, doing RST...\r\n");
    MQTT_RecoverUART();
    MQTT_SendNoRetCmd("AT+RST\r\n");
    MQTT_DELAY(8000);
    MQTT_SafePrintf("[MQTT] AT+RST done, recovering UART...\r\n");
    MQTT_RecoverUART();

    for (int i = 0; i < 10; i++) {
        if (MQTT_SendRetCmd("AT\r\n", MSG_SUCCESS, 1000) == HAL_OK) {
            MQTT_SafePrintf("[MQTT] AT Sync OK (attempt %d)\r\n", i + 1);
            return HAL_OK;
        }
        MQTT_SafePrintf("[MQTT] AT Sync retry %d/10\r\n", i + 1);
        MQTT_RecoverUART();
        MQTT_DELAY(300);
    }
    MQTT_SafePrintf("[MQTT] AT Sync Failed after 10 retries\r\n");
    return HAL_ERROR;
}

/**
 * @brief MQTT初始化
 * @retval 成功返回HAL_OK
 */
HAL_StatusTypeDef MQTT_Init(void)
{
    HAL_StatusTypeDef status;
    TickType_t beg_tick = 0;
    
    MQTT_SafePrintf("[MQTT] Init Start\r\n");

    if (queueMqttMsg == NULL)
    {
        queueMqttMsg = xQueueCreate(MQTT_QUEUE_LEN, MQTT_QUEUE_SIZE);
        if (queueMqttMsg == NULL)
        {
            MQTT_SafePrintf("[MQTT] Queue Create Failed\r\n");
            return HAL_ERROR;
        }
    }

    if (queueCloudCmd == NULL)
    {
        queueCloudCmd = xQueueCreate(MQTT_QUEUE_LEN, MQTT_QUEUE_SIZE);
        if (queueCloudCmd == NULL)
        {
            MQTT_SafePrintf("[MQTT] Cloud Queue Create Failed\r\n");
            return HAL_ERROR;
        }
    }
    MQTT_SafePrintf("[MQTT] Queue Created\r\n");

    // ====== 阶段1：软件复位ESP01并建立AT同步 ======
    status = MQTT_SoftResetAndSync();
    if (status != HAL_OK) {
        MQTT_SafePrintf("[MQTT] RST+Sync Failed\r\n");
        return status;
    }

    status = MQTT_SendRetCmd(CMD_ECHO_OFF, MSG_SUCCESS, 2000);
    if (status != HAL_OK) {
        MQTT_SafePrintf("[MQTT] Echo Off Failed\r\n");
        return status;
    }
    MQTT_SafePrintf("[MQTT] Echo Off OK\r\n");

    // ====== 阶段2：连接WiFi（带多次重试） ======
    beg_tick = xTaskGetTickCount();
    while (xTaskGetTickCount() - beg_tick < 10000)
    {
        status = MQTT_GetWiFiState(500);
        if (status == HAL_OK) break;
        MQTT_DELAY(500);
    }
    MQTT_SafePrintf("[MQTT] Cached WiFi State: %d\r\n", status);

    if (status != HAL_OK)
    {
        uint8_t wifi_ok = 0;
        for (int wifi_retry = 0; wifi_retry < 3; wifi_retry++) {
            MQTT_SafePrintf("[MQTT] WiFi Connect attempt %d/3...\r\n", wifi_retry + 1);
            status = MQTT_ConnectWiFi(MQTT_WIFI_SSID, MQTT_WIFI_PSWD, 30000);
            if (status == HAL_OK) {
                wifi_ok = 1;
                break;
            }
            MQTT_SafePrintf("[MQTT] WiFi attempt %d failed (status=%d)\r\n", wifi_retry + 1, status);
            MQTT_SendRetCmd("AT+CWQAP\r\n", MSG_SUCCESS, 3000);
            MQTT_DELAY(2000);
        }
        if (!wifi_ok) {
            MQTT_SafePrintf("[MQTT] WiFi Connect Failed after 3 attempts\r\n");
            return HAL_ERROR;
        }
    }
    MQTT_SafePrintf("[MQTT] WiFi Connected!\r\n");
    g_WiFi_Connected = 1;

    // ====== 阶段3：配置并连接 MQTT 服务器 ======
    MQTT_SendRetCmd("AT+MQTTCLEAN=0\r\n", MSG_SUCCESS, 2000); /* 清理残留会话 */
    MQTT_DELAY(500);

    status = MQTT_SendRetCmd(CMD_SET_MQTTUSERCFG, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);
    if (status != HAL_OK) { MQTT_SafePrintf("[MQTT] USERCFG Failed\r\n"); return status; }
    MQTT_SafePrintf("[MQTT] USERCFG OK\r\n");

    status = MQTT_SendRetCmd(CMD_SET_CLIENTID, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);
    if (status != HAL_OK) { MQTT_SafePrintf("[MQTT] CLIENTID Failed\r\n"); return status; }
    MQTT_SafePrintf("[MQTT] CLIENTID OK\r\n");

    status = MQTT_SendRetCmd(CMD_SET_MQTTCONN, MSG_SUCCESS, 30000);
    if (status != HAL_OK) { MQTT_SafePrintf("[MQTT] MQTTCONN Failed\r\n"); return status; }
    MQTT_SafePrintf("[MQTT] MQTTCONN OK\r\n");

    status = MQTT_SendRetCmd(MQTT_SUB_TOPIC_REPORT, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);
    if (status != HAL_OK) { MQTT_SafePrintf("[MQTT] SUB REPORT Failed\r\n"); return status; }

    status = MQTT_SendRetCmd(MQTT_SUB_TOPIC_PROPERTIES_SET, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);
    if (status != HAL_OK) { MQTT_SafePrintf("[MQTT] SUB PROP_SET Failed\r\n"); return status; }

    status = MQTT_SendRetCmd(CMD_SET_TIME_ZONE, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);
    if (status != HAL_OK) { MQTT_SafePrintf("[MQTT] TIMEZONE Failed\r\n"); return status; }
    MQTT_SafePrintf("[MQTT] TIMEZONE OK\r\n");

    status = MQTT_SyncRTCWithNTP(MQTT_DEFAULT_TIMEOUT);
    if (status != HAL_OK)
    {
        MQTT_SafePrintf("[MQTT-NTP] RTC sync failed after retries (status=%d)\r\n", status);
        if (!MQTT_IsRTCAlreadyValid())
        {
            return status;
        }
        MQTT_SafePrintf("[MQTT-NTP] Keeping existing valid RTC time\r\n");
    }

    return HAL_OK;
}

/**
 * @brief 获取Wifi状态
 * @param timeout 超时时间，超出返回 HAL_TIMEOUT
 * @retval WiFi连接正常返回 HAL_OK
 *
 * AT+CWSTATE? 返回 +CWSTATE:<state>,<"ssid">
 *   state=0: 未开始  1: 已连接未获取IP  2: 已连接已获取IP
 *         3: 正在连接  4: 已断开
 */
HAL_StatusTypeDef MQTT_GetWiFiState(uint32_t timeout)
{
    HAL_StatusTypeDef status;
    char* keyword_pos;

    status = MQTT_SendRetCmd(CMD_GET_CWSTATE, "+CWSTATE:", timeout);
    if (status != HAL_OK) return status;

    keyword_pos = strstr(TempBuff, "+CWSTATE:");
    if (keyword_pos)
    {
        char state_ch = *(keyword_pos + 9);
        #if APP_WIFI_MQTT_DEBUG_ONLY
        MQTT_SafePrintf("[DBG-WIFI] CWSTATE=%c\r\n", state_ch);
        #endif
        if (state_ch == '2')
        {
            return HAL_OK;
        }
    }

    return HAL_ERROR;
}

/**
 * @brief 连接Wifi
 * @param ssid WIFI的名称
 * @param pswd WIFI的密码
 * @param timeout 超时时间, 超过返回 HAL_TIMEOUT, 建议10s左右
 * @retval 成功连接到指定WiFi后返回 HAL_OK
 * */
HAL_StatusTypeDef MQTT_ConnectWiFi(char* ssid, char* pswd, uint32_t timeout)
{
    HAL_StatusTypeDef status;

    status = MQTT_SendRetCmd(CMD_SET_STA, MSG_SUCCESS, 4000);
    if (status != HAL_OK) return status;

    memset(TempBuff, 0, TEMP_BUFF_SIZE);
    int wifi_ret = snprintf(TempBuff, TEMP_BUFF_SIZE, CMD_CONNECT_WIFI_F, ssid, pswd);
    if (wifi_ret < 0 || wifi_ret >= (int)TEMP_BUFF_SIZE) return HAL_ERROR;

    status = MQTT_SendRetCmd(TempBuff, "WIFI GOT IP", timeout);
    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * AT+CWJAP 返回 "WIFI GOT IP" 后，ESP 仍需要短暂时间完成内部处理。
     * 如果立即发送下一条 AT 指令，会收到 "busy p..." 导致误判。
     * 等待 2 秒让 ESP 完全就绪后再做状态确认。
     */
    MQTT_DELAY(2000);

    /* 二次确认 WiFi 状态，最多重试 3 次 */
    for (int i = 0; i < 3; i++) {
        status = MQTT_GetWiFiState(2000);
        if (status == HAL_OK) return HAL_OK;
        MQTT_DELAY(1000);
    }
    return status;
}

/**
 * @brief 发送不带返回值的MQTT命令
 * @param at_cmd AT命令，应当以”\r\n”结尾
 */
void MQTT_SendNoRetCmd(char* at_cmd)
{
    /* 注意：日志只在 MQTT_SendRetCmd 中打印，此处不打印，避免重复 */
    HAL_UART_Transmit(&MQTT_UART, (uint8_t*)at_cmd, strlen(at_cmd), MQTT_DEFAULT_TIMEOUT);
}

/**
 * @brief 发送带返回值的MQTT命令
 * @param at_cmd AT命令，应当以“\\r\\n”结尾
 * @param ret_keyword 期待的返回值，当检测到该关键词之后返回 HAL_OK
 * @param timeout 超时时间（ms），在超过时间之后返回 HAL_ERROR
 * @retval 成功返回HAL_OK
 * @note 如果返回的数据中包含ERROR，则立即返回 HAL_ERROR
 * @note 发送命令之后返回的数据会留在TempBuff中
 */
HAL_StatusTypeDef MQTT_SendRetCmd(char* at_cmd, char* ret_keyword, uint32_t timeout)
{
    TickType_t beg_tick;
    HAL_StatusTypeDef status = HAL_ERROR;
    if (queueMqttMsg == NULL) return HAL_ERROR;

    beg_tick = xTaskGetTickCount();
    /* 清空队列后再接收新数据 */
    if (xQueueReset(queueMqttMsg) != pdPASS)
    {
        return HAL_ERROR;
    }

    #if APP_WIFI_MQTT_DEBUG_ONLY
    /* 打印发送的AT指令（截断过长的密码类指令） */
    {
        size_t cmd_len = strlen(at_cmd);
        if (cmd_len > 80) {
            MQTT_SafePrintf("[AT-TX] >> %.77s... (%u bytes, timeout=%lu ms, expect='%s')\r\n",
                at_cmd, (unsigned)cmd_len, (unsigned long)timeout, ret_keyword);
        } else {
            MQTT_SafePrintf("[AT-TX] >> %s", at_cmd);  /* at_cmd 自带 \r\n */
            MQTT_SafePrintf("[AT-TX]    timeout=%lu ms, expect='%s'\r\n",
                (unsigned long)timeout, ret_keyword);
        }
    }
    #endif

    MQTT_SendNoRetCmd(at_cmd);

    /* 多条数据情况下持续接收直到找到目标关键字 */
    while (xTaskGetTickCount() - beg_tick <= timeout)
    {
        if (xQueueReceive(queueMqttMsg, TempBuff, timeout) != pdTRUE)
        {
            #if APP_WIFI_MQTT_DEBUG_ONLY
            MQTT_SafePrintf("[AT-RX] << TIMEOUT (waited %lu ms)\r\n",
                (unsigned long)(xTaskGetTickCount() - beg_tick));
            #endif
            status = HAL_TIMEOUT;
            return status;
        }

        #if APP_WIFI_MQTT_DEBUG_ONLY
        /* 打印收到的每一行AT响应 */
        {
            size_t resp_len = strlen(TempBuff);
            if (resp_len > 100) {
                MQTT_SafePrintf("[AT-RX] << %.97s... (%u bytes, +%lu ms)\r\n",
                    TempBuff, (unsigned)resp_len,
                    (unsigned long)(xTaskGetTickCount() - beg_tick));
            } else {
                MQTT_SafePrintf("[AT-RX] << %s (+%lu ms)\r\n",
                    TempBuff, (unsigned long)(xTaskGetTickCount() - beg_tick));
            }
        }
        #endif

        if (strstr(TempBuff, ret_keyword))
        {
            #if APP_WIFI_MQTT_DEBUG_ONLY
            MQTT_SafePrintf("[AT-RX] MATCH '%s' found!\r\n", ret_keyword);
            #endif
            status = HAL_OK;
            return status;
        }
        if (strstr(TempBuff, MSG_FAILED))
        {
            #if APP_WIFI_MQTT_DEBUG_ONLY
            MQTT_SafePrintf("[AT-RX] ERROR response detected!\r\n");
            #endif
            status = HAL_ERROR;
            return status;
        }
    }

    #if APP_WIFI_MQTT_DEBUG_ONLY
    MQTT_SafePrintf("[AT-RX] << LOOP TIMEOUT (total %lu ms, no '%s' found)\r\n",
        (unsigned long)(xTaskGetTickCount() - beg_tick), ret_keyword);
    #endif
    return status;
}

/**
 * @brief 上报整型数据
 * @param property_name 属性名
 * @param val 值
 * @retval 成功返回HAL_OK
 * @note 需要订阅Report的Topic
 */
HAL_StatusTypeDef MQTT_ReportIntVal(char* property_name, int val)
{
    memset(TempBuff, 0, TEMP_BUFF_SIZE);
    int ret = snprintf(TempBuff, TEMP_BUFF_SIZE, MQTT_CMD_F_PUS_INT, property_name, val);
    if (ret < 0 || ret >= (int)TEMP_BUFF_SIZE) return HAL_ERROR;
    return MQTT_SendRetCmd(TempBuff, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);
}

/**
 * @brief 上报浮点数据
 * @param property_name 属性名
 * @param val 值
 * @note 需要订阅Report的Topic
 * @note 需要编译器支持浮点打印 target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)
 * @note 浮点数格式化默认保留三位小数
 * @retval 成功返回HAL_OK
 */
HAL_StatusTypeDef MQTT_ReportDoubleVal(char* property_name, double val)
{
    /*
     * target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)
     * */
    memset(TempBuff, 0, TEMP_BUFF_SIZE);
    int ret = snprintf(TempBuff, TEMP_BUFF_SIZE, MQTT_CMD_F_PUS_DOUBLE, property_name, val);
    if (ret < 0 || ret >= (int)TEMP_BUFF_SIZE) return HAL_ERROR;
    return MQTT_SendRetCmd(TempBuff, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);
}

/**
 * @brief  通过 AT+MQTTPUBRAW 发布任意长度的原始数据
 *
 * AT+MQTTPUB 整条命令长度不得超过 256 字节，传感器 JSON 很容易超限。
 * AT+MQTTPUBRAW 采用两阶段协议，数据量仅受可用内存限制：
 *   1) 发送 AT+MQTTPUBRAW=0,"<topic>",<len>,<qos>,<retain>\r\n
 *   2) 等待 ESP 返回 "OK\r\n" 后再等待 ">" 提示符
 *   3) 逐字节/块发送原始数据 (无需 AT 转义)
 *   4) 等待 "+MQTTPUB:OK"
 *
 * @param topic    MQTT 主题字符串
 * @param data     要发布的原始数据 (纯 JSON，无 AT 转义)
 * @param data_len 数据长度 (字节)
 * @param timeout  超时时间 (ms)
 * @retval HAL_OK=发布成功  HAL_ERROR/HAL_TIMEOUT=失败
 */
HAL_StatusTypeDef MQTT_PublishRaw(const char *topic, const char *data,
                                  uint16_t data_len, uint32_t timeout)
{
    HAL_StatusTypeDef status;
    TickType_t beg;

    /* --- 阶段1：发送 AT+MQTTPUBRAW 命令头 --- */
    memset(TempBuff, 0, TEMP_BUFF_SIZE);
    int hdr_len = snprintf(TempBuff, TEMP_BUFF_SIZE,
                           "AT+MQTTPUBRAW=0,\"%s\",%u,0,0\r\n",
                           topic, (unsigned)data_len);
    if (hdr_len < 0 || hdr_len >= (int)TEMP_BUFF_SIZE) return HAL_ERROR;

    /* 发送命令头并等待 "OK" 确认 (ESP 会先回 OK\r\n) */
    status = MQTT_SendRetCmd(TempBuff, MSG_SUCCESS, timeout);
    if (status != HAL_OK) return status;

    /*
     * 等待 ">" 提示符
     * ESP01S 发送 ">" 后不跟 \r\n，所以 ISR 不会将其入队。
     * 通过短暂延时等待 ESP 准备就绪即可 —— ">" 实际在 OK 之后
     * 很快就发出，200ms 的等待已经足够。
     */
    MQTT_DELAY(200);

    /* --- 阶段2：发送原始数据 --- */
    status = HAL_UART_Transmit(&MQTT_UART, (uint8_t *)data, data_len, timeout);
    if (status != HAL_OK) return status;

    /* --- 阶段3：等待发布确认 "+MQTTPUB:OK" --- */
    beg = xTaskGetTickCount();
    if (xQueueReset(queueMqttMsg) != pdPASS) return HAL_ERROR;

    while (xTaskGetTickCount() - beg <= timeout)
    {
        if (xQueueReceive(queueMqttMsg, TempBuff, timeout) != pdTRUE)
            return HAL_TIMEOUT;

        if (strstr(TempBuff, "+MQTTPUB:OK"))
            return HAL_OK;

        if (strstr(TempBuff, "+MQTTPUB:FAIL") || strstr(TempBuff, MSG_FAILED))
            return HAL_ERROR;
    }
    return HAL_TIMEOUT;
}

/**
 * @brief 上报自定义JSON Payload (使用 MQTTPUBRAW，突破 256 字节限制)
 * @param payload 已格式化的 properties JSON 字符串，使用 **纯 JSON 格式** (无 AT 转义)
 * @retval 成功返回HAL_OK
 * @note 使用示例:
 *   const char *json_payload = "{\"Temp\":%d,\"PH\":%d}";
 *   char payload_buffer[100] = "";
 *   sprintf(payload_buffer, json_payload, 10, 10);
 *   MQTT_ReportCustomJSONPayload(payload_buffer);
 */
HAL_StatusTypeDef MQTT_ReportCustomJSONPayload(char* payload)
{
    /* 构建完整的华为云 IoTDA properties 上报 JSON (纯 JSON，无 AT 转义)
     * 使用栈缓冲区以避免与 MQTT_PublishRaw 内部的 TempBuff 冲突 */
    char json_buf[TEMP_BUFF_SIZE];
    int ret = snprintf(json_buf, sizeof(json_buf),
                       "{\"services\":[{\"service_id\":\"%s\",\"properties\":%s}]}",
                       MQTT_SERVICE_ID, payload);
    if (ret < 0 || ret >= (int)sizeof(json_buf)) return HAL_ERROR;

    return MQTT_PublishRaw(MQTT_TOPIC_REPORT, json_buf, (uint16_t)ret,
                           MQTT_DEFAULT_TIMEOUT);
}

/**
 * @brief 处理下发命令中的request_id，该函数将下发内容中断 request_id提取出来并完成topic的订阅和数据推送，函数应当在收到下发指令后20S内调用
 * @param sub_recv_text 接收到的下发命令的完整字段
 * @retval 成功返回HAL_OK
 * */
HAL_StatusTypeDef MQTT_HandleRequestID(char* sub_recv_text)
{
    HAL_StatusTypeDef status = HAL_OK;
    const char* request_id_keyword =  "request_id=";

    /* 使用栈分配，消除频繁 malloc/free 导致的堆碎片化风险 */
    char request_id[MQTT_REQUEST_ID_LEN + 1];
    memset(request_id, 0, sizeof(request_id));

    char *request_id_pos = strstr(sub_recv_text, request_id_keyword);
    if (request_id_pos)
    {
    /* 校验源串剩余长度足够 */
        char *id_start = request_id_pos + strlen(request_id_keyword);
        size_t remaining = strlen(id_start);
        size_t copy_len = (remaining < MQTT_REQUEST_ID_LEN) ? remaining : MQTT_REQUEST_ID_LEN;
        memcpy(request_id, id_start, copy_len);
        request_id[copy_len] = '\0';

        memset(TempBuff, 0, TEMP_BUFF_SIZE);
        int sub_ret = snprintf(TempBuff, TEMP_BUFF_SIZE, MQTT_SUB_REQUEST_F, request_id);
        if (sub_ret < 0 || sub_ret >= (int)TEMP_BUFF_SIZE) return HAL_ERROR;
        MQTT_SendRetCmd(TempBuff, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);

        memset(TempBuff, 0, TEMP_BUFF_SIZE);
        int pub_ret = snprintf(TempBuff, TEMP_BUFF_SIZE, MQTT_PUB_REQUEST_F, request_id);
        if (pub_ret < 0 || pub_ret >= (int)TEMP_BUFF_SIZE) return HAL_ERROR;
        MQTT_SendRetCmd(TempBuff, MSG_SUCCESS, MQTT_DEFAULT_TIMEOUT);

        status = HAL_OK;
    }
    else
    {
        status = HAL_ERROR;
    }

    return status;
}

static int8_t MQTT_FindMonthIndex(const char *month_str)
{
    if (month_str == NULL) return -1;

    for (uint8_t i = 0; i < 12U; i++)
    {
        if (strncmp(month_str, MONTH_LIST[i], 3U) == 0)
        {
            return (int8_t)i;
        }
    }

    return -1;
}

static int8_t MQTT_FindWeekdayIndex(const char *weekday_str)
{
    static const char weekdays[7][4] = {
        "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"
    };

    if (weekday_str == NULL) return -1;

    for (uint8_t i = 0; i < 7U; i++)
    {
        if (strncmp(weekday_str, weekdays[i], 3U) == 0)
        {
            return (int8_t)i;
        }
    }

    return -1;
}

static uint8_t MQTT_TmWdayToRTCWeekday(int tm_wday)
{
    static const uint8_t rtc_weekdays[7] = {
        RTC_WEEKDAY_SUNDAY,
        RTC_WEEKDAY_MONDAY,
        RTC_WEEKDAY_TUESDAY,
        RTC_WEEKDAY_WEDNESDAY,
        RTC_WEEKDAY_THURSDAY,
        RTC_WEEKDAY_FRIDAY,
        RTC_WEEKDAY_SATURDAY
    };

    if (tm_wday < 0 || tm_wday > 6)
    {
        return RTC_WEEKDAY_MONDAY;
    }

    return rtc_weekdays[tm_wday];
}

static uint8_t MQTT_IsTmCalendarValid(const struct tm *p_tm)
{
    int year;

    if (p_tm == NULL) return 0U;

    year = p_tm->tm_year + 1900;
    if (year < (int)MQTT_NTP_MIN_VALID_YEAR || year > 2099) return 0U;
    if (p_tm->tm_mon < 0 || p_tm->tm_mon > 11) return 0U;
    if (p_tm->tm_mday < 1 || p_tm->tm_mday > 31) return 0U;
    if (p_tm->tm_hour < 0 || p_tm->tm_hour > 23) return 0U;
    if (p_tm->tm_min < 0 || p_tm->tm_min > 59) return 0U;
    if (p_tm->tm_sec < 0 || p_tm->tm_sec > 59) return 0U;
    if (p_tm->tm_wday < 0 || p_tm->tm_wday > 6) return 0U;

    return 1U;
}

static uint8_t MQTT_IsRTCAlreadyValid(void)
{
    RTC_TimeTypeDef rtc_time = {0};
    RTC_DateTypeDef rtc_date = {0};
    uint16_t year;

    if (HAL_RTC_GetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN) != HAL_OK) return 0U;
    if (HAL_RTC_GetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN) != HAL_OK) return 0U;

    year = (uint16_t)(2000U + rtc_date.Year);
    if (year < MQTT_NTP_MIN_VALID_YEAR) return 0U;
    if (rtc_time.Hours >= 24U || rtc_time.Minutes >= 60U || rtc_time.Seconds >= 60U) return 0U;
    if (rtc_date.Month < 1U || rtc_date.Month > 12U) return 0U;
    if (rtc_date.Date < 1U || rtc_date.Date > 31U) return 0U;
    if (rtc_date.WeekDay < RTC_WEEKDAY_MONDAY || rtc_date.WeekDay > RTC_WEEKDAY_SUNDAY) return 0U;

    return 1U;
}

static HAL_StatusTypeDef MQTT_SetRTCFromTm(const struct tm *p_tm)
{
    RTC_TimeTypeDef rtc_time = {0};
    RTC_DateTypeDef rtc_date = {0};
    int year;
    HAL_StatusTypeDef status;

    if (!MQTT_IsTmCalendarValid(p_tm)) return HAL_ERROR;

    year = p_tm->tm_year + 1900;

    rtc_time.Hours = (uint8_t)p_tm->tm_hour;
    rtc_time.Minutes = (uint8_t)p_tm->tm_min;
    rtc_time.Seconds = (uint8_t)p_tm->tm_sec;
    rtc_time.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
    rtc_time.StoreOperation = RTC_STOREOPERATION_RESET;

    rtc_date.Year = (uint8_t)(year - 2000);
    rtc_date.Month = (uint8_t)(p_tm->tm_mon + 1);
    rtc_date.Date = (uint8_t)p_tm->tm_mday;
    rtc_date.WeekDay = MQTT_TmWdayToRTCWeekday(p_tm->tm_wday);

    status = HAL_RTC_SetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN);
    if (status != HAL_OK) return status;

    return HAL_RTC_SetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN);
}

/**
 * @brief 从MQTT服务器获取时间日期
 * @param time_str 获取到的时间日期字符串，大小应 >= 25 Byte，格式为 Sat Jan 10 15:58:27 2026
 * @param timeout 超时时间，超出返回 HAL_TIMEOUT
 * @retval 成功返回 HAL_OK
 * @note 获取时间需要配置MQTT服务器，且连接正常，如果正常连接到服务器之后仍然获取失败（例如返回1970年），请等待一段时间之后再获取
 * */
HAL_StatusTypeDef MQTT_GetNTPTimeStr(char* time_str, uint32_t timeout)
{
    /*
     * +CIPSNTPTIME:Sat Jan 10 15:58:27 2026
     * Length:24
     * */
    const size_t time_str_len = 24;
    HAL_StatusTypeDef status;

    if (time_str == NULL) return HAL_ERROR;

    status = MQTT_SendRetCmd(CMD_GET_TIME, "CIPSNTPTIME", timeout);
    if (status != HAL_OK)
        return status;

    char* keyword_pos = strstr(TempBuff, "CIPSNTPTIME");
    if (keyword_pos)
    {
        char *time_begin = strchr(keyword_pos, ':');
        if (time_begin == NULL)
        {
            return HAL_ERROR;
        }
        time_begin++;

        if (strlen(time_begin) < time_str_len)
        {
            return HAL_ERROR;
        }

        memcpy(time_str, time_begin, time_str_len);
        time_str[time_str_len] = 0; //手动添加结束符

        MQTT_SafePrintf("[MQTT-NTP] 成功获取时间字符串: %s\r\n", time_str);

        status = HAL_OK;
    }
    else
    {
        status = HAL_ERROR;
    }
    return status;
}

/**
 * @brief 获取struct tm格式的时间
 * @param timeout 超时时间，超出返回 HAL_TIMEOUT
 * @retval 成功返回 HAL_OK
 * @note 获取时间需要配置MQTT服务器，且连接正常，如果正常连接到服务器之后仍然获取失败（例如返回1970年），请等待一段时间之后再获取
 */
HAL_StatusTypeDef MQTT_GetNTPTimeTm(struct tm *p_tm, uint32_t timeout)
{
    HAL_StatusTypeDef status;
    char time_str[25] = "";
    char weekday_str[4] = "";
    char month_str[4] = "";
    int mday = 0;
    int hour = 0;
    int min = 0;
    int sec = 0;
    int year = 0;
    int8_t month_index;
    int8_t weekday_index;

    if (p_tm == NULL) return HAL_ERROR;
    memset(p_tm, 0, sizeof(*p_tm));

    status = MQTT_GetNTPTimeStr(time_str, timeout);
    if (status != HAL_OK) return status;

    if (sscanf(time_str, "%3s %3s %d %d:%d:%d %d",
               weekday_str, month_str, &mday, &hour, &min, &sec, &year) != 7)
    {
        return HAL_ERROR;
    }

    month_index = MQTT_FindMonthIndex(month_str);
    weekday_index = MQTT_FindWeekdayIndex(weekday_str);
    if (month_index < 0 || weekday_index < 0) return HAL_ERROR;

    p_tm->tm_year = year - 1900;
    p_tm->tm_mon = month_index;
    p_tm->tm_mday = mday;
    p_tm->tm_hour = hour;
    p_tm->tm_min = min;
    p_tm->tm_sec = sec;
    p_tm->tm_wday = weekday_index;
    p_tm->tm_isdst = -1;

    if (!MQTT_IsTmCalendarValid(p_tm))
    {
        MQTT_SafePrintf("[MQTT-NTP] 忽略无效/未同步时间: %s\r\n", time_str);
        return HAL_ERROR;
    }

    status = HAL_OK;
    return status;
}

/**
 * @brief  从 ESP01S SNTP 时间同步 STM32 RTC
 * @param  timeout 单次 AT+CIPSNTPTIME? 等待超时
 * @retval HAL_OK 同步成功；其他值表示未能拿到可信 NTP 时间或写 RTC 失败
 */
HAL_StatusTypeDef MQTT_SyncRTCWithNTP(uint32_t timeout)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    for (uint8_t attempt = 0U; attempt < MQTT_NTP_SYNC_RETRY_COUNT; attempt++)
    {
        struct tm ntp_tm;

        status = MQTT_GetNTPTimeTm(&ntp_tm, timeout);
        if (status == HAL_OK)
        {
            status = MQTT_SetRTCFromTm(&ntp_tm);
            if (status == HAL_OK)
            {
                MQTT_SafePrintf("[MQTT-NTP] RTC synced: %04d-%02d-%02d %02d:%02d:%02d\r\n",
                                ntp_tm.tm_year + 1900, ntp_tm.tm_mon + 1,
                                ntp_tm.tm_mday, ntp_tm.tm_hour,
                                ntp_tm.tm_min, ntp_tm.tm_sec);
                return HAL_OK;
            }
            MQTT_SafePrintf("[MQTT-NTP] RTC write failed (status=%d)\r\n", status);
        }

        if ((attempt + 1U) < MQTT_NTP_SYNC_RETRY_COUNT)
        {
            MQTT_DELAY(MQTT_NTP_SYNC_RETRY_DELAY_MS);
        }
    }

    return status;
}

/**
 * @brief 处理串口中断事件，应在串口中断的中断服务函数中调用
 */
void MQTT_HandleUARTInterrupt(void)
{
    static const char subrecv_kw[] = MQTT_SUBRECV_KEYWORD;
    static const size_t subrecv_kw_len = sizeof(subrecv_kw) - 1;
    static size_t kw_match_pos = 0;   /* 当前已匹配的关键字前缀长度 */
    static uint8_t kw_found = 0;      /* 当前行中是否已检测到关键字 */

    if (RecvLen >= MQTT_QUEUE_SIZE)
    {
        /* 缓冲区溢出：仅重置索引和首字节，避免ISR中执行耗时的memset */
        RecvBuff[0] = '\0';
        RecvLen = 0;
        kw_match_pos = 0;
        kw_found = 0;
    }
    else
    {
        RecvBuff[RecvLen++] = RecvCh;

        /* 逐字符增量匹配关键字，避免在 '\n' 时做全缓冲区 strstr */
        if (!kw_found && kw_match_pos < subrecv_kw_len)
        {
            if (RecvCh == subrecv_kw[kw_match_pos])
            {
                kw_match_pos++;
                if (kw_match_pos == subrecv_kw_len)
                    kw_found = 1;
            }
            else
            {
                /* 简单复位：不处理部分重叠，MQTTSUBRECV 无重叠前缀 */
                kw_match_pos = (RecvCh == subrecv_kw[0]) ? 1 : 0;
            }
        }

        if (RecvCh == '\n')
        {
            BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
            RecvBuff[RecvLen] = '\0';  /* 确保字符串终止 */
            if (kw_found)
            {
                if (xQueueSendFromISR(queueCloudCmd, RecvBuff, &pxHigherPriorityTaskWoken) != pdTRUE)
                {
                    g_cloud_drop_count++;
                }
            }
            else
            {
                if (xQueueSendFromISR(queueMqttMsg, RecvBuff, &pxHigherPriorityTaskWoken) != pdTRUE)
                {
                    g_mqtt_drop_count++;
                }
            }
            RecvLen = 0;
            RecvBuff[0] = '\0';  /* 仅清首字节，比 memset 快得多 */
            kw_match_pos = 0;
            kw_found = 0;
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
    }
    HAL_UART_Receive_IT(&MQTT_UART, (uint8_t*)&RecvCh, 1);
}
