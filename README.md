# Aqua Sentinel — 基于 STM32H743 的智能鱼缸监控与自动控制系统

[![MCU](https://img.shields.io/badge/MCU-STM32H743IIT6-03234B?logo=stmicroelectronics)](https://www.st.com/en/microcontrollers-microprocessors/stm32h743ii.html)
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%2010.3.1-008080)](https://www.freertos.org/)
[![GUI](https://img.shields.io/badge/GUI-LVGL%208.3.10-E91E63)](https://lvgl.io/)
[![Cloud](https://img.shields.io/badge/Cloud-Huawei%20Cloud%20IoTDA-CF0A2C)](https://www.huaweicloud.com/product/iothub.html)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)](CMakeLists.txt)

**Aqua Sentinel** 是一套基于 **STM32H743IIT6**（ARM Cortex-M7 @ 480 MHz）与 **FreeRTOS** 的智能鱼缸环境监测与自动化控制固件系统。系统集成了水温、浊度、TDS、pH、大气压与水位 6 类水质/环境传感器，支持加热棒、散热风扇、潜水过滤泵、增氧泵与定时照明 LED 的闭环联动控制；本地配备 **800×480 RGB 电容触摸屏（LVGL v8.3.10）**，并通过 **ESP01S Wi-Fi 模块**对接 **华为云 IoTDA**，实现 **本地屏幕 ↔ EEPROM ↔ 云端/App** 三端参数双向同步与远程控制。

---

## 目录

- [核心特性](#核心特性)
- [系统架构](#系统架构)
- [硬件规格与引脚分配](#硬件规格与引脚分配)
- [软件与 FreeRTOS 任务设计](#软件与-freertos-任务设计)
- [自动控制策略与默认阈值](#自动控制策略与默认阈值)
- [华为云 IoTDA MQTT 通信协议](#华为云-iotda-mqtt-通信协议)
- [目录结构](#目录结构)
- [快速开始与编译指南](#快速开始与编译指南)
- [依赖库](#依赖库)

---

## 核心特性

- **多维水质与环境监测**：实时采集水温（DS18B20）、浊度、TDS（带 25°C 温度补偿）、pH、环境气压（BMP280）与液位开关量；ADC1 通过 16 位 3 通道 DMA 连续采样，内置前端电阻分压比还原、截尾均值滤波、ADC 饱和检测以及 DS18B20 异常读数剔除。
- **多执行器智能闭环控制**：
  - 水温上下限恒温控制（加热棒与散热风扇互斥保护）
  - 浊度单阈值联动潜水泵循环过滤
  - 周期性定时增氧 + **低气压自动加速增氧**（气压低于阈值时休眠间隔减半）
  - 基于片上 RTC 的跨午夜定时 LED 照明控制
  - 上电早期通过 `DeviceCtrl_InitSafeState()` 强制拉低全部 PWM/GPIO 输出，避免误动作
- **三端双向参数同步 (`param_sync`)**：以 `param_sync` 模块作为单一数据源，使用 FreeRTOS `EventGroup` 驱动 **本地触摸屏 ↔ AT24C256 EEPROM ↔ 华为云 IoTDA** 双向同步；采用先写数据后写魔数（`0xA7`）的掉电安全写入及预调度延迟落盘策略。
- **800×480 电容触摸图形界面**：基于 LTDC + DMA2D + 32 MB 外部 SDRAM 驱动 60 Hz 流畅显示，LVGL v8.3.10 实现 **概览监控页** 与 **阈值设置页**（内置弹窗数字键盘编辑与一键恢复默认），GT911 触摸驱动带释放防抖以消除双击误触。
- **可靠的云端连接与 SNTP 自动校时**：基于 ESP01S AT 固件实现 MQTT 长连接、串口异常（ORE/NE/FE/PE）自恢复、分级上报（传感器 3s / 阈值 30s / 事件即时全量上报）、下行 `properties/set` 校验与即时状态回传，以及联网后 SNTP 自动校准片上 RTC。
- **完善的运行诊断能力**：支持串口线程安全日志（`osPrintf`）、FreeRTOS 栈溢出钩子、堆分配失败钩子及 `HardFault / MemManage / BusFault` 寄存器现场转储。

---

## 系统架构

```mermaid
flowchart TB
    subgraph Sensors["传感与采集层 (TaskReadSensorData)"]
        S1["DS18B20 水温<br/>PA7 + TIM6 异常剔除"]
        S2["ADC1 + DMA (D2 SRAM)<br/>浊度 PA6 / pH PC4 / TDS PC0"]
        S3["BMP280 气压<br/>I2C1 (PB7/PB8)"]
        S4["水位开关量<br/>PA1 GPIO"]
    end

    subgraph Core["核心同步与存储层"]
        PS["param_sync 单一数据源<br/>Mutex + EventGroup"]
        EE["AT24C256 EEPROM<br/>I2C1 0x0100 (Magic 0xA7)"]
        PS <--> EE
    end

    subgraph Control["自动控制层 (TaskAutoFishCtrl)"]
        AC["自动控制状态机 (3s)<br/>恒温 / 过滤 / 低压加速增氧 / RTC照明 / 告警"]
        ACT["执行器驱动 (TIM8 PWM + GPIO)<br/>增氧泵 / 潜水泵 / 加热棒 / 风扇 / LED"]
        AC --> ACT
    end

    subgraph UI["本地交互层 (TaskUiManager + TaskLvglHandler)"]
        LV["LVGL v8.3.10 (800x480 RGB565)<br/>概览页 & 阈值设置页"]
        GT["GT911 电容触摸 (防抖)"]
        GT --> LV
    end

    subgraph Cloud["云端通信层 (Start_MQTT)"]
        ESP["ESP01S (USART2 AT/MQTT)<br/>SNTP 校时 RTC + 断线重连"]
        IOT["华为云 IoTDA<br/>properties/report & properties/set"]
        ESP <--> IOT
    end

    Sensors --> AC
    Sensors --> LV
    Sensors --> ESP
    PS <--> AC
    PS <--> LV
    PS <--> ESP
```

---

## 硬件规格与引脚分配

### 主控与存储

| 模块 | 型号 / 规格 | 说明 |
|------|-------------|------|
| MCU | **STM32H743IIT6** | ARM Cortex-M7，主频 **480 MHz**（HSE 25 MHz + PLL1），2 MB Flash |
| 外部 SDRAM | **32 MB** (FMC, `0xC0000000`) | LTDC LCD 帧缓冲区 |
| 外部 Flash | **W25Q64** 8 MB (QSPI, `0x90000000`) | 扩展存储 / 字库，支持内存映射模式 |
| 外部 EEPROM | **AT24C256** (I2C1, 地址 `0xA0`) | 传感器历史备份（`0x00~0x5F`）与控制参数持久化（`0x0100`） |

### 传感器接口

| 传感器 | 接口 / 外设 | 引脚 | 采样与信号处理说明 |
|--------|-------------|------|--------------------|
| DS18B20 水温 | 1-Wire + TIM6 | `PA7` | 微秒级时序，含 `0.0°C` 尖峰与单周期 `>5°C` 突变剔除 |
| 浊度传感器 | ADC1_INP3 (Rank 1, DMA) | `PA6` | 16 位 64 点截尾均值滤波，`10kΩ / 27kΩ` 分压还原，含 ADC 饱和检测 |
| pH 传感器 | ADC1_INP4 (Rank 2, DMA) | `PC4` | 16 位 DMA 均值滤波，`10kΩ / 10kΩ` 分压还原，支持线性斜率/偏置标定 |
| TDS 传感器 | ADC1_INP10 (Rank 3, DMA) | `PC0` | 64 点插入排序截尾均值滤波 + 25°C 温度补偿（`0.02/°C`） |
| BMP280 气压 | I2C1 (7-bit `0x76`) | `PB8` (SCL), `PB7` (SDA) | 气压 ×16 过采样 + IIR ×16 滤波，驱动低气压加速增氧 |
| 水位传感器 | GPIO 输入 (NPN) | `PA1` | 低电平有效（导通表示检测到正常水位） |

### 执行器接口

| 执行设备 | 驱动方式 | 引脚 | 默认输出参数 |
|----------|----------|------|--------------|
| 增氧泵 | TIM8_CH1 PWM | `PC6` | 占空比 `3000 / 10000` (30%)，带硬件下拉防浮空 |
| 潜水泵 / 过滤泵 | TIM8_CH2 PWM | `PC7` | 占空比 `10000 / 10000` (100%) |
| 加热棒 | TIM8_CH3 PWM | `PC8` | 占空比 `5000 / 10000` (50%) |
| 散热风扇 | GPIO 推挽输出 | `PC9` | 高电平开启 |
| 水族 LED 照明 | GPIO 继电器 | `PC1` | 高电平有效，支持 RTC 定时与手动开关 |

### 显示、触摸与通信外设

| 外设 | 接口与引脚 | 说明 |
|------|------------|------|
| 800×480 RGB LCD | LTDC (RGB565, 33 MHz) + DMA2D | 约 60 Hz 刷新率，双页面 LVGL 界面 |
| LCD 背光 | TIM12_CH1 (`PH6`) | PWM 调光，默认亮度 80% |
| GT911 电容触摸 | 软件 I2C (`PI11` SCL, `PI8` SDA, `PG3` INT, `PH4` RST) | 释放防抖 3 周期（约 90 ms）防双击 |
| ESP01S Wi-Fi | USART2 (`PD5` TX, `PA3` RX, 115200 bps) | AT MQTT 通信 + SNTP 自动同步 RTC |
| 调试串口 | USART1 (`PA9` TX, `PA10` RX, 115200 bps) | `printf` 重定向、启动日志与 Fault 诊断输出 |

---

## 软件与 FreeRTOS 任务设计

系统使用 CMSIS-RTOS v2（FreeRTOS v10.3.1）调度 5 个应用任务，并通过互斥锁、消息队列与事件标志组保证多任务线程安全：

| 任务名 | 入口函数 | 栈空间 | 优先级 | 调度机制 / 职责 |
|--------|----------|--------|--------|-----------------|
| `UiManager` | `TaskUiManager` | 8 KB | `AboveNormal` | 初始化 LTDC、背光、LVGL 与 UI 组件，完成后自删释放栈空间 |
| `LvglHandler` | `TaskLvglHandler` | 4 KB | `AboveNormal` | 动态延时（1–30 ms）驱动 `lv_timer_handler()`，由递归锁 `mutex_lvgl` 保护 |
| `MQTT` | `Start_MQTT` | 4 KB (调试 6 KB) | `Normal` | Wi-Fi/MQTT 状态机、SNTP 校时、分级上报、下行解析与事件触发上报 |
| `AutoFishCtrl` | `TaskAutoFishCtrl` | 4 KB | `Normal` | 每 3 s 依据 `ParamSync_Read()` 快照执行恒温/过滤/增氧/照明与告警判断 |
| `ReadSensorData` | `TaskReadSensorData` | 4 KB | `Low` | ADC DMA D-Cache 同步、多传感器周期采集与每 60 s 写入 EEPROM |

### 同步与并发机制

- **递归互斥锁 `mutex_lvgl`**：启用优先级继承，保护所有 LVGL API 调用。
- **串口互斥锁 `mutex_printf`**：供 `osPrintf()` / `MQTT_SafePrintf()` 使用，防止多任务日志交错。
- **参数同步模块 `param_sync`**：内部持有互斥锁与 `EventGroup`（`EVT_LOCAL_PARAM_CHANGED`、`EVT_LOCAL_DEVICE_CHANGED`、`EVT_CLOUD_PARAM_CHANGED`、`EVT_CLOUD_DEVICE_CHANGED`），解耦 LCD、自动控制任务与云端通信任务。
- **串口消息队列**：`queueMqttMsg`（AT 响应）与 `queueCloudCmd`（异步 `MQTTSUBRECV` 云端推送），在 `USART2` 中断中分流投递。

---

## 自动控制策略与默认阈值

自动控制参数统一存储在紧凑结构体 `SyncParams_t`（39 字节，EEPROM 地址 `0x0100`，Magic `0xA7`）中。每次上电保留已存储的阈值，并默认进入 **自动模式**。

| 参数字段 | 默认值 | 同步范围 | 自动控制 / 告警逻辑 |
|----------|--------|----------|---------------------|
| `temp_lower_limit` | `20.0 °C` | LCD / EEPROM / 云端 | 水温 `< 下限`：关闭风扇，开启加热棒 |
| `temp_upper_limit` | `23.0 °C` | LCD / EEPROM / 云端 | 水温 `> 上限`：关闭加热棒，开启风扇；区间内两者均关闭 |
| `turbidity_on_thresh` | `50.0 NTU` | LCD / EEPROM / 云端 | 单一阈值：浊度 `> 阈值` 开启潜水泵，`<= 阈值` 关闭潜水泵 |
| `tds_high_thresh` | `500.0 ppm` | LCD / EEPROM / 云端 | 超限触发 TDS 告警标志与屏幕提示 |
| `ph_low_thresh` / `ph_high_thresh` | `6.5 ~ 8.5` | LCD / EEPROM / 云端 | 超出区间触发 pH 偏高/偏低告警 |
| `pressure_low_thresh_pa` | `99000.0 Pa` | LCD / EEPROM / 云端 | 气压低于该阈值时，增氧泵休眠间隔减半以加速增氧 |
| `aeration_on_ms` / `aeration_off_ms` | `5 min` / `30 min` | 本地 EEPROM | 增氧泵周期性运行/休眠时长（低气压时休眠减至 `15 min`） |
| `led_hour_on` / `led_hour_off` | `22:00` ~ `08:00` | 本地 EEPROM | 基于片上 RTC 小时判断自动照明（支持跨午夜时段） |
| `device_operating_state` | `1`（固件自动） | LCD / EEPROM / 云端 | 自动模式下执行闭环联动；手动模式下允许屏幕或云端独立控制执行器 |

---

## 华为云 IoTDA MQTT 通信协议

- **服务 ID (`service_id`)**：`data`
- **属性上报 Topic**：`$oc/devices/{device_id}/sys/properties/report`
  - **传感器与执行器上报（每 3 s）**：`temp`, `turbidity`, `tds`, `PH`, `Atmospheric_pressure`, `water_level`, `led_state`, `heater_state`, `submersiblepump_state`, `oxygenpump_state`, `fan_state`
  - **阈值与模式上报（每 30 s）**：`temp_upper_limit`, `temp_lower_limit`, `turbidity_on_thresh`, `tds_high_thresh`, `ph_low_thresh`, `ph_high_thresh`, `pressure_low_thresh_pa`, `device_operating_state`
  - **事件触发全量上报**：本地屏幕修改阈值/开关或成功处理云端下发指令后，立即触发全部 19 项属性全量上报，避免远程客户端拉取到过时的周期快照。
- **属性下发订阅 Topic**：`$oc/devices/{device_id}/sys/properties/set/#`
- **下发确认响应 Topic**：`$oc/devices/{device_id}/sys/properties/set/response/request_id={rid}`
- **关键约束**：
  - `device_operating_state` 语义转换：云端 `0 = 自动 / 1 = 手动` ↔ 固件内部 `1 = 自动 / 0 = 手动`。
  - 处于自动模式时，云端下发的 5 路执行器开关指令会被安全拒绝，防止与自动控制逻辑冲突。
  - 阈值下发内置范围钳位与上下限配对约束校验（如 `temp_lower_limit < temp_upper_limit`、`ph_low_thresh < ph_high_thresh`）。

---

## 目录结构

```text
aqua_sentinel/
├── aqua_sentinel.ioc           # STM32CubeMX 硬件外设配置文件
├── CMakeLists.txt              # 主构建配置（C23 + ARM GCC + LVGL）
├── CMakePresets.json           # CMake 构建预设（Debug / Release 等）
├── STM32H743XX_FLASH.ld        # STM32H743 链接脚本（含 D2 SRAM 段定义）
├── startup_stm32h743xx.s       # 启动汇编文件
├── cmake/
│   ├── gcc-arm-none-eabi.cmake # ARM 交叉编译工具链定义
│   └── stm32cubemx/            # CubeMX 生成的 HAL / FreeRTOS CMake 子模块
├── Core/
│   ├── Inc/
│   │   ├── mqtt_secrets.h.example  # Wi-Fi 与华为云凭据配置模板
│   │   ├── param_sync.h            # 多端参数同步结构体与 API
│   │   ├── adc_config.h            # 3 通道 ADC DMA 与前端分压比配置
│   │   ├── AT_MQTT_OS.h            # ESP01S AT / MQTT / SNTP 驱动接口
│   │   ├── lv_ui.h                 # LVGL 水族箱 UI 接口
│   │   └── ...                     # 传感器、执行器、LCD/触摸、外设头文件
│   └── Src/
│       ├── main.c                  # 系统时钟(480MHz)、MPU/Cache、外设与 Fault 诊断
│       ├── freertos.c              # FreeRTOS 任务创建、UI/LVGL 任务与自动控制逻辑
│       ├── param_sync.c            # 统一参数同步与 EEPROM 持久化实现
│       ├── task_sensor.c           # 多传感器周期采集与定时存储任务
│       ├── task_mqtt.c             # 华为云 MQTT 连接、分级上报与属性下发任务
│       ├── AT_MQTT_OS.c            # ESP01S AT 指令引擎与 SNTP 同步 RTC 实现
│       ├── lv_ui.c                 # 800×480 概览页/设置页 UI 与弹窗键盘实现
│       ├── device_ctrl.c           # TIM8 PWM / GPIO 执行器控制与上电安全态
│       ├── ds18b20.c / tds.c / turbidity.c / ph_sensor.c / bmp280function.c / waterlevel.c
│       └── lcd_rgb.c / sdram.c / qspi_w25q64.c / touch_800x480.c / AT24C256.c
├── Drivers/                    # STM32H7xx HAL 驱动与 CMSIS
├── LVGL/                       # LVGL v8.3.10 源码、显示/触摸移植层与 lv_conf.h
└── Middlewares/                # FreeRTOS v10.3.1 与 CMSIS-RTOS v2
```

---

## 快速开始与编译指南

### 1. 环境要求

- **工具链**：`arm-none-eabi-gcc`（推荐使用 [STM32CubeCLT](https://www.st.com/en/development-tools/stm32cubeclt.html) 1.20+）
- **构建工具**：`CMake` >= 3.22、`Ninja`
- **烧录调试器**：ST-LINK / J-Link（SWD 接口）

### 2. 配置 Wi-Fi 与华为云凭据

仓库不包含敏感凭据文件。首次编译前请先基于模板创建 `Core/Inc/mqtt_secrets.h`：

```bash
cp Core/Inc/mqtt_secrets.h.example Core/Inc/mqtt_secrets.h
```

随后按实际环境填写 `Core/Inc/mqtt_secrets.h`：

```c
#define MQTT_WIFI_SSID            "YOUR_2.4G_WIFI_SSID"
#define MQTT_WIFI_PSWD            "YOUR_WIFI_PASSWORD"
#define MQTT_CLIENTID             "YOUR_DEVICE_ID_0_0_YYYYMMDDHH"
#define MQTT_USERNAME             "YOUR_DEVICE_ID"
#define MQTT_USERPWSD             "YOUR_HMAC_SHA256_PASSWORD"
#define MQTT_HOST_NAME            "YOUR_INSTANCE.st1.iotda-device.cn-north-4.myhuaweicloud.com"
```

> `Core/Inc/mqtt_secrets.h` 已在 `.gitignore` 中忽略，请勿将其提交至公开仓库。

### 3. 编译固件

使用项目内置的 `CMakePresets.json` 一键配置并编译：

```bash
# 配置 Debug 工程
cmake --preset Debug

# 编译生成 aqua_sentinel.elf
cmake --build --preset Debug
```

如需构建优化版本，可将预设替换为 `Release` 或 `RelWithDebInfo`。编译产物默认位于 `build/Debug/aqua_sentinel.elf`。

### 4. 调试开关与硬件标定提示

- **单模块调试开关**（位于 `Core/Src/freertos.c`）：
  - `#define APP_LCD_DEBUG_ONLY 1`：跳过 MQTT 任务，专注调试 LCD/LVGL 界面。
  - `#define APP_WIFI_MQTT_DEBUG_ONLY 1`：仅运行 MQTT 任务并输出详尽 Wi-Fi/AT 诊断日志。
- **传感器标定**：
  - 浊度清水基线可在 `Core/Inc/turbidity.h` 中调整 `TURBIDITY_CLEAR_WATER_VOLTAGE`。
  - pH 斜率与偏置可在 `Core/Inc/ph_sensor.h` 中配置，或调用 `PH_SetCalibration()` 在运行时标定。
  - `Core/Src/task_sensor.c` 中针对硬件损坏场景预留了带注释说明的演示回退逻辑，接入完好探头后按代码注释切换即可直接输出传感器原始实测值。

---

## 依赖库

| 组件 | 版本 | 用途 |
|------|------|------|
| STM32CubeH7 HAL Driver | — | STM32H743 外设硬件抽象层 |
| CMSIS | v5.x | ARM Cortex-M7 内核与 DSP/系统支持 |
| FreeRTOS (CMSIS-RTOS v2) | v10.3.1 | 实时多任务调度与同步原语 |
| LVGL | v8.3.10 | 800×480 嵌入式图形界面框架 |
| cJSON | — | 轻量级嵌入式 JSON 解析与封装 |
