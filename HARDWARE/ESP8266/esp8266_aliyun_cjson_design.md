# ESP8266 + cJSON 接入阿里云物联网平台方案设计文档

## 1. 设计目标、技术选型与边界

本方案面向当前 `STM32H743VIT6 + FreeRTOS (CMSIS-RTOS V2)` 工程，基于 [DaveGamble/cJSON](https://github.com/DaveGamble/cJSON) 与 ESP8266 AT 指令集，实现设备与阿里云物联网平台（MQTT 3.1.1）的稳定连接、属性上报（Publish）与云端指令订阅（Subscribe）。

### 1.1 核心架构设计

采用 **“MCU 侧轻量 MQTT 协议栈 + ESP8266 非透传 TCP AT 通道 + cJSON 编解码”** 架构：

| 设计维度 | 架构要点与依据 |
| :--- | :--- |
| 固件兼容性 | 兼容乐鑫 NONOS V2.1.0 及标准 AT 固件，与工程内 [ESP8266_AT指令集V2.1.0.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/ESP8266_AT%E6%8C%87%E4%BB%A4%E9%9B%86V2.1.0.pdf) 完全匹配，无需依赖特定 MQTT AT 固件 |
| cJSON 长报文传输 | 通过 `AT+CIPSEND=<len>` 直接发送原始 MQTT 二进制包（单包上限 `2048 B`），彻底规避 AT 参数长度截断及引号/逗号转义问题 |
| 链路可控性 | 非透传模式（`AT+CIPMODE=0`）将控制面（状态查询/RSSI/断链 URC）与数据面（`+IPD`/`AT+CIPSEND`）解耦，规避透传 `+++` 退出时序冲突 |
| 平台扩展性 | MQTT + Alink + cJSON 层通过 `net_transport_t` 解耦底层传输，后续可零改动复用至板载 `ETH` 以太网链路 |

### 1.2 设计硬边界

- **严守分层边界**：底层串口/AT 驱动、MQTT 会话、阿里云 Alink + cJSON 业务编解码严格解耦，互不越层访问。
- **二进制安全与并发确定性**：`+IPD` 下行负载按精确字节长度切分，禁止字符串 API 扫描二进制流；跨任务交互仅通过 `osMessageQueue` 传递定长结构体，禁止跨任务传递裸 `cJSON *` 指针。
- **内存可控**：`cJSON` 内存分配统一接管至 FreeRTOS `heap_4`，序列化优先采用静态预分配缓冲，任务栈与缓冲上限显式预算。

---

## 2. 硬件与工程基线核对

以下参数均核自原理图 [SCH_STM32H743VIT6.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/SCH_STM32H743VIT6.pdf)（Page 2 / Page 3）、[main.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Inc/main.h)、[gpio.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/gpio.c)、[usart.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/usart.c)、[FreeRTOSConfig.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Inc/FreeRTOSConfig.h)、[freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/freertos.c) 及 [ESP8266_AT指令集V2.1.0.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/ESP8266_AT%E6%8C%87%E4%BB%A4%E9%9B%86V2.1.0.pdf)：

| 检查项 | 工程 / 原理图实况 | 对软件设计的直接约束 |
| :--- | :--- | :--- |
| Wi-Fi 模组型号 | `ESP1` = `ESP-12F (ESP8266MOD)`（32 Mbit / 4 MB Flash） | `EN(CH_PD)` 经 `R91=5.1kΩ` 上拉常使能；`IO15` 经 `R90=5.1kΩ` 下拉；`IO0` 接烧录按键，常规上电自动 Flash 启动 |
| 串口引脚与参数 | `USART2`：`PD5` (`ESPAT_TX`) → 模组 `RXD0`；`PD6` (`ESPAT_RX`) ← 模组 `TXD0`；`115200 8N1`，无硬件流控 | `usart.c` 当前关闭 FIFO、未配置 DMA，仅开启 `USART2_IRQn`（优先级 `7`），满足 `>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)`，ISR 可调用 `FromISR` API |
| **复位引脚极性（重点）** | `PD10` (`ESPAT_REST`) 直连模组 `Pin 1 (RST)`，低电平复位；**`gpio.c:67` 上电默认将其置为 `GPIO_PIN_RESET`（低电平）** | **上电后模组一直处于复位态！** 驱动初始化必须先将 `PD10` 保持低电平 `>=10ms`，再置 `GPIO_PIN_SET` 释放复位并等待模组输出 `ready`（约 `400~800ms`）；后续也可将 `.ioc` 默认输出电平改为 `High` |
| 供电与射频峰值 | `VCC (3.3V)` 由 `U25 (AMS1117-3.3)` 统一供电，`ESP1` 本地退耦仅 `C92=100nF`（总输出端 `C10=100uF`） | Wi-Fi 发射峰值电流 `300~400mA`，若上板联调出现模组随机重启（串口吐 `ready`），需监控 `3.3V` 压降并可按需调用 `AT+RFPOWER` 适度限功率 |
| CPU Cache 配置 | `.ioc` 已开启 `CPU_ICache` 与 `CPU_DCache` | 若后续为 `USART2` 开启 RX/TX DMA，DMA 缓冲必须放入 Non-Cacheable RAM（MPU 配置）或 32 字节对齐并显式执行 `SCB_InvalidateDCache_by_Addr` / `SCB_CleanDCache_by_Addr` |
| RTOS 与内存 | FreeRTOS V10.3.1 (CMSIS-RTOS V2)，`heap_4`，`configTOTAL_HEAP_SIZE = 65536 B` | `ESP8266_Task` 当前栈仅 `512 * 4 = 2048 B`，引入 `cJSON` 递归解析后栈裕量偏紧，需调整至 `1024 * 4 = 4096 B` |
| 编译器与日志 | Keil MDK **Arm Compiler 5 (`uAC6 = 0`)**；工程已有 `ULOG` 异步日志（`USART1 115200`） | `cJSON` 原生遵循 ANSI C89，与 AC5 兼容；所有模块状态、错误码与重连事件统一接入 `ULOG_INFO/WARN/ERROR`，严禁在 ISR 中打日志 |
| 工程路径与存储 | `.uvprojx` 已含 `../HARDWARE/ESP8266` 与 `../Application`；板载 `AT24C02`（256 B）与 `W25Q128`（16 MB） | 引入 `cJSON`、`MQTTPacket`、`Application/IoT` 时需同步加入 `.uvprojx` 源码分组与 `IncludePath`；预留凭证存储接口，后期可无缝迁移至 `W25Q128` 持久化 |

---

## 3. 软件分层架构与文件布局

### 3.1 分层架构图

```mermaid
flowchart TD
    Biz["5. 业务任务 (LED/传感器/CANFD/RS485 等)"] -->|"Aliyun_ReportProperty() 投递定长结构体"| Queue["osMessageQueue (上行发送队列)"]
    Queue --> Ali["4. 阿里云 Alink & cJSON 层 (aliyun_iot.c / hmac_sha256.c)"]
    Ali -->|"cJSON 组装/校验 (接管 heap_4)"| cJSON["Middlewares/Third_Party/cJSON"]
    Ali --> MQTT["3. MQTT 会话层 (mqtt_client.c + Paho MQTTPacket)"]
    MQTT -->|"net_transport_t 抽象接口"| Net["2. ESP8266 链路状态机 (esp8266_net.c)"]
    Net --> AT["2. ESP8266 AT 同步引擎 & 流式解析器 (esp8266_at.c)"]
    AT --> UART["1. USART2 驱动 & RingBuffer (esp8266_uart.c)"]
    UART --> HW["STM32H743 USART2 (PD5/PD6) + PD10 硬复位"]
    Net -.->|"后续无缝扩展"| ETH["板载 ETH (LAN8720) 传输实现"]
```

### 3.2 目录与文件规划

```text
STM32H743VIT6_Borad_Project/
├── Middlewares/
│   └── Third_Party/
│       ├── cJSON/
│       │   ├── cJSON.h                     # 官方原版，零修改
│       │   └── cJSON.c                     # 官方原版，零修改
│       └── MQTTPacket/
│           ├── MQTTPacket.h / .c           # Eclipse Paho Embedded C MQTT 3.1.1 编解码核心
│           ├── MQTTConnectClient.c / ...   # CONNECT / PUBLISH / SUBSCRIBE / UNSUBSCRIBE 序列化与解析
│           └── MQTTFormat.h / .c           # 可选调试辅助
├── HARDWARE/
│   └── ESP8266/
│       ├── esp8266_aliyun_cjson_design.md  # 本设计文档
│       ├── esp8266_uart.h / .c             # USART2 收发驱动、RingBuffer、ORE 恢复与 PD10 复位控制
│       ├── esp8266_at.h / .c               # AT 同步命令发送、流式 URC/+IPD 二进制拆包器
│       └── esp8266_net.h / .c              # Wi-Fi/TCP 连接状态机 + net_transport_t 实现
└── Application/
    ├── System_Config.h                     # 统一对外包含 aliyun_iot.h
    └── IoT/
        ├── iot_config.h                    # Wi-Fi 凭证、阿里云三元组、缓冲尺寸与超时宏配置
        ├── hmac_sha256.h / .c              # 纯 C SHA-256 & HMAC-SHA256（一机一密密码动态计算）
        ├── mqtt_client.h / .c              # MQTT 会话维护、TCP 半包重组、KeepAlive 保活、订阅路由
        └── aliyun_iot.h / .c               # 阿里云 Topic 管理、Alink cJSON 编解码、对外线程安全 API
```

---

## 4. 核心模块详细设计

### 4.1 串口底层驱动（`esp8266_uart.c/.h`）

采用 **`USART2_RX` 循环 DMA + `IDLE` 空闲中断** 方案，对上层 `esp8266_at` 提供统一的非阻塞字节流读取接口：

- **DMA 接收配置**：
  - 在 CubeMX 中为 `USART2_RX` 分配 DMA1 Stream（`Circular` 循环模式，中断优先级 `>= 5`），通过 `HAL_UARTEx_ReceiveToIdle_DMA()` 启动接收；在 `HAL_UARTEx_RxEventCallback()` 中根据当前写入偏移与上次读取偏移计算增量区间（支持 DMA 环形回绕拆分两段拷贝），快速写入 `2048 B` 静态软件 `RingBuffer` 后发送 `osThreadFlagsSet(esp_rx_task, FLAG_RX_DATA)`。
  - 异常自愈：在 `HAL_UART_ErrorCallback()` 中针对 `USART2` 清除 `ORE/FE/NE` 错误标志并重新拉起 `HAL_UARTEx_ReceiveToIdle_DMA()`，防止干扰帧导致接收锁死。
- **STM32H7 内存域与 D-Cache 一致性硬要求**：
  - DMA1 无法访问 `DTCM (0x20000000)`，DMA 接收缓冲（例如 `uint8_t s_dma_rx_buf[512]`）必须定位在 DMA 可访问域（AXI SRAM `0x24000000` 或 D2 SRAM `0x30000000`）。
  - 缓冲必须按 32 字节对齐（`__ALIGNED(32)`）且长度为 32 字节整数倍；在 ISR 读取新到达数据前执行 `SCB_InvalidateDCache_by_Addr()`（或通过 MPU 将 DMA 专用段配置为 Non-Cacheable），避免读取到过期 Cache 脏数据。
- **发送接口**：单任务写（仅 `ESP8266_Task` 调用），采用 `HAL_UART_Transmit()`（或非阻塞 `HAL_UART_Transmit_IT()` + 信号量等待完成），需避免与 [usart.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/usart.c#L535-L543) 中已注册的 `ulog` 回调函数冲突——在 `HAL_UART_TxCpltCallback` / `HAL_UART_ErrorCallback` 中按 `huart->Instance == USART2` 分发。

### 4.2 AT 指令引擎与 `+IPD` 二进制安全流式解析器（`esp8266_at.c/.h`）

MQTT 报文为二进制帧（含大量 `0x00` 字节），而 ESP8266 在普通模式下会在同一串口交替吐出 AT 命令响应（文本）与 `+IPD,<len>:<binary>`（网络下行数据）。

采用 **逐字节双状态流式解析器** 根治粘包、半包与二进制截断：

```mermaid
stateDiagram-v2
    [*] --> PARSE_LINE
    PARSE_LINE --> PARSE_IPD_LEN : 匹配到前缀 "+IPD,"
    PARSE_LINE --> PARSE_LINE : 收到 "\r\n" → 分发 AT 响应或 URC 事件
    PARSE_LINE --> PARSE_LINE : 收到 ">" → 置位 CIPSEND 就绪标志
    PARSE_IPD_LEN --> PARSE_IPD_BIN : 收到 ":" 并解析出十进制 len (1..2048)
    PARSE_IPD_LEN --> PARSE_LINE : 非法字符/超长 → 丢弃并告警
    PARSE_IPD_BIN --> PARSE_IPD_BIN : 原始字节直写 mqtt_rx_ringbuf (剩余计数--)
    PARSE_IPD_BIN --> PARSE_LINE : 收满 len 字节 → 置位 MQTT_RX_READY 标志
```

关键约束：
1. **同步命令机制**：`esp8266_at_send_cmd(cmd, expect, timeout_ms)` 内部加 `osMutex` 保护，清空响应信号量后发指令，阻塞等待 `ESP_AT_RxTask` 匹配到目标行（`OK` / `SEND OK` / `>`）或错误行（`ERROR` / `FAIL` / `SEND FAIL`）后唤醒。
2. **发送数据两阶段握手**：发 MQTT 报文时先发 `AT+CIPSEND=<len>\r\n` → 等待 `>`（超时 2 s）→ 连续发送 `<len>` 字节原始二进制 → 等待 `SEND OK`（超时 5 s）。
3. **异步 URC 实时捕获**：解析器在 `PARSE_LINE` 阶段捕获以下 URC 并通过事件标志组上报状态机：
   - `CLOSED`：TCP 断开，立即触发重连 TCP。
   - `WIFI DISCONNECT`：Wi-Fi 断开，立即回退至连 Wi-Fi 态。
   - `ready`（非预期重启）：模组异常复位，触发全链路重新初始化。
   - `busy p...` / `busy s...`：记录计数，连续出现则延时退避或触发硬复位。

### 4.3 FreeRTOS 任务模型与并发设计

为彻底消除“等待 AT 响应期间丢失云端主动推送的 `+IPD` 数据”的竞态，拆分为两个职责单一的任务：

| 任务名称 | 栈大小 | 优先级 | 核心职责 |
| :--- | :--- | :--- | :--- |
| **`ESP_AT_RxTask`**（新增） | `256 * 4 = 1024 B` | `osPriorityNormal1` | 唯一消费 `at_rx_ringbuf`，运行流式解析器：分流 AT 响应、剥离 `+IPD` 二进制至 `mqtt_rx_ringbuf`、置位 URC 事件标志 |
| **`ESP8266_Task`**（复用） | **`1024 * 4 = 4096 B`**（原 2048 B 扩容） | `osPriorityNormal` | 唯一写 `USART2`，运行 Wi-Fi/TCP/MQTT 全状态机、周期调用 MQTT 收包解析、发心跳 `PINGREQ`、消费上行发送队列并调用 `cJSON` 序列化 |

**并发与队列边界**：
- 上行消息队列 `iot_tx_queue`：深度 `8`，元素为定长业务结构体 `iot_tx_msg_t`（例如包含 `msg_type`、属性结构或小定长 payload），业务任务调用 `Aliyun_Publish*()` 仅执行非阻塞/短超时 `osMessageQueuePut()`，绝不被网络超时拖死。
- 下行指令分发：在 `ESP8266_Task` 中完成 `cJSON_Parse` 与合法性校验后，通过注册的回调函数或目标业务队列下发给外设（如控制 `LED1`/`LED2` 或更新参数），回调函数须轻量化、禁止长时间阻塞。

### 4.4 MQTT 会话层与传输抽象（`mqtt_client.c/.h`）

选用 **Eclipse Paho Embedded `MQTTPacket`**（纯 C、无操作系统绑定、零动态分配）：
- **传输抽象接口 `net_transport_t`**：
  ```c
  typedef struct {
      int (*connect)(const char *host, uint16_t port, uint32_t timeout_ms);
      int (*send)(const uint8_t *buf, uint16_t len, uint32_t timeout_ms);
      int (*recv)(uint8_t *buf, uint16_t max_len, uint32_t timeout_ms);
      void (*close)(void);
      int (*is_connected)(void);
  } net_transport_t;
  ```
  ESP8266 模块实现该接口即可驱动 MQTT；未来接入板载 `LAN8720` 以太网时仅需提供另一套 `net_transport_t` 实例。
- **TCP 粘包 / 半包流式重组**：
  - `MQTTPacket_read()` 的底层回调从 `mqtt_rx_ringbuf` 按需读取：先读固定报头（1 字节 Type+Flags + 1~4 字节变长 Remaining Length），再按剩余长度精确读满整帧；若环形缓冲字节不足则等待超时返回“半包待续”而不丢数据。
- **QoS 与保活策略**：
  - 属性上报与指令订阅优先采用 **QoS 0**（或关键指令采用 **QoS 1** + `PUBACK` 确认），单并发 in-flight 控制，降低内存与状态复杂度。
  - `KeepAlive = 60 s`：每 `45 s`（或距上次有效发包达 `45 s`）发一次 `PINGREQ`；若 `15 s` 内未收到 `PINGRESP` 且连续 2 次超时，判定半开连接，主动断链重连。

### 4.5 cJSON 移植与内存确定性规范

1. **接管 FreeRTOS 堆（强制）**：
   - 在 `Aliyun_IoT_Init()` 入口最先执行，杜绝标准库 `malloc/free` 非线程安全及 startup 小堆溢出问题：
     ```c
     cJSON_Hooks hooks = {
         .malloc_fn = pvPortMalloc,
         .free_fn   = vPortFree
     };
     cJSON_InitHooks(&hooks);
     ```
2. **预分配静态缓冲序列化（防碎片）**：
   - 上行 JSON 构造优先采用 `cJSON_PrintPreallocated(root, s_json_tx_buf, sizeof(s_json_tx_buf), 0)`（紧凑无空格输出，零额外动态字符串分配），发送完毕立即 `cJSON_Delete(root)`。
3. **防御式下行解析与防栈爆**：
   - 限制嵌套深度：在工程预处理器宏或封装头中约束 `CJSON_NESTING_LIMIT`（建议 `16`），防止恶意深层嵌套 JSON 压爆任务栈。
   - **单出口释放原则**：解析函数统一 `goto cleanup;` 释放 `cJSON *root`，避免中途异常 `return` 导致堆泄漏。
   - **严格类型校验**：每个下行字段必须先校验存在性与类型后再读取：
     ```c
     const cJSON *item = cJSON_GetObjectItemCaseSensitive(params, "Led1State");
     if (cJSON_IsNumber(item)) {
         led1_cmd = (uint8_t)item->valueint;
     } else if (cJSON_IsBool(item)) {
         led1_cmd = cJSON_IsTrue(item) ? 1U : 0U;
     }
     ```
   - 超过单包最大长度（默认 `1024 B`）的下行 payload 直接拒收并记录 `ULOG_WARN`，不送入 `cJSON_Parse`。

### 4.6 阿里云物联网平台接入与 Alink 协议映射（`aliyun_iot.c/.h`）

#### (1) 一机一密动态鉴权（`hmac_sha256.c/.h`）

基于设备三元组（`ProductKey`、`DeviceName`、`DeviceSecret`）在 MCU 侧实时计算 MQTT 连接参数，支持后续每台板卡从 Flash/EEPROM 读取独立三元组：

- **服务器地址**：
  - 公共实例：`<ProductKey>.iot-as-mqtt.<RegionId>.aliyuncs.com`（例如 `cn-shanghai`），端口 `1883`（TCP 直连）。
  - 企业版实例：使用控制台分配的专属域名 `iot-xxxxxx.mqtt.iothub.aliyuncs.com`，端口 `1883`。
- **CONNECT 字段计算规则**：
  - `timestamp`：可使用固定数字串（如 `"2524608000000"`）或通过 `AT+CIPSNTPTIME?` / RTC 获取。
  - `clientId`：`<DeviceName>|securemode=3,signmethod=hmacsha256,timestamp=<ts>|`（`securemode=3` 表示 TCP 直连；若后续升级 TLS 则改为 `securemode=2`）。
  - `username`：`<DeviceName>&<ProductKey>`
  - `password`：`HMAC-SHA256(key = DeviceSecret, msg = "clientId<DeviceName>deviceName<DeviceName>productKey<ProductKey>timestamp<ts>")`，输出 64 字符小写十六进制字符串。

> [!IMPORTANT]
> `securemode=3` 仅在登录阶段使用 HMAC-SHA256 保护密钥，TCP 载荷本身为明文。当前手册版本（NONOS V2.1.0）内置 SSL 栈老旧且限制最大 4 KB SSL 缓冲、不支持现代加密套件兼容性；若项目对传输层加密有硬要求，需先验证或升级 ESP-12F 固件至支持 TLS 1.2 的新版 AT 固件（配合 `securemode=2`）。

#### (2) Topic 规划与 Alink JSON 报文格式

- **属性上报（Device → Cloud）**：
  - Topic：`/sys/${ProductKey}/${DeviceName}/thing/event/property/post`
  - 可选订阅回复 Topic：`/sys/${ProductKey}/${DeviceName}/thing/event/property/post_reply`
  - Payload 示例（由 `cJSON` 生成）：
    ```json
    {
      "id": "1001",
      "version": "1.0",
      "method": "thing.event.property.post",
      "params": {
        "Temperature": 25.6,
        "Humidity": 58,
        "Led1State": 1,
        "Led2State": 0
      }
    }
    ```
- **属性下发（Cloud → Device，订阅）**：
  - 订阅 Topic：`/sys/${ProductKey}/${DeviceName}/thing/service/property/set`
  - 回复 Topic：`/sys/${ProductKey}/${DeviceName}/thing/service/property/set_reply`
  - 云端下发示例：
    ```json
    {
      "method": "thing.service.property.set",
      "id": "123456789",
      "params": {
        "Led1State": 1
      },
      "version": "1.0.0"
    }
    ```
  - 设备校验并执行后，用 `cJSON` 组装回复（沿用下行的 `id`）：
    ```json
    {
      "id": "123456789",
      "code": 200,
      "data": {}
    }
    ```
- **自定义 Topic 兼容**：若项目不使用物模型，仅需在 `aliyun_iot.c` 中将 Topic 模板切换为 `/${ProductKey}/${DeviceName}/user/update`（上报）与 `/${ProductKey}/${DeviceName}/user/get`（订阅）并调整编解码字段，下层架构无需改动。

### 4.7 全链路状态机与自愈策略

```mermaid
stateDiagram-v2
    [*] --> STATE_HW_RESET
    STATE_HW_RESET --> STATE_AT_INIT : PD10 拉低50ms再拉高，等ready/600ms
    STATE_AT_INIT --> STATE_WIFI_JOIN : AT / ATE0 / CWMODE_CUR=1 / CIPMUX=0 / CIPMODE=0 成功
    STATE_WIFI_JOIN --> STATE_TCP_CONN : AT+CWJAP_CUR 连AP成功并获IP
    STATE_TCP_CONN --> STATE_MQTT_CONN : AT+CIPSTART="TCP",host,1883 成功
    STATE_MQTT_CONN --> STATE_MQTT_SUB : CONNECT → 收到 CONNACK(rc=0)
    STATE_MQTT_SUB --> STATE_ONLINE : SUBSCRIBE → 收到 SUBACK
    STATE_ONLINE --> STATE_ONLINE : 消费上行队列 / 解析下行JSON / 45s保活心跳

    STATE_ONLINE --> STATE_TCP_CONN : URC CLOSED 或 连续2次PING超时
    STATE_ONLINE --> STATE_WIFI_JOIN : URC WIFI DISCONNECT
    STATE_ONLINE --> STATE_AT_INIT : 非预期 ready 重启

    STATE_AT_INIT --> STATE_HW_RESET : 连续3次AT无响应
    STATE_WIFI_JOIN --> STATE_HW_RESET : 连续5次连网失败 (指数退避 2s→4s→8s→30s)
    STATE_TCP_CONN --> STATE_WIFI_JOIN : 连续3次建链失败，查Wi-Fi状态并重连
```

**退避与兜底约束**：
- 重连失败采用指数退避（`2 s -> 4 s -> 8 s -> 16 s -> 30 s` 封顶），避免频繁拨号打满串口日志或触发路由器/云端限流。
- 模组任何阶段出现连续 `3` 次 AT 超时或 `busy` 卡死，立即通过 `PD10`（`ESPAT_REST`）触发硬件复位重建整条链路。

---

## 5. 对外应用接口契约（草案）

`Application/IoT/aliyun_iot.h` 对上层业务暴露最小、线程安全的接口集合：

```c
typedef enum {
    ALIYUN_STATE_OFFLINE = 0,
    ALIYUN_STATE_WIFI_CONNECTED,
    ALIYUN_STATE_TCP_CONNECTED,
    ALIYUN_STATE_ONLINE
} aliyun_state_t;

typedef struct {
    const char *wifi_ssid;
    const char *wifi_pwd;
    const char *product_key;
    const char *device_name;
    const char *device_secret;
    const char *host;          /* 例如 "<pk>.iot-as-mqtt.cn-shanghai.aliyuncs.com" */
    uint16_t    port;          /* 默认 1883 */
} aliyun_config_t;

/* 下行属性设置回调（在 ESP8266_Task 上下文执行，禁止长时间阻塞） */
typedef int (*aliyun_prop_set_cb_t)(const char *req_id, const cJSON *params);

int            Aliyun_IoT_Init(const aliyun_config_t *cfg, aliyun_prop_set_cb_t set_cb);
void           Aliyun_IoT_TaskLoop(void);          /* 由 freertos.c 中的 esp8266Task() 调用 */
aliyun_state_t Aliyun_IoT_GetState(void);

/* 线程安全：将上行消息入队，供传感器/按键等其他任务调用 */
int            Aliyun_IoT_PostRawParamsJson(const char *params_json, uint32_t timeout_ms);
int            Aliyun_IoT_PostTelemetry(float temp, int32_t humi, uint8_t led1, uint8_t led2);
```

> [!TIP]
> `Aliyun_IoT_PostTelemetry()` 等业务封装函数在调用方仅打包轻量定长结构体入队，真正的 `cJSON` 节点创建与序列化全部收口在 `ESP8266_Task` 中完成，避免在低栈业务任务（如 1024 B 栈的 `LED_KEY_Task`）里触发 `cJSON` 递归调用。

---

## 6. 资源占用预算（STM32H743 + FreeRTOS `heap_4`）

| 资源项 | 预算大小 | 归属区域 | 说明 |
| :--- | :--- | :--- | :--- |
| `at_rx_ringbuf` | `2048 B` | 静态 BSS | 吸收 115200 波特率下突发 AT 响应与 `+IPD` 报文 |
| `mqtt_rx_ringbuf` | `2048 B` | 静态 BSS | 存放已剥离 `+IPD` 头的纯 MQTT 二进制流 |
| `mqtt_tx_buf` / `mqtt_rx_buf` | `1536 B × 2 = 3072 B` | 静态 BSS | 单帧 MQTT 最大缓冲（覆盖 1024 B JSON + Topic + 报头） |
| `json_tx_buf` | `1024 B` | 静态 BSS | `cJSON_PrintPreallocated` 输出缓冲 |
| `ESP8266_Task` 栈 | `4096 B`（原 2048 B，净增 2048 B） | FreeRTOS `heap_4` | 满足 `cJSON_Parse` 递归 + `MQTTPacket` + `ULOG` 调用深度 |
| `ESP_AT_RxTask` 栈 | `1024 B` | FreeRTOS `heap_4` | 仅运行字节流状态机，无大局部变量 |
| `iot_tx_queue`（深度 8 × 128 B） | `1024 B` | FreeRTOS `heap_4` | 上行异步解耦队列 |
| `cJSON` 瞬态峰值堆占用 | `~2~4 KB` | FreeRTOS `heap_4` | 单包 1 KB JSON 解析期间约占 2~3 倍树节点内存，解析完即释放 |
| **合计新增占用** | 静态 RAM `~8.2 KB`；`heap_4` 常驻 `+4.1 KB` / 瞬态峰值 `+4 KB` | 远低于 H743 1 MB RAM 与 64 KB `heap_4` 余量 | 需在 `.map` 与运行时 `xPortGetFreeHeapSize()` 实测核验 |

---

## 7. 分阶段实施与验证计划

按风险从低到高分 4 个阶段闭环推进，每阶段单独通过后再进入下一阶段：

| 阶段 | 实施内容 | 核心验收标准 |
| :--- | :--- | :--- |
| **阶段 1：串口与 AT 基础通路** | 实现 `esp8266_uart`、`PD10` 硬件复位释放、`esp8266_at` 流式解析器与 `ESP_AT_RxTask` | 上电后自动释放复位，串口收到 `ready`；`ULOG` 正常打印 `AT+GMR` 固件版本、连入 AP 后的本地 IP，无丢字节与 `ORE` 死锁 |
| **阶段 2：TCP 通道与 MQTT 接入** | 引入 `MQTTPacket`、实现 `hmac_sha256`、`esp8266_net`、`mqtt_client` | 成功连接阿里云 `1883`，收到 `CONNACK (rc=0)`；阿里云控制台设备状态变为“在线”；连续保持 10 分钟以上 `PINGREQ/PINGRESP` 心跳稳定 |
| **阶段 3：cJSON 上报与订阅闭环** | 引入 `cJSON` 绑定 `heap_4`、实现 `aliyun_iot` 属性上报与下发控制（如驱动 `LED1/LED2`） | 阿里云物模型“物模型数据”正确刷新上报值；控制台“在线调试”下发属性后板卡即时响应并回传 `set_reply (code=200)`；连续收发 500 次后 `xPortGetFreeHeapSize()` 无持续下降，`uxTaskGetStackHighWaterMark()` 剩余 `> 512 B` |
| **阶段 4：异常与边界回归** | 链路自愈压测与容错回归 | 路由器断电/重连后自动恢复在线；下发缺字段/类型错误/截断/超长 JSON 不崩溃、不泄漏内存；人为拔插或模拟 AT 无响应时触发 `PD10` 硬复位成功自愈 |
