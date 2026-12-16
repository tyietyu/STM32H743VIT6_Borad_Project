# ulog STM32H7 + FreeRTOS 异步日志方案设计文档

## 1. 设计目标与边界

直接在 `HARDWARE/LOG/` 现有的 [ulog.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.h) / [ulog.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.c) 内部完成 STM32H743 + Keil AC5 + FreeRTOS (CMSIS-RTOS V2) 异步串口日志适配，**不新增 `bsp_log.h/.c` 等额外文件**。

**核心优势与目标：**

- **零新增文件、API 统一**：对外直接沿用 `ulog` 原生宏（`ULOG_TRACE/DEBUG/INFO/WARNING/ERROR/CRITICAL/ALWAYS`），并原生具备 FreeRTOS 线程安全与 ISR 拦截能力，无需维护两套日志宏。
- **零半主机风险**：不依赖 `printf`/`stderr`/`time.h`，在当前 Keil AC5（`<useUlib>0</useUlib>`）下脱机安全运行。
- **业务任务零阻塞**：高优先级任务（`ETH_Task`、`CANFD_Task`、`USB_Task` 等）仅执行微秒级格式化与环形缓冲写入，由低优先级 `LOG_Task` 通过 `USART1` 中断异步刷出。
- **小栈安全与多后端扩展**：格式化缓冲全部静态分配，适配 512B 栈任务；保留 `ulog_subscribe()` 多订阅机制，后续可直接叠加 `SD_CARD` / `NOR_FLASH` 后端。

---

## 2. 硬件与工程基线核对

所有配置均核自 [usart.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/usart.c)、[stm32h7xx_it.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/stm32h7xx_it.c)、[freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/freertos.c)、[FreeRTOSConfig.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Inc/FreeRTOSConfig.h) 及 [stm32h7xx_hal_conf.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Inc/stm32h7xx_hal_conf.h)：

| 检查项            | 实测工程状态                                                                                                                                    | 对软件设计的直接约束                                                                                                                                    |
| :---------------- | :---------------------------------------------------------------------------------------------------------------------------------------------- | :------------------------------------------------------------------------------------------------------------------------------------------------------ |
| 日志串口与引脚    | `USART1` (`huart1`)，`PA9` (`LOG_TX`) / `PA10` (`LOG_RX`)，`115200 8N1`，已开启硬件 FIFO                                          | 直接复用 `huart1` 发送，无需改 CubeMX 配置                                                                                                            |
| UART 中断与优先级 | `USART1_IRQn` 已开启，抢占优先级 `7`；FreeRTOS `MAX_SYSCALL_INTERRUPT_PRIORITY = 5`                                                       | `7 >= 5`，`HAL_UART_TxCpltCallback` 中调用 `osSemaphoreRelease` 完全合法                                                                          |
| HAL 回调机制      | `USE_HAL_UART_REGISTER_CALLBACKS = 0U`，全工程尚无 `HAL_UART_TxCpltCallback` 实现；共有 5 路 UART                                           | 在 `usart.c` 的 `USER CODE BEGIN 1` 统一实现 HAL 回调并按 `Instance` 分发给 `ulog_uart_*_callback`，避免与后续 ESP8266/RS485/RS232 产生符号冲突 |
| Cache 一致性      | H7 开启了 I/D-Cache，`USART1` 未启用 DMA                                                                                                      | 使用中断发送 `HAL_UART_Transmit_IT`（CPU ISR 搬运），无 D-Cache 一致性问题                                                                            |
| 任务栈与优先级    | `LOG_Task` 为 `osPriorityLow` / `1024B` 栈；`EEPROM_Task` 等为 `Normal`~`AboveNormal`；`LED_KEY_Task`/`RTC_Task` 仅 `512B` 栈 | ① 初始化不能只放在 `LOG_Task` 里（否则高优先级任务启动竞态）；② 格式化缓冲全部静态分配，严控调用者栈帧                                              |

---

## 3. 软件架构与并发时序

### 3.1 `ulog.c` 内部两区结构与数据流

`ulog.c` 内部按职责划分为“**核心分发区（原 ulog 逻辑 + 锁保护）**”与“**STM32 串口异步后端区（RingBuffer + USART1 IT）**”：

```mermaid
flowchart LR
    subgraph Producers["业务任务 (任意优先级)"]
        T1["调用 ULOG_INFO / WARN / ERROR 等"]
    end

    subgraph UlogFile["HARDWARE/LOG/ulog.c"]
        Lock["ISR 拦截 + osMutex (PrioInherit)"]
        Core["ulog_vmessage() -> static s_message[160]"]
        Sub["USART1 订阅回调: 拼时间戳/级别/CRLF -> static line_buf[224]"]
        RB["静态 RingBuffer (2048B, SPSC 单调索引 + __DMB)"]
    end

    subgraph Consumer["LOG_Task (osPriorityLow)"]
        Task["ulog_task_loop(): 等待 data_sem -> 取连续段 (<=256B)"]
        IT["HAL_UART_Transmit_IT(&huart1)"]
        ISR["USART1_IRQ -> usart.c 分发 -> tx_done_sem"]
    end

    T1 --> Lock --> Core --> Sub --> RB
    Sub -. "osSemaphoreRelease(data_sem)" .-> Task
    RB --> Task --> IT --> ISR -. "osSemaphoreRelease(tx_done_sem)" .-> Task
```

### 3.2 关键并发与时序设计

1. **解决开机启动优先级竞态**：

   - `EEPROM_Task`（`osPriorityNormal`）等任务优先级高于 `LOG_Task`（`osPriorityLow`）。
   - 在 [freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/freertos.c#L170) 的 `MX_FREERTOS_Init()`（`USER CODE BEGIN Init`，此时 `osKernelInitialize()` 已完成、线程未启动）中调用 `ulog_port_init()`，完成互斥锁、信号量、RingBuffer 初始化及默认 `USART1` 订阅；`logTask` 入口幂等调用一次 `ulog_port_init()` 后直接进入 `ulog_task_loop()`。
   - 调度器启动前（`osKernelGetState() != osKernelRunning`）调用 `ULOG_*` 时，自动降级为 `HAL_UART_Transmit(&huart1, ...)` 同步直发，保证开机极早期日志不丢失。
2. **两级解耦锁与防死锁边界**：

   - `gs_log_mutex`（`osMutexPrioInherit`）仅包裹“写 `s_message` → 触发订阅回调 → 拼装 `line_buf` 写入 `RingBuffer` 并更新 `head`”，持锁仅数十微秒，**不在串口发送等待期间持锁**。
   - 所有会操作共享表的内部函数拆为 `prv_*_unlocked()`（例如 `prv_subscribe_unlocked()`、`prv_flush_unlocked()`），对外 API 仅在顶层加一次锁，杜绝非递归锁重入死锁。
   - `RingBuffer` 采用 2 的幂次容量（`2048B`）+ 单调递增 `volatile uint32_t head / tail` + `__DMB()` 内存屏障：多生产者经 `gs_log_mutex` 串行推进 `head`，唯一消费者 `LOG_Task` 独立推进 `tail`，消费端无锁零拷贝直发连续段。
3. **满缓冲、异常恢复与严重故障直刷**：

   - **满缓冲不阻塞**：若 `RingBuffer` 剩余空间 `< line_len`，整行丢弃（防止残缺乱码行）并递增 `gs_drop_count`，不阻塞高优先级实时任务。
   - **发送异常自恢复**：`ulog_task_loop()` 等待 `gs_tx_done_sem` 设 `100ms` 超时（256B @ 115200bps 理论耗时 `22.2ms`）；超时或触发 `HAL_UART_ErrorCallback` 时调用 `HAL_UART_AbortTransmit_IT(&huart1)` 恢复外设并推进 `tail`，避免 `LOG_Task` 永久挂死。
   - **严重故障兜底**：`ULOG_CRITICAL_LEVEL` 日志写入后或主动调用 `ulog_flush_blocking()` 时，等待/中止当前 IT 传输并将 RingBuffer 积压内容通过 `HAL_UART_Transmit` 阻塞刷空，确保复位/Fault 前最后现场不丢。

---

## 4. `ulog` 原生缺陷修复清单

在改造 `HARDWARE/LOG/ulog.h/.c` 时同步修复原有 4 处问题：

| 文件位置                                                                                                    | 现状问题                                                       | 修正动作                                                            |
| :---------------------------------------------------------------------------------------------------------- | :------------------------------------------------------------- | :------------------------------------------------------------------ |
| [ulog.h:89](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.h#L89)        | `//#define ULOG_ENABLED` 默认关闭                            | 改为 `#ifndef ULOG_ENABLED` / `#define ULOG_ENABLED`            |
| [ulog.h:132](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.h#L132)      | `ULOG_MAX_MESSAGE_LENGTH` 默认 `120` 略短                  | 放宽默认值为 `160`（支持外部宏覆盖）                              |
| [ulog.c:71-74](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.c#L71-L74) | 重复订阅更新级别时直接 `return`，漏刷 `s_lowest_log_level` | `return` 前刷新 `s_lowest_log_level = ulog_lowest_log_level();` |
| [ulog.c:49,61,142](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.c#L49) | 空参数函数写成 `()`                                          | 补全为 `(void)`，消除 Keil AC5 严格原型告警                       |

---

## 5. 文件布局与 API 规格设计

### 5.1 文件布局

**严格收敛在现有 1 对文件中，不新增文件：**

- [HARDWARE/LOG/ulog.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.h)
- [HARDWARE/LOG/ulog.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.c)

### 5.2 配置宏定义（置于 `ulog.h`）

```c
#ifndef ULOG_ENABLED
#define ULOG_ENABLED
#endif

#ifndef ULOG_MAX_SUBSCRIBERS
#define ULOG_MAX_SUBSCRIBERS        6
#endif

#ifndef ULOG_MAX_MESSAGE_LENGTH
#define ULOG_MAX_MESSAGE_LENGTH     160
#endif

#define ULOG_RINGBUF_SIZE           2048U   /* 静态环形缓冲大小，必须为 2 的幂 */
#define ULOG_TX_CHUNK_MAX           256U    /* 单次 UART IT 发送最大字节数 */
#define ULOG_LINE_BUF_SIZE          224U    /* 单行拼装缓冲 (时间戳 + 级别 + 正文 + CRLF) */
#define ULOG_MUTEX_TIMEOUT_MS       50U     /* 业务任务获取日志锁超时 (ms) */
#define ULOG_TX_TIMEOUT_MS          100U    /* 单块 UART IT 发送完成超时 (ms) */
#define ULOG_DEFAULT_LEVEL          ULOG_DEBUG_LEVEL

#ifndef ULOG_SHOW_FILE_LINE
#define ULOG_SHOW_FILE_LINE         0       /* 1: 附加短文件名与行号 [freertos.c:306] */
#endif

#ifndef ULOG_USE_COLOR
#define ULOG_USE_COLOR              0       /* 1: 启用 ANSI 彩色分级输出 */
#endif
```

### 5.3 对外接口清单（全部统一为 `ulog_*` / `ULOG_*`）

| 分类                                   | 接口原型 / 宏                                                                                                                                                             | 说明                                                                                                                                                     |
| :------------------------------------- | :------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | :------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **原生日志宏（已升级线程安全）** | `ULOG_TRACE(...)` / `ULOG_DEBUG(...)` / `ULOG_INFO(...)` / `ULOG_WARNING(...)` / `ULOG_ERROR(...)` / `ULOG_CRITICAL(...)` / `ULOG_ALWAYS(...)`              | 自动拦截 ISR、加 `osMutex` 保护后调用 `ulog`；当 `ULOG_SHOW_FILE_LINE == 1` 时自动附带裁剪后的短文件名与行号；关闭 `ULOG_ENABLED` 时零代码开销。 |
| **原生核心函数**                 | `void ulog_init(void);` / `ulog_err_t ulog_subscribe(...)` / `ulog_err_t ulog_unsubscribe(...)` / `const char *ulog_level_name(...)` / `void ulog_message(...)` | 保持原有签名与语义完全兼容，内部加入互斥保护并修复 `s_lowest_log_level` 刷新 bug。                                                                     |
| **变参透传接口**                 | `void ulog_vmessage(ulog_level_t severity, const char *fmt, va_list ap);`                                                                                               | 供第三方驱动的 `debug_print(fmt, ...)` 回调（如 `at24c02.c`）直接透传 `va_list`，零二次缓冲开销。                                                  |
| **STM32 平台初始化与消费**       | `int32_t ulog_port_init(void);`                                                                                                                                         | 幂等初始化互斥锁、信号量、RingBuffer、调用 `ulog_init()` 并注册默认 `USART1` 订阅者；返回 `0` 成功，负值失败。                                     |
|                                        | `void ulog_task_loop(void);`                                                                                                                                            | 供 `freertos.c` 中 `logTask` 调用的异步消费循环。                                                                                                    |
|                                        | `void ulog_flush_blocking(uint32_t timeout_ms);`                                                                                                                        | 将 RingBuffer 积压日志通过 `HAL_UART_Transmit` 阻塞刷空。                                                                                              |
| **运行期控制与诊断**             | `void ulog_set_level(ulog_level_t level);`                                                                                                                              | 动态调整默认 `USART1` 后端的输出阈值。                                                                                                                 |
|                                        | `uint32_t ulog_get_drop_count(void);`                                                                                                                                   | 查询因缓冲满、锁超时或 ISR 误调导致的丢包计数。                                                                                                          |
| **UART 中断回调派发钩子**        | `void ulog_uart_tx_cplt_callback(UART_HandleTypeDef *huart);`                                                                                                           | 供 `usart.c` 中 `HAL_UART_TxCpltCallback` 调用，仅响应 `USART1`。                                                                                  |
|                                        | `void ulog_uart_error_callback(UART_HandleTypeDef *huart);`                                                                                                             | 供 `usart.c` 中 `HAL_UART_ErrorCallback` 调用，仅响应 `USART1`。                                                                                   |

### 5.4 输出格式示例

```text
/* ULOG_SHOW_FILE_LINE == 0 (默认简洁格式) */
[00000.012][INFO ] System log ready (USART1 115200)
[00000.018][INFO ] AT24C02 init ok
[00001.520][WARN ] Retry count=1

/* ULOG_SHOW_FILE_LINE == 1 (自动裁剪 Keil 长路径，仅保留短文件名) */
[00000.018][INFO ][freertos.c:306] AT24C02 init ok
```

---

## 6. 工程联动范围与资源预算

### 6.1 涉及改动文件清单

1. **改造** [HARDWARE/LOG/ulog.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.h)、[HARDWARE/LOG/ulog.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LOG/ulog.c)：内置 4 处原版修正 + FreeRTOS 互斥锁 + 2KB SPSC RingBuffer + `USART1` 中断异步后端。
2. **修改** [Core/Src/usart.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/usart.c#L534)：在 `USER CODE BEGIN 1` 添加统一的 `HAL_UART_TxCpltCallback` 与 `HAL_UART_ErrorCallback` 派发给 `ulog_uart_*_callback`。
3. **修改** [Application/System_Config.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Application/System_Config.h)：引入 `ulog.h`。
4. **修改** [Core/Src/freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/freertos.c)：在 `MX_FREERTOS_Init` 中调用 `ulog_port_init()`，在 `logTask` 中调用 `ulog_task_loop()`，并在 `eepromTask` 中用 `ULOG_INFO` / `ULOG_ERROR` 打印 AT24C02 初始化结果。
5. **修改** [MDK-ARM/STM32H743VIT6_Borad_Project.uvprojx](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/MDK-ARM/STM32H743VIT6_Borad_Project.uvprojx)：将 `ulog.c` 加入 `HARDWARE` 编译组。
6. **可选联动** [HARDWARE/EEPROM/at24c02.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/EEPROM/at24c02.c#L168)：将 `prv_debug_print` 改接 `ulog_vmessage(ULOG_DEBUG_LEVEL, fmt, args)`，彻底摆脱半主机 `vprintf`。

### 6.2 内存与栈预算

- **静态 RAM 增量**：`RingBuffer (2048B)` + `s_message (160B)` + `line_buf (224B)` + 订阅表与控制变量（~112B）≈ **2.55 KB**。
- **业务任务栈深**：`s_message` 与 `line_buf` 均静态分配，调用 `ULOG_INFO(...)` 栈占用 `< 220B`，`512B` 栈的 `LED_KEY_Task` / `RTC_Task` 可安全使用。
- **`LOG_Task` 栈深**：仅执行索引读取与 `HAL_UART_Transmit_IT`，不触发格式化，栈占用 `< 128B`（预算 `1024B`）。

---

## 7. 验证计划（实现后执行）

1. **交叉编译验证**：使用本机 Keil MDK（ARMCC V5.06）全量/增量编译，目标 `0 Error(s), 0 Warning(s)`；核对 `.map` 确认无半主机符号引入，确认 `ulog.o` 的静态 RAM 占用符合预算。
2. **上板实测核对要点**：
   - 串口助手连 `PA9/PA10`（115200 8N1），确认开机完整打印 `eepromTask` 初始化日志且无丢字、无阶梯错行；
   - 多任务高频并发打印，验证整行无交叉乱码、`ulog_get_drop_count()` 为 0；
   - 运行中调用 `ulog_set_level(ULOG_WARNING_LEVEL)` 后再调回 `ULOG_DEBUG_LEVEL`，验证动态调级正常生效。
