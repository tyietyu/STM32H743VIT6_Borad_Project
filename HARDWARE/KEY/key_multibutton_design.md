# KEY1 / KEY2 接入 multi_button 驱动设计方案文档

## 1. 设计目标与边界

基于工程已有第三方状态机驱动 [multi_button.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/KEY/multi_button.h) / [multi_button.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/KEY/multi_button.c)（v1.1.1），在 `HARDWARE/KEY/` 目录下实现面向 STM32H743 HAL 与 FreeRTOS（CMSIS-RTOS V2）的板级按键适配层，将原理图中的 `KEY1` 和 `KEY2` 接入驱动。

**核心约束：**
- **零侵入第三方驱动**：不修改 `multi_button.h/.c`，保留底层状态机独立升级能力；通过适配层隔离其原生缺陷（多事件共享单个 `user_data` 覆盖问题）。
- **修补硬件上下拉隐患**：原理图无外部上拉电阻，适配层须强制保证 `PE3`/`PE4` 工作在内部上拉输入模式，防止悬空误触发。
- **确定性周期与 RTOS 并发安全**：复用现有 `LED_KEY_Task` 以 `5ms` 固定周期驱动状态机，支持任意任务安全注册/注销回调与查询状态，不占用额外硬件定时器或任务。

---

## 2. 硬件与工程基线核对

所有参数核自原理图 [SCH_STM32H743VIT6.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/SCH_STM32H743VIT6.pdf)（Page 2「按键」与 Page 3「IO」）、[main.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Inc/main.h)、[gpio.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/gpio.c)、[freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/freertos.c)、[FreeRTOSConfig.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Inc/FreeRTOSConfig.h)、[STM32H743VIT6_Borad_Project.ioc](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/STM32H743VIT6_Borad_Project.ioc) 及 [STM32H743VIT6_Borad_Project.uvprojx](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/MDK-ARM/STM32H743VIT6_Borad_Project.uvprojx)：

| 检查项 | 原理图 / 工程实测状态 | 对软件设计的直接约束 |
| :--- | :--- | :--- |
| `KEY1` 电路 | `TS-1088R-02526` 轻触开关，Pin1 → `PE3_KEY1`（MCU Pin 2 + IO 排针 Pin 8），Pin2 → `GND`，**无外部上拉电阻、无 RC 滤波电容** | **低电平有效**（`active_level = 0`）；必须启用 MCU 内部上拉（`GPIO_PULLUP`）；完全依赖软件消抖 |
| `KEY2` 电路 | `TS-1088R-02526` 轻触开关，Pin1 → `PE4_KEY2`（MCU Pin 3 + IO 排针 Pin 9），Pin2 → `GND`，**无外部上拉电阻、无 RC 滤波电容** | **低电平有效**（`active_level = 0`）；必须启用 MCU 内部上拉（`GPIO_PULLUP`）；完全依赖软件消抖 |
| **原 GPIO 缺陷** | 原 `gpio.c` 与 `.ioc` 中 `PE3`/`PE4` 均配置为 `GPIO_NOPULL` | 松手时引脚浮空，易受干扰持续误触发；已同步修改 `gpio.c`/`.ioc` 为 `GPIO_PULLUP`，并在 `KEY_Init()` 中做幂等兜底配置 |
| 其余板载按键（范围外） | `WKUP`（`PA0` 接 `VCC`，高电平有效，已配 `PWR_WKUP1`）；`RST`/`BOOT0`/ESP8266 专用按键 | 本次仅接入 `KEY1`/`KEY2`；采用表驱动硬件描述，后续如需接入 `WKUP` 仅需增补 1 行配置 |
| `multi_button` 时基参数 | `TICKS_INTERVAL = 5ms`、`DEBOUNCE_TICKS = 3`（15ms）、`SHORT_TICKS = 60`（300ms）、`LONG_TICKS = 200`（1000ms） | `button_ticks()` 必须以 `5ms` 周期调用；实测单击判定延迟为 `305ms`，长按触发为 `1005ms`（源码条件为 `>`） |
| 任务与 RTOS 配置 | `LED_KEY_Task` 为 `osPriorityLow`（8），栈已从 `512B` 扩至 `256 * 4 = 1024B`，改为 `5ms` `osDelayUntil`；`configTICK_RATE_HZ = 1000`；`configTIMER_TASK_PRIORITY = 2`；`configENABLE_FPU = 1` | ① `Tmr Svc` 优先级（2）低于所有业务任务，不适合承载按键扫描；② `LED_KEY_Task` 5ms 周期兼顾 LED 与按键；③ `1024B` 栈确保回调内调用 `ULOG_INFO` 安全 |
| 编译与工程配置 | Keil AC5（`<uAC6>0`）、`--c99` 与 MicroLIB 已开启；`IncludePath` 已含 `../HARDWARE/KEY` | `multi_button.c` 与 `key.c` 一并纳入 `.uvprojx` 的 `HARDWARE` 分组 |

---

## 3. 软件分层与关键设计

### 3.1 分层架构与数据流

```mermaid
flowchart TD
    App["业务任务 (LED_KEY_Task / LCD_Task / 其他任务)"] -->|"KEY_RegisterCallback / KEY_IsPressed / KEY_Reset"| API["KEY 应用封装层 (HARDWARE/KEY/key.h/.c)"]
    Task["LED_KEY_Task (5ms osDelayUntil)"] -->|"KEY_Process()"| API
    API -->|"临界区快照 + 锁外分发"| Dispatch["独立回调分发表 (s_key_slots: 2 x 7)"]
    API -->|"固定 2 节点链表"| Core["multi_button 核心状态机 (multi_button.c - 零修改)"]
    Core -->|"prv_read_pin_level(button_id)"| HAL["STM32H7 HAL GPIO (PE3 / PE4, GPIO_PULLUP)"]
    Dispatch -->|"key_callback_t(key, event, user_data)"| App
```

### 3.2 关键设计决策

1. **零侵入封装**：新增 `HARDWARE/KEY/key.h`、`key.c`，保持 `multi_button.h/.c` 零改动；与工程既有 [led.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/LED/led.h)、[at24c02.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/EEPROM/at24c02.h) 分层一致。
2. **复用 `LED_KEY_Task` 5ms `osDelayUntil` 调度**：`LED_Blink()` 基于 `HAL_GetTick()`，任务周期从 `10ms` 改为 `5ms` 后 LED 闪烁精度更高且无累计漂移，同时满足 `multi_button` 的 `TICKS_INTERVAL = 5ms` 节拍。
3. **修复 `multi_button` 原生 `user_data` 覆盖缺陷**：统一将 7 类事件挂接到内部跳板函数 `prv_btn_event_trampoline()`，在 `key.c` 中维护二维数组 `s_key_slots[KEY_MAX][KEY_EVENT_COUNT]`（112 Bytes），实现每个按键每种事件独立的回调与 `user_data`。
4. **RTOS 并发安全**：
   - `KEY_Init()` 在 `MX_FREERTOS_Init()`（调度器启动前）完成链表挂载，运行期链表只读不变；
   - `s_key_slots` 读写使用极短临界区（仅调度器运行后启用 `taskENTER_CRITICAL`/`taskEXIT_CRITICAL`），退出临界区后再执行用户回调，允许在回调内重新注册/注销而无死锁；
   - `KEY_Reset()` 通过延迟标志 `s_reset_req[key]` 交由 `KEY_Process()` 执行 `button_reset()`，消除跨线程访问 `Button` 结构体的竞态。
5. **回调纪律与节流提示**：
   - 回调在 `LED_KEY_Task` 上下文执行，禁止长时间阻塞；耗时业务须在回调内通过 `osMessageQueuePut(..., 0)` 或 `osEventFlagsSet()` 异步转发；
   - `KEY_EVENT_LONG_PRESS_HOLD` 每 `5ms` 触发一次，订阅时须自行分频，防止高频日志刷爆 `ulog` 环形缓冲。

---

## 4. 接口规格（`HARDWARE/KEY/key.h`）

| 分类 | 函数原型 | 职责与行为约束 |
| :--- | :--- | :--- |
| **生命周期与驱动** | `key_status_t KEY_Init(void);` | 幂等初始化：强制配置 `PE3`/`PE4` 为内部上拉输入，初始化并启动 `KEY1`/`KEY2` 实例，绑定跳板回调。 |
| | `void KEY_DeInit(void);` | 停止按键扫描并清空分发表。 |
| | `void KEY_Process(void);` | 供 `LED_KEY_Task` 按 `5ms` 固定周期调用，处理挂起复位并推进 `button_ticks()`。 |
| **事件订阅** | `key_status_t KEY_RegisterCallback(key_id_t key, key_event_t event, key_callback_t cb, void *user_data);` | 线程安全注册独立事件回调与上下文；`cb == NULL` 等效注销；禁止 ISR 调用。 |
| | `key_status_t KEY_UnregisterCallback(key_id_t key, key_event_t event);` | 线程安全注销指定事件回调；禁止 ISR 调用。 |
| **状态查询与控制** | `uint8_t KEY_IsPressed(key_id_t key);` | 返回消抖后的按压状态（`1` 按下，`0` 未按）。 |
| | `uint8_t KEY_ReadRawActive(key_id_t key);` | 直接读取硬件电平并按有效电平归一，适用于开机早期按键检测。 |
| | `uint8_t KEY_GetRepeatCount(key_id_t key);` | 获取连击次数（配合 `KEY_EVENT_PRESS_REPEAT` 使用）。 |
| | `key_status_t KEY_Reset(key_id_t key);` | 请求延迟复位指定按键状态机至 `IDLE`。 |
| **诊断辅助** | `const char *KEY_GetName(key_id_t key);` | 返回 `"KEY1"` / `"KEY2"` / `"UNKNOWN"`。 |
| | `const char *KEY_GetEventName(key_event_t event);` | 返回事件可读名称（如 `"SINGLE_CLICK"`）。 |

---

## 5. 默认板级验证配置（`freertos.c`）

- `MX_FREERTOS_Init()`（`USER CODE BEGIN Init`）中在 `ulog_port_init()` 后调用 `KEY_Init()`；
- `LED_KEY_Task` 栈容量配置为 `256 * 4`（1024B）；
- `led_keyTask()` 入口为 `KEY_1` 与 `KEY_2` 默认注册 `KEY_EVENT_SINGLE_CLICK`、`KEY_EVENT_DOUBLE_CLICK`、`KEY_EVENT_LONG_PRESS_START` 三类验证回调，触发时通过 `ULOG_INFO("[KEY] %s %s", ...)` 打印日志，随后以 `5ms` `osDelayUntil` 周期执行 `KEY_Process()` 与 `LED_Blink()`。

---

## 6. 改动清单与验证要点

### 6.1 文件清单

| 文件路径 | 操作类型 | 改动内容 |
| :--- | :--- | :--- |
| `HARDWARE/KEY/multi_button.h/.c` | 零修改 | 保持第三方驱动原貌 |
| `HARDWARE/KEY/key.h` / `key.c` | 新增 | `PE3`/`PE4` 硬件适配与 `multi_button` 应用封装 |
| `HARDWARE/KEY/key_multibutton_design.md` | 新增 | 归档本设计方案文档 |
| `Core/Src/gpio.c` | 修改 | `KEY1_Pin \| KEY2_Pin` 由 `GPIO_NOPULL` 改为 `GPIO_PULLUP` |
| `STM32H743VIT6_Borad_Project.ioc` | 修改 | `PE3`/`PE4` 配置为 `GPIO_PULLUP`；`LED_KEY_Task` 栈扩至 `256` 字 |
| `Application/System_Config.h` | 修改 | 增加 `#include "key.h"` |
| `Core/Src/freertos.c` | 修改 | 接入 `KEY_Init()`、`KEY_Process()`、默认验证回调及 1024B 任务栈 |
| `MDK-ARM/STM32H743VIT6_Borad_Project.uvprojx` | 修改 | 将 `multi_button.c` 与 `key.c` 加入 `HARDWARE` 分组 |

### 6.2 上板实测核对项

1. **空闲电平**：未按键时测 `PE3`/`PE4` 对地电压约 `3.3V`，静置 60 秒串口无误触发日志；
2. **单击/双击/长按**：分别操作 `KEY1`、`KEY2`，串口分别输出 `[KEY] KEY1/KEY2 SINGLE_CLICK`、`DOUBLE_CLICK`、`LONG_PRESS_START`；
3. **回归验证**：按键操作期间 `LED1`（200ms）与 `LED2`（1000ms）闪烁节拍稳定，`LED_KEY_Task` 剩余栈水位健康。
