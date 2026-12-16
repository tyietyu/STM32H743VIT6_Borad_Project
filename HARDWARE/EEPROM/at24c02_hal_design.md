# AT24C02 HAL 层应用代码方案设计文档

## 1. 设计目标与边界

基于工程已有第三方底层驱动 [driver_at24cxx.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/EEPROM/driver_at24cxx.h) / [driver_at24cxx.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/EEPROM/driver_at24cxx.c)（LibDriver v2.0.0），在 `HARDWARE/EEPROM/` 目录下提供面向 STM32H743 HAL 与 FreeRTOS (CMSIS-RTOS V2) 的 AT24C02 应用层封装。

**核心约束：**
- **零侵入底层驱动**：不修改 `driver_at24cxx.h/.c`，保留底层独立升级能力；通过应用层补齐其缺失的边界校验与 RTOS 并发保护。
- **开箱即用**：对上层业务隐藏 `at24cxx_handle_t` 句柄与回调注册细节，对外暴露统一、类型安全、带明确错误码的 `AT24C02_*` 接口。
- **确定性资源与 RTOS 安全**：兼容调度器启动前后调用、支持多任务并发访问、严格禁止 ISR 调用、严控栈帧以适配 `EEPROM_Task`（1024B 栈）。

---

## 2. 硬件与工程基线核对

所有硬件参数均核自原理图 [SCH_STM32H743VIT6.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/SCH_STM32H743VIT6.pdf)（Page 1）、[i2c.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/i2c.c)、[main.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/main.c) 及 [FreeRTOSConfig.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Inc/FreeRTOSConfig.h)：

| 检查项 | 实测工程/原理图配置 | 对软件设计的直接约束 |
| :--- | :--- | :--- |
| 器件型号与位号 | `U24` = `AT24C02`（256 Bytes，8 Bytes/Page） | 有效地址 `0x00 ~ 0xFF`，单页写耗时 $t_{WR} \le 5\text{ ms}$（驱动内置 6ms 等待） |
| 地址引脚 `A0/A1/A2` | Pin1/2/3 全部直接接 `GND` | 固定为 `AT24CXX_ADDRESS_A000`，7-bit 地址 `0x50`，HAL 8-bit 地址 `0xA0` |
| 写保护引脚 `WP` | Pin7 直接接 `GND` | 硬件永久关闭写保护，无需软件控制 WP GPIO |
| I2C 引脚与上拉 | `PB8` (`EEPROM_SCL_Pin`) / `PB9` (`EEPROM_SDA_Pin`)，外部 `R47/R48 = 5.1kΩ` 上拉至 3.3V | `i2c.c` 已配为 `AF4_I2C1` + `AF_OD` + `NOPULL`，直接复用 `hi2c1` |
| I2C 外设参数 | `hi2c1`，`D2PCLK1 = 120MHz`，标准模式 `100kHz`（`Timing = 0x307075b1`），轮询模式 | 未启用 I2C DMA，无需处理 D-Cache Clean/Invalidate；读写均走阻塞轮询接口 |
| **总线共享风险** | `PB8_DCMI_SCL` / `PB9_DCMI_SDA` 同时连至摄像头插座 `FPC1` | `iic_init` 不重复粗暴重置已就绪的 `hi2c1`；`iic_deinit` 不直接反初始化总线；预留总线级互斥锁扩展位 |
| RTOS 与时基 | FreeRTOS V10.3.1 (CMSIS-RTOS V2)，`1000Hz` Tick，`USE_MUTEXES = 1`，HAL 时基为 `TIM6` | 调度器运行期间延时走 `osDelay`，启动前走 `HAL_Delay`；互斥锁采用 `osMutexPrioInherit` |
| 任务栈与日志环境 | `EEPROM_Task` 栈 = `256 * 4 = 1024B`；`HARDWARE/LOG` 尚为空；Keil AC5 且无 `fputc` 重定向 | 函数内禁止大栈缓冲（局部缓冲 ≤ 32B）；`debug_print` 默认空实现，避免 AC5 半主机断死 |

---

## 3. 软件分层与文件组织

### 3.1 分层架构

```mermaid
flowchart TD
    App["业务任务 / freertos.c (EEPROM_Task 等)"] --> API["AT24C02 应用接口层 (AT24C02_Init / Read / Write / Update / Record)"]
    API --> Guard["并发与边界保护 (ISR 拦截 / 参数与越界校验 / osMutex 事务锁)"]
    Guard --> Drv["LibDriver 核心驱动层 (driver_at24cxx.c - 零修改，负责 8B 自动分页)"]
    Drv --> Port["HAL 适配回调层 (at24c02.c 内部 static 回调)"]
    Port --> HAL["STM32H7 HAL (hi2c1: HAL_I2C_Mem_Read/Write/IsDeviceReady)"]
    Port --> OS["CMSIS-RTOS V2 / HAL 时基 (osDelay / HAL_Delay 自适应)"]
```

### 3.2 文件布局（推荐方案 vs 备选方案）

| 方案 | `HARDWARE/EEPROM/` 新增文件 | 优缺点与取舍 |
| :--- | :--- | :--- |
| **方案 A（推荐）**：单对应用封装文件 | `at24c02.h`、`at24c02.c` | 内部清晰划分“HAL 回调适配区（`static`）”与“对外应用 API 区”；与工程现有 `led.h/.c` 风格一致，调用方只需 `#include "at24c02.h"`，无多余胶水文件。 |
| 方案 B（备选）：拆分接口层与应用层 | `driver_at24cxx_interface.h/.c` + `at24c02.h/.c` | 贴近 LibDriver 官方示例目录结构，适合同时挂载多颗不同型号 AT24Cxx 芯片的场景；对单颗 AT24C02 板卡略显繁琐。 |

> [!NOTE]
> `MDK-ARM/STM32H743VIT6_Borad_Project.uvprojx` 的 `IncludePath` 已包含 `../HARDWARE/EEPROM`，但目前 `HARDWARE` 源码分组尚未加入 `driver_at24cxx.c`。审核通过后需将 `driver_at24cxx.c` 与 `at24c02.c` 一并纳入编译分组，并在 `Application/System_Config.h` 中引入 `at24c02.h`。

---

## 4. HAL 回调适配层设计细节

`driver_at24cxx.c` 的 `at24cxx_init()` 会强制校验全部 8 个回调函数非 `NULL`（任一为空即返回错误码 `3`），适配层按以下契约完整绑定：

| 回调字段 | 适配实现 | 关键设计依据 |
| :--- | :--- | :--- |
| `iic_init` | 检查 `HAL_I2C_GetState(&hi2c1)`，仅当为 `HAL_I2C_STATE_RESET` 时调用 `MX_I2C1_Init()` | `main.c` 已调用 `MX_I2C1_Init()`，避免重复初始化影响同总线设备 |
| `iic_deinit` | 默认空操作直接返回 `0` | 防止反初始化 `hi2c1` 误伤共享 `I2C1` 的摄像头接口 `FPC1` |
| `iic_read` | `HAL_I2C_Mem_Read(&hi2c1, addr, reg, I2C_MEMADD_SIZE_8BIT, buf, len, AT24C02_I2C_TIMEOUT_MS)` | 驱动层 `addr` 已是 8-bit 地址 `0xA0`，直接透传，无需再次左移；失败返回 `1` |
| `iic_write` | `HAL_I2C_Mem_Write(&hi2c1, addr, reg, I2C_MEMADD_SIZE_8BIT, buf, len, AT24C02_I2C_TIMEOUT_MS)` | 每次传输最多 8 字节（由底层分页控制），超时默认 `100ms` 足够覆盖 100kHz 总线通信 |
| `iic_read_address16` | `HAL_I2C_Mem_Read(&hi2c1, addr, reg, I2C_MEMADD_SIZE_16BIT, buf, len, AT24C02_I2C_TIMEOUT_MS)` | 满足 `at24cxx_init()` 强校验，同时保留未来无缝替换 AT24C32~C512 的兼容性 |
| `iic_write_address16` | `HAL_I2C_Mem_Write(&hi2c1, addr, reg, I2C_MEMADD_SIZE_16BIT, buf, len, AT24C02_I2C_TIMEOUT_MS)` | 同上 |
| `delay_ms` | 若 `osKernelGetState() == osKernelRunning` 调用 `osDelay(ms)`，否则调用 `HAL_Delay(ms)` | 多页写入期间主动让出 CPU，同时兼容 `main()` 启动阶段初始化 |
| `debug_print` | 受 `AT24C02_DEBUG_ENABLE` 宏控制（默认 `0` 为空函数） | 当前工程未实现 `fputc` 重定向且使用 AC5，禁用默认 `printf` 防止半主机卡死；后续可一键对接 `HARDWARE/LOG` |

### 写事务时序示意

```mermaid
sequenceDiagram
    participant Task as 调用任务
    participant App as AT24C02_Write / Update
    participant Mutex as osMutex (PrioInherit)
    participant Drv as at24cxx_write (LibDriver)
    participant HAL as hi2c1 (HAL_I2C_Mem_Write)

    Task->>App: 请求写入 (addr, buf, len)
    App->>App: 校验非 ISR、已初始化、buf 非空、addr+len<=256
    App->>Mutex: osMutexAcquire (timeout)
    App->>Drv: at24cxx_write(&gs_handle, addr, buf, len)
    loop 按 8B 页边界自动拆分
        Drv->>HAL: HAL_I2C_Mem_Write(0xA0, page_addr, chunk, <=8B)
        HAL-->>Drv: HAL_OK
        Drv->>Drv: delay_ms(6) -> osDelay(6) 让出 CPU
    end
    Drv-->>App: 0 (成功)
    App->>Mutex: osMutexRelease()
    App-->>Task: AT24C02_OK
```

---

## 5. 对外应用层 API 规格设计

### 5.1 常量配置与状态码

```c
#define AT24C02_TOTAL_SIZE          256U    /* 总容量 256 Bytes (0x00 ~ 0xFF) */
#define AT24C02_PAGE_SIZE           8U      /* 页大小 8 Bytes */
#define AT24C02_I2C_TIMEOUT_MS      100U    /* 单次 I2C 传输超时 */
#define AT24C02_MUTEX_TIMEOUT_MS    500U    /* 获取互斥锁超时 */
#define AT24C02_RECORD_HEADER_SIZE  6U      /* Record 头部: Magic(2) + Len(2) + CRC16(2) */

#ifndef AT24C02_DEBUG_ENABLE
#define AT24C02_DEBUG_ENABLE        0       /* 默认关闭 printf，待 LOG 模块就绪后开启 */
#endif

typedef enum
{
    AT24C02_OK = 0,          /* 成功 */
    AT24C02_ERR_PARAM,       /* 参数非法 (空指针 / len==0) */
    AT24C02_ERR_NOT_INIT,    /* 模块未初始化 */
    AT24C02_ERR_RANGE,       /* 地址或长度越界 (> 256B) */
    AT24C02_ERR_IO,          /* I2C 通信失败 / 器件无应答 */
    AT24C02_ERR_TIMEOUT,     /* 获取互斥锁或总线超时 */
    AT24C02_ERR_ISR,         /* 禁止在中断上下文调用 */
    AT24C02_ERR_CRC,         /* Record 魔数或 CRC16 校验失败 */
} at24c02_status_t;
```

### 5.2 API 清单

| 分类 | 函数原型 | 职责与行为说明 |
| :--- | :--- | :--- |
| **生命周期与诊断** | `at24c02_status_t AT24C02_Init(void);` | 创建带优先级继承的互斥锁、绑定 8 个回调、配置 `AT24C02` + `A000`、调用 `at24cxx_init()` 并探测芯片在线；幂等安全。 |
| | `at24c02_status_t AT24C02_DeInit(void);` | 反初始化驱动句柄（不释放/破坏共享 `hi2c1`）。 |
| | `at24c02_status_t AT24C02_IsReady(uint32_t trials);` | 调用 `HAL_I2C_IsDeviceReady()` 检测芯片在线或内部写周期是否完成。 |
| | `at24c02_status_t AT24C02_GetInfo(at24cxx_info_t *info);` | 获取底层驱动芯片元信息。 |
| **基础数据读写** | `at24c02_status_t AT24C02_Read(uint8_t addr, uint8_t *buf, uint16_t len);` | 线程安全连续读取，支持任意长度（`addr + len <= 256`）。 |
| | `at24c02_status_t AT24C02_Write(uint8_t addr, const uint8_t *buf, uint16_t len);` | 线程安全跨页写入，底层自动按 8B 页边界切分并延时。 |
| | `at24c02_status_t AT24C02_Update(uint8_t addr, const uint8_t *buf, uint16_t len);` | **写前比对（Write-on-Diff）**：按 16B 小块读回比对，仅写入发生变更的区间；数据未变直接返回，降低 EEPROM 擦写损耗与阻塞时间。 |
| | `at24c02_status_t AT24C02_ReadByte(uint8_t addr, uint8_t *data);` | 单字节快捷读。 |
| | `at24c02_status_t AT24C02_WriteByte(uint8_t addr, uint8_t data);` | 单字节快捷写（内部走写前比对，值相同不擦写）。 |
| | `at24c02_status_t AT24C02_Erase(uint8_t addr, uint16_t len, uint8_t fill_byte);` | 按 16B 分块将指定区域填充为 `fill_byte`（如 `0xFF` 恢复出厂）。 |
| **结构化参数存取** | `at24c02_status_t AT24C02_WriteRecord(uint8_t addr, const void *data, uint16_t len);` | 在目标数据前附加 6B 头部（`Magic=0xA55A` + `len` + `CRC16-CCITT`），采用 `AT24C02_Update` 写入（占用 `len + 6` 字节）。 |
| | `at24c02_status_t AT24C02_ReadRecord(uint8_t addr, void *data, uint16_t len);` | 读出头部与负载并校验魔数、长度与 CRC16；首次上电（全 `0xFF`）或掉电写坏时返回 `AT24C02_ERR_CRC`，便于业务直接回退默认参数。 |
| **板级自检（可选）** | `at24c02_status_t AT24C02_SelfTest(uint8_t test_addr);` | 受 `AT24C02_ENABLE_SELFTEST` 宏控制：对跨页 12B 区域执行“备份原值 → 写测试序列 → 回读校验 → 恢复原值”的无损验证。 |

### 5.3 上层调用示例（预览）

```c
typedef struct {
    uint32_t baudrate;
    uint16_t device_id;
    uint8_t  mode;
    uint8_t  reserved;
} sys_param_t;

static sys_param_t g_param;

void eepromTask(void *argument)
{
    if (AT24C02_Init() == AT24C02_OK)
    {
        if (AT24C02_ReadRecord(0x00, &g_param, sizeof(g_param)) != AT24C02_OK)
        {
            /* 首次上电或校验失败，写入默认参数 */
            g_param.baudrate  = 115200U;
            g_param.device_id = 1U;
            g_param.mode      = 0U;
            (void)AT24C02_WriteRecord(0x00, &g_param, sizeof(g_param));
        }
    }

    for (;;)
    {
        osDelay(100);
    }
}
```

---

## 6. 关键边界与风险控制

1. **驱动层缺失校验的兜底**：
   - 底层 `driver_at24cxx.c` 未校验 `buf == NULL` 与 `len == 0`，且 `address + len` 存在溢出风险。应用层在加锁前统一执行：`__get_IPSR() == 0`、`buf != NULL`、`len > 0`、`((uint32_t)addr + (uint32_t)len) <= AT24C02_TOTAL_SIZE`。
2. **互斥锁与死锁防护**：
   - `AT24C02_Init()` 在调度器启动前或启动后均可调用：若在 `main()` 中调用，仅初始化硬件与句柄，待首次任务内调用（或在 `MX_FREERTOS_Init` 后）延迟确保互斥锁就绪；或在 `AT24C02_Init()` 时直接创建互斥锁（`osKernelInitialize()` 之后可创建，若在 `main()` 早于 `osKernelInitialize()` 调用则通过静态标志在任务上下文惰性补建，避免 `osMutexNew` 失败）。
   - 内部复用逻辑拆分为 `prv_read_unlocked()` / `prv_write_unlocked()`，`AT24C02_Update` / `WriteRecord` / `SelfTest` 仅在顶层加一次锁，杜绝非递归锁重入死锁。
3. **栈深控制**：
   - `AT24C02_Update`、`AT24C02_Erase`、`AT24C02_ReadRecord/WriteRecord` 的局部缓冲区严格限制在 `16 Bytes`，整条调用链栈占用预计 `< 160 Bytes`，在 1024B 的 `EEPROM_Task` 中有充足余量。
4. **后续与摄像头共享 `I2C1` 演进**：
   - 若后续启用 `FPC1` 摄像头，可将 `at24c02.c` 内部互斥锁替换为工程公共的 `I2C1` 总线互斥锁句柄，应用层 API 无需任何改动。

---

## 7. 验证计划（代码实现后执行）

1. **静态与接口检查**：核对 `at24c02.h/.c` 符号、类型、`const` 正确性、边界条件与栈帧大小；核对 `driver_at24cxx.c` 零改动。
2. **交叉编译验证**：检查 Keil 工程 `.uvprojx` 分组与头文件依赖（如本地有 `UV4.exe`/ARMCC 可执行编译检查，否则交付清晰工程配置核对项）。
3. **上板实测要点（供板级调试核对）**：
   - 逻辑分析仪/示波器确认 `PB8/PB9` 波形：器件地址 `0xA0`（写）/ `0xA1`（读），100kHz 时钟、ACK 正常；
   - 跨 8B 页边界测试（如起始地址 `0x06`，写入 12 字节跨越 Page 0/1/2）回读一致；
   - `AT24C02_Update` 重复写相同数据耗时应明显低于初次写入（跳过 6ms 页写延时）；
   - `AT24C02_ReadRecord` 掉电重启后能正常恢复参数，篡改任意 1 字节后返回 `AT24C02_ERR_CRC`。
