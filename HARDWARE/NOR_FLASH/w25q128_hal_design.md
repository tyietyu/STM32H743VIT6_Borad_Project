# W25Q128 QSPI NOR Flash HAL 层应用代码方案设计文档

## 1. 设计目标与边界

基于工程已有第三方底层驱动 [driver_w25qxx.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/NOR_FLASH/driver_w25qxx.h) / [driver_w25qxx.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/NOR_FLASH/driver_w25qxx.c)（LibDriver v1.0.0），在 `HARDWARE/NOR_FLASH/` 目录下提供面向 STM32H743 QUADSPI HAL 与 FreeRTOS（CMSIS-RTOS V2）的 W25Q128 应用层封装。

**核心约束：**
- **零侵入底层驱动**：不修改 `driver_w25qxx.h/.c`，保留底层独立升级能力；通过应用层补齐其缺失的空指针/越界/对齐校验、RTOS 互斥锁保护，以及 `w25qxx_deinit()` 未清零 `handle->inited` 的遗漏。
- **修补现有 `quadspi.c` 硬件配置缺陷**：同步修正 CubeMX 默认占位参数（`FlashSize=1`、`Prescaler=255`、`CS_HIGH_TIME=1_CYCLE`、`GPIO_SPEED_FREQ_LOW` 等）以可靠驱动 16MB 60MHz QSPI Flash。
- **全型号兼容 + 四线高速**：默认采用 `W25Q128_USE_QPI_MODE = 0`（Quad SPI：1-4-4 读 `0xEB` / 1-1-4 写 `0x32`）并主动易失置位 `QE=1`，兼容 `W25Q128JV-IQ` / `JV-IM` / `FV` 全型号；保留 `W25Q128_USE_QPI_MODE = 1` 编译期宏一键切换全四线 QPI。
- **范围边界（仅间接模式）**：本次仅提供间接读写与擦除存储接口，**暂不引入 `0x90000000` Memory-Mapped XIP 模式**（如需挂载字库/图片等 XIP 场景后续单独扩展并配套 MPU 配置）。
- **确定性内存与 RTOS 友好**：`w25qxx_handle_t`（约 4.4KB，含 4KB 扇区缓冲）静态分配在 AXI SRAM，擦除等待期通过 `osDelay` 让出 CPU，严控栈深适配 `NORFLASH_Task`（1024B 栈）。

---

## 2. 硬件与工程基线核对

所有参数核自原理图 [SCH_STM32H743VIT6.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/SCH_STM32H743VIT6.pdf)（Page 1「QSPI NOR-Flash」）、[quadspi.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/quadspi.c)、[STM32H743VIT6_Borad_Project.ioc](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/STM32H743VIT6_Borad_Project.ioc) 及 [freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/freertos.c)：

### 2.1 原理图引脚映射

| `U3` (W25Q128) 引脚 | 原理图网络 | MCU 引脚与复用 | 电气说明与软件约束 |
| :--- | :--- | :--- | :--- |
| Pin 1 `CS#` | `PB10-QSPI-NCS` | `PB10` (`AF9_QUADSPI`, Bank1 NCS) | 独立片选，`QUADSPI` 专用于 `U3` |
| Pin 2 `SO/IO1` | `PD12-QSPI-IO1` | `PD12` (`AF9_QUADSPI`, BK1_IO1) | 四线数据线 IO1 |
| Pin 3 `WP#/IO2` | `PE2-QSPI-IO2` | `PE2` (`AF9_QUADSPI`, BK1_IO2) | 无外部上拉；四线传输前须置位 Status2 `QE=1` |
| Pin 5 `SI/IO0` | `PD11-QSPI-IO0` | `PD11` (`AF9_QUADSPI`, BK1_IO0) | 四线数据线 IO0 |
| Pin 6 `SCLK` | `PB2-QSPI-CLK` | `PB2` (`AF9_QUADSPI`, CLK) | 时钟源 `D1HCLK = 240 MHz` |
| Pin 7 `HOLD#/IO3` | `PD13-QSPI-IO3` | `PD13` (`AF9_QUADSPI`, BK1_IO3) | 无 `NRST` 联动；初始化前先发 4 线 `0xFF` 清除软复位残留 QPI 状态 |
| Pin 8 `VCC` / Pin 4 `VSS` | `VCC` (3.3V) / `GND` | `C24=100nF` + `C25=10uF` 去耦 | 容量 `16MB`（`0x000000 ~ 0xFFFFFF`），3-Byte 地址模式全覆盖 |

### 2.2 `quadspi.c` 与 `.ioc` 修正配置

| 配置项 | 原默认值 | 修正值 | 依据 |
| :--- | :--- | :--- | :--- |
| `FlashSize` | `1`（4B） | **`23`**（16MB） | $2^{23+1} = 16\text{ MB}$ |
| `ClockPrescaler` | `255`（937.5kHz） | **`3`**（60MHz） | `240MHz / (3 + 1) = 60MHz` |
| `ChipSelectHighTime` | `QSPI_CS_HIGH_TIME_1_CYCLE` | **`QSPI_CS_HIGH_TIME_4_CYCLE`** | 60MHz 下 `66.7ns ≥ 50ns`（满足 $t_{SHSL2}$） |
| `SampleShifting` | `QSPI_SAMPLE_SHIFTING_NONE` | **`QSPI_SAMPLE_SHIFTING_HALFCYCLE`** | STM32H7 高频 SDR 采样补偿 |
| `FifoThreshold` | `1` | **`4`** | 匹配 32 位总线门槛 |
| QSPI 6 根引脚速度 | `GPIO_SPEED_FREQ_LOW` | **`GPIO_SPEED_FREQ_VERY_HIGH`** | 满足 60MHz 信号边沿完整性 |

---

## 3. 软件分层与 HAL 回调适配

```mermaid
flowchart TD
    App["业务任务 (NORFLASH_Task / 文件系统 / 参数存储)"] --> API["W25Q128 应用接口层 (w25q128.h/.c)"]
    API --> Guard["并发与边界保护 (ISR 拦截 / 范围与对齐校验 / osMutex 事务锁)"]
    Guard --> Drv["LibDriver 核心驱动层 (driver_w25qxx.c - 零修改)"]
    Drv --> Port["HAL 回调适配层 (w25q128.c 内部 static 回调)"]
    Port --> QSPI["STM32H7 HAL QUADSPI (hqspi: 60MHz, FlashSize=23)"]
    Port --> Time["时基适配 (delay_ms -> osDelay/HAL_Delay; delay_us -> DWT->CYCCNT)"]
    Port --> Log["日志适配 (debug_print -> ulog_vmessage)"]
```

- **`spi_qspi_init`**：检查 `hqspi` 状态、解锁并启振 Cortex-M7 `DWT->CYCCNT`（写入 `DWT->LAR = 0xC5ACCE55U`）、发送 4 线 `0xFF` 退出可能残留的 QPI 状态。
- **`spi_qspi_write_read`**：精确映射指令/地址/交替字节/Dummy/数据的 0/1/2/4 线宽与 8/16/24/32 位长度，拦截非法全双工调用，按传输长度动态放大超时并在 HAL 失败时自动 `HAL_QSPI_Abort()` 恢复外设。
- **`delay_ms` / `delay_us`**：毫秒延时自适应 `osDelay` / `HAL_Delay`；微秒延时优先走 `DWT->CYCCNT`（≥ 1000us 部分先让出 CPU），无 DWT 时自动降级至校准忙等。
- **`debug_print`**：默认对接 `ulog_vmessage(ULOG_DEBUG_LEVEL, ...)`。

---

## 4. 对外 API 规格（`HARDWARE/NOR_FLASH/w25q128.h`）

| 分类 | 函数原型 | 职责说明 |
| :--- | :--- | :--- |
| **生命周期与识别** | `W25Q128_Init` / `W25Q128_DeInit` | 幂等初始化（校验 `0xEF17` + 易失置位 `QE=1`）与低功耗反初始化 |
| | `W25Q128_ReadJedecId` / `W25Q128_ReadUniqueId` / `W25Q128_GetInfo` | 读取 JEDEC ID、64-bit 唯一序列号及驱动元信息 |
| **数据读写** | `W25Q128_Read(addr, buf, len)` | 任意地址/长度连续读（Quad SPI 下走 `0xEB` 1-4-4 四线快读） |
| | `W25Q128_Write(addr, buf, len)` | 任意地址安全写（底层自动 4KB 读-改-擦-写） |
| | `W25Q128_WriteNoErase(addr, buf, len)` | 256B 页对齐不擦除高速写（Quad SPI 下走 `0x32` 1-1-4 四线页编程） |
| **擦除控制** | `W25Q128_EraseSector4K` / `EraseBlock32K` / `EraseBlock64K` | 按 4KB / 32KB / 64KB 严格对齐擦除 |
| | `W25Q128_EraseRange(addr, len)` / `W25Q128_EraseChip()` | 4KB 对齐区间贪心块擦除 / 整片擦除 |
| **电源与自检** | `W25Q128_PowerDown` / `W25Q128_WakeUp` / `W25Q128_SelfTest` | 深度掉电唤醒及 512B 跨页擦写回读自检 |

---

## 5. 任务启动接入与工程集成

- **`norflashTask()` 启动行为**（[freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Core/Src/freertos.c)）：沿用 `eepromTask()` 风格，开机仅调用 `W25Q128_Init()`，成功后读取并通过 `ULOG_INFO` 打印 3 字节 JEDEC ID（`W25Q128 init ok, JEDEC=0x...`）与 8 字节 Unique ID（`W25Q128 UID=...`），失败时输出 `ULOG_ERROR`；**不在开机路径自动执行破坏性 `W25Q128_SelfTest()`**，避免每次上电产生额外擦写损耗。
- **工程与头文件接入**：
  - [System_Config.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Application/System_Config.h) 引入 `#include "w25q128.h"`；
  - [STM32H743VIT6_Borad_Project.uvprojx](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/MDK-ARM/STM32H743VIT6_Borad_Project.uvprojx) 的 `HARDWARE` 分组加入 `driver_w25qxx.c` 与 `w25q128.c`。

---

## 6. 上板实测核对项

1. 上电与连续多次按 MCU `NRST` 软复位，串口稳定打印 `W25Q128 init ok` 及有效 JEDEC ID（`0xEF 0x4018` 或 `0xEF 0x7018`）与 8 字节 Unique ID。
2. 对尾扇区 `0x00FFF000` 调用 `W25Q128_SelfTest(0x00FFF000)` 返回 `W25Q128_OK`；对业务扇区执行 `W25Q128_Write` 局部覆盖写入并回读校验一致。
3. 示波器/逻辑分析仪确认 `PB2`（CLK）为 `60MHz`、波形边沿清晰，读数据阶段 `IO0~IO3` 四线并发活动。
