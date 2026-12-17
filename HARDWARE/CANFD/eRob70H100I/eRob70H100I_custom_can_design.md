# eRob70H100I 单轴自定义 CAN 协议驱动方案设计文档

> [!IMPORTANT]
> **协议路线与资料基线（已全部实测与手册双核对）**
> 1. 实物产品信息：`eRob70H100I-BS-18EN`（序列号 `07000139530`，固件 `550403170` / `18-2838x-EtherCAT-5mΩ-9700`，硬件 `1005_5_0`，出厂 `20260710`）。
> 2. 2026-12-17 上板 `FDCAN1` 1 Mbps 探测实测：
>    - 物理层：`TEC=0, REC=0, LEC=NONE, BO=0`；
>    - 标准 CANopen（`0x60A`）：`rx(CANopen=0)`，**彻底弃用 `Middlewares/CanOpenSTM32`**；
>    - 零差自定义 CAN（`0x64A` 发 `00 02`）：`0x5CA` 立即应答 `00 04 00 00 3E`，按**大端序（Big-Endian）**解析为 **`262144`**（单圈 19-bit 中点，与 eTuner 机械标零一致）。
> 3. 协议权威依据：[eRunner_User_Manual_V1.7.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/CANFD/eRob70H100I/eRunner_User_Manual_V1.7.pdf)（第 4 章、第 7 章、附录 A）与 [eRob机器人关节模组用户手册_V3.44.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/CANFD/eRob70H100I/eRob机器人关节模组用户手册_V3.44.pdf)（第 7、9、12 章）。本文档所有指令码、字节序、应答格式与错误码均已逐条核对完毕，可直接指导编码落地。

---

## 1. 设计目标与边界

基于已调通的 `FDCAN1`（1 Mbps Classic CAN，RX FIFO0 中断 + TX FIFO），在 `HARDWARE/CANFD/eRob70H100I/` 下实现 **零第三方协议栈依赖** 的轻量级零差云控自定义 CAN 单轴驱动，首阶段完成单轴绝对/相对点位控制（低速 ±10° 往返）与完整状态/故障/离线诊断。

**核心边界与约束：**
- **节点与协议定案**：目标关节 `Node-ID = 10`（`0x0A`），请求 `COB-ID = 0x64A`（`0x640 + ID`），应答 `COB-ID = 0x5CA`（`0x5C0 + ID`），索引/子索引与 32-bit 数值均采用**大端序（MSB 在前）**。
- **零重型栈依赖**：不引入 `Middlewares/CanOpenSTM32`，无动态 `calloc`，全部静态内存分配，Keil AC5 下零半主机隐患。
- **半双工串行事务与超时静默隔离**：所有应答共享同一 `0x5CA` 且不回传寄存器索引，全部读写在 `CANFD_Task` 内严格一问一答；一旦事务超时，总线立即进入静默隔离窗口（`EROB_BUS_QUIET_MS`，排空迟到帧后恢复），防止旧请求的迟到应答错配到新请求。
- **可扩展架构**：驱动按 `eRob_Axis_t` 句柄设计，总线事务层与单轴控制层解耦，后续扩至多关节只需增加实例并按 `Node-ID` 轮询。
- **硬安全底线**：上电固定等待 **≥ 8 秒启动门限（`EROB_POWERON_WAIT_MS = 8000`）** 后再发起探测、配置与使能，且上电仅监控、**绝不自动使能或转动电机**；运动中拒绝直接覆写新目标（防 `0x0015`）；内置使能后 ≥ 500 ms 抱闸保护、下使能后 ≥ 300 ms 冷却期、绝对定位前必写 `0x0087 = 0`、加减速度 ≤ 3×轮廓速度、单圈软限位约束在 `-175° ~ +175°`、日常运行禁止调用 `0x00E8` 保存参数以防磨损 Flash。

---

## 2. 硬件与工程实测基线

所有基线核自原理图 [SCH_STM32H743VIT6.pdf](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/SCH_STM32H743VIT6.pdf)（Page 3）、[fdcan.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/CORE/Src/fdcan.c)、eTuner 实测界面及 2026-12-17 上板实测日志：

| 检查项 | 实测确认状态 | 对软件设计的直接约束 |
| :--- | :--- | :--- |
| **关节型号与固件** | `eRob70H100I-BS-18EN`，固件 `550403170` (`18-2838x-EtherCAT-5mΩ-9700`)，硬件 `1005_5_0` | 带摩擦式抱闸（动作约 150 ms）；CAN 口走自定义 CAN 协议 |
| **编码器与标零状态** | 电机端 17-bit (`131072`)、负载端 **单圈 19-bit (`524288`)**、**全闭环开启**、传动比 **`101`**、正向未反转；**已标零至单圈中点 `262144`** | `1° = 1456.3556 counts`；以 `262144` 为零点时单圈安全不跨界行程为 **`-175° ~ +175°`（`7282 ~ 517006 counts`）** |
| **速度与加减速硬边界** | eRob70H100I 最大输出转速 `30 RPM = 262144 count/s`；《eRunner》7.5.1 规定**最大推荐加减速度 ≤ 3 × 轮廓速度**，《关节手册》推荐加减速时间 ≥ `0.3 s` | 驱动硬钳位：速度 ≤ `262144 count/s`，加减速度 ≤ `min(3 × vel, vel / 0.3)`；首调默认 **`3 RPM (26214 count/s)`**、加减速 **`0.5 s`（`52428 count/s²` ≤ `3 × 26214`）** |
| **FDCAN1 硬件与参数** | `PD0/PD1` → `TJA1042T/1118` + `120 Ω`；`PLL1Q=64 MHz`，Classic CAN **1.000 Mbps**（`PSC=4, TSeg1=13, TSeg2=2, SJW=2`），`RxFifo0=32`, `TxFifoQ=32`, `FDCAN1_IT0` Prio 5 | **已实测零错误通车**（`TEC=0, REC=0, LEC=NONE`）；无需修改 CubeMX FDCAN1 配置 |
| **TIM7 状态** | 1 ms 定时器已生成（Prio 6），自定义 CAN 方案不强依赖 `TIM7` | 保持空闲备用 |
| **RTOS 与按键模块** | FreeRTOS 1000 Hz Tick；`KEY_1 (PE3)` / `KEY_2 (PE4)` 在 `LED_KEY_Task` 扫描（[key.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/KEY/key.h)）；日志走 `ulog`（`USART1 115200`） | 按键回调内仅向 `CANFD_Task` 非阻塞投递命令队列，严禁在回调或 ISR 内等待 CAN 应答 |

---

## 3. 软件分层架构与文件组织

### 3.1 分层架构

```mermaid
flowchart TD
    subgraph TaskKey["LED_KEY_Task (5ms 扫描)"]
        K1["KEY_1 / KEY_2 回调"]
    end

    subgraph TaskCan["CANFD_Task (osPriorityAboveNormal1, 20ms 节拍)"]
        CmdQ["控制命令队列 (osMessageQueue, 绝对优先)"]
        Ctrl["单轴状态机 & 点位控制 (eRob70H100I.c)"]
        Xact["半双工事务引擎 (DLC=1/5 区分 + 超时静默隔离 + RTT 统计)"]
        Codec["大端编解码器 (BE16/BE32 <-> counts <-> deg/RPM)"]
    end

    subgraph ISR["FDCAN1_IT0_IRQHandler (Prio 5, 极短非阻塞)"]
        RxCB["HAL_FDCAN_RxFifo0Callback: 取帧入 s_rx_queue"]
        ErrCB["HAL_FDCAN_ErrorStatusCallback: Bus-Off 清 INIT 恢复"]
    end

    K1 -- "非阻塞投递按键指令" --> CmdQ
    CmdQ --> Ctrl
    Ctrl --> Codec
    Codec --> Xact
    Xact -- "HAL_FDCAN_AddMessageToTxFifoQ (0x64A)" --> HW["FDCAN1 (1 Mbps) <--> eRob70H100I (ID=10)"]
    HW --> RxCB
    HW --> ErrCB
    RxCB -- "s_rx_queue (0x5CA)" --> Xact
```

### 3.2 文件清单

| 文件路径 | 操作 | 职责说明 |
| :--- | :--- | :--- |
| [eRob70H100I.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/CANFD/eRob70H100I/eRob70H100I.h) | 升级 | 定义错误码、协议常量、轴配置与状态结构体、自定义 CAN 单轴控制 API |
| [eRob70H100I.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/HARDWARE/CANFD/eRob70H100I/eRob70H100I.c) | 升级 | 复用已验证的 FDCAN1 初始化/ISR/Bus-Off 恢复，实现 Read/WriteData/WriteCmd 事务引擎、定位控制流程、安全护栏与错误码译码 |
| [freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/CORE/Src/freertos.c) | 修改 | 提升 `CANFD_Task` 优先级与栈深，对接 `KEY_1`/`KEY_2` 命令队列与周期状态监控 |
| [System_Config.h](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/Application/System_Config.h) | 保持 | 已包含 `#include "eRob70H100I.h"` |
| [STM32H743VIT6_Borad_Project.uvprojx](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/MDK-ARM/STM32H743VIT6_Borad_Project.uvprojx) | 保持 | 已将 `eRob70H100I.c` 加入 `HARDWARE` 分组并配好头文件路径，**无需引入任何 `CanOpenSTM32` 文件** |

---

## 4. 零差自定义 CAN 协议规范（核自《eRunner V1.7》第 7 章与附录 A）

### 4.1 帧结构与应答判别规则

所有字段（2 字节索引、2 字节子索引、4 字节数据）均采用 **大端序（Big-Endian，高字节在前）**，请求帧 `COB-ID = 0x640 + ID`（Node 10 = **`0x64A`**），应答帧 `COB-ID = 0x5C0 + ID`（Node 10 = **`0x5CA`**）：

| 操作类型 | 请求帧格式 (`0x64A`) | 正常应答 (`0x5CA`) | 异常应答 (`0x5CA`) | 手册出处 |
| :--- | :--- | :--- | :--- | :--- |
| **读数据（无子索引）** | `2B`: `[Idx_H, Idx_L]` | **`5B`**: `[B3, B2, B1, B0, 0x3E]` | **`1B`**: `[0x80]` | 表 7-1 / 7-3 / 7-4 |
| **读数据（有子索引）** | `4B`: `[Idx_H, Idx_L, Sub_H, Sub_L]` | **`5B`**: `[B3, B2, B1, B0, 0x3E]` | **`1B`**: `[0x80]` | 表 7-2 / 7-3 / 7-4 |
| **写数据（无子索引）** | `6B`: `[Idx_H, Idx_L, B3, B2, B1, B0]` | **`1B`**: `[0x3E]` | **`5B`**: `[Err3, Err2, Err1, Err0, 0x3E]` | 表 7-5 / 7-7 / 7-8 |
| **写数据（有子索引）** | `8B`: `[Idx_H, Idx_L, Sub_H, Sub_L, B3, B2, B1, B0]` | **`1B`**: `[0x3E]` | **`5B`**: `[Err3, Err2, Err1, Err0, 0x3E]` | 表 7-6 / 7-7 / 7-8 |
| **写命令（无参数）** | `2B`: `[Idx_H, Idx_L]` | **`1B`**: `[0x3E]` | **`5B`**: `[Err3, Err2, Err1, Err0, 0x3E]` | 表 7-9 / 7-11 / 7-12 |
| **写命令（带参数）** | `6B`: `[Idx_H, Idx_L, B3, B2, B1, B0]` | **`1B`**: `[0x3E]` | **`5B`**: `[Err3, Err2, Err1, Err0, 0x3E]` | 表 7-10 / 7-11 / 7-12 |

> [!CAUTION]
> **写操作成功与异常必须严格按 `DLC` 区分**：写数据/写命令失败时，驱动器同样以 `0x3E` 结尾，但帧长为 **`5 字节`**（前 4 字节为附录 A 通信错误码），成功时帧长为 **`1 字节`**（仅 `0x3E`）。代码绝不可只判断末字节是否为 `0x3E`！

### 4.2 驱动所需核心参数与命令地址表（核自 7.5.1 & 7.5.2）

#### A. 只读监控寄存器（Read Data）

| Index (HEX) | Sub-Index (HEX) | 名称 | 单位 / 数值含义 | 发送示例 (`0x64A`) |
| :--- | :--- | :--- | :--- | :--- |
| `0x0001` | `0x0003` | Hardware Version | 硬件版本号（十进制） | `00 01 00 03` |
| `0x0001` | `0x0004` | Firmware Version | 固件版本号（十进制，本机 `550403170`） | `00 01 00 04` |
| `0x0002` | — | Actual Position | 负载端实际位置（`int32`, `count`） | `00 02` |
| `0x0005` | `0x0001` | Actual Speed | 负载端实际转速（`int32`, `count/s`） | `00 05 00 01` |
| `0x0008` | — | Actual Motor Current | 实时电机电流（`int32`, `mA`） | `00 08` |
| `0x001F` | — | Error Codes | `0`: 无故障；非 0: 设备故障码（见《CANopen/ECAT手册》7.2 节） | `00 1F` |
| `0x0020` | — | Operation State | `0`: Stop motion；`1`: In motion；`3`: Repeat stop | `00 20` |
| `0x0024` | — | DC Bus Voltage | 母线供电电压（`mV`，正常 44000~55000） | `00 24` |
| `0x0026` | — | Power Temperature | 功率级温度（`℃`） | `00 26` |
| `0x009F` | — | Load Angle | 负载端单圈角度原始值（`0 ~ 524287`） | `00 9F` |
| `0x010C` | — | **State of Achieving Target** | **`0`: Power OFF；`1`: Power ON；`2`: In motion；`3`: Wait settling；`4`: Achieve target** | `01 0C` |

#### B. 运动控制参数寄存器（Write Data / Read Data，RW）

| Index (HEX) | 名称 | 单位 / 有效值 | 关键约束 |
| :--- | :--- | :--- | :--- |
| `0x004E` | Operation Mode | `1`: Torque；`2`: Velocity；**`3`: Position control** | 定位控制固定写 `3` |
| `0x0052` | Position Limit (MIN) | `int32`, `count` | 单圈最小软限位（可设 `7282` = `-175°`） |
| `0x0053` | Position Limit (MAX) | `int32`, `count` | 单圈最大软限位（可设 `517006` = `+175°`） |
| `0x0086` | **Target Absolute Position** | `int32`, `count` | 绝对目标位置；**写之前须先将 `0x0087` 清 `0`** |
| `0x0087` | **Relative Position** | `int32`, `count` | 相对位移量；做绝对定位时固定写 `0` |
| `0x0088` | Profile Acceleration | `uint32`, `count/s²` | **上限 ≤ 3 × `0x008A` 轮廓速度** |
| `0x0089` | Profile Deceleration | `uint32`, `count/s²` | **上限 ≤ 3 × `0x008A` 轮廓速度** |
| `0x008A` | Profile Speed | `uint32`, `count/s` | 不超 `262144 count/s`（30 RPM）；首调默认 `26214`（3 RPM） |
| `0x008D` | Motion Mode | `0`: Move continuous；**`1`: Target position**；`2`: Repetitive | 点位控制固定写 `1`；切模式前若在运动需先发 `0x0084` 停机 |
| `0x0109` | Positioning Completion Threshold | `uint32`, `count` | 位置到达判定窗口 |
| `0x010A` | Judgment Time of Positioning | `uint32`, `ms` | 位置到达判定保持时间 |

#### C. 执行命令地址（Write Command，7.5.2）

| Index (HEX) | 名称 | 请求报文 (`0x64A`) | 说明 |
| :--- | :--- | :--- | :--- |
| `0x0100` | **Enable / Disable Motor** | 使能：`01 00 00 00 00 01` (6B)<br>失能：`01 00 00 00 00 00` (6B) | `1`: 上使能并自动松抱闸（需等 ≥ 500 ms 再动）<br>`0`: 下使能并自动抱闸（冷却 ≥ 300 ms 再使能） |
| `0x0083` | **Start Motion** | `00 83` (2B) | 按设定轮廓参数启动目标点运动 |
| `0x0084` | **Stop Motion** | `00 84` (2B) | 按设定减速度 `0x0089` 平稳减速停机 |
| `0x00E8` | Save Parameters | `00 E8` (2B) | 写后须等 ≥ 3 s 勿断电；**日常控制严禁调用** |
| `0x014F` | Disengage Brake | `01 4F` (2B) | 非使能强制松闸（仅紧急维修用，常规控制不开放给按键） |

### 4.3 附录 A 通信协议异常码（写返回 5B `<ErrCode> 3E`）

| Error Code (HEX) | 含义 | 驱动处理策略 |
| :--- | :--- | :--- |
| `0x0015` | 运动中禁止修改该参数/调用该函数 | 拒绝并打印日志，提示先 `Stop (0x0084)` |
| `0x0016` | 使能状态下禁止修改该参数/调用该函数 | 拒绝并打印日志，提示先 `Disable (0x0100=0)` |
| `0x001F` | 上电换向尚未完成，禁止上使能 | 启动默认已硬等 ≥ 8 s；若关节晚于 MCU 上电仍返回此码，拒绝使能并提示等关节自身上电满 8 s 后重试 |
| `0x0027` | 电机处于 OFF 态，无法启动运动 | 检查使能态与 `0x001F` 设备报错，禁止发 `0x0083` |
| `0x0030` | 无效的运行模式值（如 `-1`） | 重新配置 `0x004E = 3` 与 `0x008D = 1` |
| `0x0032` / `0x0033` | 命令缺少参数 / 命令不应带参数 | 报文帧长错误，记录协议错误日志 |
| `0x0056` | 内部继电器未吸合，禁止上使能 | 同 `0x001F`，提示等待关节上电满 8 s 完成后重试 |
| `0x014A` | 未启用抱闸控制 | 检查 eTuner 抱闸配置 |

---

## 5. `eRob70H100I` 驱动核心机制设计

### 5.1 半双工事务引擎（严格按表 7-1 ~ 7-12 校验）

```mermaid
sequenceDiagram
    participant Caller as eRob_Axis* API (CANFD_Task)
    participant Xact as prv_read / prv_write
    participant Q as s_rx_queue (24 帧)
    participant CAN as FDCAN1 <--> eRob (ID=10)

    Note over Caller,CAN: 场景 1: Read Data (2B 无子索引 / 4B 带子索引)
    Caller->>Xact: eRob_ReadReg(idx, sub, &val)
    Xact->>Q: 清空队列中残留旧帧
    Xact->>CAN: 发送 0x64A (2B/4B)
    CAN-->>Q: 0x5CA 入队
    Q-->>Xact: 取出并匹配 std_id == 0x5CA (timeout=20ms)
    alt DLC == 5 && data[4] == 0x3E
        Xact-->>Caller: EROB_OK + 大端解析 int32 val + 更新 RTT 统计
    else DLC == 1 && data[0] == 0x80
        Xact-->>Caller: EROB_ERR_READ_ABNORMAL
    else 超时
        Xact->>Q: 触发总线静默隔离 (EROB_BUS_QUIET_MS=50ms)，禁止新事务并丢弃迟到帧
        Xact-->>Caller: EROB_ERR_TIMEOUT
    end

    Note over Caller,CAN: 场景 2: Write Data (6B/8B) / Write Command (2B/6B)
    Caller->>Xact: eRob_WriteReg / eRob_WriteCmd(...)
    Xact->>Q: 检查静默隔离窗已结束并清空残留旧帧
    Xact->>CAN: 发送 0x64A
    CAN-->>Q: 0x5CA 入队
    Q-->>Xact: 取出并匹配 std_id == 0x5CA (timeout=20ms)
    alt DLC == 1 && data[0] == 0x3E
        Xact-->>Caller: EROB_OK + 更新 RTT 统计
    else DLC == 5 && data[4] == 0x3E
        Xact-->>Caller: EROB_ERR_PROTO_NAK (记录大端 Appendix A 错误码)
    else 超时
        Xact->>Q: 触发总线静默隔离 (EROB_BUS_QUIET_MS=50ms)
        Xact-->>Caller: EROB_ERR_TIMEOUT
    end
```

**防串包与超时隔离规则：**
- **超时静默隔离窗（解决迟到应答错配）**：应答 `0x5CA` 不携带请求索引，发前清队列无法拦住“上次超时后、下次发出后才到达”的迟到应答。因此一旦任意事务超时，总线立即置位隔离截止时间戳 `bus_quiet_until_ms = now + EROB_BUS_QUIET_MS`（初始保守值 **`50 ms`**，阶段 1 实测正常 RTT 最大值 `RTT_max` 后按 `≥ 3 × RTT_max` 校准，单次超时 `EROB_XACT_TIMEOUT_MS` 设为 **`20 ms`**）：
  1. 隔离期内拒绝发起任何常规新事务（直接返回 `EROB_ERR_BUS_QUIET`，不阻塞等待），同时持续排空丢弃 `s_rx_queue` 中迟到的 `0x5CA` 帧并累计 `late_rx_cnt`；
  2. 静默窗期满并确认队列已空后，才解除隔离允许下一事务；
  3. 仅紧急停机 `CMD_EMERGENCY_STOP`（`0x0084` / `0x0100=0`）允许在排空当前队列后立即直发，保障急停零延迟。
- **RTT 实测统计**：每次成功事务通过 `DWT->CYCCNT` 或毫秒/微秒计时记录 `rtt_min_us / rtt_avg_us / rtt_max_us`，在阶段 1 日志输出，作为超时与静默窗参数的客观校准依据。
- **无内联阻塞重试 + 离线退避**：周期监控读超时**不做内联阻塞重试**，当次立即短路中止本轮剩余监控读并进入静默隔离，累加 `comm_fail_cnt`；连续 `5` 次超时切入 `EROB_STATE_OFFLINE` 后自动降频为每 **`500 ms`** 发 1 帧轻探针（读 `0x0002`）检测恢复，恢复后退回 `DISABLED` 态（不自动恢复运动）。

### 5.2 标准绝对点位控制流程（对齐《eRunner》7.4.1 与附录 A）

1. **上电启动硬等待与单轴初始化 `eRob_AxisInit()`（保持未使能）**：
   - **固定 ≥ 8 秒启动门限**：遵循附录 A（`0x001F` / `0x0056`）建议，系统上电后固定静默等待 **`EROB_POWERON_WAIT_MS = 8000 ms`**（期间处于 `EROB_STATE_BOOT_WAIT`，不发送任何探测/配置/使能指令）；
   - 满 8 秒后执行只读快照：读 `0x0001:0004`（固件版本）、`0x0002`（实际位置）、`0x001F`（设备错误码）、`0x0024`（母线电压）、`0x010C`（目标状态）；
   - 若当前仍使能（`0x010C != 0`），先发 `0x0084`（Stop）+ `0x0100 = 0`（Disable）确保处于安全起点；
   - 写 `0x004E = 3`（位置控制）、`0x008D = 1`（目标位置模式）；
   - 写默认轮廓参数：`0x008A = 26214`（3 RPM）、`0x0088 = 52428`（0.5 s 加速）、`0x0089 = 52428`（0.5 s 减速）；
   - 写 `0x0087 = 0`（清相对位移寄存器），同步 `target_counts = actual_counts`（约 `262144`）。
2. **安全上使能 `eRob_AxisEnable()`**：
   - 检查已过 8 秒启动门限且未处于下使能 300 ms 冷却期；检查 `0x001F == 0`（有故障拒绝使能）且母线电压 `0x0024` 在 `44000 ~ 55000 mV` 正常范围；
   - 发送 `0x0100 = 1`（若关节比 STM32 晚通电仍返回 `0x001F`/`0x0056`，记录错误并提示等待关节自身上电满 8 秒）；
   - 记录 `enable_tick_ms = osKernelGetTickCount()`，切入 `EROB_STATE_ENABLING_WAIT`，**500 ms 内拒绝一切运动指令**（等摩擦抱闸完全松开）；满 500 ms 且 `0x010C == 1` 后切入 `EROB_STATE_ENABLED_IDLE`。
3. **绝对/相对点位移动 `eRob_AxisMoveAbsDeg()` / `eRob_AxisMoveRelDeg()`（严格规避 `0x0015`）**：
   - **运动中禁止直接改目标**：仅当 `state == EROB_STATE_ENABLED_IDLE`（即 `0x010C == 1` 或 `4`，且 `0x0020 == 0` 确认实际静止、无故障）时允许下发新目标；若当前处于 `EROB_STATE_MOVING`，**直接拒绝并返回 `EROB_ERR_BUSY`**（严禁在运动中写 `0x0087` / `0x0086`，否则驱动器返回附录 A `0x0015`）；
   - 若上层确需中途变更目标，必须显式执行两步流程：先调用 `eRob_AxisStop()`（发 `0x0084`）→ 等待 `eRob_AxisPoll()` 读到 `0x010C` / `0x0020` 实际停止并回到 `EROB_STATE_ENABLED_IDLE` → 再调用 `eRob_AxisMoveAbsDeg()` 下发新目标并 `0x0083` 启动；
   - 将目标角度换算为绝对 `target_counts`（相对移动在驱动层换算 `target = actual + delta`），**强制校验 `7282 <= target_counts <= 517006`**（单圈 `±175°` 软限位），越界直接返回 `EROB_ERR_SOFT_LIMIT`；
   - 严格按 7.4.1 顺序下发：
     1. 写 `0x0087 = 0`（清相对位置，防叠加）；
     2. 写 `0x0086 = target_counts`（大端 int32 目标绝对位置）；
     3. 发 `0x0083`（Start Motion）；
   - 状态切入 `EROB_STATE_MOVING`，周期轮询 `0x010C` 与 `0x0020`：当 `0x010C == 4`（Achieve target）或 `0x010C == 1 && 0x0020 == 0` 时判定停止/到位，切回 `EROB_STATE_ENABLED_IDLE`。
4. **停机与下使能**：
   - `eRob_AxisStop()`：发送 `0x0084`（按 `0x0089` 减速平稳停机）；
   - `eRob_AxisDisable()`：先发 `0x0084` 再发 `0x0100 = 0`（抱闸闭合），记录 `disable_tick_ms` 启动 **300 ms 防重入冷却期**。

### 5.3 核心数据结构与对外 API（`eRob70H100I.h`）

```c
typedef enum {
    EROB_OK = 0,
    EROB_ERR_PARAM,
    EROB_ERR_NOT_INIT,
    EROB_ERR_HAL,
    EROB_ERR_TIMEOUT,          /* 等待 0x5CA 应答超时（已触发总线静默隔离） */
    EROB_ERR_BUS_QUIET,        /* 总线处于超时静默隔离窗内，暂拒常规事务 */
    EROB_ERR_READ_ABNORMAL,    /* 读操作返回 0x80 */
    EROB_ERR_PROTO_NAK,        /* 写操作返回 5B 异常码，具体码见 last_comm_err (Appendix A) */
    EROB_ERR_OFFLINE,          /* 连续 5 次通信超时离线 */
    EROB_ERR_DEVICE_FAULT,     /* 0x001F 非 0 设备报错 */
    EROB_ERR_COOLDOWN,         /* 8s 启动等待 / 500ms 抱闸期 / 300ms 下使能冷却期 */
    EROB_ERR_BUSY,             /* 电机运动中，拒绝直接覆写目标（防 0x0015） */
    EROB_ERR_SOFT_LIMIT        /* 目标位置超出单圈安全软限位 [-175°, +175°] */
} eRob_Status_t;

typedef enum {
    EROB_STATE_BOOT_WAIT = 0,  /* 上电 8 秒静默门限等待态 */
    EROB_STATE_OFFLINE,        /* 连续通信超时离线，500ms 降频轻探针 */
    EROB_STATE_DISABLED,       /* 在线未使能 (0x010C == 0) */
    EROB_STATE_ENABLING_WAIT,  /* 已使能，处于 500ms 抱闸打开等待期 */
    EROB_STATE_ENABLED_IDLE,   /* 已使能静止就绪 (0x010C == 1 或 4, 0x0020 == 0) */
    EROB_STATE_MOVING,         /* 运动中 (0x010C == 2 或 3) */
    EROB_STATE_FAULT           /* 0x001F != 0 设备故障 */
} eRob_State_t;
```

- **总线与原始读写**：`eRob_BusInit()`、`eRob_ReadReg()`、`eRob_ReadSubReg()`、`eRob_WriteReg()`、`eRob_WriteCmd()`
- **单轴生命周期与控制**：
  - `eRob_AxisInit(eRob_Axis_t *axis, const eRob_AxisConfig_t *cfg)`
  - `eRob_AxisPoll(eRob_Axis_t *axis)`（周期轮询 `0x0002` 位置、`0x010C` 状态、`0x001F` 故障码，降频轮询 `0x0005:01` 速度、`0x0008` 电流、`0x0024` 电压、`0x0026` 温度）
  - `eRob_AxisEnable()` / `eRob_AxisDisable()` / `eRob_AxisStop()`
  - `eRob_AxisSetProfile(axis, rpm, acc_time_s, dec_time_s)`（自动钳位 `rpm <= 30`、`acc/dec <= 3 * vel`、`time >= 0.3 s`）
  - `eRob_AxisMoveAbsDeg(axis, deg_from_zero)` / `eRob_AxisMoveRelDeg(axis, delta_deg)`
  - `eRob_AxisLogDiag(axis)`（打印完整诊断快照：固件版本、电压、温度、电流、位置、速度、`0x010C`、`0x001F` 与最近通信错误码）

---

## 6. FreeRTOS 任务与板载按键调试方案

### 6.1 任务调度与离线/超时确定性设计
- `CANFD_Task`（[freertos.c](file:///e:/0001_LCWork/project_STM32/STM32H743VIT6_Borad_Project/CORE/Src/freertos.c#L87-L92)）：
  - 优先级：`osPriorityAboveNormal1`；栈深：`1024 * 4`（4 KB）；
  - 基准节拍：`20 ms`（`osDelayUntil`；若单轮因超时发生阻塞导致超时，自动重同步 `next_tick = osKernelGetTickCount() + 20`，防止补偿追赶连发）。
- **分态调度预算（避免离线/超时阻塞 180 ms 拖慢按键响应）**：
  1. **命令队列绝对优先**：每轮周期先消费 `s_cmd_queue`（急停 `CMD_EMERGENCY_STOP` 无视静默窗优先执行）；
  2. **正常在线态（`DISABLED` / `ENABLED_*` / `MOVING`）**：单轮读核心 3 项（`0x0002`、`0x010C`、`0x001F`，另按每 5 轮分时读 1 项低频诊断 `0x0005:01`/`0x0008`/`0x0024`/`0x0026`），正常总耗时 `< 2 ms`；**一旦本轮任一读帧超时（20 ms），不做重试，立刻短路中止本轮剩余监控读并进入 50 ms 静默隔离窗**，单轮最坏阻塞严格封顶在 `20 ms`；
  3. **静默隔离态（`now < bus_quiet_until_ms`）**：跳过监控发帧，仅排空丢弃迟到 `0x5CA` 帧并正常响应按键队列；
  4. **离线退避态（`EROB_STATE_OFFLINE`）**：停止 20 ms 高频读轮询，改为每 **`500 ms`** 仅发 1 帧轻探针（读 `0x0002`，单次超时 20 ms），其余 480 ms 维持 20 ms 节拍零阻塞响应按键；
  5. **启动门限态（`EROB_STATE_BOOT_WAIT`）**：上电前 8 秒仅响应串口倒计时日志与按键提示，满 8 秒后执行 `eRob_AxisInit()`。
- 串口 `ulog` 每 500 ms 及状态跃迁/按键操作/故障时打印精炼摘要：
  `[eRob10] st=EN_IDLE tgt=4 pos=262144(+0.00deg) vel=0 cur=45mA err=0x0000 rtt(max)=850us`

### 6.2 `KEY_1` / `KEY_2` 安全联调映射

`LED_KEY_Task` 中的按键回调仅调用 `osMessageQueuePut(s_cmd_queue, &cmd, 0, 0)`（零阻塞），由 `CANFD_Task` 串行消费：

| 按键与动作 | 投递命令 | 执行行为与安全保护 |
| :--- | :--- | :--- |
| **`KEY_1` 单击** | `CMD_TOGGLE_ENABLE` | 未使能 → 检查 `0x001F==0` 与电压后发 `0x0100=1` 上使能，进 500 ms 抱闸等待；<br>已使能 → 发 `0x0084` + `0x0100=0` 下使能，进 300 ms 冷却期 |
| **`KEY_1` 长按** | `CMD_DIAG_AND_SAFE_RESET` | 发 `0x0084` 停机 + `0x0100=0` 下使能，并读取打印完整诊断快照（`0x0024` 母线电压、`0x0026` 温度、`0x0008` 电流、`0x001F` 错误码、`0x010C` 状态，便于排障；注：手册自定义 CAN 无单独清错指令，严重硬件故障须排障后重新上电） |
| **`KEY_2` 单击** | `CMD_STEP_TOGGLE_10DEG` | 仅当 `EROB_STATE_ENABLED_IDLE`（已过 500 ms 抱闸期、无故障）时允许：<br>第 1 次按走 **`+10°`**（目标 `262144 + 14564 = 276708`，3 RPM / 0.5 s）；第 2 次按回 **`0°`**（`262144`），交替往返；未就绪或超限直接 `ULOG_WARNING` 拦截 |
| **`KEY_2` 长按** | `CMD_EMERGENCY_STOP` | 立即发 `0x0084` 停机并 `0x0100=0` 下使能 |

---

## 7. 分阶段上板验收检查表

1. **阶段 1 — 8 秒启动门限、只读监控与 RTT 实测校准（不上使能）**：下载运行，确认前 8 秒处于 `BOOT_WAIT` 不发任何控制帧；满 8 秒后自动完成初始化并读出 `Firmware=550403170`、`Vbus≈48000mV`、`pos=262144 (+0.00deg)`、`0x010C=0 (Power OFF)`、`0x001F=0`、`TEC=0`；**实测并记录正常应答 `RTT (min/avg/max)`**，校验 `EROB_XACT_TIMEOUT_MS (20 ms)` 与 `EROB_BUS_QUIET_MS (50 ms ≥ 3×RTT_max)` 裕量充足。
2. **阶段 2 — 静止使能与抱闸/冷却时序验证**：单击 `KEY_1`，听抱闸吸合声，观察 `0x010C` 由 `0` 变 `1`，状态经 `ENABLING_WAIT (500ms) → ENABLED_IDLE` 且 500 ms 内关节稳锁 `262144` 无抖动；再次单击 `KEY_1` 抱闸下使能，300 ms 内连按验证被 `EROB_ERR_COOLDOWN` 拦截。
3. **阶段 3 — 低速 ±10° 点位闭环与运动中防重入验证**：使能稳定后单击 `KEY_2`，观察关节以 3 RPM 平顺转至 `+10°`（`~276708 counts`）；**运动途中再次单击 `KEY_2` 验证被 `EROB_ERR_BUSY` 安全拒绝（不触发 `0x0015`）**；到位后（`0x010C == 4`）再次单击精确回零 `262144 (+0.00deg)`。
4. **阶段 4 — 急停、超限、离线退避与静默隔离验证**：运动中途长按 `KEY_2` 验证立即发 `0x0084` 停机并下使能；长按 `KEY_1` 验证完整诊断打印；拔掉 CAN 线验证首帧超时即短路切入 50 ms 静默隔离、连续 5 次超时进入 `OFFLINE` 500 ms 退避探测且按键仍即时响应无卡顿；插回后恢复只读监控且不自动重使能、`late_rx_cnt` 无数据错配。
