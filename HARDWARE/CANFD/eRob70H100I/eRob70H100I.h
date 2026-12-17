/**
 * @file    eRob70H100I.h
 * @brief   eRob70H100I 单轴零差云控自定义 CAN 协议驱动接口
 * @note    1. 物理层: FDCAN1 Classic CAN 1 Mbps, 请求 0x640+ID, 应答 0x5C0+ID, 大端序
 *          2. 零第三方协议栈依赖, 全静态内存分配, 严格半双工一问一答 + 超时静默隔离
 *          3. 安全底线: 上电 8s 启动门限、使能 500ms 抱闸期、下使能 300ms 冷却期、
 *             单圈软限位 [-175°, +175°]、运动中禁止覆写目标 (防 0x0015)
 */

#ifndef EROB70H100I_H
#define EROB70H100I_H

#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= 节点与物理常量 ============================= */

/** 默认从站 CAN Node-ID (实测为 10 / 0x0A) */
#define EROB_DEFAULT_NODE_ID            (10U)
#define EROB_NODE_ID_MIN                (1U)
#define EROB_NODE_ID_MAX                (127U)

/** 零差自定义 CAN COB-ID 基址 */
#define EROB_COB_ID_TX_BASE             (0x640U)
#define EROB_COB_ID_RX_BASE             (0x5C0U)

/** 自定义 CAN 应答特征字节 */
#define EROB_RESP_OK_BYTE               (0x3EU)
#define EROB_RESP_READ_ERR_BYTE         (0x80U)

/** 负载端单圈编码器分辨率 (19-bit) 与标零中点 */
#define EROB_ENCODER_CPR                (524288U)
#define EROB_ZERO_POS_COUNTS            (262144)

/** 单圈安全软限位: -175° ~ +175° (以 262144 为零点) */
#define EROB_SOFT_LIMIT_DEG             (175.0f)
#define EROB_SOFT_LIMIT_MIN_COUNTS      (7282)
#define EROB_SOFT_LIMIT_MAX_COUNTS      (517006)

/** 速度与加减速硬边界 (eRob70H100I 最大 30 RPM = 262144 count/s) */
#define EROB_MAX_SPEED_RPM              (30.0f)
#define EROB_MAX_SPEED_CPS              (262144U)
#define EROB_MIN_ACC_DEC_TIME_S         (0.3f)
#define EROB_MAX_ACC_VEL_RATIO          (3U)

/** 默认轮廓参数 : 15 RPM (131072 count/s), 加减速 0.5s (262144 count/s^2) */
#define EROB_DEFAULT_SPEED_RPM          (15.0f)
#define EROB_DEFAULT_ACC_TIME_S         (0.5f)
#define EROB_DEFAULT_DEC_TIME_S         (0.5f)
#define EROB_DEFAULT_SPEED_CPS          (131072U)
#define EROB_DEFAULT_ACC_CPS2           (262144U)
#define EROB_DEFAULT_DEC_CPS2           (262144U)

/** 母线电压正常安全范围 (mV) */
#define EROB_VBUS_MIN_MV                (44000)
#define EROB_VBUS_MAX_MV                (55000)

/* ============================= 时序与保护常数 ============================= */

#define EROB_POWERON_WAIT_MS            (8000U)  /* 上电固定启动门限 (ms) */
#define EROB_BRAKE_RELEASE_WAIT_MS      (500U)   /* 上使能后摩擦抱闸释放等待期 (ms) */
#define EROB_DISABLE_COOLDOWN_MS        (300U)   /* 下使能后防重入冷却期 (ms) */
#define EROB_XACT_TIMEOUT_MS            (20U)    /* 单次半双工事务超时 (ms) */
#define EROB_BUS_QUIET_MS               (50U)    /* 事务超时后的总线静默隔离窗 (ms) */
#define EROB_OFFLINE_FAIL_THRESHOLD     (5U)     /* 连续超时判定离线阈值 */
#define EROB_OFFLINE_PROBE_MS           (500U)   /* 离线退避轻探针周期 (ms) */
#define EROB_LOW_FREQ_POLL_DIV          (5U)     /* 低频诊断分时轮询分频 */

/* ============================= 自定义 CAN 寄存器与命令索引 ============================= */

/* 只读监控寄存器 (Read Data) */
#define EROB_REG_VERSION                (0x0001U)
#define EROB_SUB_HW_VERSION             (0x0003U)
#define EROB_SUB_FW_VERSION             (0x0004U)
#define EROB_REG_ACTUAL_POS             (0x0002U)
#define EROB_REG_ACTUAL_SPEED           (0x0005U)
#define EROB_SUB_ACTUAL_SPEED_LOAD      (0x0001U)
#define EROB_REG_ACTUAL_CURRENT         (0x0008U)
#define EROB_REG_ERROR_CODE             (0x001FU)
#define EROB_REG_OP_STATE               (0x0020U)
#define EROB_REG_DC_BUS_VOLTAGE         (0x0024U)
#define EROB_REG_POWER_TEMP             (0x0026U)
#define EROB_REG_LOAD_ANGLE             (0x009FU)
#define EROB_REG_TARGET_STATE           (0x010CU)

/* 运动控制参数寄存器 (Read / Write Data) */
#define EROB_REG_OP_MODE                (0x004EU)
#define EROB_REG_POS_LIMIT_MIN          (0x0052U)
#define EROB_REG_POS_LIMIT_MAX          (0x0053U)
#define EROB_REG_TARGET_ABS_POS         (0x0086U)
#define EROB_REG_TARGET_REL_POS         (0x0087U)
#define EROB_REG_PROFILE_ACC            (0x0088U)
#define EROB_REG_PROFILE_DEC            (0x0089U)
#define EROB_REG_PROFILE_SPEED          (0x008AU)
#define EROB_REG_MOTION_MODE            (0x008DU)
#define EROB_REG_POS_WIN_THRESHOLD      (0x0109U)
#define EROB_REG_POS_WIN_TIME           (0x010AU)

/* 执行命令地址 (Write Command) */
#define EROB_CMD_START_MOTION           (0x0083U) /* 2B 无参数 */
#define EROB_CMD_STOP_MOTION            (0x0084U) /* 2B 无参数 */
#define EROB_CMD_SAVE_PARAMS            (0x00E8U) /* 2B 无参数, 日常运行禁止调用 */
#define EROB_CMD_ENABLE_MOTOR           (0x0100U) /* 6B 带参数: 1=使能, 0=失能 */
#define EROB_CMD_DISENGAGE_BRAKE        (0x014FU) /* 2B 无参数, 仅紧急维修 */

/* 寄存器有效枚举值 */
#define EROB_OPMODE_TORQUE              (1)
#define EROB_OPMODE_VELOCITY            (2)
#define EROB_OPMODE_POSITION            (3)

#define EROB_MOTION_CONTINUOUS          (0)
#define EROB_MOTION_TARGET_POS          (1)
#define EROB_MOTION_REPETITIVE          (2)

#define EROB_OPSTATE_STOP               (0)
#define EROB_OPSTATE_IN_MOTION          (1)
#define EROB_OPSTATE_REPEAT_STOP        (3)

#define EROB_TGT_POWER_OFF              (0)
#define EROB_TGT_POWER_ON               (1)
#define EROB_TGT_IN_MOTION              (2)
#define EROB_TGT_WAIT_SETTLING          (3)
#define EROB_TGT_ACHIEVE_TARGET         (4)

/* 附录 A 通信协议异常码 (写返回 5B <ErrCode> 3E) */
#define EROB_COMM_ERR_NONE                  (0x0000U)
#define EROB_COMM_ERR_IN_MOTION             (0x0015U)
#define EROB_COMM_ERR_MOTOR_ENABLED         (0x0016U)
#define EROB_COMM_ERR_COMMUTATION_PENDING   (0x001FU)
#define EROB_COMM_ERR_MOTOR_OFF             (0x0027U)
#define EROB_COMM_ERR_INVALID_MODE          (0x0030U)
#define EROB_COMM_ERR_MISSING_ARG           (0x0032U)
#define EROB_COMM_ERR_UNEXPECTED_ARG        (0x0033U)
#define EROB_COMM_ERR_RELAY_OPEN            (0x0056U)
#define EROB_COMM_ERR_BRAKE_DISABLED        (0x014AU)

/* ============================= 状态码与数据结构 ============================= */

typedef enum
{
    EROB_OK = 0,
    EROB_ERR_PARAM,
    EROB_ERR_NOT_INIT,
    EROB_ERR_HAL,
    EROB_ERR_TIMEOUT,          /* 等待 0x5CA 应答超时 (已触发总线静默隔离) */
    EROB_ERR_BUS_QUIET,        /* 总线处于超时静默隔离窗内, 暂拒常规事务 */
    EROB_ERR_READ_ABNORMAL,    /* 读操作返回 0x80 */
    EROB_ERR_PROTO_NAK,        /* 写操作返回 5B 异常码, 详见 last_comm_err (Appendix A) */
    EROB_ERR_OFFLINE,          /* 连续 5 次通信超时离线 */
    EROB_ERR_DEVICE_FAULT,     /* 0x001F 非 0 设备报错或母线电压越界 */
    EROB_ERR_COOLDOWN,         /* 8s 启动等待 / 500ms 抱闸期 / 300ms 下使能冷却期 */
    EROB_ERR_BUSY,             /* 电机运动中, 拒绝直接覆写目标 (防 0x0015) */
    EROB_ERR_SOFT_LIMIT        /* 目标位置超出单圈安全软限位 [-175°, +175°] */
} eRob_Status_t;

typedef enum
{
    EROB_STATE_BOOT_WAIT = 0,  /* 上电 8 秒静默门限等待态 */
    EROB_STATE_OFFLINE,        /* 连续通信超时离线, 500ms 降频轻探针 */
    EROB_STATE_DISABLED,       /* 在线未使能 (0x010C == 0) */
    EROB_STATE_ENABLING_WAIT,  /* 已使能, 处于 500ms 抱闸打开等待期 */
    EROB_STATE_ENABLED_IDLE,   /* 已使能静止就绪 (0x010C == 1 或 4, 0x0020 == 0) */
    EROB_STATE_MOVING,         /* 运动中 (0x010C == 2 或 3) */
    EROB_STATE_FAULT           /* 0x001F != 0 设备故障 */
} eRob_State_t;

typedef struct
{
    uint32_t xact_ok_cnt;      /* 累计成功事务次数 */
    uint32_t timeout_cnt;      /* 累计事务超时次数 */
    uint32_t late_rx_cnt;      /* 静默隔离期排空丢弃的迟到应答帧计数 */
    uint32_t rx_drop_cnt;      /* ISR 队列满丢帧计数 */
    uint32_t busoff_cnt;       /* FDCAN1 Bus-Off 恢复计数 */
    uint32_t rtt_min_us;       /* 实测最小事务 RTT (us) */
    uint32_t rtt_avg_us;       /* 实测平均事务 RTT (us) */
    uint32_t rtt_max_us;       /* 实测最大事务 RTT (us) */
    uint8_t  quiet_active;     /* 1: 当前处于超时静默隔离窗 */
    uint32_t quiet_until_ms;   /* 静默隔离截止 tick */
} eRob_BusStats_t;

typedef struct
{
    uint8_t  node_id;                  /* 从站 CAN Node-ID (1 ~ 127) */
    int32_t  zero_pos_counts;          /* 机械标零偏移 (默认 262144) */
    int32_t  soft_limit_min_counts;    /* 最小软限位 counts (默认 7282, -175°) */
    int32_t  soft_limit_max_counts;    /* 最大软限位 counts (默认 517006, +175°) */
    float    default_rpm;              /* 默认轮廓速度 (RPM, 默认 15.0) */
    float    default_acc_time_s;       /* 默认加速时间 (s, 默认 0.5) */
    float    default_dec_time_s;       /* 默认减速时间 (s, 默认 0.5) */
} eRob_AxisConfig_t;

typedef struct
{
    eRob_AxisConfig_t cfg;
    eRob_State_t      state;
    uint8_t           inited;            /* 1: 句柄已绑定配置 */
    uint8_t           hw_configured;     /* 1: 已完成上电只读快照与模式/轮廓配置 */
    uint8_t           has_disabled;      /* 1: 记录过下使能冷却时间戳 */

    /* 设备版本与实时监控快照 */
    uint32_t          hw_version;
    uint32_t          fw_version;
    int32_t           actual_pos_counts;
    int32_t           target_pos_counts;
    int32_t           actual_speed_cps;
    int32_t           actual_current_ma;
    int32_t           dc_bus_mv;
    int32_t           power_temp_c;
    int32_t           load_angle_raw;
    uint32_t          error_code;        /* 0x001F 设备故障码 */
    int32_t           op_state;          /* 0x0020 Operation State */
    int32_t           target_state;      /* 0x010C State of Achieving Target */

    /* 当前已下发轮廓参数 */
    uint32_t          profile_speed_cps;
    uint32_t          profile_acc_cps2;
    uint32_t          profile_dec_cps2;

    /* 诊断与时序追踪 */
    uint32_t          last_comm_err;     /* 最近一次附录 A 通信异常码 */
    uint32_t          last_logged_fault; /* 防重复刷屏用故障记录 */
    uint32_t          enable_tick_ms;    /* 上使能时间戳 (500ms 抱闸期起点) */
    uint32_t          disable_tick_ms;   /* 下使能时间戳 (300ms 冷却期起点) */
    uint32_t          last_probe_tick_ms;/* 离线退避轻探针上次发送时间戳 */
    uint8_t           comm_fail_cnt;     /* 连续通信超时计数 */
    uint32_t          poll_cycle_cnt;    /* 周期轮询计数 */
    uint8_t           low_freq_slot;     /* 低频诊断分时槽位 (0~3) */
} eRob_Axis_t;

/* ============================= 总线与原始读写 API ============================= */

/**
 * @brief  初始化 FDCAN1 滤波器、静态接收队列、DWT 计时并启动 1 Mbps Classic CAN
 * @note   幂等安全，必须在任务上下文调用
 */
eRob_Status_t eRob_BusInit(void);

/**
 * @brief  维护总线超时静默隔离窗并排空迟到帧 (非阻塞)
 */
void eRob_BusServiceQuiet(void);

/**
 * @brief  查询总线是否处于超时静默隔离窗内
 * @retval 1: 静默隔离中, 0: 正常可发帧
 */
uint8_t eRob_BusIsQuiet(void);

/**
 * @brief  获取总线通信与 RTT 实测统计快照
 */
void eRob_BusGetStats(eRob_BusStats_t *out_stats);

/**
 * @brief  读无子索引寄存器 (2B 请求 -> 5B <BE32 + 0x3E> 或 1B <0x80>)
 */
eRob_Status_t eRob_ReadReg(uint8_t node_id, uint16_t index, int32_t *out_val);

/**
 * @brief  读带子索引寄存器 (4B 请求 -> 5B <BE32 + 0x3E> 或 1B <0x80>)
 */
eRob_Status_t eRob_ReadSubReg(uint8_t node_id, uint16_t index, uint16_t sub_index, int32_t *out_val);

/**
 * @brief  写无子索引寄存器 (6B 请求 -> 1B <0x3E> 或 5B <ErrBE32 + 0x3E>)
 */
eRob_Status_t eRob_WriteReg(uint8_t node_id, uint16_t index, int32_t val, uint32_t *out_comm_err);

/**
 * @brief  写带子索引寄存器 (8B 请求 -> 1B <0x3E> 或 5B <ErrBE32 + 0x3E>)
 */
eRob_Status_t eRob_WriteSubReg(uint8_t node_id, uint16_t index, uint16_t sub_index, int32_t val, uint32_t *out_comm_err);

/**
 * @brief  发送执行命令 (无参数 2B 或带参数 6B -> 1B <0x3E> 或 5B <ErrBE32 + 0x3E>)
 */
eRob_Status_t eRob_WriteCmd(uint8_t node_id, uint16_t index, uint8_t has_arg, int32_t arg, uint32_t *out_comm_err);

/* ============================= 单轴生命周期与控制 API ============================= */

/**
 * @brief  填充单轴默认安全配置 (15 RPM / 0.5s 加减速 / 软限位 [-175°, +175°])
 */
void eRob_AxisConfigDefault(eRob_AxisConfig_t *cfg, uint8_t node_id);

/**
 * @brief  绑定配置并置入 BOOT_WAIT 等待态 (不发任何 CAN 帧)
 */
eRob_Status_t eRob_AxisPrepareBootWait(eRob_Axis_t *axis, const eRob_AxisConfig_t *cfg);

/**
 * @brief  查询距离 8 秒上电启动门限还剩多少毫秒 (0 表示已满足)
 */
uint32_t eRob_AxisBootWaitRemainingMs(void);

/**
 * @brief  单轴初始化 (强制检查 >= 8s 启动门限, 只读快照 + 安全下使能 + 配位置模式与默认轮廓)
 * @note   上电未满 8s 时拒绝发帧并返回 EROB_ERR_COOLDOWN; 完成后始终保持未使能
 */
eRob_Status_t eRob_AxisInit(eRob_Axis_t *axis, const eRob_AxisConfig_t *cfg);

/**
 * @brief  周期状态轮询 (在线核心 3 项 + 5 轮分时低频诊断 + 超时短路 + 离线 500ms 轻探针)
 */
eRob_Status_t eRob_AxisPoll(eRob_Axis_t *axis);

/**
 * @brief  安全上使能 (检查 8s 门限 / 300ms 冷却 / 无故障 / 母线电压正常, 成功后进 500ms 抱闸等待)
 */
eRob_Status_t eRob_AxisEnable(eRob_Axis_t *axis);

/**
 * @brief  平稳停机并下使能 (发 0x0084 + 0x0100=0, 启动 300ms 防重入冷却期)
 */
eRob_Status_t eRob_AxisDisable(eRob_Axis_t *axis);

/**
 * @brief  按 0x0089 减速度平稳停机 (仅发 0x0084, 保持当前使能状态)
 */
eRob_Status_t eRob_AxisStop(eRob_Axis_t *axis);

/**
 * @brief  急停并下使能 (无视静默隔离窗, 排空队列后立即直发 0x0084 与 0x0100=0)
 */
eRob_Status_t eRob_AxisEmergencyStop(eRob_Axis_t *axis);

/**
 * @brief  设置点位运动轮廓参数 (自动硬钳位 rpm<=30, time>=0.3s, acc/dec<=3*vel)
 */
eRob_Status_t eRob_AxisSetProfile(eRob_Axis_t *axis, float rpm, float acc_time_s, float dec_time_s);

/**
 * @brief  绝对点位移动 (相对于机械零点 262144 的角度, 强制软限位校验与静止防 0x0015 门禁)
 */
eRob_Status_t eRob_AxisMoveAbsDeg(eRob_Axis_t *axis, float deg_from_zero);

/**
 * @brief  相对点位移动 (以当前实际位置叠加 delta_deg 换算绝对目标后执行)
 */
eRob_Status_t eRob_AxisMoveRelDeg(eRob_Axis_t *axis, float delta_deg);

/**
 * @brief  主动读取完整诊断快照 (位置/速度/电流/母线电压/温度/故障码/目标状态)
 */
eRob_Status_t eRob_AxisRefreshDiag(eRob_Axis_t *axis);

/**
 * @brief  打印完整单轴诊断快照与 FDCAN 物理层/RTT 统计
 */
void eRob_AxisLogDiag(const eRob_Axis_t *axis);

/**
 * @brief  打印单行周期状态摘要 (500ms / 状态跃迁用)
 */
void eRob_AxisLogSummary(const eRob_Axis_t *axis);

/* ============================= 单位换算与日志译码辅助 ============================= */

float eRob_CountsToDeg(int32_t counts, int32_t zero_pos_counts);
int32_t eRob_DegToCounts(float deg_from_zero, int32_t zero_pos_counts);
const char *eRob_StateName(eRob_State_t state);
const char *eRob_StatusName(eRob_Status_t status);
const char *eRob_CommErrName(uint32_t comm_err);

#ifdef __cplusplus
}
#endif

#endif /* EROB70H100I_H */
