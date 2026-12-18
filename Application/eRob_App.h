/**
 * @file    eRob_App.h
 * @brief   eRob70H100I 按键控制与命令队列应用层接口
 * @note    从 freertos.c 抽离的业务控制模块，负责按键回调映射、急停优先命令队列管理及轴控制指令执行。
 */

#ifndef EROB_APP_H
#define EROB_APP_H

#include <stdint.h>
#include "key.h"
#include "eRob70H100I.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= 应用层周期与参数常量 ============================= */

#define EROB_TASK_PERIOD_MS         (20U)
#define EROB_SUMMARY_PERIOD_MS      (500U)
#define EROB_CMD_QUEUE_DEPTH        (8U)
#define EROB_STEP_TEST_DEG          (60.0f)

/* ============================= 按键控制命令定义 ============================= */

typedef enum
{
  CMD_NONE = 0,
  CMD_TOGGLE_ENABLE,        /* KEY_1 单击: 使能/下使能切换 */
  CMD_DIAG_AND_SAFE_RESET,  /* KEY_1 长按: 停机下使能并打印完整诊断快照 */
  CMD_STEP_TARGET_DEG,      /* KEY_2 单击: 交替往返点位测试 */
  CMD_EMERGENCY_STOP        /* KEY_2 长按: 急停并下使能 (无视静默窗优先执行) */
} eRob_KeyCmd_t;

/* ============================= 对外应用接口 ============================= */

/**
 * @brief  静态初始化 eRob 按键命令消息队列（需在任务启动前的 MX_FREERTOS_Init 中调用）
 */
void eRob_App_QueueInit(void);

/**
 * @brief  获取 eRob 轴运行时控制结构体指针
 * @retval 指向模块内部 eRob_Axis_t 实例的指针
 */
eRob_Axis_t *eRob_App_GetAxis(void);

/**
 * @brief  仅记录按键事件日志的通用回调
 */
void eRob_App_KeyLogCallback(key_id_t key, key_event_t event, void *user_data);

/**
 * @brief  按键事件转 CAN 控制命令回调（投递至命令队列，急停同步置位高优先标志）
 */
void eRob_App_KeyCanCallback(key_id_t key, key_event_t event, void *user_data);

/**
 * @brief  执行单条 eRob 控制命令
 * @param  axis       目标轴控制结构体指针
 * @param  cmd        待执行控制命令
 * @param  target_deg 往返点位测试目标角度（单位：度，在 target_deg 与 0° 间交替）
 */
void eRob_App_ExecCanCmd(eRob_Axis_t *axis, eRob_KeyCmd_t cmd, float target_deg);

/**
 * @brief  在 CANFD 任务周期中消费待处理命令队列（急停标志与队列内急停指令绝对优先）
 * @param  axis       目标轴控制结构体指针
 * @param  target_deg 往返点位测试目标角度（单位：度，在 target_deg 与 0° 间交替）
 */
void eRob_App_ProcessCmdQueue(eRob_Axis_t *axis, float target_deg);

#ifdef __cplusplus
}
#endif

#endif /* EROB_APP_H */
