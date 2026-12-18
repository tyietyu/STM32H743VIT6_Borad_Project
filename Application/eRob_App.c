/**
 * @file    eRob_App.c
 * @brief   eRob70H100I 按键控制与命令队列应用层实现
 */

#include "eRob_App.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"
#include "ulog.h"

/* ============================= 模块私有状态变量 ============================= */

static StaticQueue_t      s_can_cmd_queue_cb;
static eRob_KeyCmd_t      s_can_cmd_queue_buf[EROB_CMD_QUEUE_DEPTH];
static osMessageQueueId_t s_can_cmd_queue = NULL;
static volatile uint8_t   s_estop_pending = 0U;
static eRob_Axis_t        s_erob_axis;
static uint8_t            s_step_to_target = 1U;  /* 往返测试方向标志: 1 去 target_deg, 0 回 0° */

/* ============================= 内部辅助函数 ============================= */

static float prv_fabsf(float x)
{
  return (x < 0.0f) ? -x : x;
}

/* 按当前角度距 0° 与 target_deg 的远近决定下次往返方向，兼容正负目标角度 */
static uint8_t prv_calc_next_step_dir(const eRob_Axis_t *axis, float target_deg)
{
  float cur_deg = eRob_CountsToDeg(axis->actual_pos_counts, axis->cfg.zero_pos_counts);
  return (prv_fabsf(cur_deg) <= prv_fabsf(cur_deg - target_deg)) ? 1U : 0U;
}

static void prv_post_can_cmd(eRob_KeyCmd_t cmd)
{
  if (cmd == CMD_EMERGENCY_STOP)
  {
    /* 急停置位独立高优先标志，即使队列满也绝不丢失 */
    s_estop_pending = 1U;
  }

  if (s_can_cmd_queue != NULL)
  {
    if (osMessageQueuePut(s_can_cmd_queue, &cmd, 0U, 0U) != osOK)
    {
      if (cmd != CMD_EMERGENCY_STOP)
      {
        ULOG_WARNING("[KEY] CAN cmd queue full, drop cmd=%d", (int)cmd);
      }
    }
  }
}

/* ============================= 对外接口实现 ============================= */

void eRob_App_QueueInit(void)
{
  const osMessageQueueAttr_t cmd_q_attr = {
    .name    = "eRobCmdQ",
    .cb_mem  = &s_can_cmd_queue_cb,
    .cb_size = sizeof(s_can_cmd_queue_cb),
    .mq_mem  = s_can_cmd_queue_buf,
    .mq_size = sizeof(s_can_cmd_queue_buf),
  };
  s_can_cmd_queue = osMessageQueueNew(EROB_CMD_QUEUE_DEPTH, sizeof(eRob_KeyCmd_t), &cmd_q_attr);
}

eRob_Axis_t *eRob_App_GetAxis(void)
{
  return &s_erob_axis;
}

void eRob_App_KeyLogCallback(key_id_t key, key_event_t event, void *user_data)
{
  (void)user_data;
  ULOG_INFO("[KEY] %s %s", KEY_GetName(key), KEY_GetEventName(event));
}

void eRob_App_KeyCanCallback(key_id_t key, key_event_t event, void *user_data)
{
  (void)user_data;
  ULOG_INFO("[KEY] %s %s", KEY_GetName(key), KEY_GetEventName(event));

  if ((key == KEY_1) && (event == KEY_EVENT_SINGLE_CLICK))
  {
    prv_post_can_cmd(CMD_TOGGLE_ENABLE);
  }
  else if ((key == KEY_1) && (event == KEY_EVENT_LONG_PRESS_START))
  {
    prv_post_can_cmd(CMD_DIAG_AND_SAFE_RESET);
  }
  else if ((key == KEY_2) && (event == KEY_EVENT_SINGLE_CLICK))
  {
    prv_post_can_cmd(CMD_STEP_TARGET_DEG);
  }
  else if ((key == KEY_2) && (event == KEY_EVENT_LONG_PRESS_START))
  {
    prv_post_can_cmd(CMD_EMERGENCY_STOP);
  }
}

void eRob_App_ExecCanCmd(eRob_Axis_t *axis, eRob_KeyCmd_t cmd, float target_deg)
{
  eRob_Status_t st;

  if (cmd == CMD_EMERGENCY_STOP)
  {
    st = eRob_AxisEmergencyStop(axis);
    if (st != EROB_OK)
    {
      ULOG_ERROR("[eRob%u] E-STOP failed: %s",
                 (unsigned int)axis->cfg.node_id, eRob_StatusName(st));
    }
    s_step_to_target = prv_calc_next_step_dir(axis, target_deg);
    eRob_AxisLogSummary(axis);
    return;
  }

  /* 8 秒启动门限期间拒绝一切常规控制命令 */
  if (axis->state == EROB_STATE_BOOT_WAIT)
  {
    ULOG_WARNING("[eRob%u] BOOT_WAIT (%lu ms left), ignore cmd=%d",
                 (unsigned int)axis->cfg.node_id,
                 (unsigned long)eRob_AxisBootWaitRemainingMs(),
                 (int)cmd);
    return;
  }

  switch (cmd)
  {
    case CMD_TOGGLE_ENABLE:
      if ((axis->state == EROB_STATE_ENABLING_WAIT) ||
          (axis->state == EROB_STATE_ENABLED_IDLE) ||
          (axis->state == EROB_STATE_MOVING))
      {
        st = eRob_AxisDisable(axis);
        if (st != EROB_OK)
        {
          ULOG_WARNING("[eRob%u] KEY1 Disable failed: %s",
                       (unsigned int)axis->cfg.node_id, eRob_StatusName(st));
        }
      }
      else
      {
        st = eRob_AxisEnable(axis);
        if (st == EROB_OK)
        {
          s_step_to_target = prv_calc_next_step_dir(axis, target_deg);
        }
        else
        {
          ULOG_WARNING("[eRob%u] KEY1 Enable blocked/failed: %s",
                       (unsigned int)axis->cfg.node_id, eRob_StatusName(st));
        }
      }
      break;

    case CMD_DIAG_AND_SAFE_RESET:
      st = eRob_AxisDisable(axis);
      if (st == EROB_ERR_BUS_QUIET)
      {
        st = eRob_AxisEmergencyStop(axis);
      }
      if (st != EROB_OK)
      {
        ULOG_WARNING("[eRob%u] KEY1-Long safe disable returned %s",
                     (unsigned int)axis->cfg.node_id, eRob_StatusName(st));
      }
      (void)eRob_AxisRefreshDiag(axis);
      eRob_AxisLogDiag(axis);
      if (axis->error_code != 0U)
      {
        ULOG_WARNING("[eRob%u] Custom CAN has no fault-clear cmd; fix fault & power-cycle drive",
                     (unsigned int)axis->cfg.node_id);
      }
      break;

    case CMD_STEP_TARGET_DEG:
    {
      float move_deg = (s_step_to_target != 0U) ? target_deg : 0.0f;
      st = eRob_AxisMoveAbsDeg(axis, move_deg);
      if (st == EROB_OK)
      {
        char          sign_ch  = (move_deg < 0.0f) ? '-' : '+';
        int32_t       scaled   = (int32_t)(prv_fabsf(move_deg) * 100.0f + 0.5f);
        long          deg_int  = (long)(scaled / 100);
        unsigned long deg_frac = (unsigned long)(scaled % 100);

        ULOG_INFO("[eRob%u] KEY2 MoveAbs -> %c%ld.%02lddeg (target=%ld counts)",
                  (unsigned int)axis->cfg.node_id,
                  sign_ch, deg_int, deg_frac,
                  (long)axis->target_pos_counts);
        s_step_to_target ^= 1U;
      }
      else
      {
        ULOG_WARNING("[eRob%u] KEY2 MoveAbs blocked: %s (state=%s)",
                     (unsigned int)axis->cfg.node_id,
                     eRob_StatusName(st),
                     eRob_StateName(axis->state));
      }
      break;
    }

    default:
      break;
  }
}

void eRob_App_ProcessCmdQueue(eRob_Axis_t *axis, float target_deg)
{
  /* 命令队列绝对优先: 先检查急停标志与队列中是否包含急停指令 */
  if (s_estop_pending != 0U)
  {
    eRob_KeyCmd_t discard;
    s_estop_pending = 0U;
    if (s_can_cmd_queue != NULL)
    {
      while (osMessageQueueGet(s_can_cmd_queue, &discard, NULL, 0U) == osOK) {}
    }
    eRob_App_ExecCanCmd(axis, CMD_EMERGENCY_STOP, target_deg);
  }
  else if (s_can_cmd_queue != NULL)
  {
    eRob_KeyCmd_t batch[EROB_CMD_QUEUE_DEPTH];
    uint32_t      cnt       = 0U;
    uint8_t       has_estop = 0U;
    uint32_t      i;

    while ((cnt < EROB_CMD_QUEUE_DEPTH) &&
           (osMessageQueueGet(s_can_cmd_queue, &batch[cnt], NULL, 0U) == osOK))
    {
      if (batch[cnt] == CMD_EMERGENCY_STOP)
      {
        has_estop = 1U;
      }
      cnt++;
    }

    if (has_estop != 0U)
    {
      eRob_App_ExecCanCmd(axis, CMD_EMERGENCY_STOP, target_deg);
    }
    else
    {
      for (i = 0U; i < cnt; i++)
      {
        eRob_App_ExecCanCmd(axis, batch[i], target_deg);
      }
    }
  }
}
