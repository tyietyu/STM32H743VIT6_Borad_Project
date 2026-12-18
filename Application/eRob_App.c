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

/* ============================= 内部辅助函数 ============================= */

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
    prv_post_can_cmd(CMD_STEP_TOGGLE_10DEG);
  }
  else if ((key == KEY_2) && (event == KEY_EVENT_LONG_PRESS_START))
  {
    prv_post_can_cmd(CMD_EMERGENCY_STOP);
  }
}

void eRob_App_ExecCanCmd(eRob_Axis_t *axis, eRob_KeyCmd_t cmd, uint8_t *step_to_pos10)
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
    *step_to_pos10 = (eRob_CountsToDeg(axis->actual_pos_counts, axis->cfg.zero_pos_counts) < (EROB_STEP_TEST_DEG * 0.5f)) ? 1U : 0U;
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
          *step_to_pos10 = (eRob_CountsToDeg(axis->actual_pos_counts, axis->cfg.zero_pos_counts) < (EROB_STEP_TEST_DEG * 0.5f)) ? 1U : 0U;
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

    case CMD_STEP_TOGGLE_10DEG:
    {
      float target_deg = (*step_to_pos10 != 0U) ? EROB_STEP_TEST_DEG : 0.0f;
      st = eRob_AxisMoveAbsDeg(axis, target_deg);
      if (st == EROB_OK)
      {
        ULOG_INFO("[eRob%u] KEY2 MoveAbs -> %s (target=%ld counts)",
                  (unsigned int)axis->cfg.node_id,
                  (*step_to_pos10 != 0U) ? "+10.00deg" : "+0.00deg",
                  (long)axis->target_pos_counts);
        *step_to_pos10 ^= 1U;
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

void eRob_App_ProcessCmdQueue(eRob_Axis_t *axis, uint8_t *step_to_pos10)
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
    eRob_App_ExecCanCmd(axis, CMD_EMERGENCY_STOP, step_to_pos10);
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
      eRob_App_ExecCanCmd(axis, CMD_EMERGENCY_STOP, step_to_pos10);
    }
    else
    {
      for (i = 0U; i < cnt; i++)
      {
        eRob_App_ExecCanCmd(axis, batch[i], step_to_pos10);
      }
    }
  }
}
