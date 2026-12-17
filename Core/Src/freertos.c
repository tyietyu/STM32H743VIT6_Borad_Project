/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usb_device.h"
#include "System_Config.h"
#include "queue.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  CMD_NONE = 0,
  CMD_TOGGLE_ENABLE,        /* KEY_1 单击: 使能/下使能切换 */
  CMD_DIAG_AND_SAFE_RESET,  /* KEY_1 长按: 停机下使能并打印完整诊断快照 */
  CMD_STEP_TOGGLE_10DEG,    /* KEY_2 单击: +10° <-> 0° 交替往返点位测试 */
  CMD_EMERGENCY_STOP        /* KEY_2 长按: 急停并下使能 (无视静默窗优先执行) */
} eRob_KeyCmd_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define EROB_TASK_PERIOD_MS         (20U)
#define EROB_SUMMARY_PERIOD_MS      (500U)
#define EROB_CMD_QUEUE_DEPTH        (8U)
#define EROB_STEP_TEST_DEG          (60.0f)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static StaticQueue_t      s_can_cmd_queue_cb;
static eRob_KeyCmd_t      s_can_cmd_queue_buf[EROB_CMD_QUEUE_DEPTH];
static osMessageQueueId_t s_can_cmd_queue = NULL;
static volatile uint8_t   s_estop_pending = 0U;
static eRob_Axis_t        s_erob_axis;
/* USER CODE END Variables */
/* Definitions for LED_KEY_Task */
osThreadId_t LED_KEY_TaskHandle;
const osThreadAttr_t LED_KEY_Task_attributes = {
  .name = "LED_KEY_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for ETH_Task */
osThreadId_t ETH_TaskHandle;
const osThreadAttr_t ETH_Task_attributes = {
  .name = "ETH_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for NORFLASH_Task */
osThreadId_t NORFLASH_TaskHandle;
const osThreadAttr_t NORFLASH_Task_attributes = {
  .name = "NORFLASH_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for EEPROM_Task */
osThreadId_t EEPROM_TaskHandle;
const osThreadAttr_t EEPROM_Task_attributes = {
  .name = "EEPROM_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LOG_Task */
osThreadId_t LOG_TaskHandle;
const osThreadAttr_t LOG_Task_attributes = {
  .name = "LOG_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for CANFD_Task */
osThreadId_t CANFD_TaskHandle;
const osThreadAttr_t CANFD_Task_attributes = {
  .name = "CANFD_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal1,
};
/* Definitions for RS485_Task */
osThreadId_t RS485_TaskHandle;
const osThreadAttr_t RS485_Task_attributes = {
  .name = "RS485_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for RS232_Task */
osThreadId_t RS232_TaskHandle;
const osThreadAttr_t RS232_Task_attributes = {
  .name = "RS232_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal2,
};
/* Definitions for ESP8266_Task */
osThreadId_t ESP8266_TaskHandle;
const osThreadAttr_t ESP8266_Task_attributes = {
  .name = "ESP8266_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for USB_Task */
osThreadId_t USB_TaskHandle;
const osThreadAttr_t USB_Task_attributes = {
  .name = "USB_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for SDMMC_Task */
osThreadId_t SDMMC_TaskHandle;
const osThreadAttr_t SDMMC_Task_attributes = {
  .name = "SDMMC_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LCD_Task */
osThreadId_t LCD_TaskHandle;
const osThreadAttr_t LCD_Task_attributes = {
  .name = "LCD_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for RTC_Task */
osThreadId_t RTC_TaskHandle;
const osThreadAttr_t RTC_Task_attributes = {
  .name = "RTC_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void prv_key_log_callback(key_id_t key, key_event_t event, void *user_data);
static void prv_key_can_callback(key_id_t key, key_event_t event, void *user_data);
static void prv_post_can_cmd(eRob_KeyCmd_t cmd);
static void prv_exec_can_cmd(eRob_Axis_t *axis, eRob_KeyCmd_t cmd, uint8_t *step_to_pos10);
/* USER CODE END FunctionPrototypes */

void led_keyTask(void *argument);
void ethTask(void *argument);
void norflashTask(void *argument);
void eepromTask(void *argument);
void logTask(void *argument);
void canfdTask(void *argument);
void rs485Task(void *argument);
void rs232Task(void *argument);
void esp8266Task(void *argument);
void usbTask(void *argument);
void sdmmcTask(void *argument);
void lcdTask(void *argument);
void rtcTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  (void)ulog_port_init();
  (void)KEY_Init();
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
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
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of LED_KEY_Task */
  LED_KEY_TaskHandle = osThreadNew(led_keyTask, NULL, &LED_KEY_Task_attributes);

  /* creation of ETH_Task */
  ETH_TaskHandle = osThreadNew(ethTask, NULL, &ETH_Task_attributes);

  /* creation of NORFLASH_Task */
  NORFLASH_TaskHandle = osThreadNew(norflashTask, NULL, &NORFLASH_Task_attributes);

  /* creation of EEPROM_Task */
  EEPROM_TaskHandle = osThreadNew(eepromTask, NULL, &EEPROM_Task_attributes);

  /* creation of LOG_Task */
  LOG_TaskHandle = osThreadNew(logTask, NULL, &LOG_Task_attributes);

  /* creation of CANFD_Task */
  CANFD_TaskHandle = osThreadNew(canfdTask, NULL, &CANFD_Task_attributes);

  /* creation of RS485_Task */
  RS485_TaskHandle = osThreadNew(rs485Task, NULL, &RS485_Task_attributes);

  /* creation of RS232_Task */
  RS232_TaskHandle = osThreadNew(rs232Task, NULL, &RS232_Task_attributes);

  /* creation of ESP8266_Task */
  ESP8266_TaskHandle = osThreadNew(esp8266Task, NULL, &ESP8266_Task_attributes);

  /* creation of USB_Task */
  USB_TaskHandle = osThreadNew(usbTask, NULL, &USB_Task_attributes);

  /* creation of SDMMC_Task */
  SDMMC_TaskHandle = osThreadNew(sdmmcTask, NULL, &SDMMC_Task_attributes);

  /* creation of LCD_Task */
  LCD_TaskHandle = osThreadNew(lcdTask, NULL, &LCD_Task_attributes);

  /* creation of RTC_Task */
  RTC_TaskHandle = osThreadNew(rtcTask, NULL, &RTC_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_led_keyTask */
/**
  * @brief  Function implementing the LED_KEY_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_led_keyTask */
void led_keyTask(void *argument)
{
  /* USER CODE BEGIN led_keyTask */
  uint32_t tick;

  (void)argument;
  (void)KEY_Init();

  (void)KEY_RegisterCallback(KEY_1, KEY_EVENT_SINGLE_CLICK, prv_key_can_callback, NULL);
  (void)KEY_RegisterCallback(KEY_1, KEY_EVENT_DOUBLE_CLICK, prv_key_log_callback, NULL);
  (void)KEY_RegisterCallback(KEY_1, KEY_EVENT_LONG_PRESS_START, prv_key_can_callback, NULL);
  (void)KEY_RegisterCallback(KEY_2, KEY_EVENT_SINGLE_CLICK, prv_key_can_callback, NULL);
  (void)KEY_RegisterCallback(KEY_2, KEY_EVENT_DOUBLE_CLICK, prv_key_log_callback, NULL);
  (void)KEY_RegisterCallback(KEY_2, KEY_EVENT_LONG_PRESS_START, prv_key_can_callback, NULL);

  tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    KEY_Process();
    LED_Blink(LED_1, 200U);
    LED_Blink(LED_2, 1000U);
    tick += KEY_SCAN_PERIOD_MS;
    (void)osDelayUntil(tick);
  }
  /* USER CODE END led_keyTask */
}

/* USER CODE BEGIN Header_ethTask */
/**
* @brief Function implementing the ETH_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ethTask */
void ethTask(void *argument)
{
  /* USER CODE BEGIN ethTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END ethTask */
}

/* USER CODE BEGIN Header_norflashTask */
/**
* @brief Function implementing the NORFLASH_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_norflashTask */
void norflashTask(void *argument)
{
  /* USER CODE BEGIN norflashTask */
  w25q128_status_t flash_status;
  uint8_t          mfr = 0U;
  uint16_t         dev_id = 0U;
  uint8_t          uid[8] = {0};

  (void)argument;

  flash_status = W25Q128_Init();
  if (flash_status == W25Q128_OK)
  {
    if (W25Q128_ReadJedecId(&mfr, &dev_id) == W25Q128_OK)
    {
      ULOG_INFO("W25Q128 init ok, JEDEC=0x%02X%04X", mfr, dev_id);
    }
    else
    {
      ULOG_INFO("W25Q128 init ok");
    }

    if (W25Q128_ReadUniqueId(uid) == W25Q128_OK)
    {
      ULOG_INFO("W25Q128 UID=%02X%02X%02X%02X%02X%02X%02X%02X",
                uid[0], uid[1], uid[2], uid[3], uid[4], uid[5], uid[6], uid[7]);
    }
  }
  else
  {
    ULOG_ERROR("W25Q128 init failed, err=%d", (int)flash_status);
  }

  /* Infinite loop */
  for(;;)
  {
    osDelay(100);
  }
  /* USER CODE END norflashTask */
}

/* USER CODE BEGIN Header_eepromTask */
/**
* @brief Function implementing the EEPROM_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_eepromTask */
void eepromTask(void *argument)
{
  /* USER CODE BEGIN eepromTask */
  at24c02_status_t eeprom_init_status = AT24C02_Init();
  if (eeprom_init_status == AT24C02_OK)
  {
    ULOG_INFO("AT24C02 init ok");
  }
  else
  {
    ULOG_ERROR("AT24C02 init failed, err=%d", (int)eeprom_init_status);
  }

  /* Infinite loop */
  for(;;)
  {
    osDelay(100);
  }
  /* USER CODE END eepromTask */
}

/* USER CODE BEGIN Header_logTask */
/**
* @brief Function implementing the LOG_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_logTask */
void logTask(void *argument)
{
  /* USER CODE BEGIN logTask */
  ULOG_INFO("System log ready (USART1 115200)");
  ulog_task_loop();
  /* USER CODE END logTask */
}

/* USER CODE BEGIN Header_canfdTask */
/**
* @brief Function implementing the CANFD_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_canfdTask */
void canfdTask(void *argument)
{
  /* USER CODE BEGIN canfdTask */
  eRob_AxisConfig_t cfg;
  eRob_Status_t     bus_st;
  eRob_State_t      prev_state        = EROB_STATE_BOOT_WAIT;
  uint8_t           step_to_pos10     = 1U;
  uint32_t          next_tick;
  uint32_t          last_summary_tick = 0U;
  uint32_t          last_boot_sec     = 0xFFFFFFFFU;

  (void)argument;

  /* 等待 LOG_Task 就绪后再输出启动信息 */
  osDelay(200U);

  eRob_AxisConfigDefault(&cfg, EROB_DEFAULT_NODE_ID);
  (void)eRob_AxisPrepareBootWait(&s_erob_axis, &cfg);

  bus_st = eRob_BusInit();
  if (bus_st != EROB_OK)
  {
    ULOG_ERROR("[eRob%u] FDCAN1 bus init failed: %s",
               (unsigned int)cfg.node_id, eRob_StatusName(bus_st));
  }
  else
  {
    ULOG_INFO("[eRob%u] Entering %ums power-on BOOT_WAIT (no CAN TX until gate elapsed)",
              (unsigned int)cfg.node_id, (unsigned int)EROB_POWERON_WAIT_MS);
  }

  next_tick         = osKernelGetTickCount();
  last_summary_tick = next_tick;

  /* Infinite loop */
  for(;;)
  {
    if (bus_st == EROB_OK)
    {
      /* 1. 命令队列绝对优先: 先检查急停标志与队列中是否包含急停指令 */
      if (s_estop_pending != 0U)
      {
        eRob_KeyCmd_t discard;
        s_estop_pending = 0U;
        if (s_can_cmd_queue != NULL)
        {
          while (osMessageQueueGet(s_can_cmd_queue, &discard, NULL, 0U) == osOK) {}
        }
        prv_exec_can_cmd(&s_erob_axis, CMD_EMERGENCY_STOP, &step_to_pos10);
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
          prv_exec_can_cmd(&s_erob_axis, CMD_EMERGENCY_STOP, &step_to_pos10);
        }
        else
        {
          for (i = 0U; i < cnt; i++)
          {
            prv_exec_can_cmd(&s_erob_axis, batch[i], &step_to_pos10);
          }
        }
      }

      /* 2. 启动 8s 门限检查与周期轮询 */
      if (s_erob_axis.state == EROB_STATE_BOOT_WAIT)
      {
        uint32_t rem_ms = eRob_AxisBootWaitRemainingMs();
        if (rem_ms > 0U)
        {
          uint32_t rem_sec = (rem_ms + 999U) / 1000U;
          if (rem_sec != last_boot_sec)
          {
            last_boot_sec = rem_sec;
            ULOG_INFO("[eRob%u] BOOT_WAIT: %lus remaining...",
                      (unsigned int)cfg.node_id, (unsigned long)rem_sec);
          }
        }
        else if (eRob_BusIsQuiet() == 0U)
        {
          eRob_Status_t init_st;
          ULOG_INFO("[eRob%u] 8s boot wait elapsed, running eRob_AxisInit()...",
                    (unsigned int)cfg.node_id);
          init_st = eRob_AxisInit(&s_erob_axis, &cfg);
          if (init_st != EROB_OK)
          {
            ULOG_WARNING("[eRob%u] AxisInit returned %s (auto-probe active if offline)",
                         (unsigned int)cfg.node_id, eRob_StatusName(init_st));
          }
          last_summary_tick = osKernelGetTickCount();
          prev_state        = s_erob_axis.state;
        }
      }
      else
      {
        uint32_t now;
        (void)eRob_AxisPoll(&s_erob_axis);

        now = osKernelGetTickCount();
        if ((s_erob_axis.state != prev_state) ||
            ((uint32_t)(now - last_summary_tick) >= EROB_SUMMARY_PERIOD_MS))
        {
          prev_state        = s_erob_axis.state;
          last_summary_tick = now;
          eRob_AxisLogSummary(&s_erob_axis);
        }
      }
    }

    /* 3. 20ms 固定节拍调度: 发生超时阻塞时自动重同步，避免补偿追赶连发 */
    {
      uint32_t now = osKernelGetTickCount();
      next_tick += EROB_TASK_PERIOD_MS;
      if ((int32_t)(now - next_tick) >= 0)
      {
        next_tick = now + EROB_TASK_PERIOD_MS;
      }
      (void)osDelayUntil(next_tick);
    }
  }
  /* USER CODE END canfdTask */
}

/* USER CODE BEGIN Header_rs485Task */
/**
* @brief Function implementing the RS485_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_rs485Task */
void rs485Task(void *argument)
{
  /* USER CODE BEGIN rs485Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END rs485Task */
}

/* USER CODE BEGIN Header_rs232Task */
/**
* @brief Function implementing the RS232_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_rs232Task */
void rs232Task(void *argument)
{
  /* USER CODE BEGIN rs232Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END rs232Task */
}

/* USER CODE BEGIN Header_esp8266Task */
/**
* @brief Function implementing the ESP8266_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_esp8266Task */
void esp8266Task(void *argument)
{
  /* USER CODE BEGIN esp8266Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END esp8266Task */
}

/* USER CODE BEGIN Header_usbTask */
/**
* @brief Function implementing the USB_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_usbTask */
void usbTask(void *argument)
{
  /* USER CODE BEGIN usbTask */
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END usbTask */
}

/* USER CODE BEGIN Header_sdmmcTask */
/**
* @brief Function implementing the SDMMC_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_sdmmcTask */
void sdmmcTask(void *argument)
{
  /* USER CODE BEGIN sdmmcTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END sdmmcTask */
}

/* USER CODE BEGIN Header_lcdTask */
/**
* @brief Function implementing the LCD_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_lcdTask */
void lcdTask(void *argument)
{
  /* USER CODE BEGIN lcdTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END lcdTask */
}

/* USER CODE BEGIN Header_rtcTask */
/**
* @brief Function implementing the RTC_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_rtcTask */
void rtcTask(void *argument)
{
  /* USER CODE BEGIN rtcTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END rtcTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void prv_key_log_callback(key_id_t key, key_event_t event, void *user_data)
{
  (void)user_data;
  ULOG_INFO("[KEY] %s %s", KEY_GetName(key), KEY_GetEventName(event));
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

static void prv_key_can_callback(key_id_t key, key_event_t event, void *user_data)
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

static void prv_exec_can_cmd(eRob_Axis_t *axis, eRob_KeyCmd_t cmd, uint8_t *step_to_pos10)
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
/* USER CODE END Application */

