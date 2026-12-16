/**
 * @file    key.c
 * @brief   板载 KEY1(PE3)/KEY2(PE4) 接入 multi_button 适配层实现
 * @note    通过内部统一跳板函数与独立二维分发表，在不修改 multi_button.c 的前提下：
 *          1. 隔离 multi_button 原生单 user_data 跨事件互相覆盖的问题；
 *          2. 提供 RTOS 任务安全的回调注册/注销与延迟状态机复位；
 *          3. 在初始化阶段强制启用 PE3/PE4 内部上拉，规避原理图无外部上拉的浮空风险。
 */

#include "key.h"

#include <string.h>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

/* ============================================================================
 * 硬件配置表与私有数据结构
 * ============================================================================ */

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       active_level;     /* 0: 低电平有效，1: 高电平有效 */
    uint32_t      pull;             /* GPIO_PULLUP / GPIO_PULLDOWN / GPIO_NOPULL */
    const char   *name;
} key_hw_cfg_t;

typedef struct
{
    key_callback_t cb;
    void          *user_data;
} key_event_slot_t;

/* 顺序必须与 key_id_t 枚举严格一致 */
static const key_hw_cfg_t s_key_hw_cfg[KEY_MAX] = {
    { KEY1_GPIO_Port, KEY1_Pin, 0U, GPIO_PULLUP, "KEY1" },  /* KEY_1: PE3 */
    { KEY2_GPIO_Port, KEY2_Pin, 0U, GPIO_PULLUP, "KEY2" },  /* KEY_2: PE4 */
};

static const char *const s_key_event_names[KEY_EVENT_COUNT] = {
    "PRESS_DOWN",
    "PRESS_UP",
    "PRESS_REPEAT",
    "SINGLE_CLICK",
    "DOUBLE_CLICK",
    "LONG_PRESS_START",
    "LONG_PRESS_HOLD",
};

static Button           s_buttons[KEY_MAX];
static key_event_slot_t s_key_slots[KEY_MAX][KEY_EVENT_COUNT];
static volatile uint8_t s_reset_req[KEY_MAX];
static volatile uint8_t s_inited = 0U;

/* ============================================================================
 * 内部辅助函数
 * ============================================================================ */

static uint8_t prv_in_isr(void)
{
    return (__get_IPSR() != 0U) ? 1U : 0U;
}

static uint8_t prv_enter_critical(void)
{
    /* 仅调度器运行后才使用 FreeRTOS 临界区，避免启动前破坏 uxCriticalNesting */
    if (osKernelGetState() == osKernelRunning)
    {
        taskENTER_CRITICAL();
        return 1U;
    }
    return 0U;
}

static void prv_exit_critical(uint8_t entered)
{
    if (entered != 0U)
    {
        taskEXIT_CRITICAL();
    }
}

static void prv_key_gpio_init(void)
{
    GPIO_InitTypeDef gpio_init = {0};
    uint8_t i;

    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* 原理图 KEY1/KEY2 无外部上拉电阻，此处幂等加固内部上拉配置 */
    for (i = 0U; i < (uint8_t)KEY_MAX; i++)
    {
        gpio_init.Pin  = s_key_hw_cfg[i].pin;
        gpio_init.Mode = GPIO_MODE_INPUT;
        gpio_init.Pull = s_key_hw_cfg[i].pull;
        HAL_GPIO_Init(s_key_hw_cfg[i].port, &gpio_init);
    }
}

static uint8_t prv_read_pin_level(uint8_t button_id)
{
    if (button_id >= (uint8_t)KEY_MAX)
    {
        return 1U;
    }

    return (HAL_GPIO_ReadPin(s_key_hw_cfg[button_id].port, s_key_hw_cfg[button_id].pin) == GPIO_PIN_SET)
               ? 1U
               : 0U;
}

static void prv_btn_event_trampoline(Button *handle, void *user_data)
{
    key_id_t       key;
    key_event_t    ev;
    key_callback_t cb;
    void          *cb_ctx;
    uint8_t        crit;

    (void)user_data;

    if ((handle == NULL) || (handle->button_id >= (uint8_t)KEY_MAX))
    {
        return;
    }

    key = (key_id_t)handle->button_id;
    ev  = (key_event_t)button_get_event(handle);
    if ((uint32_t)ev >= (uint32_t)KEY_EVENT_COUNT)
    {
        return;
    }

    /* 临界区内原子读取回调与上下文快照，退出临界区后再执行用户回调 */
    crit   = prv_enter_critical();
    cb     = s_key_slots[key][ev].cb;
    cb_ctx = s_key_slots[key][ev].user_data;
    prv_exit_critical(crit);

    if (cb != NULL)
    {
        cb(key, ev, cb_ctx);
    }
}

/* ============================================================================
 * 公共应用 API 实现
 * ============================================================================ */

key_status_t KEY_Init(void)
{
    uint8_t i;
    uint8_t ev;

    if (prv_in_isr() != 0U)
    {
        return KEY_ERR_ISR;
    }

    if (s_inited != 0U)
    {
        return KEY_OK;
    }

    prv_key_gpio_init();

    memset(s_key_slots, 0, sizeof(s_key_slots));
    for (i = 0U; i < (uint8_t)KEY_MAX; i++)
    {
        s_reset_req[i] = 0U;
        button_init(&s_buttons[i], prv_read_pin_level, s_key_hw_cfg[i].active_level, i);

        for (ev = 0U; ev < (uint8_t)KEY_EVENT_COUNT; ev++)
        {
            button_attach(&s_buttons[i], (ButtonEvent)ev, prv_btn_event_trampoline, NULL);
        }

        (void)button_start(&s_buttons[i]);
    }

    s_inited = 1U;
    return KEY_OK;
}

void KEY_DeInit(void)
{
    uint8_t i;
    uint8_t crit;

    if ((prv_in_isr() != 0U) || (s_inited == 0U))
    {
        return;
    }

    s_inited = 0U;

    for (i = 0U; i < (uint8_t)KEY_MAX; i++)
    {
        button_stop(&s_buttons[i]);
        s_reset_req[i] = 0U;
    }

    crit = prv_enter_critical();
    memset(s_key_slots, 0, sizeof(s_key_slots));
    prv_exit_critical(crit);
}

void KEY_Process(void)
{
    uint8_t i;

    if ((s_inited == 0U) || (prv_in_isr() != 0U))
    {
        return;
    }

    for (i = 0U; i < (uint8_t)KEY_MAX; i++)
    {
        if (s_reset_req[i] != 0U)
        {
            s_reset_req[i] = 0U;
            button_reset(&s_buttons[i]);
        }
    }

    button_ticks();
}

key_status_t KEY_RegisterCallback(key_id_t key, key_event_t event, key_callback_t cb, void *user_data)
{
    uint8_t crit;

    if (prv_in_isr() != 0U)
    {
        return KEY_ERR_ISR;
    }

    if (s_inited == 0U)
    {
        return KEY_ERR_NOT_INIT;
    }

    if (((uint32_t)key >= (uint32_t)KEY_MAX) || ((uint32_t)event >= (uint32_t)KEY_EVENT_COUNT))
    {
        return KEY_ERR_PARAM;
    }

    crit = prv_enter_critical();
    s_key_slots[key][event].cb        = cb;
    s_key_slots[key][event].user_data = (cb != NULL) ? user_data : NULL;
    prv_exit_critical(crit);

    return KEY_OK;
}

key_status_t KEY_UnregisterCallback(key_id_t key, key_event_t event)
{
    return KEY_RegisterCallback(key, event, NULL, NULL);
}

uint8_t KEY_IsPressed(key_id_t key)
{
    if ((s_inited == 0U) || ((uint32_t)key >= (uint32_t)KEY_MAX))
    {
        return 0U;
    }

    return (button_is_pressed(&s_buttons[key]) == 1) ? 1U : 0U;
}

uint8_t KEY_ReadRawActive(key_id_t key)
{
    uint8_t level;

    if ((uint32_t)key >= (uint32_t)KEY_MAX)
    {
        return 0U;
    }

    level = prv_read_pin_level((uint8_t)key);
    return (level == s_key_hw_cfg[key].active_level) ? 1U : 0U;
}

uint8_t KEY_GetRepeatCount(key_id_t key)
{
    if ((s_inited == 0U) || ((uint32_t)key >= (uint32_t)KEY_MAX))
    {
        return 0U;
    }

    return button_get_repeat_count(&s_buttons[key]);
}

key_status_t KEY_Reset(key_id_t key)
{
    if (s_inited == 0U)
    {
        return KEY_ERR_NOT_INIT;
    }

    if ((uint32_t)key >= (uint32_t)KEY_MAX)
    {
        return KEY_ERR_PARAM;
    }

    /* 延迟至 KEY_Process() 线程上下文执行 button_reset，消除并发竞态 */
    s_reset_req[key] = 1U;
    return KEY_OK;
}

const char *KEY_GetName(key_id_t key)
{
    if ((uint32_t)key >= (uint32_t)KEY_MAX)
    {
        return "UNKNOWN";
    }

    return s_key_hw_cfg[key].name;
}

const char *KEY_GetEventName(key_event_t event)
{
    if ((uint32_t)event < (uint32_t)KEY_EVENT_COUNT)
    {
        return s_key_event_names[event];
    }

    if (event == KEY_EVENT_NONE)
    {
        return "NONE";
    }

    return "UNKNOWN";
}
