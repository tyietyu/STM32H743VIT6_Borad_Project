/**
 * @file    at24c02.c
 * @brief   AT24C02 EEPROM STM32H7 HAL 适配层与应用接口实现
 * @note    内部划分为两部分:
 *          1. HAL 回调适配层 (static): 实现 driver_at24cxx 所需的全部 8 个接口回调
 *          2. 对外应用 API 层 (AT24C02_*): 提供线程安全、边界受控的读写与参数校验存取
 */

#include "at24c02.h"
#include "i2c.h"
#include "cmsis_os.h"
#include <string.h>

#if (AT24C02_DEBUG_ENABLE == 1)
#include <stdarg.h>
#include "ulog.h"
#endif

/* ============================= 私有常量与静态状态 ============================= */

#define AT24C02_CHUNK_SIZE      16U         /* 写前比对/擦除分块缓冲大小，严控任务栈占用 */
#define AT24C02_RECORD_MAGIC    0xA55AU     /* Record 校验魔数 */

static at24cxx_handle_t gs_handle;          /* LibDriver 底层句柄 */
static osMutexId_t      gs_mutex  = NULL;   /* FreeRTOS 事务互斥锁 */
static uint8_t          gs_inited = 0U;     /* 应用层初始化标志 */

static const osMutexAttr_t gs_mutex_attr = {
    .name      = "AT24C02_Mutex",
    .attr_bits = osMutexPrioInherit,
    .cb_mem    = NULL,
    .cb_size   = 0U,
};

/* ============================================================================
 * HAL 回调适配层 (对接 driver_at24cxx)
 * ============================================================================ */

/**
 * @brief  I2C 总线初始化回调
 * @note   main.c 已初始化 hi2c1 且总线与摄像头 FPC1 共享，仅在 RESET 态下初始化
 */
static uint8_t prv_iic_init(void)
{
    if (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_RESET)
    {
        MX_I2C1_Init();
    }

    return (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY) ? 0U : 1U;
}

/**
 * @brief  I2C 总线反初始化回调
 * @note   PB8/PB9 与摄像头接口 FPC1 共用 I2C1，此处不反初始化外设以免影响其他设备
 */
static uint8_t prv_iic_deinit(void)
{
    return 0U;
}

/**
 * @brief  8 位内存地址 I2C 读回调
 * @note   driver_at24cxx 传入的 addr 已为 8-bit 地址 (0xA0)，直接透传给 HAL
 */
static uint8_t prv_iic_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Read(&hi2c1,
                           (uint16_t)addr,
                           (uint16_t)reg,
                           I2C_MEMADD_SIZE_8BIT,
                           buf,
                           len,
                           AT24C02_I2C_TIMEOUT_MS);

    return (ret == HAL_OK) ? 0U : 1U;
}

/**
 * @brief  8 位内存地址 I2C 写回调
 */
static uint8_t prv_iic_write(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Write(&hi2c1,
                            (uint16_t)addr,
                            (uint16_t)reg,
                            I2C_MEMADD_SIZE_8BIT,
                            buf,
                            len,
                            AT24C02_I2C_TIMEOUT_MS);

    return (ret == HAL_OK) ? 0U : 1U;
}

/**
 * @brief  16 位内存地址 I2C 读回调 (满足 at24cxx_init 非空校验并兼容大容量器件)
 */
static uint8_t prv_iic_read_address16(uint8_t addr, uint16_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Read(&hi2c1,
                           (uint16_t)addr,
                           reg,
                           I2C_MEMADD_SIZE_16BIT,
                           buf,
                           len,
                           AT24C02_I2C_TIMEOUT_MS);

    return (ret == HAL_OK) ? 0U : 1U;
}

/**
 * @brief  16 位内存地址 I2C 写回调 (满足 at24cxx_init 非空校验并兼容大容量器件)
 */
static uint8_t prv_iic_write_address16(uint8_t addr, uint16_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Write(&hi2c1,
                            (uint16_t)addr,
                            reg,
                            I2C_MEMADD_SIZE_16BIT,
                            buf,
                            len,
                            AT24C02_I2C_TIMEOUT_MS);

    return (ret == HAL_OK) ? 0U : 1U;
}

/**
 * @brief  毫秒延时回调（自适应 RTOS 调度状态）
 * @note   调度器运行时调用 osDelay 让出 CPU，启动前调用 HAL_Delay
 */
static void prv_delay_ms(uint32_t ms)
{
    if (ms == 0U)
    {
        return;
    }

    if (osKernelGetState() == osKernelRunning)
    {
        (void)osDelay(ms);
    }
    else
    {
        HAL_Delay(ms);
    }
}

/**
 * @brief  驱动调试打印回调（必须非空以满足 at24cxx_init 校验）
 */
static void prv_debug_print(const char *const fmt, ...)
{
#if (AT24C02_DEBUG_ENABLE == 1)
    va_list args;

    va_start(args, fmt);
    ulog_vmessage(ULOG_DEBUG_LEVEL, fmt, args);
    va_end(args);
#else
    (void)fmt;
#endif
}

/* ============================================================================
 * 第二部分: 内部辅助函数 (并发锁、状态映射、无锁读写与 CRC16)
 * ============================================================================ */

static uint8_t prv_in_isr(void)
{
    return (__get_IPSR() != 0U) ? 1U : 0U;
}

static at24c02_status_t prv_map_drv_err(uint8_t drv_ret)
{
    switch (drv_ret)
    {
        case 0U:  return AT24C02_OK;
        case 1U:  return AT24C02_ERR_IO;
        case 2U:  return AT24C02_ERR_PARAM;
        case 3U:  return AT24C02_ERR_NOT_INIT;
        case 4U:  return AT24C02_ERR_RANGE;
        default:  return AT24C02_ERR_IO;
    }
}

/**
 * @brief  确保 RTOS 互斥锁已创建（兼容在 osKernelInitialize 之前调用 AT24C02_Init）
 */
static at24c02_status_t prv_ensure_mutex(void)
{
    osMutexId_t new_mutex;
    int32_t     lock_state;

    if (gs_mutex != NULL)
    {
        return AT24C02_OK;
    }

    if (osKernelGetState() == osKernelInactive)
    {
        return AT24C02_OK;
    }

    /* 在调度器锁外创建内核对象，再以 CAS 方式发布，避免竞态重复创建 */
    new_mutex = osMutexNew(&gs_mutex_attr);
    if (new_mutex == NULL)
    {
        return AT24C02_ERR_IO;
    }

    if (osKernelGetState() == osKernelRunning)
    {
        lock_state = osKernelLock();
        if (gs_mutex == NULL)
        {
            gs_mutex  = new_mutex;
            new_mutex = NULL;
        }
        (void)osKernelRestoreLock(lock_state);
    }
    else
    {
        gs_mutex  = new_mutex;
        new_mutex = NULL;
    }

    if (new_mutex != NULL)
    {
        (void)osMutexDelete(new_mutex);
    }

    return AT24C02_OK;
}

static at24c02_status_t prv_lock(uint8_t *locked)
{
    osStatus_t os_ret;

    *locked = 0U;

    if (osKernelGetState() != osKernelRunning)
    {
        return AT24C02_OK;
    }

    if (prv_ensure_mutex() != AT24C02_OK)
    {
        return AT24C02_ERR_IO;
    }

    os_ret = osMutexAcquire(gs_mutex, AT24C02_MUTEX_TIMEOUT_MS);
    if (os_ret != osOK)
    {
        return AT24C02_ERR_TIMEOUT;
    }

    *locked = 1U;
    return AT24C02_OK;
}

static void prv_unlock(uint8_t locked)
{
    if ((locked != 0U) && (gs_mutex != NULL))
    {
        (void)osMutexRelease(gs_mutex);
    }
}

static at24c02_status_t prv_check_range(uint8_t addr, uint16_t len)
{
    if (len == 0U)
    {
        return AT24C02_ERR_PARAM;
    }

    if (((uint32_t)addr + (uint32_t)len) > (uint32_t)AT24C02_TOTAL_SIZE)
    {
        return AT24C02_ERR_RANGE;
    }

    return AT24C02_OK;
}

static at24c02_status_t prv_read_unlocked(uint8_t addr, uint8_t *buf, uint16_t len)
{
    uint8_t drv_ret;

    drv_ret = at24cxx_read(&gs_handle, (uint32_t)addr, buf, len);
    return prv_map_drv_err(drv_ret);
}

static at24c02_status_t prv_write_unlocked(uint8_t addr, const uint8_t *buf, uint16_t len)
{
    uint8_t drv_ret;

    /* driver_at24cxx 与 HAL_I2C_Mem_Write 均仅读取 buf，不修改缓冲区内容 */
    drv_ret = at24cxx_write(&gs_handle, (uint32_t)addr, (uint8_t *)buf, len);
    return prv_map_drv_err(drv_ret);
}

/**
 * @brief  无锁写前比对更新：按 16B 小块读回，仅写入发生变化的连续子区间
 */
static at24c02_status_t prv_update_unlocked(uint8_t addr, const uint8_t *buf, uint16_t len)
{
    uint8_t          verify_buf[AT24C02_CHUNK_SIZE];
    uint16_t         offset = 0U;
    at24c02_status_t status;

    while (offset < len)
    {
        uint16_t chunk      = len - offset;
        uint16_t diff_start = 0U;
        uint16_t diff_end   = 0U;
        uint8_t  has_diff   = 0U;
        uint16_t i;

        if (chunk > AT24C02_CHUNK_SIZE)
        {
            chunk = AT24C02_CHUNK_SIZE;
        }

        status = prv_read_unlocked((uint8_t)(addr + offset), verify_buf, chunk);
        if (status != AT24C02_OK)
        {
            return status;
        }

        for (i = 0U; i < chunk; i++)
        {
            if (verify_buf[i] != buf[offset + i])
            {
                if (has_diff == 0U)
                {
                    diff_start = i;
                    has_diff   = 1U;
                }
                diff_end = i;
            }
        }

        if (has_diff != 0U)
        {
            status = prv_write_unlocked((uint8_t)(addr + offset + diff_start),
                                        &buf[offset + diff_start],
                                        (uint16_t)(diff_end - diff_start + 1U));
            if (status != AT24C02_OK)
            {
                return status;
            }
        }

        offset = (uint16_t)(offset + chunk);
    }

    return AT24C02_OK;
}

/**
 * @brief  计算 CRC16-CCITT (Poly=0x1021, Init=0xFFFF)
 */
static uint16_t prv_crc16_update(uint16_t crc, const uint8_t *data, uint16_t len)
{
    uint16_t i;
    uint8_t  bit;

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

/* ============================================================================
 * 第三部分: 对外应用接口层 (AT24C02_*)
 * ============================================================================ */

at24c02_status_t AT24C02_Init(void)
{
    uint8_t          drv_ret;
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    status = prv_ensure_mutex();
    if (status != AT24C02_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited != 0U)
    {
        prv_unlock(locked);
        return AT24C02_OK;
    }

    DRIVER_AT24CXX_LINK_INIT(&gs_handle, at24cxx_handle_t);
    DRIVER_AT24CXX_LINK_IIC_INIT(&gs_handle, prv_iic_init);
    DRIVER_AT24CXX_LINK_IIC_DEINIT(&gs_handle, prv_iic_deinit);
    DRIVER_AT24CXX_LINK_IIC_READ(&gs_handle, prv_iic_read);
    DRIVER_AT24CXX_LINK_IIC_WRITE(&gs_handle, prv_iic_write);
    DRIVER_AT24CXX_LINK_IIC_READ_ADDRESS16(&gs_handle, prv_iic_read_address16);
    DRIVER_AT24CXX_LINK_IIC_WRITE_ADDRESS16(&gs_handle, prv_iic_write_address16);
    DRIVER_AT24CXX_LINK_DELAY_MS(&gs_handle, prv_delay_ms);
    DRIVER_AT24CXX_LINK_DEBUG_PRINT(&gs_handle, prv_debug_print);

    drv_ret = at24cxx_set_type(&gs_handle, AT24C02);
    if (drv_ret != 0U)
    {
        prv_unlock(locked);
        return prv_map_drv_err(drv_ret);
    }

    /* 原理图 U24: A2/A1/A0 均接地 -> 8-bit 地址 0xA0 */
    drv_ret = at24cxx_set_addr_pin(&gs_handle, AT24CXX_ADDRESS_A000);
    if (drv_ret != 0U)
    {
        prv_unlock(locked);
        return prv_map_drv_err(drv_ret);
    }

    drv_ret = at24cxx_init(&gs_handle);
    if (drv_ret != 0U)
    {
        prv_unlock(locked);
        return prv_map_drv_err(drv_ret);
    }

    /* 探测器件是否在线应答，防止硬件异常时伪成功 */
    if (HAL_I2C_IsDeviceReady(&hi2c1,
                              (uint16_t)gs_handle.iic_addr,
                              AT24C02_READY_TRIALS,
                              AT24C02_I2C_TIMEOUT_MS) != HAL_OK)
    {
        (void)at24cxx_deinit(&gs_handle);
        prv_unlock(locked);
        return AT24C02_ERR_IO;
    }

    gs_inited = 1U;
    prv_unlock(locked);

    return AT24C02_OK;
}

at24c02_status_t AT24C02_DeInit(void)
{
    uint8_t          drv_ret;
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    drv_ret = at24cxx_deinit(&gs_handle);
    if (drv_ret == 0U)
    {
        gs_inited = 0U;
    }

    prv_unlock(locked);
    return prv_map_drv_err(drv_ret);
}

at24c02_status_t AT24C02_IsReady(uint32_t trials)
{
    HAL_StatusTypeDef hal_ret;
    uint8_t           locked = 0U;
    at24c02_status_t  status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    if (trials == 0U)
    {
        trials = AT24C02_READY_TRIALS;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    hal_ret = HAL_I2C_IsDeviceReady(&hi2c1,
                                    (uint16_t)gs_handle.iic_addr,
                                    trials,
                                    AT24C02_I2C_TIMEOUT_MS);

    prv_unlock(locked);
    return (hal_ret == HAL_OK) ? AT24C02_OK : AT24C02_ERR_IO;
}

at24c02_status_t AT24C02_GetInfo(at24cxx_info_t *info)
{
    if (info == NULL)
    {
        return AT24C02_ERR_PARAM;
    }

    return prv_map_drv_err(at24cxx_info(info));
}

at24c02_status_t AT24C02_Read(uint8_t addr, uint8_t *buf, uint16_t len)
{
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    if (buf == NULL)
    {
        return AT24C02_ERR_PARAM;
    }

    status = prv_check_range(addr, len);
    if (status != AT24C02_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    status = prv_read_unlocked(addr, buf, len);
    prv_unlock(locked);

    return status;
}

at24c02_status_t AT24C02_Write(uint8_t addr, const uint8_t *buf, uint16_t len)
{
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    if (buf == NULL)
    {
        return AT24C02_ERR_PARAM;
    }

    status = prv_check_range(addr, len);
    if (status != AT24C02_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    status = prv_write_unlocked(addr, buf, len);
    prv_unlock(locked);

    return status;
}

at24c02_status_t AT24C02_Update(uint8_t addr, const uint8_t *buf, uint16_t len)
{
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    if (buf == NULL)
    {
        return AT24C02_ERR_PARAM;
    }

    status = prv_check_range(addr, len);
    if (status != AT24C02_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    status = prv_update_unlocked(addr, buf, len);
    prv_unlock(locked);

    return status;
}

at24c02_status_t AT24C02_ReadByte(uint8_t addr, uint8_t *data)
{
    return AT24C02_Read(addr, data, 1U);
}

at24c02_status_t AT24C02_WriteByte(uint8_t addr, uint8_t data)
{
    return AT24C02_Update(addr, &data, 1U);
}

at24c02_status_t AT24C02_Erase(uint8_t addr, uint16_t len, uint8_t fill_byte)
{
    uint8_t          fill_buf[AT24C02_CHUNK_SIZE];
    uint16_t         offset = 0U;
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    status = prv_check_range(addr, len);
    if (status != AT24C02_OK)
    {
        return status;
    }

    memset(fill_buf, (int)fill_byte, sizeof(fill_buf));

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    while (offset < len)
    {
        uint16_t chunk = len - offset;
        if (chunk > AT24C02_CHUNK_SIZE)
        {
            chunk = AT24C02_CHUNK_SIZE;
        }

        status = prv_update_unlocked((uint8_t)(addr + offset), fill_buf, chunk);
        if (status != AT24C02_OK)
        {
            prv_unlock(locked);
            return status;
        }

        offset = (uint16_t)(offset + chunk);
    }

    prv_unlock(locked);
    return AT24C02_OK;
}

at24c02_status_t AT24C02_WriteRecord(uint8_t addr, const void *data, uint16_t len)
{
    uint8_t          hdr[AT24C02_RECORD_HEADER_SIZE];
    const uint8_t   *payload = (const uint8_t *)data;
    uint16_t         crc;
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    if ((data == NULL) || (len == 0U))
    {
        return AT24C02_ERR_PARAM;
    }

    if (((uint32_t)addr + (uint32_t)AT24C02_RECORD_HEADER_SIZE + (uint32_t)len) > (uint32_t)AT24C02_TOTAL_SIZE)
    {
        return AT24C02_ERR_RANGE;
    }

    /* 小端序组装头部前 4 字节: Magic(2) + Len(2) */
    hdr[0] = (uint8_t)(AT24C02_RECORD_MAGIC & 0xFFU);
    hdr[1] = (uint8_t)((AT24C02_RECORD_MAGIC >> 8) & 0xFFU);
    hdr[2] = (uint8_t)(len & 0xFFU);
    hdr[3] = (uint8_t)((len >> 8) & 0xFFU);

    /* CRC16 覆盖 Magic + Len + Payload */
    crc = prv_crc16_update(0xFFFFU, hdr, 4U);
    crc = prv_crc16_update(crc, payload, len);
    hdr[4] = (uint8_t)(crc & 0xFFU);
    hdr[5] = (uint8_t)((crc >> 8) & 0xFFU);

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    /* 先写负载再写校验头，降低中途掉电导致旧头误判有效的风险 */
    status = prv_update_unlocked((uint8_t)(addr + AT24C02_RECORD_HEADER_SIZE), payload, len);
    if (status == AT24C02_OK)
    {
        status = prv_update_unlocked(addr, hdr, AT24C02_RECORD_HEADER_SIZE);
    }

    prv_unlock(locked);
    return status;
}

at24c02_status_t AT24C02_ReadRecord(uint8_t addr, void *data, uint16_t len)
{
    uint8_t          hdr[AT24C02_RECORD_HEADER_SIZE];
    uint8_t         *payload = (uint8_t *)data;
    uint16_t         magic;
    uint16_t         stored_len;
    uint16_t         stored_crc;
    uint16_t         calc_crc;
    uint8_t          locked = 0U;
    at24c02_status_t status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    if ((data == NULL) || (len == 0U))
    {
        return AT24C02_ERR_PARAM;
    }

    if (((uint32_t)addr + (uint32_t)AT24C02_RECORD_HEADER_SIZE + (uint32_t)len) > (uint32_t)AT24C02_TOTAL_SIZE)
    {
        return AT24C02_ERR_RANGE;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    status = prv_read_unlocked(addr, hdr, AT24C02_RECORD_HEADER_SIZE);
    if (status != AT24C02_OK)
    {
        prv_unlock(locked);
        return status;
    }

    magic      = (uint16_t)((uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8));
    stored_len = (uint16_t)((uint16_t)hdr[2] | ((uint16_t)hdr[3] << 8));
    stored_crc = (uint16_t)((uint16_t)hdr[4] | ((uint16_t)hdr[5] << 8));

    if ((magic != AT24C02_RECORD_MAGIC) || (stored_len != len))
    {
        prv_unlock(locked);
        return AT24C02_ERR_CRC;
    }

    status = prv_read_unlocked((uint8_t)(addr + AT24C02_RECORD_HEADER_SIZE), payload, len);
    if (status != AT24C02_OK)
    {
        prv_unlock(locked);
        return status;
    }

    calc_crc = prv_crc16_update(0xFFFFU, hdr, 4U);
    calc_crc = prv_crc16_update(calc_crc, payload, len);

    prv_unlock(locked);
    return (calc_crc == stored_crc) ? AT24C02_OK : AT24C02_ERR_CRC;
}

#if (AT24C02_ENABLE_SELFTEST == 1)
at24c02_status_t AT24C02_SelfTest(uint8_t test_addr)
{
    uint8_t          backup[AT24C02_SELFTEST_LEN];
    uint8_t          pattern[AT24C02_SELFTEST_LEN];
    uint8_t          readback[AT24C02_SELFTEST_LEN];
    uint16_t         i;
    uint8_t          locked = 0U;
    at24c02_status_t status;
    at24c02_status_t restore_status;

    if (prv_in_isr() != 0U)
    {
        return AT24C02_ERR_ISR;
    }

    status = prv_check_range(test_addr, AT24C02_SELFTEST_LEN);
    if (status != AT24C02_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != AT24C02_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return AT24C02_ERR_NOT_INIT;
    }

    /* 1. 备份原有数据 */
    status = prv_read_unlocked(test_addr, backup, AT24C02_SELFTEST_LEN);
    if (status != AT24C02_OK)
    {
        prv_unlock(locked);
        return status;
    }

    /* 2. 生成与原值不同的跨页测试样式 */
    for (i = 0U; i < AT24C02_SELFTEST_LEN; i++)
    {
        uint8_t mask = (uint8_t)(0x5AU ^ (uint8_t)(i * 0x11U));
        if (mask == 0U)
        {
            mask = 0xA5U;
        }
        pattern[i] = (uint8_t)(backup[i] ^ mask);
    }

    /* 3. 写入并回读比对 */
    status = prv_write_unlocked(test_addr, pattern, AT24C02_SELFTEST_LEN);
    if (status == AT24C02_OK)
    {
        status = prv_read_unlocked(test_addr, readback, AT24C02_SELFTEST_LEN);
        if ((status == AT24C02_OK) && (memcmp(pattern, readback, AT24C02_SELFTEST_LEN) != 0))
        {
            status = AT24C02_ERR_IO;
        }
    }

    /* 4. 无论测试结果如何，均恢复原有数据 */
    restore_status = prv_write_unlocked(test_addr, backup, AT24C02_SELFTEST_LEN);
    if ((status == AT24C02_OK) && (restore_status != AT24C02_OK))
    {
        status = restore_status;
    }

    prv_unlock(locked);
    return status;
}
#endif
