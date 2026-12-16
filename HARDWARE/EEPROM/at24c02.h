/**
 * @file    at24c02.h
 * @brief   AT24C02 EEPROM STM32H7 HAL 应用层封装接口
 * @note    对应原理图 U24 (AT24C02):
 *          - I2C 总线 : I2C1 (PB8=SCL, PB9=SDA, 外部 5.1k 上拉, 100kHz)
 *          - 地址引脚 : A2/A1/A0 全部接地 -> 7-bit 0x50 / 8-bit 0xA0
 *          - 写保护   : WP 接地 (硬件永久关闭写保护)
 *          - 并发安全 : 内部通过 CMSIS-RTOS V2 互斥锁保护事务，禁止在 ISR 中调用
 */

#ifndef AT24C02_H
#define AT24C02_H

#include <stdint.h>
#include "driver_at24cxx.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= 硬件与参数配置 ============================= */

#define AT24C02_TOTAL_SIZE          256U    /* AT24C02 总容量: 256 Bytes (0x00 ~ 0xFF) */
#define AT24C02_PAGE_SIZE           8U      /* AT24C02 页大小: 8 Bytes */
#define AT24C02_I2C_TIMEOUT_MS      100U    /* 单次 HAL I2C 传输超时 (ms) */
#define AT24C02_MUTEX_TIMEOUT_MS    500U    /* 获取 RTOS 互斥锁超时 (ms) */
#define AT24C02_READY_TRIALS        3U      /* 器件在位检测默认重试次数 */
#define AT24C02_RECORD_HEADER_SIZE  6U      /* Record 头部开销: Magic(2) + Len(2) + CRC16(2) */
#define AT24C02_SELFTEST_LEN        12U     /* 无损自检测试字节数 (覆盖跨 8B 页边界) */

/* 调试输出开关: 已接入 ulog 异步串口日志（无半主机依赖），默认开启 */
#ifndef AT24C02_DEBUG_ENABLE
#define AT24C02_DEBUG_ENABLE        1
#endif

/* 无损跨页自检接口开关 */
#ifndef AT24C02_ENABLE_SELFTEST
#define AT24C02_ENABLE_SELFTEST     1
#endif

/* ============================= 状态码定义 ============================= */

typedef enum
{
    AT24C02_OK = 0,         /* 操作成功 */
    AT24C02_ERR_PARAM,      /* 参数非法 (空指针或长度为 0) */
    AT24C02_ERR_NOT_INIT,   /* 模块未初始化 */
    AT24C02_ERR_RANGE,      /* 地址或长度超出 256B 容量范围 */
    AT24C02_ERR_IO,         /* I2C 通信失败或器件无应答 */
    AT24C02_ERR_TIMEOUT,    /* 获取互斥锁或总线超时 */
    AT24C02_ERR_ISR,        /* 禁止在中断上下文调用 */
    AT24C02_ERR_CRC,        /* Record 魔数、长度或 CRC16 校验失败 */
} at24c02_status_t;

/* ============================= 生命周期与诊断 ============================= */

/**
 * @brief  初始化 AT24C02 应用层与底层驱动，并检测芯片在线
 * @note   支持幂等调用；兼容调度器启动前后调用，但禁止在 ISR 中调用
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_Init(void);

/**
 * @brief  反初始化 AT24C02 驱动句柄（不会反初始化共享的 I2C1 外设）
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_DeInit(void);

/**
 * @brief  检测 AT24C02 是否在线或内部写周期是否完成
 * @param  trials 探测次数，传 0 时使用默认值 AT24C02_READY_TRIALS
 * @retval AT24C02_OK 器件就绪，否则返回错误码
 */
at24c02_status_t AT24C02_IsReady(uint32_t trials);

/**
 * @brief  获取底层驱动芯片元信息
 * @param  info 输出信息结构体指针
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_GetInfo(at24cxx_info_t *info);

/* ============================= 基础数据读写 ============================= */

/**
 * @brief  从指定起始地址连续读取数据
 * @param  addr 起始地址 (0x00 ~ 0xFF)
 * @param  buf  接收缓冲区指针
 * @param  len  读取字节数 (len > 0 且 addr + len <= 256)
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_Read(uint8_t addr, uint8_t *buf, uint16_t len);

/**
 * @brief  向指定起始地址写入数据（底层自动按 8B 页边界拆分）
 * @param  addr 起始地址 (0x00 ~ 0xFF)
 * @param  buf  待写入数据指针
 * @param  len  写入字节数 (len > 0 且 addr + len <= 256)
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_Write(uint8_t addr, const uint8_t *buf, uint16_t len);

/**
 * @brief  写前比对更新（仅写入与 EEPROM 原值不同的字节区间，减少擦写损耗与耗时）
 * @param  addr 起始地址 (0x00 ~ 0xFF)
 * @param  buf  目标数据指针
 * @param  len  字节数 (len > 0 且 addr + len <= 256)
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_Update(uint8_t addr, const uint8_t *buf, uint16_t len);

/**
 * @brief  读取单字节
 * @param  addr 目标地址 (0x00 ~ 0xFF)
 * @param  data 输出字节指针
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_ReadByte(uint8_t addr, uint8_t *data);

/**
 * @brief  写入单字节（内部采用写前比对，值未变化时不触发物理写）
 * @param  addr 目标地址 (0x00 ~ 0xFF)
 * @param  data 待写入字节
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_WriteByte(uint8_t addr, uint8_t data);

/**
 * @brief  使用指定填充字节擦除/填充指定地址区间
 * @param  addr      起始地址 (0x00 ~ 0xFF)
 * @param  len       擦除字节数 (len > 0 且 addr + len <= 256)
 * @param  fill_byte 填充值（常见为 0xFF 或 0x00）
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_Erase(uint8_t addr, uint16_t len, uint8_t fill_byte);

/* ============================= 结构化参数存取 ============================= */

/**
 * @brief  写入带完整校验头（Magic + Len + CRC16-CCITT）的参数块
 * @note   实际占用 EEPROM 空间为 len + AT24C02_RECORD_HEADER_SIZE (len + 6) 字节；
 *         先更新负载区再更新校验头，降低写半途掉电引入伪有效数据的风险
 * @param  addr 起始地址 (0x00 ~ 0xFF)
 * @param  data 参数结构体/缓冲区指针
 * @param  len  有效负载长度 (len > 0 且 addr + len + 6 <= 256)
 * @retval at24c02_status_t
 */
at24c02_status_t AT24C02_WriteRecord(uint8_t addr, const void *data, uint16_t len);

/**
 * @brief  读取并校验带头部（Magic + Len + CRC16-CCITT）的参数块
 * @note   首次上电（全 0xFF）或存储损坏时返回 AT24C02_ERR_CRC，此时 data 内容不可信
 * @param  addr 起始地址 (0x00 ~ 0xFF)
 * @param  data 输出参数结构体/缓冲区指针
 * @param  len  期望的有效负载长度 (需与写入时一致)
 * @retval AT24C02_OK 校验通过，AT24C02_ERR_CRC 校验失败，或其他错误码
 */
at24c02_status_t AT24C02_ReadRecord(uint8_t addr, void *data, uint16_t len);

/* ============================= 板级无损自检 ============================= */

#if (AT24C02_ENABLE_SELFTEST == 1)
/**
 * @brief  对指定起始地址执行 12 字节跨页无损读写自检
 * @note   先备份原数据 -> 写入按位变换样式 -> 回读比对 -> 恢复原数据
 * @param  test_addr 起始测试地址（需满足 test_addr + AT24C02_SELFTEST_LEN <= 256，推荐 0x06 测试跨页）
 * @retval AT24C02_OK 自检通过，否则返回错误码
 */
at24c02_status_t AT24C02_SelfTest(uint8_t test_addr);
#endif

#ifdef __cplusplus
}
#endif

#endif /* AT24C02_H */
