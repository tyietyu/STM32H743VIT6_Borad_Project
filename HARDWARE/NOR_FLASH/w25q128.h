/**
 * @file    w25q128.h
 * @brief   W25Q128 QSPI NOR Flash STM32H7 HAL 应用层封装接口
 * @note    对应原理图 Page 1 U3 (W25Q128, 128Mbit / 16MB):
 *          - QSPI 引脚: PB10(NCS), PB2(CLK), PD11(IO0), PD12(IO1), PE2(IO2), PD13(IO3)
 *          - 默认模式 : Quad SPI (1-4-4 四线快读 0xEB / 1-1-4 四线页编程 0x32)，兼容 JV-IQ / JV-IM / FV 全系芯片
 *          - 并发安全 : 内部通过 CMSIS-RTOS V2 互斥锁保护事务，擦除等待期让出 CPU，禁止在 ISR 中调用
 */

#ifndef W25Q128_H
#define W25Q128_H

#include <stdint.h>
#include "driver_w25qxx.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= 硬件与参数配置 ============================= */

#define W25Q128_TOTAL_SIZE          (16U * 1024U * 1024U)   /* 总容量 16MB (0x000000 ~ 0xFFFFFF) */
#define W25Q128_BLOCK_64K_SIZE      (64U * 1024U)           /* 64KB 擦除块 */
#define W25Q128_BLOCK_32K_SIZE      (32U * 1024U)           /* 32KB 擦除块 */
#define W25Q128_SECTOR_SIZE         (4U * 1024U)            /* 4KB 最小擦除扇区 */
#define W25Q128_PAGE_SIZE           256U                    /* 256B 页编程单位 */

#define W25Q128_QSPI_TIMEOUT_MS     1000U                   /* 单次 HAL QSPI 基础超时 (ms) */
#define W25Q128_MUTEX_TIMEOUT_MS    5000U                   /* 获取 RTOS 互斥锁超时 (ms) */

/* 0: Quad SPI (1-4-4/1-1-4，兼容 JV-IQ/JV-IM/FV 全型号)；1: 全四线 QPI (仅 FV/JV-IM 支持) */
#ifndef W25Q128_USE_QPI_MODE
#define W25Q128_USE_QPI_MODE        0
#endif

/* 调试输出开关: 默认接入 ulog 异步串口日志 */
#ifndef W25Q128_DEBUG_ENABLE
#define W25Q128_DEBUG_ENABLE        1
#endif

/* 跨页读写擦除自检接口开关 */
#ifndef W25Q128_ENABLE_SELFTEST
#define W25Q128_ENABLE_SELFTEST     1
#endif

/* ============================= 状态码定义 ============================= */

typedef enum
{
    W25Q128_OK = 0,         /* 操作成功 */
    W25Q128_ERR_PARAM,      /* 参数非法 (空指针或长度为 0) */
    W25Q128_ERR_NOT_INIT,   /* 模块未初始化 */
    W25Q128_ERR_RANGE,      /* 地址或长度超出 16MB 容量范围 */
    W25Q128_ERR_ALIGN,      /* 地址或长度未满足页/扇区/块对齐要求 */
    W25Q128_ERR_IO,         /* QSPI 通信失败或器件异常 */
    W25Q128_ERR_ID,         /* 芯片 ID 校验不匹配 (期望 0xEF17) */
    W25Q128_ERR_TIMEOUT,    /* 获取互斥锁或擦写等待超时 */
    W25Q128_ERR_ISR,        /* 禁止在中断上下文调用 */
    W25Q128_ERR_VERIFY,     /* 自检回读比对失败 */
} w25q128_status_t;

/* ============================= 生命周期与识别 ============================= */

/**
 * @brief  初始化 W25Q128 应用层与底层驱动，核验芯片 ID 并使能 Quad 模式
 * @note   幂等安全；支持调度器启动前后调用；自动清除软复位残留的 QPI 状态；禁止 ISR 调用
 */
w25q128_status_t W25Q128_Init(void);

/**
 * @brief  反初始化 W25Q128 并使芯片进入 Power-Down 低功耗状态
 */
w25q128_status_t W25Q128_DeInit(void);

/**
 * @brief  读取 3 字节 JEDEC ID (厂商码 + 16 位器件类型/容量码)
 * @param  manufacturer 输出厂商 ID (Winbond 为 0xEF)，可为 NULL
 * @param  device_id    输出 16 位器件 ID (如 JV-IQ: 0x4018，JV-IM: 0x7018)，可为 NULL
 */
w25q128_status_t W25Q128_ReadJedecId(uint8_t *manufacturer, uint16_t *device_id);

/**
 * @brief  读取芯片 64-bit 出厂唯一 ID
 * @note   仅在 Quad SPI 模式 (W25Q128_USE_QPI_MODE == 0) 下可用
 */
w25q128_status_t W25Q128_ReadUniqueId(uint8_t uid[8]);

/**
 * @brief  获取底层驱动芯片元信息
 */
w25q128_status_t W25Q128_GetInfo(w25qxx_info_t *info);

/* ============================= 数据读写接口 ============================= */

/**
 * @brief  从指定起始地址连续读取数据（自动使用四线高速读）
 * @param  addr 起始地址 (0x000000 ~ 0xFFFFFF)
 * @param  buf  接收缓冲区指针
 * @param  len  读取字节数 (len > 0 且 addr + len <= 16MB)
 */
w25q128_status_t W25Q128_Read(uint32_t addr, uint8_t *buf, uint32_t len);

/**
 * @brief  任意地址/长度安全写入（底层自动按 4KB 扇区执行读-改-擦-写）
 * @note   适合小块配置/参数局部更新；若目标区间已预先擦除，建议使用 W25Q128_WriteNoErase 提升速度
 */
w25q128_status_t W25Q128_Write(uint32_t addr, const uint8_t *buf, uint32_t len);

/**
 * @brief  不擦除高速顺序写入（自动按 256B 页切分并使用四线页编程）
 * @note   调用前须确保目标区间已擦除为 0xFF，且起始地址满足 256B 页对齐 (addr % 256 == 0)
 */
w25q128_status_t W25Q128_WriteNoErase(uint32_t addr, const uint8_t *buf, uint32_t len);

/* ============================= 擦除控制接口 ============================= */

/**
 * @brief  擦除指定 4KB 扇区 (要求 addr % 4096 == 0)
 */
w25q128_status_t W25Q128_EraseSector4K(uint32_t addr);

/**
 * @brief  擦除指定 32KB 块 (要求 addr % 32768 == 0)
 */
w25q128_status_t W25Q128_EraseBlock32K(uint32_t addr);

/**
 * @brief  擦除指定 64KB 块 (要求 addr % 65536 == 0)
 */
w25q128_status_t W25Q128_EraseBlock64K(uint32_t addr);

/**
 * @brief  按 64KB/32KB/4KB 贪心组合擦除指定区间 [addr, addr + len)
 * @note   要求 addr 与 len 均满足 4KB 对齐
 */
w25q128_status_t W25Q128_EraseRange(uint32_t addr, uint32_t len);

/**
 * @brief  整片擦除 16MB 空间
 * @note   耗时约 40~200 秒，等待期间通过 osDelay 让出 CPU，但会持续占用模块互斥锁
 */
w25q128_status_t W25Q128_EraseChip(void);

/* ============================= 电源管理接口 ============================= */

/**
 * @brief  使能芯片深度掉电模式 (Power-Down)
 */
w25q128_status_t W25Q128_PowerDown(void);

/**
 * @brief  从深度掉电模式唤醒芯片
 */
w25q128_status_t W25Q128_WakeUp(void);

/* ============================= 板级自检接口 ============================= */

#if (W25Q128_ENABLE_SELFTEST == 1)
/**
 * @brief  对指定 4KB 对齐测试扇区执行“擦除 -> 跨 256B 页写入 512B -> 四线回读校验 -> 擦空”自检
 * @note   该操作会破坏指定测试扇区原有内容，请传入专用测试扇区（如末尾扇区 0x00FFF000）
 */
w25q128_status_t W25Q128_SelfTest(uint32_t sector_addr);
#endif

#ifdef __cplusplus
}
#endif

#endif /* W25Q128_H */
