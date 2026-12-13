/*
 * DMA BSP —— 对 HPM HDMA（外设 DMA）的一层薄封装
 *
 * 目的：
 *   UART / SPI 的 DMA 收发共用同一条 IRQn_HDMA 中断，必须有统一的
 *   中断入口和通道注册表，否则两个驱动各写一个 ISR 会重复定义。
 *
 * 面向对象：通道 = 资源，注册时绑定回调，回调里回到各自的对象。
 */

#ifndef BSP_DMA_H
#define BSP_DMA_H

#include "bsp_common.h"
#include "hpm_dma_drv.h"
#include "hpm_dmamux_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_DMA_INVALID_CH      (0xFFU)
#define BSP_DMA_CH_COUNT        (DMA_SOC_CHANNEL_NUM)

/* 回调事件位 */
#define BSP_DMA_EV_TC           BSP_BIT(0)
#define BSP_DMA_EV_ERROR        BSP_BIT(1)
#define BSP_DMA_EV_ABORT        BSP_BIT(2)

/**
 * @brief DMA 完成/错误回调（中断上下文）
 * @param ch   通道号
 * @param events BSP_DMA_EV_xxx
 * @param user 上层上下文
 */
typedef void (*Bsp_Dma_Cb_t)(uint8_t ch, uint32_t events, void *user);

/** 绑定通道回调（不启动传输） */
Bsp_Status_t Bsp_Dma_Attach(uint8_t ch, Bsp_Dma_Cb_t cb, void *user);
/** 解绑并停止通道 */
Bsp_Status_t Bsp_Dma_Detach(uint8_t ch);

/**
 * @brief 内存 -> 外设寄存器（例如 UART THR / SPI DATA）
 * @param ch           HDMA 通道 0..7
 * @param src          源地址（内存）
 * @param dst_reg      目的寄存器地址（固定不递增）
 * @param len          字节数
 * @param dmamux_src   HPM_DMA_SRC_xxx（外设请求线）
 */
Bsp_Status_t Bsp_Dma_Mem_To_Periph(uint8_t ch, const void *src, volatile void *dst_reg,
                                   uint32_t len, uint8_t dmamux_src);

/**
 * @brief 外设寄存器 -> 内存（例如 UART RBR / SPI DATA）
 */
Bsp_Status_t Bsp_Dma_Periph_To_Mem(uint8_t ch, volatile const void *src_reg, void *dst,
                                   uint32_t len, uint8_t dmamux_src);

/** 停止通道（可安全地在回调里调用） */
void     Bsp_Dma_Stop(uint8_t ch);
/** 剩余字节数 */
uint32_t Bsp_Dma_Remaining(uint8_t ch);
/** 通道是否还在搬运 */
bool     Bsp_Dma_Busy(uint8_t ch);

#ifdef __cplusplus
}
#endif

#endif /* BSP_DMA_H */
