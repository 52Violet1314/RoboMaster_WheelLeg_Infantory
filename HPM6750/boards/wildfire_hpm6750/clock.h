/*
 * 野火 HPM6750 开发板 时钟树
 *
 * 与 SDK 官方 hpm6750evk2 的时钟规划保持一致：
 *   XTAL 24MHz -> PLL0 = 816MHz  -> CPU0/CPU1
 *              -> PLL1 = 400MHz  -> AXI/AHB(200MHz)、CAN(80MHz) 等
 * 外设时钟采用"按需入组"的方式，驱动初始化时调用对应 init_xxx_clock()。
 */

#ifndef WILDFIRE_HPM6750_CLOCK_H
#define WILDFIRE_HPM6750_CLOCK_H

#include "hpm_common.h"
#include "hpm_clock_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 基础时钟：CPU 域 + 常用总线/外设入组 */
void init_board_clock(void);
void init_board_cpu1_clock(void);
void init_board_clock_source(void);

/* UART */
void init_uart0_clock(void);
void init_uart1_clock(void);
void init_uart7_clock(void);
void init_uart10_clock(void);

/* CAN */
void init_can2_clock(void);

/* SPI / I2C */
void init_spi2_clock(void);
void init_i2c0_clock(void);
void init_i2c3_clock(void);

/* ENET（RMII，参考时钟由 PHY 提供） */
void init_enet0_rmii_clock(void);
void init_enet1_rmii_clock(void);
void init_enet0_rmii_clock_group1(void);
void init_enet1_rmii_clock_group1(void);

#ifdef __cplusplus
}
#endif

#endif /* WILDFIRE_HPM6750_CLOCK_H */
