/*
 * 野火 HPM6750 开发板 时钟树实现
 *
 * 参考 HPM Pinmux Tool 生成的 hpm6750evk2/clock.c，删掉板上没用到的外设，
 * 只保留本工程实际使用的外设时钟节点。
 */

#include "clock.h"

#include "hpm_soc.h"
#include "hpm_clock_drv.h"
#include "hpm_pllctl_drv.h"

/* ------------------------------------------------------------------------ *
 * 基础时钟
 * ------------------------------------------------------------------------ */
void init_board_clock(void)
{
    clock_add_to_group(clock_cpu0, 0);
    clock_add_to_group(clock_mchtmr0, 0);

    clock_add_to_group(clock_axi0, 0);
    clock_add_to_group(clock_axi1, 0);
    clock_add_to_group(clock_axi2, 0);
    clock_add_to_group(clock_ahb, 0);

    clock_add_to_group(clock_xdma, 0);
    clock_add_to_group(clock_hdma, 0);

    clock_add_to_group(clock_xpi0, 0);
    clock_add_to_group(clock_ram0, 0);
    clock_add_to_group(clock_ram1, 0);
    clock_add_to_group(clock_lmm0, 0);
    clock_add_to_group(clock_lmm1, 0);

    clock_add_to_group(clock_gpio, 0);
    clock_add_to_group(clock_ptpc, 0);
}

void init_board_cpu1_clock(void)
{
    clock_add_to_group(clock_cpu1, 1);
    clock_add_to_group(clock_mchtmr1, 1);
}

void init_board_clock_source(void)
{
    /* CPU0 / CPU1 = PLL0 clk0 */
    clock_set_source_divider(clock_cpu0, clk_src_pll0_clk0, 1);
    clock_set_source_divider(clock_cpu1, clk_src_pll0_clk0, 1);

    /* AHB = PLL1 clk1 / 2 = 200MHz */
    clock_set_source_divider(clock_ahb, clk_src_pll1_clk1, 2);

    /* 机器定时器固定 24MHz，方便做 us 级延时 */
    clock_set_source_divider(clock_mchtmr0, clk_src_osc24m, 1);
    clock_set_source_divider(clock_mchtmr1, clk_src_osc24m, 1);
}

/* ------------------------------------------------------------------------ *
 * UART
 * ------------------------------------------------------------------------ */
void init_uart0_clock(void)  { clock_add_to_group(clock_uart0, 0); }
void init_uart1_clock(void)  { clock_add_to_group(clock_uart1, 0); }
void init_uart7_clock(void)  { clock_add_to_group(clock_uart7, 0); }
void init_uart10_clock(void) { clock_add_to_group(clock_uart10, 0); }

/* ------------------------------------------------------------------------ *
 * CAN：源时钟 PLL1 clk1 / 5 = 80MHz，符合 CAN 位时序对时钟的要求
 * ------------------------------------------------------------------------ */
void init_can2_clock(void)
{
    clock_set_source_divider(clock_can2, clk_src_pll1_clk1, 5);
    clock_add_to_group(clock_can2, 0);
}

/* ------------------------------------------------------------------------ *
 * SPI / I2C
 * ------------------------------------------------------------------------ */
void init_spi2_clock(void)
{
    clock_add_to_group(clock_spi2, 0);
}

void init_i2c0_clock(void)
{
    clock_add_to_group(clock_i2c0, 0);
}

void init_i2c3_clock(void)
{
    clock_add_to_group(clock_i2c3, 0);
}

/* ------------------------------------------------------------------------ *
 * ENET：板上两片 LAN8720 都输出 50MHz 参考时钟给 MCU，
 *       所以这里只是把 ETH 时钟入组（不分频、也不使能内部参考时钟输出）。
 * ------------------------------------------------------------------------ */
void init_enet0_rmii_clock(void)
{
    clock_add_to_group(clock_eth0, 0);
}

void init_enet0_rmii_clock_group1(void)
{
    clock_add_to_group(clock_eth0, 1);
}

void init_enet1_rmii_clock(void)
{
    clock_add_to_group(clock_eth1, 0);
}

void init_enet1_rmii_clock_group1(void)
{
    clock_add_to_group(clock_eth1, 1);
}
