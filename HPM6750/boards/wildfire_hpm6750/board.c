/*
 * 野火 HPM6750 开发板 板级支持
 *
 * 只做“板子”该做的事：时钟树、调试串口、PMP 属性、延时、外设引脚/时钟。
 * 外设的具体行为全部在 bsp/ 下用面向对象的方式实现。
 */

#include "board.h"

#include "clock.h"

#include "hpm_pcfg_drv.h"
#include "hpm_sysctl_drv.h"
#include "hpm_pllctl_drv.h"
#include "hpm_pmp_drv.h"
#include "hpm_enet_drv.h"

/* ------------------------------------------------------------------------ *
 * 调试串口
 * ------------------------------------------------------------------------ */
void board_init_console(void)
{
    console_config_t cfg;

    /* 先配引脚再开时钟：避免 UART RX 引脚切换复用瞬间的低电平被当成起始位 */
    board_uart_init_pins((UART_Type *) BOARD_CONSOLE_UART_BASE);
    init_uart0_clock();

    cfg.type = CONSOLE_TYPE_UART;
    cfg.base = (uint32_t) BOARD_CONSOLE_UART_BASE;
    cfg.src_freq_in_hz = clock_get_frequency(BOARD_CONSOLE_UART_CLK_NAME);
    cfg.baudrate = BOARD_CONSOLE_UART_BAUDRATE;

    if (status_success != console_init(&cfg)) {
        while (1) {
        }
    }
}

/* ------------------------------------------------------------------------ *
 * 时钟
 * ------------------------------------------------------------------------ */
void board_init_clock(void)
{
    uint32_t cpu0_freq = clock_get_frequency(clock_cpu0);

    if (cpu0_freq == PLLCTL_SOC_PLL_REFCLK_FREQ) {
        /* 外部 24MHz 晶振起振时间 ~9ms */
        pllctl_xtal_set_rampup_time(HPM_PLLCTL, 32UL * 1000UL * 9U);
        /* 预置位 1：PLL1=400MHz 等 */
        sysctl_clock_set_preset(HPM_SYSCTL, sysctl_preset_1);
    }

    init_board_clock();
    clock_connect_group_to_cpu(0, 0);

    init_board_cpu1_clock();
    clock_connect_group_to_cpu(1, 1);

    /* 816MHz 需要把内核电压抬到 1.275V（板上有外部 DCDC 时按需注释） */
    pcfg_dcdc_set_voltage(HPM_PCFG, 1275);

    if (status_success != pllctl_init_int_pll_with_freq(HPM_PLLCTL, 0, BOARD_CPU_FREQ)) {
        printf("Failed to set pll0_clk0 to %luHz\n", (uint32_t) BOARD_CPU_FREQ);
        while (1) {
        }
    }

    init_board_clock_source();
    clock_update_core_clock();
}

void board_print_clock_freq(void)
{
    printf("==========================\n");
    printf(" %s clock summary\n", BOARD_NAME);
    printf("==========================\n");
    printf("cpu0:\t\t%luHz\n", clock_get_frequency(clock_cpu0));
    printf("cpu1:\t\t%luHz\n", clock_get_frequency(clock_cpu1));
    printf("axi0:\t\t%luHz\n", clock_get_frequency(clock_axi0));
    printf("axi1:\t\t%luHz\n", clock_get_frequency(clock_axi1));
    printf("axi2:\t\t%luHz\n", clock_get_frequency(clock_axi2));
    printf("ahb:\t\t%luHz\n", clock_get_frequency(clock_ahb));
    printf("mchtmr0:\t%luHz\n", clock_get_frequency(clock_mchtmr0));
    printf("xpi0:\t\t%luHz\n", clock_get_frequency(clock_xpi0));
    printf("==========================\n");
}

void board_print_banner(void)
{
    printf("\n");
    printf("--------------------------------------------------\n");
    printf("  WildFire HPM6750 BSP (%s)\n", BOARD_NAME);
    printf("  RISC-V x2 @ %luMHz, AHB %luMHz\n",
           (uint32_t) (BOARD_CPU_FREQ / 1000000UL), (uint32_t) (BOARD_AHB_FREQ / 1000000UL));
    printf("--------------------------------------------------\n");
}

/* ------------------------------------------------------------------------ *
 * PMP：把 .noncacheable / .share_mem 段设成 non-cacheable
 *       DMA 描述符、DMA 收发缓冲区全部依赖这一段
 * ------------------------------------------------------------------------ */
void board_init_pmp(void)
{
    uint32_t start_addr;
    uint32_t end_addr;
    uint32_t length;
    pmp_entry_t pmp_entry[16] = {0};
    uint8_t index = 0;

    extern uint32_t __noncacheable_start__[];
    extern uint32_t __noncacheable_end__[];
    start_addr = (uint32_t) __noncacheable_start__;
    end_addr = (uint32_t) __noncacheable_end__;
    length = end_addr - start_addr;
    if (length > 0U) {
        assert((length & (length - 1U)) == 0U);
        assert((start_addr & (length - 1U)) == 0U);
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
        index++;
    }

    extern uint32_t __share_mem_start__[];
    extern uint32_t __share_mem_end__[];
    start_addr = (uint32_t) __share_mem_start__;
    end_addr = (uint32_t) __share_mem_end__;
    length = end_addr - start_addr;
    if (length > 0U) {
        assert((length & (length - 1U)) == 0U);
        assert((start_addr & (length - 1U)) == 0U);
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
        index++;
    }

    pmp_config(&pmp_entry[0], index);
}

/* ------------------------------------------------------------------------ *
 * 板级入口
 * ------------------------------------------------------------------------ */
void board_init(void)
{
    /* 使用外部 DCDC 时不要打开下面这一句（内部 DCDC 切 DCM） */
    pcfg_dcdc_switch_to_dcm_mode(HPM_PCFG);

    board_init_clock();
    board_init_console();
    board_init_pmp();
}

/* ------------------------------------------------------------------------ *
 * 延时
 * ------------------------------------------------------------------------ */
void board_delay_us(uint32_t us)
{
    clock_cpu_delay_us(us);
}

void board_delay_ms(uint32_t ms)
{
    clock_cpu_delay_ms(ms);
}

uint32_t board_get_cpu_freq(void)
{
    return clock_get_frequency(clock_cpu0);
}

/* ------------------------------------------------------------------------ *
 * 外设时钟
 * ------------------------------------------------------------------------ */
uint32_t board_uart_init_clock(UART_Type *ptr)
{
    clock_name_t clk;

    if (ptr == (UART_Type *) BOARD_CONSOLE_UART_BASE) {
        init_uart0_clock();
        clk = BOARD_CONSOLE_UART_CLK_NAME;
    } else if (ptr == (UART_Type *) BOARD_RS485_UART_BASE) {
        init_uart1_clock();
        clk = BOARD_RS485_UART_CLK_NAME;
    } else if (ptr == (UART_Type *) BOARD_RS232A_UART_BASE) {
        init_uart10_clock();
        clk = BOARD_RS232A_UART_CLK_NAME;
    } else if (ptr == (UART_Type *) BOARD_RS232B_UART_BASE) {
        init_uart7_clock();
        clk = BOARD_RS232B_UART_CLK_NAME;
    } else {
        return 0U;
    }

    return clock_get_frequency(clk);
}

uint8_t board_uart_get_tx_dma_req(UART_Type *ptr)
{
    if (ptr == (UART_Type *) BOARD_CONSOLE_UART_BASE) {
        return HPM_DMA_SRC_UART0_TX;
    }
    if (ptr == (UART_Type *) BOARD_RS485_UART_BASE) {
        return BOARD_RS485_TX_DMA_REQ;
    }
    if (ptr == (UART_Type *) BOARD_RS232A_UART_BASE) {
        return BOARD_RS232A_TX_DMA_REQ;
    }
    if (ptr == (UART_Type *) BOARD_RS232B_UART_BASE) {
        return BOARD_RS232B_TX_DMA_REQ;
    }
    return 0U;
}

uint8_t board_uart_get_rx_dma_req(UART_Type *ptr)
{
    if (ptr == (UART_Type *) BOARD_CONSOLE_UART_BASE) {
        return HPM_DMA_SRC_UART0_RX;
    }
    if (ptr == (UART_Type *) BOARD_RS485_UART_BASE) {
        return BOARD_RS485_RX_DMA_REQ;
    }
    if (ptr == (UART_Type *) BOARD_RS232A_UART_BASE) {
        return BOARD_RS232A_RX_DMA_REQ;
    }
    if (ptr == (UART_Type *) BOARD_RS232B_UART_BASE) {
        return BOARD_RS232B_RX_DMA_REQ;
    }
    return 0U;
}

uint8_t board_spi_get_tx_dma_req(SPI_Type *ptr)
{
    return (ptr == (SPI_Type *) BOARD_SPI_BASE) ? BOARD_SPI_TX_DMA_REQ : 0U;
}

uint8_t board_spi_get_rx_dma_req(SPI_Type *ptr)
{
    return (ptr == (SPI_Type *) BOARD_SPI_BASE) ? BOARD_SPI_RX_DMA_REQ : 0U;
}

uint32_t board_can_init_clock(CAN_Type *ptr)
{
    if (ptr != (CAN_Type *) BOARD_CAN_BASE) {
        return 0U;
    }

    init_can2_clock();
    return clock_get_frequency(BOARD_CAN_CLK_NAME);
}

uint32_t board_spi_init_clock(SPI_Type *ptr)
{
    if (ptr != (SPI_Type *) BOARD_SPI_BASE) {
        return 0U;
    }

    init_spi2_clock();
    return clock_get_frequency(BOARD_SPI_CLK_NAME);
}

uint32_t board_i2c_init_clock(I2C_Type *ptr)
{
    if (ptr == (I2C_Type *) BOARD_I2C_TOUCH_BASE) {
        init_i2c0_clock();
        return clock_get_frequency(BOARD_I2C_TOUCH_CLK_NAME);
    }

    if (ptr == (I2C_Type *) BOARD_I2C_AUDIO_BASE) {
        init_i2c3_clock();
        return clock_get_frequency(BOARD_I2C_AUDIO_CLK_NAME);
    }

    return 0U;
}

/* ------------------------------------------------------------------------ *
 * ENET 时钟：板上两片 LAN8720 都输出 50MHz 给 MCU 的 REF_CLK，
 *             internal_refclk 固定传 false。
 * ------------------------------------------------------------------------ */
hpm_stat_t board_enet_init_clock(ENET_Type *ptr, bool internal_refclk)
{
    if (ptr == (ENET_Type *) BOARD_ENET0_BASE) {
        init_enet0_rmii_clock();
    } else if (ptr == (ENET_Type *) BOARD_ENET1_BASE) {
        init_enet1_rmii_clock();
    } else {
        return status_invalid_argument;
    }

    enet_rmii_enable_clock(ptr, internal_refclk);

    return status_success;
}
