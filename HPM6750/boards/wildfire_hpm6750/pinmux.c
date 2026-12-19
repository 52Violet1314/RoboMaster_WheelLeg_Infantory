/*
 * 野火 HPM6750 开发板 引脚复用
 *
 * 全部按 board.h 里的宏建表，改板只需要改 board.h。
 */

#include "board.h"

#include "hpm_enet_drv.h"

/* ------------------------------------------------------------------------ *
 * 引脚表
 * ------------------------------------------------------------------------ */

/* UART0：DAP 虚拟串口 */
static const board_pin_t s_uart0_pins[] = {
    { BOARD_CONSOLE_UART_TX_PAD, BOARD_CONSOLE_UART_TX_FUNC, BOARD_PADCTL_OUT },
    { BOARD_CONSOLE_UART_RX_PAD, BOARD_CONSOLE_UART_RX_FUNC, BOARD_PADCTL_IN_PU },
    BOARD_PIN_END
};

/* UART1：RS485（方向脚单独由 board_rs485_de_init 初始化） */
static const board_pin_t s_uart1_pins[] = {
    { BOARD_RS485_UART_TX_PAD, BOARD_RS485_UART_TX_FUNC, BOARD_PADCTL_OUT },
    { BOARD_RS485_UART_RX_PAD, BOARD_RS485_UART_RX_FUNC, BOARD_PADCTL_IN_PU },
    { BOARD_RS485_DE_PAD,      BOARD_RS485_DE_FUNC,      BOARD_PADCTL_OUT_SLOW },
    BOARD_PIN_END
};

/* UART10：RS232 通道 A */
static const board_pin_t s_uart10_pins[] = {
    { BOARD_RS232A_UART_TX_PAD, BOARD_RS232A_UART_TX_FUNC, BOARD_PADCTL_OUT },
    { BOARD_RS232A_UART_RX_PAD, BOARD_RS232A_UART_RX_FUNC, BOARD_PADCTL_IN_PU },
    BOARD_PIN_END
};

/* UART7：RS232 通道 B */
static const board_pin_t s_uart7_pins[] = {
    { BOARD_RS232B_UART_TX_PAD, BOARD_RS232B_UART_TX_FUNC, BOARD_PADCTL_OUT },
    { BOARD_RS232B_UART_RX_PAD, BOARD_RS232B_UART_RX_FUNC, BOARD_PADCTL_IN_PU },
    BOARD_PIN_END
};

/* CAN2：TJA1042T，S 脚硬件接地，无 STB 控制 */
static const board_pin_t s_can2_pins[] = {
    { BOARD_CAN_TX_PAD, BOARD_CAN_TX_FUNC, BOARD_PADCTL_OUT },
    { BOARD_CAN_RX_PAD, BOARD_CAN_RX_FUNC, BOARD_PADCTL_IN_PU },
    BOARD_PIN_END
};

/* SPI2：IO 排针 J5 */
static const board_pin_t s_spi2_pins[] = {
    { BOARD_SPI_SCLK_PAD, BOARD_SPI_SCLK_FUNC, BOARD_PADCTL_OUT },
    { BOARD_SPI_MOSI_PAD, BOARD_SPI_MOSI_FUNC, BOARD_PADCTL_OUT },
    { BOARD_SPI_MISO_PAD, BOARD_SPI_MISO_FUNC, BOARD_PADCTL_IN_PU },
    { BOARD_SPI_CS_PAD,   BOARD_SPI_CS_FUNC,   BOARD_PADCTL_OUT },
    BOARD_PIN_END
};

/* I2C0：GT911 触摸（开漏 + 板上 10K 上拉） */
static const board_pin_t s_i2c0_pins[] = {
    { BOARD_I2C_TOUCH_SCL_PAD, BOARD_I2C_TOUCH_SCL_FUNC, BOARD_PADCTL_I2C_OD },
    { BOARD_I2C_TOUCH_SDA_PAD, BOARD_I2C_TOUCH_SDA_FUNC, BOARD_PADCTL_I2C_OD },
    { BOARD_TOUCH_RST_PAD,     BOARD_TOUCH_RST_FUNC,     BOARD_PADCTL_OUT_SLOW },
    BOARD_PIN_END
};

/* I2C3：WM8960 / 摄像头 SCCB */
static const board_pin_t s_i2c3_pins[] = {
    { BOARD_I2C_AUDIO_SCL_PAD, BOARD_I2C_AUDIO_SCL_FUNC, BOARD_PADCTL_I2C_OD },
    { BOARD_I2C_AUDIO_SDA_PAD, BOARD_I2C_AUDIO_SDA_FUNC, BOARD_PADCTL_I2C_OD },
    BOARD_PIN_END
};

/* ETH0：RMII + LAN8720 */
static const board_pin_t s_enet0_pins[] = {
    { BOARD_ENET0_MDC_PAD,    BOARD_ENET0_MDC_FUNC,    BOARD_PADCTL_ENET_TX },
    { BOARD_ENET0_MDIO_PAD,   BOARD_ENET0_MDIO_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET0_TXEN_PAD,   BOARD_ENET0_TXEN_FUNC,   BOARD_PADCTL_ENET_TX },
    { BOARD_ENET0_TXD0_PAD,   BOARD_ENET0_TXD0_FUNC,   BOARD_PADCTL_ENET_TX },
    { BOARD_ENET0_TXD1_PAD,   BOARD_ENET0_TXD1_FUNC,   BOARD_PADCTL_ENET_TX },
    { BOARD_ENET0_RXD0_PAD,   BOARD_ENET0_RXD0_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET0_RXD1_PAD,   BOARD_ENET0_RXD1_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET0_RXDV_PAD,   BOARD_ENET0_RXDV_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET0_REFCLK_PAD, BOARD_ENET0_REFCLK_FUNC, BOARD_PADCTL_IN_FLOAT },
    { BOARD_ENET0_RST_PAD,    BOARD_ENET0_RST_FUNC,    BOARD_PADCTL_OUT_SLOW },
    BOARD_PIN_END
};

/* ETH1：RMII + LAN8720（EtherCAT 用这一路） */
static const board_pin_t s_enet1_pins[] = {
    { BOARD_ENET1_MDC_PAD,    BOARD_ENET1_MDC_FUNC,    BOARD_PADCTL_ENET_TX },
    { BOARD_ENET1_MDIO_PAD,   BOARD_ENET1_MDIO_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET1_TXEN_PAD,   BOARD_ENET1_TXEN_FUNC,   BOARD_PADCTL_ENET_TX },
    { BOARD_ENET1_TXD0_PAD,   BOARD_ENET1_TXD0_FUNC,   BOARD_PADCTL_ENET_TX },
    { BOARD_ENET1_TXD1_PAD,   BOARD_ENET1_TXD1_FUNC,   BOARD_PADCTL_ENET_TX },
    { BOARD_ENET1_RXD0_PAD,   BOARD_ENET1_RXD0_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET1_RXD1_PAD,   BOARD_ENET1_RXD1_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET1_RXDV_PAD,   BOARD_ENET1_RXDV_FUNC,   BOARD_PADCTL_ENET_RX },
    { BOARD_ENET1_REFCLK_PAD, BOARD_ENET1_REFCLK_FUNC, BOARD_PADCTL_IN_FLOAT },
    { BOARD_ENET1_RST_PAD,    BOARD_ENET1_RST_FUNC,    BOARD_PADCTL_OUT_SLOW },
    BOARD_PIN_END
};

/* ------------------------------------------------------------------------ *
 * 实现
 * ------------------------------------------------------------------------ */
void board_pin_init(const board_pin_t *pins)
{
    if (pins == NULL) {
        return;
    }

    for (uint32_t i = 0U; pins[i].pad != 0xFFFFU; i++) {
        HPM_IOC->PAD[pins[i].pad].FUNC_CTL = pins[i].func_ctl;
        HPM_IOC->PAD[pins[i].pad].PAD_CTL  = pins[i].pad_ctl;
    }
}

void board_uart_init_pins(UART_Type *ptr)
{
    if (ptr == (UART_Type *) BOARD_CONSOLE_UART_BASE) {
        board_pin_init(s_uart0_pins);
    } else if (ptr == (UART_Type *) BOARD_RS485_UART_BASE) {
        board_pin_init(s_uart1_pins);
        board_rs485_de_init();
    } else if (ptr == (UART_Type *) BOARD_RS232A_UART_BASE) {
        board_pin_init(s_uart10_pins);
    } else if (ptr == (UART_Type *) BOARD_RS232B_UART_BASE) {
        board_pin_init(s_uart7_pins);
    } else {
        /* 其它 UART 未在板上引出 */
    }
}

void board_can_init_pins(CAN_Type *ptr)
{
    if (ptr == (CAN_Type *) BOARD_CAN_BASE) {
        board_pin_init(s_can2_pins);
    }
}

void board_spi_init_pins(SPI_Type *ptr)
{
    if (ptr == (SPI_Type *) BOARD_SPI_BASE) {
        board_pin_init(s_spi2_pins);
    }
}

void board_i2c_init_pins(I2C_Type *ptr)
{
    if (ptr == (I2C_Type *) BOARD_I2C_TOUCH_BASE) {
        board_pin_init(s_i2c0_pins);
        /* 触摸复位脚默认释放（高） */
        gpio_set_pin_output_with_initial(BOARD_TOUCH_RST_GPIO, BOARD_TOUCH_RST_GPIO_INDEX,
                                         BOARD_TOUCH_RST_GPIO_PIN, 1);
    } else if (ptr == (I2C_Type *) BOARD_I2C_AUDIO_BASE) {
        board_pin_init(s_i2c3_pins);
    }
}

void board_rs485_de_init(void)
{
    /* 默认接收：DE=0, /RE=0（MAX3485 低电平使能接收） */
    gpio_set_pin_output_with_initial(BOARD_RS485_DE_GPIO, BOARD_RS485_DE_GPIO_INDEX,
                                     BOARD_RS485_DE_GPIO_PIN, 0);
}

void board_rs485_de_write(bool transmit)
{
    gpio_write_pin(BOARD_RS485_DE_GPIO, BOARD_RS485_DE_GPIO_INDEX,
                   BOARD_RS485_DE_GPIO_PIN, transmit ? 1U : 0U);
}

hpm_stat_t board_enet_init_pins(ENET_Type *ptr)
{
    if (ptr == (ENET_Type *) BOARD_ENET0_BASE) {
        board_pin_init(s_enet0_pins);
        /* 先保持复位，等 board_enet_reset_phy 释放 */
        gpio_set_pin_output_with_initial(BOARD_ENET0_RST_GPIO, BOARD_ENET0_RST_GPIO_INDEX,
                                         BOARD_ENET0_RST_GPIO_PIN, 0);
    } else if (ptr == (ENET_Type *) BOARD_ENET1_BASE) {
        board_pin_init(s_enet1_pins);
        gpio_set_pin_output_with_initial(BOARD_ENET1_RST_GPIO, BOARD_ENET1_RST_GPIO_INDEX,
                                         BOARD_ENET1_RST_GPIO_PIN, 0);
    } else {
        return status_invalid_argument;
    }

    return status_success;
}

hpm_stat_t board_enet_reset_phy(ENET_Type *ptr)
{
    if (ptr == (ENET_Type *) BOARD_ENET0_BASE) {
        gpio_write_pin(BOARD_ENET0_RST_GPIO, BOARD_ENET0_RST_GPIO_INDEX, BOARD_ENET0_RST_GPIO_PIN, 0);
        board_delay_ms(2);
        gpio_write_pin(BOARD_ENET0_RST_GPIO, BOARD_ENET0_RST_GPIO_INDEX, BOARD_ENET0_RST_GPIO_PIN, 1);
    } else if (ptr == (ENET_Type *) BOARD_ENET1_BASE) {
        gpio_write_pin(BOARD_ENET1_RST_GPIO, BOARD_ENET1_RST_GPIO_INDEX, BOARD_ENET1_RST_GPIO_PIN, 0);
        board_delay_ms(2);
        gpio_write_pin(BOARD_ENET1_RST_GPIO, BOARD_ENET1_RST_GPIO_INDEX, BOARD_ENET1_RST_GPIO_PIN, 1);
    } else {
        return status_invalid_argument;
    }

    /* LAN8720 复位后需要 ~25ms 才能访问 MDIO */
    board_delay_ms(50);

    return status_success;
}

uint8_t board_enet_get_dma_pbl(ENET_Type *ptr)
{
    (void) ptr;
    return enet_pbl_32;
}
