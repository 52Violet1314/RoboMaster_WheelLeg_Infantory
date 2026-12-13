/*
 * 野火 HPM6750 开发板 板级定义
 *
 * 所有引脚号均来自野火官方原理图（见 docs/01_硬件与引脚.md 的对照表）：
 *   - 底板 Sheet 6  : CAN / RS485 / RS232
 *   - 底板 Sheet 7/8: 以太网 1 / 以太网 2（RMII + LAN8720）
 *   - 底板 Sheet 10 : WM8960 音频（I2C3）
 *   - 底板 Sheet 12 : RGB_LCD（I2C0 触摸）+ IO 引出（SPI2）
 *   - 底板 Sheet 4  : 核心板 BTB 连接器（网络名 -> MCU 引脚）
 *
 * 命名约定：
 *   BOARD_<外设>_<信号>_PAD / _FUNC   引脚复用
 *   BOARD_<外设>_<信号>_PIN           同一信号的 MCU 端口号
 */

#ifndef WILDFIRE_HPM6750_BOARD_H
#define WILDFIRE_HPM6750_BOARD_H

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#include "hpm_common.h"
#include "hpm_soc.h"
#include "hpm_iomux.h"
#include "hpm_gpio_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_debug_console.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------ *
 * 板级基本信息
 * ------------------------------------------------------------------------ */
#define BOARD_NAME                  "wildfire_hpm6750"
#define BOARD_CPU_FREQ              (816000000UL)   /* PLL0 clk0 */
#define BOARD_AHB_FREQ              (200000000UL)   /* PLL1 clk1 / 2 */

/* ------------------------------------------------------------------------ *
 * 调试串口：UART0，接板载 DAP 虚拟串口（底板上标 JTAG+UART）
 *   PY06 = UART0_TXD (ALT2)
 *   PY07 = UART0_RXD (ALT2)
 * ------------------------------------------------------------------------ */
#define BOARD_CONSOLE_UART_BASE     HPM_UART0
#define BOARD_CONSOLE_UART_CLK_NAME clock_uart0
#define BOARD_CONSOLE_UART_IRQ      IRQn_UART0
#define BOARD_CONSOLE_UART_BAUDRATE (115200UL)
#define BOARD_CONSOLE_UART_TX_PAD   IOC_PAD_PY06
#define BOARD_CONSOLE_UART_TX_FUNC  IOC_PY06_FUNC_CTL_UART0_TXD
#define BOARD_CONSOLE_UART_RX_PAD   IOC_PAD_PY07
#define BOARD_CONSOLE_UART_RX_FUNC  IOC_PY07_FUNC_CTL_UART0_RXD

/* ------------------------------------------------------------------------ *
 * RS485：UART1 + MAX3485（底板 Sheet 6，"485接口"）
 *   PB27 = UART1_TXD (ALT2)   -> R31 22R -> MAX3485 TXD(4)
 *   PB26 = UART1_RXD (ALT2)   <- R27 22R <- MAX3485 RXD(1)
 *   PB20 = GPIO 输出           -> R29 22R -> MAX3485 /RE(2) + DE(3)，高=发送
 *   J15: A/B 端子，板上 R28 120R 终端电阻；R168 4.7K 失效保护偏置
 *
 * 注意：PB20 没有 UART1_DE 复用功能（PB19 才有），所以本板只能
 *       用 GPIO 控制方向，BSP 在“发送完成”中断里切回接收，时序由硬件
 *       事件驱动而不是软件延时。若改板把 DE 接到 PB19，可把
 *       bsp_uart_cfg_t.rs485.mode 改成 BSP_RS485_MODE_UART_DE 走硬件自动方向。
 * ------------------------------------------------------------------------ */
#define BOARD_RS485_UART_BASE       HPM_UART1
#define BOARD_RS485_UART_CLK_NAME   clock_uart1
#define BOARD_RS485_UART_IRQ        IRQn_UART1
#define BOARD_RS485_TX_DMA_REQ      HPM_DMA_SRC_UART1_TX
#define BOARD_RS485_RX_DMA_REQ      HPM_DMA_SRC_UART1_RX
#define BOARD_RS485_UART_TX_PAD     IOC_PAD_PB27
#define BOARD_RS485_UART_TX_FUNC    IOC_PB27_FUNC_CTL_UART1_TXD
#define BOARD_RS485_UART_RX_PAD     IOC_PAD_PB26
#define BOARD_RS485_UART_RX_FUNC    IOC_PB26_FUNC_CTL_UART1_RXD
#define BOARD_RS485_DE_PAD          IOC_PAD_PB20
#define BOARD_RS485_DE_FUNC         IOC_PB20_FUNC_CTL_GPIO_B_20
#define BOARD_RS485_DE_GPIO         HPM_GPIO0
#define BOARD_RS485_DE_GPIO_INDEX   GPIO_DO_GPIOB
#define BOARD_RS485_DE_GPIO_PIN     (20U)

/* ------------------------------------------------------------------------ *
 * RS232 通道 A：UART10 + MAX3232 第 1 通道（底板 Sheet 6，"232接口"）
 *   PD24 = UART10_TXD (ALT2) -> R34 -> T1IN(11)
 *   PD23 = UART10_RXD (ALT2) <- R37 <- R1OUT(12)
 *   T1OUT(14)/R1IN(13) -> J13
 * ------------------------------------------------------------------------ */
#define BOARD_RS232A_UART_BASE      HPM_UART10
#define BOARD_RS232A_UART_CLK_NAME  clock_uart10
#define BOARD_RS232A_UART_IRQ       IRQn_UART10
#define BOARD_RS232A_TX_DMA_REQ     HPM_DMA_SRC_UART10_TX
#define BOARD_RS232A_RX_DMA_REQ     HPM_DMA_SRC_UART10_RX
#define BOARD_RS232A_UART_TX_PAD    IOC_PAD_PD24
#define BOARD_RS232A_UART_TX_FUNC   IOC_PD24_FUNC_CTL_UART10_TXD
#define BOARD_RS232A_UART_RX_PAD    IOC_PAD_PD23
#define BOARD_RS232A_UART_RX_FUNC   IOC_PD23_FUNC_CTL_UART10_RXD

/* ------------------------------------------------------------------------ *
 * RS232 通道 B：UART7 + MAX3232 第 2 通道
 *   PC03 = UART7_TXD (ALT2) -> R36 -> T2IN(10)
 *   PC02 = UART7_RXD (ALT2) <- R35 <- R2OUT(9)
 *   T2OUT(7)/R2IN(8) -> J13
 * ------------------------------------------------------------------------ */
#define BOARD_RS232B_UART_BASE      HPM_UART7
#define BOARD_RS232B_UART_CLK_NAME  clock_uart7
#define BOARD_RS232B_UART_IRQ       IRQn_UART7
#define BOARD_RS232B_TX_DMA_REQ     HPM_DMA_SRC_UART7_TX
#define BOARD_RS232B_RX_DMA_REQ     HPM_DMA_SRC_UART7_RX
#define BOARD_RS232B_UART_TX_PAD    IOC_PAD_PC03
#define BOARD_RS232B_UART_TX_FUNC   IOC_PC03_FUNC_CTL_UART7_TXD
#define BOARD_RS232B_UART_RX_PAD    IOC_PAD_PC02
#define BOARD_RS232B_UART_RX_FUNC   IOC_PC02_FUNC_CTL_UART7_RXD

/* ------------------------------------------------------------------------ *
 * CAN：CAN2 + TJA1042T（底板 Sheet 6，"CAN接口"，J14）
 *   PD20 = CAN2_TXD (ALT7) -> R32 22R -> TXD(1)
 *   PD25 = CAN2_RXD (ALT7) <- R33 22R <- RXD(4)
 *   TJA1042 的 S 脚直接接地 -> 一直工作在 Normal 模式，没有 STB 控制脚
 *   J14: CAN_H / CAN_L，板上 R30 120R 终端电阻
 * ------------------------------------------------------------------------ */
#define BOARD_CAN_BASE              HPM_CAN2
#define BOARD_CAN_CLK_NAME          clock_can2
#define BOARD_CAN_IRQ               IRQn_CAN2
#define BOARD_CAN_TX_PAD            IOC_PAD_PD20
#define BOARD_CAN_TX_FUNC           IOC_PD20_FUNC_CTL_CAN2_TXD
#define BOARD_CAN_RX_PAD            IOC_PAD_PD25
#define BOARD_CAN_RX_FUNC           IOC_PD25_FUNC_CTL_CAN2_RXD

/* ------------------------------------------------------------------------ *
 * SPI：SPI2 引出到 2x23P IO 排针 J5（底板 Sheet 12 "IO引出"）
 *   PB21 = SPI2_SCLK (ALT5)
 *   PB22 = SPI2_MOSI (ALT5)
 *   PB25 = SPI2_MISO (ALT5)
 *   PB24 = SPI2_CSN  (ALT5)
 *   PB20/PB23 还复用 SPI2_DAT3/DAT2（双线/四线模式时才用）
 * ------------------------------------------------------------------------ */
#define BOARD_SPI_BASE              HPM_SPI2
#define BOARD_SPI_CLK_NAME          clock_spi2
#define BOARD_SPI_IRQ               IRQn_SPI2
#define BOARD_SPI_TX_DMA_REQ        HPM_DMA_SRC_SPI2_TX
#define BOARD_SPI_RX_DMA_REQ        HPM_DMA_SRC_SPI2_RX
#define BOARD_SPI_SCLK_PAD          IOC_PAD_PB21
#define BOARD_SPI_SCLK_FUNC         IOC_PB21_FUNC_CTL_SPI2_SCLK
#define BOARD_SPI_MOSI_PAD          IOC_PAD_PB22
#define BOARD_SPI_MOSI_FUNC         IOC_PB22_FUNC_CTL_SPI2_MOSI
#define BOARD_SPI_MISO_PAD          IOC_PAD_PB25
#define BOARD_SPI_MISO_FUNC         IOC_PB25_FUNC_CTL_SPI2_MISO
#define BOARD_SPI_CS_PAD            IOC_PAD_PB24
#define BOARD_SPI_CS_FUNC           IOC_PB24_FUNC_CTL_SPI2_CSN

/* ------------------------------------------------------------------------ *
 * I2C0：RGB LCD 电容触摸 GT911（底板 Sheet 12，J11 FPC 40P）
 *   PB11 = I2C0_SCL (ALT4, 开漏) - R14 100R -> J11.1
 *   PB10 = I2C0_SDA (ALT4, 开漏) - R13 100R -> J11.3
 *   板上 R4/R6 10K 上拉到 VDD_3V3；触摸复位 PB08、中断 PB09
 * ------------------------------------------------------------------------ */
#define BOARD_I2C_TOUCH_BASE        HPM_I2C0
#define BOARD_I2C_TOUCH_CLK_NAME    clock_i2c0
#define BOARD_I2C_TOUCH_IRQ         IRQn_I2C0
#define BOARD_I2C_TOUCH_DMA_REQ     HPM_DMA_SRC_I2C0
#define BOARD_I2C_TOUCH_SCL_PAD     IOC_PAD_PB11
#define BOARD_I2C_TOUCH_SCL_FUNC    IOC_PB11_FUNC_CTL_I2C0_SCL
#define BOARD_I2C_TOUCH_SDA_PAD     IOC_PAD_PB10
#define BOARD_I2C_TOUCH_SDA_FUNC    IOC_PB10_FUNC_CTL_I2C0_SDA
#define BOARD_TOUCH_RST_PAD         IOC_PAD_PB08
#define BOARD_TOUCH_RST_FUNC        IOC_PB08_FUNC_CTL_GPIO_B_08
#define BOARD_TOUCH_RST_GPIO        HPM_GPIO0
#define BOARD_TOUCH_RST_GPIO_INDEX  GPIO_DO_GPIOB
#define BOARD_TOUCH_RST_GPIO_PIN    (8U)
#define BOARD_TOUCH_INT_GPIO_INDEX  GPIO_DI_GPIOB
#define BOARD_TOUCH_INT_GPIO_PIN    (9U)

/* ------------------------------------------------------------------------ *
 * I2C3：WM8960 音频 codec + 摄像头 SCCB（底板 Sheet 10 / 11）
 *   PB14 = I2C3_SCL (ALT4, 开漏)
 *   PB13 = I2C3_SDA (ALT4, 开漏)
 * ------------------------------------------------------------------------ */
#define BOARD_I2C_AUDIO_BASE        HPM_I2C3
#define BOARD_I2C_AUDIO_CLK_NAME    clock_i2c3
#define BOARD_I2C_AUDIO_IRQ         IRQn_I2C3
#define BOARD_I2C_AUDIO_SCL_PAD     IOC_PAD_PB14
#define BOARD_I2C_AUDIO_SCL_FUNC    IOC_PB14_FUNC_CTL_I2C3_SCL
#define BOARD_I2C_AUDIO_SDA_PAD     IOC_PAD_PB13
#define BOARD_I2C_AUDIO_SDA_FUNC    IOC_PB13_FUNC_CTL_I2C3_SDA

/* ------------------------------------------------------------------------ *
 * 以太网：两路 RMII + LAN8720（底板 Sheet 7 / 8）
 *   两片 PHY 均使用 25MHz 晶振，REF_CLK 由 PHY 输出 50MHz 给 MCU，
 *   所以 MAC 侧用“外部参考时钟”(internal = false)。
 *
 *   ETH0 (ENET0)                         ETH1 (ENET1)
 *   PE22 = MDC    (ALT19)                PD11 = MDC    (ALT19)
 *   PE23 = MDIO   (ALT19)                PD14 = MDIO   (ALT19)
 *   PE26 = TXEN   (ALT18)                PE14 = TXEN   (ALT18)
 *   PE28 = TXD0   (ALT18)                PE19 = TXD0   (ALT18)
 *   PE27 = TXD1   (ALT18)                PE17 = TXD1   (ALT18)
 *   PD31 = RXD0   (ALT18)                PE20 = RXD0   (ALT18)
 *   PE04 = RXD1   (ALT18)                PE18 = RXD1   (ALT18)
 *   PD30 = RXDV   (ALT18)                PE15 = RXDV   (ALT18)
 *   PE31 = REFCLK (ALT18)                PE16 = REFCLK (ALT18)
 *   PE29 = PHY1 NRST (GPIO)              PE24 = PHY2 NRST (GPIO)
 * ------------------------------------------------------------------------ */
#define BOARD_ENET0_BASE            HPM_ENET0
#define BOARD_ENET0_IRQ             IRQn_ENET0
#define BOARD_ENET0_MDC_PAD         IOC_PAD_PE22
#define BOARD_ENET0_MDC_FUNC        IOC_PE22_FUNC_CTL_ETH0_MDC
#define BOARD_ENET0_MDIO_PAD        IOC_PAD_PE23
#define BOARD_ENET0_MDIO_FUNC       IOC_PE23_FUNC_CTL_ETH0_MDIO
#define BOARD_ENET0_TXEN_PAD        IOC_PAD_PE26
#define BOARD_ENET0_TXEN_FUNC       IOC_PE26_FUNC_CTL_ETH0_TXEN
#define BOARD_ENET0_TXD0_PAD        IOC_PAD_PE28
#define BOARD_ENET0_TXD0_FUNC       IOC_PE28_FUNC_CTL_ETH0_TXD_0
#define BOARD_ENET0_TXD1_PAD        IOC_PAD_PE27
#define BOARD_ENET0_TXD1_FUNC       IOC_PE27_FUNC_CTL_ETH0_TXD_1
#define BOARD_ENET0_RXD0_PAD        IOC_PAD_PD31
#define BOARD_ENET0_RXD0_FUNC       IOC_PD31_FUNC_CTL_ETH0_RXD_0
#define BOARD_ENET0_RXD1_PAD        IOC_PAD_PE04
#define BOARD_ENET0_RXD1_FUNC       IOC_PE04_FUNC_CTL_ETH0_RXD_1
#define BOARD_ENET0_RXDV_PAD        IOC_PAD_PD30
#define BOARD_ENET0_RXDV_FUNC       IOC_PD30_FUNC_CTL_ETH0_RXDV
#define BOARD_ENET0_REFCLK_PAD      IOC_PAD_PE31
#define BOARD_ENET0_REFCLK_FUNC     IOC_PE31_FUNC_CTL_ETH0_REFCLK
#define BOARD_ENET0_RST_PAD         IOC_PAD_PE29
#define BOARD_ENET0_RST_FUNC        IOC_PE29_FUNC_CTL_GPIO_E_29
#define BOARD_ENET0_RST_GPIO        HPM_GPIO0
#define BOARD_ENET0_RST_GPIO_INDEX  GPIO_DO_GPIOE
#define BOARD_ENET0_RST_GPIO_PIN    (29U)

#define BOARD_ENET1_BASE            HPM_ENET1
#define BOARD_ENET1_IRQ             IRQn_ENET1
#define BOARD_ENET1_MDC_PAD         IOC_PAD_PD11
#define BOARD_ENET1_MDC_FUNC        IOC_PD11_FUNC_CTL_ETH1_MDC
#define BOARD_ENET1_MDIO_PAD        IOC_PAD_PD14
#define BOARD_ENET1_MDIO_FUNC       IOC_PD14_FUNC_CTL_ETH1_MDIO
#define BOARD_ENET1_TXEN_PAD        IOC_PAD_PE14
#define BOARD_ENET1_TXEN_FUNC       IOC_PE14_FUNC_CTL_ETH1_TXEN
#define BOARD_ENET1_TXD0_PAD        IOC_PAD_PE19
#define BOARD_ENET1_TXD0_FUNC       IOC_PE19_FUNC_CTL_ETH1_TXD_0
#define BOARD_ENET1_TXD1_PAD        IOC_PAD_PE17
#define BOARD_ENET1_TXD1_FUNC       IOC_PE17_FUNC_CTL_ETH1_TXD_1
#define BOARD_ENET1_RXD0_PAD        IOC_PAD_PE20
#define BOARD_ENET1_RXD0_FUNC       IOC_PE20_FUNC_CTL_ETH1_RXD_0
#define BOARD_ENET1_RXD1_PAD        IOC_PAD_PE18
#define BOARD_ENET1_RXD1_FUNC       IOC_PE18_FUNC_CTL_ETH1_RXD_1
#define BOARD_ENET1_RXDV_PAD        IOC_PAD_PE15
#define BOARD_ENET1_RXDV_FUNC       IOC_PE15_FUNC_CTL_ETH1_RXDV
#define BOARD_ENET1_REFCLK_PAD      IOC_PAD_PE16
#define BOARD_ENET1_REFCLK_FUNC     IOC_PE16_FUNC_CTL_ETH1_REFCLK
#define BOARD_ENET1_RST_PAD         IOC_PAD_PE24
#define BOARD_ENET1_RST_FUNC        IOC_PE24_FUNC_CTL_GPIO_E_24
#define BOARD_ENET1_RST_GPIO        HPM_GPIO0
#define BOARD_ENET1_RST_GPIO_INDEX  GPIO_DO_GPIOE
#define BOARD_ENET1_RST_GPIO_PIN    (24U)

/* EtherCAT 走 ETH1(ENET1)：ETH0 留给 TCP/IP，互不打扰 */
#define BOARD_ECAT_ENET_BASE        BOARD_ENET1_BASE
#define BOARD_ECAT_ENET_IRQ         BOARD_ENET1_IRQ
#define BOARD_ECAT_PHY_ADDR         (0U)    /* LAN8720 默认 PHYAD=0 */

/* 板载 DMA（外设 DMA 走 HDMA） */
#define BOARD_APP_DMA0              HPM_HDMA
#define BOARD_APP_DMA0_IRQ          IRQn_HDMA
#define BOARD_APP_DMAMUX            HPM_DMAMUX

/* ------------------------------------------------------------------------ *
 * 引脚描述表：把 "pad + 复用 + 上下拉" 做成数据，方便移植和自检
 * ------------------------------------------------------------------------ */
typedef struct {
    uint16_t pad;        /**< IOC_PAD_Pxxx */
    uint32_t func_ctl;   /**< IOC_Pxxx_FUNC_CTL_xxx */
    uint32_t pad_ctl;    /**< IOC_PAD_PAD_CTL_xxx 的组合 */
} board_pin_t;

#define BOARD_PIN_END           { 0xFFFFU, 0U, 0U }

/* 驱动能力/上下拉/开漏 预设 */
#define BOARD_PADCTL_OUT        (IOC_PAD_PAD_CTL_DS_SET(7))
#define BOARD_PADCTL_OUT_SLOW   (IOC_PAD_PAD_CTL_DS_SET(3))
#define BOARD_PADCTL_IN_PU      (IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1))
#define BOARD_PADCTL_IN_PD      (IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(0))
#define BOARD_PADCTL_IN_FLOAT   (0U)
#define BOARD_PADCTL_I2C_OD     (IOC_PAD_PAD_CTL_OD_SET(1) | IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1))
#define BOARD_PADCTL_ENET_TX    (IOC_PAD_PAD_CTL_DS_SET(7))
#define BOARD_PADCTL_ENET_RX    (IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1) | IOC_PAD_PAD_CTL_SMT_SET(1))

/* ------------------------------------------------------------------------ *
 * 板级初始化 / 通用服务
 * ------------------------------------------------------------------------ */
/** 板级总初始化：时钟树、调试串口、引脚、PMP。main() 第一句调用 */
void     board_init(void);
/** 时钟树：PLL0=816MHz(CPU0/1)，AXI/AHB，外设时钟入组 */
void     board_init_clock(void);
/** 非缓存区/共享内存的 PMP 属性，DMA 描述符必须靠它 */
void     board_init_pmp(void);
/** 调试串口（UART0/DAP 虚拟串口） */
void     board_init_console(void);
/** 打印时钟树 + 版本信息 */
void     board_print_clock_freq(void);
void     board_print_banner(void);

void     board_delay_us(uint32_t us);
void     board_delay_ms(uint32_t ms);
uint32_t board_get_cpu_freq(void);

/** 按表初始化引脚（表以 BOARD_PIN_END 结尾） */
void     board_pin_init(const board_pin_t *pins);

/* 各外设的引脚 / 时钟初始化（BSP 内部调用，重复调用安全） */
void     board_uart_init_pins(UART_Type *ptr);
uint32_t board_uart_init_clock(UART_Type *ptr);
void     board_can_init_pins(CAN_Type *ptr);
uint32_t board_can_init_clock(CAN_Type *ptr);
void     board_spi_init_pins(SPI_Type *ptr);
uint32_t board_spi_init_clock(SPI_Type *ptr);
void     board_i2c_init_pins(I2C_Type *ptr);
uint32_t board_i2c_init_clock(I2C_Type *ptr);

/* 外设 DMA 请求线（DMAMUX 源），找不到返回 0 */
uint8_t    board_uart_get_tx_dma_req(UART_Type *ptr);
uint8_t    board_uart_get_rx_dma_req(UART_Type *ptr);
uint8_t    board_spi_get_tx_dma_req(SPI_Type *ptr);
uint8_t    board_spi_get_rx_dma_req(SPI_Type *ptr);

hpm_stat_t board_enet_init_pins(ENET_Type *ptr);
hpm_stat_t board_enet_init_clock(ENET_Type *ptr, bool internal_refclk);
hpm_stat_t board_enet_reset_phy(ENET_Type *ptr);
uint8_t    board_enet_get_dma_pbl(ENET_Type *ptr);

/* RS485 方向脚（PB20），高电平 = 发送 */
void     board_rs485_de_init(void);
void     board_rs485_de_write(bool transmit);

#ifdef __cplusplus
}
#endif

#endif /* WILDFIRE_HPM6750_BOARD_H */
