/*
 * SPI BSP —— 面向对象封装（HPM6750 SPI2，引出到 IO 排针 J5）
 *
 * 模型：
 *   - 传输引擎只有一套：FIFO 阈值中断 + 传输结束中断，ISR 里喂/收数据；
 *   - transfer()        : 启动后等 done 标志（同步接口，超时可控）
 *   - transfer_async()  : 启动即返回，结束时回调 on_done（中断上下文）
 *   - CS 默认用 GPIO（PB24）手动控制，保证和器件时序确定；
 *     也可以用硬件 CSN：cfg->cs_mode = BSP_SPI_CS_HARDWARE
 *
 * 限制：HPM SPI 单帧传输计数上限 SPI_SOC_TRANSFER_COUNT_MAX(512)，
 *       超过请用 Bsp_Spi_Cs() 自己保持片选分帧。
 */

#ifndef BSP_SPI_H
#define BSP_SPI_H

#include "bsp_common.h"
#include "hpm_spi_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_SPI_EV_OVERRUN   BSP_BIT(0)

typedef enum {
    BSP_SPI_CS_GPIO = 0,    /**< 软件 GPIO 片选 */
    BSP_SPI_CS_HARDWARE,    /**< 控制器 CSN 引脚 */
} Bsp_Spi_Cs_Mode_t;

typedef struct Bsp_Spi Bsp_Spi_t;

typedef struct {
    SPI_Type *base;
    uint8_t   irq;
    uint8_t   irq_priority;

    uint32_t  sclk_freq;        /**< 目标 SCLK，如 10MHz */
    uint8_t   data_bits;        /**< 8/16/32 */
    uint8_t   cpol;             /**< 0: 空闲低；1: 空闲高 */
    uint8_t   cpha;             /**< 0: 第一个边沿采样；1: 第二个边沿采样 */

    Bsp_Spi_Cs_Mode_t cs_mode;
    GPIO_Type *cs_gpio;
    uint32_t   cs_gpio_index;   /**< GPIO_DO_GPIOB */
    uint8_t    cs_gpio_pin;     /**< 24 */
    uint16_t   cs_pad;          /**< IOC_PAD_PB24 */
    uint32_t   cs_pad_func;     /**< IOC_PB24_FUNC_CTL_GPIO_B_24 */
    uint32_t   cs_pad_ctl;
    bool       cs_active_low;

    bool       use_dma;         /**< 预留：DMA 通道号（0xFF 表示不用） */
    uint8_t    tx_dma_ch;
    uint8_t    rx_dma_ch;
} Bsp_Spi_Cfg_t;

typedef struct Bsp_Spi_Ops {
    Bsp_Status_t (*init)(Bsp_Spi_t *self);
    Bsp_Status_t (*deinit)(Bsp_Spi_t *self);
    Bsp_Status_t (*transfer)(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len,
                             uint32_t timeout_ms);
    Bsp_Status_t (*transfer_async)(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len);
    Bsp_Status_t (*cs)(Bsp_Spi_t *self, bool assert);
    void         (*isr)(Bsp_Spi_t *self);
} Bsp_Spi_Ops_t;

struct Bsp_Spi {
    const Bsp_Spi_Cfg_t *cfg;
    const Bsp_Spi_Ops_t *ops;

    void (*on_done)(Bsp_Spi_t *self, void *user);
    void (*on_error)(Bsp_Spi_t *self, uint32_t events, void *user);
    void *user;

    /* 当前传输 */
    const uint8_t *tx;
    uint8_t       *rx;
    uint32_t       len;
    uint32_t       tx_cnt;
    uint32_t       rx_cnt;
    volatile bool  busy;
    volatile bool  done;
    volatile Bsp_Status_t result;
    bool           cs_asserted;
    bool           inited;

    spi_control_config_t control;   /**< 控制配置（cmd/addr 关闭，全双工） */

    struct {
        uint32_t frames;
        uint32_t bytes;
        uint32_t errors;
    } stats;
};

extern const Bsp_Spi_Ops_t Bsp_Spi_Ops;

Bsp_Status_t Bsp_Spi_Attach(Bsp_Spi_t *self, const Bsp_Spi_Cfg_t *cfg);
void         Bsp_Spi_Detach(Bsp_Spi_t *self);

Bsp_Status_t Bsp_Spi_Init(Bsp_Spi_t *self);
Bsp_Status_t Bsp_Spi_Deinit(Bsp_Spi_t *self);

/** 同步全双工传输（tx/rx 任一可为 NULL） */
Bsp_Status_t Bsp_Spi_Transfer(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len,
                              uint32_t timeout_ms);
/** 异步全双工传输（tx 缓冲必须常驻到 on_done） */
Bsp_Status_t Bsp_Spi_Transfer_Async(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len);
/** 手动片选（GPIO 模式；用于分帧时保持 CS） */
Bsp_Status_t Bsp_Spi_Cs(Bsp_Spi_t *self, bool assert);

/** 传输是否结束 */
bool         Bsp_Spi_Is_Busy(Bsp_Spi_t *self);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SPI_H */
