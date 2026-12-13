/*
 * SPI BSP 实现（HPM6750 SPI2）
 *
 * 中断驱动引擎：
 *   TX FIFO 阈值中断 -> 补数据
 *   RX FIFO 阈值中断 -> 收数据
 *   传输结束中断     -> 收尾、拉高 CS、回调 on_done
 */

#include "bsp_spi.h"

#include "board.h"
#include "hpm_mchtmr_drv.h"

#define BSP_SPI_MCHTMR_HZ   (24000000UL)

static Bsp_Spi_t *s_Spi_Obj;

static uint32_t Bsp_Spi_Now_Us(void)
{
    return (uint32_t) ((mchtmr_get_count(HPM_MCHTMR) * 1000000ULL) / BSP_SPI_MCHTMR_HZ);
}

/* ------------------------------------------------------------------------ *
 * 数据打包（支持 8/16/32 位字长）
 * ------------------------------------------------------------------------ */
static uint32_t Bsp_Spi_Pack(const uint8_t *buf, uint8_t bytes)
{
    uint32_t w = 0U;

    for (uint8_t i = 0U; i < bytes; i++) {
        w |= ((uint32_t) buf[i]) << (8U * i);
    }

    return w;
}

static void Bsp_Spi_Unpack(uint8_t *buf, uint32_t w, uint8_t bytes)
{
    for (uint8_t i = 0U; i < bytes; i++) {
        buf[i] = (uint8_t) (w >> (8U * i));
    }
}

/* ------------------------------------------------------------------------ *
 * CS 控制
 * ------------------------------------------------------------------------ */
static void Bsp_Spi_Cs_Write(Bsp_Spi_t *self, bool assert)
{
    const Bsp_Spi_Cfg_t *cfg = self->cfg;

    if (cfg->cs_mode != BSP_SPI_CS_GPIO) {
        return;     /* 硬件 CSN 由控制器驱动 */
    }

    uint8_t level = assert ? (cfg->cs_active_low ? 0U : 1U)
                           : (cfg->cs_active_low ? 1U : 0U);

    gpio_write_pin(cfg->cs_gpio, cfg->cs_gpio_index, cfg->cs_gpio_pin, level);
    self->cs_asserted = assert;
}

/* ------------------------------------------------------------------------ *
 * FIFO 搬运
 * ------------------------------------------------------------------------ */
static void Bsp_Spi_Feed_Tx(Bsp_Spi_t *self)
{
    SPI_Type *base = self->cfg->base;
    uint8_t bytes = (uint8_t) (self->cfg->data_bits / 8U);

    while ((self->tx_cnt < self->len) &&
           ((base->STATUS & SPI_STATUS_TXFULL_MASK) == 0U)) {
        uint32_t w;

        if (self->tx != NULL) {
            w = Bsp_Spi_Pack(self->tx + (self->tx_cnt * bytes), bytes);
        } else {
            w = 0xFFFFFFFFUL;   /* 只读：发 0xFF 当 dummy */
        }

        base->DATA = w;
        self->tx_cnt++;
    }
}

static void Bsp_Spi_Drain_Rx(Bsp_Spi_t *self)
{
    SPI_Type *base = self->cfg->base;
    uint8_t bytes = (uint8_t) (self->cfg->data_bits / 8U);

    while (((base->STATUS & SPI_STATUS_RXEMPTY_MASK) == 0U) && (self->rx_cnt < self->len)) {
        uint32_t w = base->DATA;

        if (self->rx != NULL) {
            Bsp_Spi_Unpack(self->rx + (self->rx_cnt * bytes), w, bytes);
        }
        self->rx_cnt++;
    }
}

/* ------------------------------------------------------------------------ *
 * 中断
 * ------------------------------------------------------------------------ */
static void Bsp_Spi_Finish(Bsp_Spi_t *self, Bsp_Status_t result)
{
    SPI_Type *base = self->cfg->base;

    spi_disable_interrupt(base, spi_tx_fifo_threshold_int | spi_rx_fifo_threshold_int | spi_end_int);
    spi_clear_interrupt_status(base, 0xFFFFFFFFUL);
    Bsp_Spi_Cs_Write(self, false);

    self->busy = false;
    self->done = true;
    self->result = result;

    if (result == BSP_OK) {
        self->stats.frames++;
        self->stats.bytes += self->len;
    } else {
        self->stats.errors++;
    }

    if (result == BSP_OK) {
        if (self->on_done != NULL) {
            self->on_done(self, self->user);
        }
    } else {
        if (self->on_error != NULL) {
            self->on_error(self, BSP_SPI_EV_OVERRUN, self->user);
        }
    }
}

static void Bsp_Spi_Hpm_Isr(Bsp_Spi_t *self)
{
    SPI_Type *base = self->cfg->base;
    uint32_t status = spi_get_interrupt_status(base);

    if ((status & spi_tx_fifo_threshold_int) != 0U) {
        Bsp_Spi_Feed_Tx(self);
        spi_clear_interrupt_status(base, spi_tx_fifo_threshold_int);
    }

    if ((status & spi_rx_fifo_threshold_int) != 0U) {
        Bsp_Spi_Drain_Rx(self);
        spi_clear_interrupt_status(base, spi_rx_fifo_threshold_int);
    }

    if ((status & spi_end_int) != 0U) {
        spi_clear_interrupt_status(base, spi_end_int);
        Bsp_Spi_Drain_Rx(self);
        Bsp_Spi_Finish(self, BSP_OK);
    }
}

SDK_DECLARE_EXT_ISR_M(IRQn_SPI2, Bsp_Spi2_Isr)
void Bsp_Spi2_Isr(void)
{
    if ((s_Spi_Obj != NULL) && (s_Spi_Obj->ops != NULL) && (s_Spi_Obj->ops->isr != NULL)) {
        s_Spi_Obj->ops->isr(s_Spi_Obj);
    }
}

/* ------------------------------------------------------------------------ *
 * 默认实现
 * ------------------------------------------------------------------------ */
static Bsp_Status_t Bsp_Spi_Hpm_Init(Bsp_Spi_t *self)
{
    const Bsp_Spi_Cfg_t *cfg = self->cfg;
    SPI_Type *base = cfg->base;
    spi_timing_config_t timing = {0};
    spi_format_config_t format = {0};
    uint32_t src_clk;

    if ((base == NULL) || (cfg->sclk_freq == 0U)) {
        return BSP_ERR_PARAM;
    }
    if (base != (SPI_Type *) BOARD_SPI_BASE) {
        return BSP_ERR_NOTSUP;
    }

    board_spi_init_pins(base);
    src_clk = board_spi_init_clock(base);
    if (src_clk == 0U) {
        return BSP_ERR_PARAM;
    }

    /* 片选：GPIO 模式把 CSN 脚改回 GPIO 并置为无效 */
    if (cfg->cs_mode == BSP_SPI_CS_GPIO) {
        HPM_IOC->PAD[cfg->cs_pad].FUNC_CTL = cfg->cs_pad_func;
        HPM_IOC->PAD[cfg->cs_pad].PAD_CTL = cfg->cs_pad_ctl;
        gpio_set_pin_output_with_initial(cfg->cs_gpio, cfg->cs_gpio_index, cfg->cs_gpio_pin,
                                         cfg->cs_active_low ? 1U : 0U);
        self->cs_asserted = false;
    }

    /* 时序 */
    spi_master_get_default_timing_config(&timing);
    timing.master_config.clk_src_freq_in_hz = src_clk;
    timing.master_config.sclk_freq_in_hz = cfg->sclk_freq;
    if (spi_master_timing_init(base, &timing) != status_success) {
        return BSP_ERR_PARAM;
    }

    /* 格式 */
    spi_master_get_default_format_config(&format);
    format.common_config.data_len_in_bits = cfg->data_bits;
    format.common_config.mode = spi_master_mode;
    format.common_config.cpol = (cfg->cpol != 0U) ? spi_sclk_high_idle : spi_sclk_low_idle;
    format.common_config.cpha = (cfg->cpha != 0U) ? spi_sclk_sampling_odd_clk_edges
                                                  : spi_sclk_sampling_even_clk_edges;
    spi_format_init(base, &format);

    /* 控制：无命令/地址阶段，全双工 */
    spi_master_get_default_control_config(&self->control);
    self->control.master_config.cmd_enable = false;
    self->control.master_config.addr_enable = false;
    self->control.common_config.trans_mode = spi_trans_write_read_together;
    self->control.common_config.tx_dma_enable = false;
    self->control.common_config.rx_dma_enable = false;

    /* 阈值 + 中断 */
    spi_set_tx_fifo_threshold(base, 1U);
    spi_set_rx_fifo_threshold(base, 1U);
    spi_disable_interrupt(base, spi_tx_fifo_threshold_int | spi_rx_fifo_threshold_int | spi_end_int);
    spi_clear_interrupt_status(base, 0xFFFFFFFFUL);

    intc_m_enable_irq_with_priority(cfg->irq, (cfg->irq_priority == 0U) ? 1U : cfg->irq_priority);

    s_Spi_Obj = self;
    self->inited = true;
    self->busy = false;
    self->done = true;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Spi_Hpm_Deinit(Bsp_Spi_t *self)
{
    spi_disable_interrupt(self->cfg->base,
                          spi_tx_fifo_threshold_int | spi_rx_fifo_threshold_int | spi_end_int);
    intc_m_disable_irq((uint32_t) self->cfg->irq);

    if (s_Spi_Obj == self) {
        s_Spi_Obj = NULL;
    }

    self->inited = false;
    self->busy = false;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Spi_Start(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len)
{
    SPI_Type *base = self->cfg->base;

    if (!self->inited) {
        return BSP_ERR_STATE;
    }
    if ((len == 0U) || (len > SPI_SOC_TRANSFER_COUNT_MAX)) {
        return BSP_ERR_PARAM;
    }
    if (self->busy) {
        return BSP_ERR_BUSY;
    }

    self->tx = (const uint8_t *) tx;
    self->rx = (uint8_t *) rx;
    self->len = len;
    self->tx_cnt = 0U;
    self->rx_cnt = 0U;
    self->done = false;
    self->result = BSP_OK;
    self->busy = true;

    /* 使能片选（GPIO 模式），再配置并启动 */
    Bsp_Spi_Cs_Write(self, true);

    if (spi_control_init(base, &self->control, len, len) != status_success) {
        Bsp_Spi_Cs_Write(self, false);
        self->busy = false;
        return BSP_ERR_IO;
    }

    spi_clear_interrupt_status(base, 0xFFFFFFFFUL);
    spi_enable_interrupt(base, spi_tx_fifo_threshold_int | spi_rx_fifo_threshold_int | spi_end_int);

    /* 预填 TX FIFO 启动时钟 */
    Bsp_Spi_Feed_Tx(self);

    return BSP_OK;
}

static Bsp_Status_t Bsp_Spi_Hpm_Transfer_Async(Bsp_Spi_t *self, const void *tx, void *rx,
                                               uint32_t len)
{
    return Bsp_Spi_Start(self, tx, rx, len);
}

static Bsp_Status_t Bsp_Spi_Hpm_Transfer(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len,
                                         uint32_t timeout_ms)
{
    Bsp_Status_t stat;
    uint32_t start_us;

    stat = Bsp_Spi_Start(self, tx, rx, len);
    if (stat != BSP_OK) {
        return stat;
    }

    start_us = Bsp_Spi_Now_Us();

    while (!self->done) {
        if ((timeout_ms != 0U) && ((Bsp_Spi_Now_Us() - start_us) >= (timeout_ms * 1000U))) {
            spi_disable_interrupt(self->cfg->base,
                                  spi_tx_fifo_threshold_int | spi_rx_fifo_threshold_int | spi_end_int);
            Bsp_Spi_Cs_Write(self, false);
            self->busy = false;
            self->stats.errors++;
            return BSP_ERR_TIMEOUT;
        }
    }

    return self->result;
}

static Bsp_Status_t Bsp_Spi_Hpm_Cs(Bsp_Spi_t *self, bool assert)
{
    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    Bsp_Spi_Cs_Write(self, assert);

    return BSP_OK;
}

const Bsp_Spi_Ops_t Bsp_Spi_Ops = {
    .init           = Bsp_Spi_Hpm_Init,
    .deinit         = Bsp_Spi_Hpm_Deinit,
    .transfer       = Bsp_Spi_Hpm_Transfer,
    .transfer_async = Bsp_Spi_Hpm_Transfer_Async,
    .cs             = Bsp_Spi_Hpm_Cs,
    .isr            = Bsp_Spi_Hpm_Isr,
};

/* ------------------------------------------------------------------------ *
 * 对象级 API
 * ------------------------------------------------------------------------ */
Bsp_Status_t Bsp_Spi_Attach(Bsp_Spi_t *self, const Bsp_Spi_Cfg_t *cfg)
{
    if ((self == NULL) || (cfg == NULL) || (cfg->base == NULL)) {
        return BSP_ERR_PARAM;
    }

    memset(self, 0, sizeof(*self));
    self->cfg = cfg;
    self->ops = &Bsp_Spi_Ops;

    return BSP_OK;
}

void Bsp_Spi_Detach(Bsp_Spi_t *self)
{
    if ((self != NULL) && self->inited) {
        (void) Bsp_Spi_Deinit(self);
    }
}

Bsp_Status_t Bsp_Spi_Init(Bsp_Spi_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->init == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->init(self);
}

Bsp_Status_t Bsp_Spi_Deinit(Bsp_Spi_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->deinit == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->deinit(self);
}

Bsp_Status_t Bsp_Spi_Transfer(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len,
                              uint32_t timeout_ms)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->transfer == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->transfer(self, tx, rx, len, timeout_ms);
}

Bsp_Status_t Bsp_Spi_Transfer_Async(Bsp_Spi_t *self, const void *tx, void *rx, uint32_t len)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->transfer_async == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->transfer_async(self, tx, rx, len);
}

Bsp_Status_t Bsp_Spi_Cs(Bsp_Spi_t *self, bool assert)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->cs == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->cs(self, assert);
}

bool Bsp_Spi_Is_Busy(Bsp_Spi_t *self)
{
    return (self != NULL) && self->busy;
}
