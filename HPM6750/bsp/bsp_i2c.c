/*
 * I2C BSP 实现（HPM6750 I2C0 / I2C3）
 *
 * 传输状态机：
 *   start -> 配置从机地址/方向/长度 -> 打开 FIFO 阈值中断 + CMPL
 *         -> FIFO 中断搬运数据 -> CMPL 收尾 -> on_done / on_error
 */

#include "bsp_i2c.h"

#include "board.h"
#include "hpm_mchtmr_drv.h"

#define BSP_I2C_MCHTMR_HZ   (24000000UL)

static Bsp_I2c_t *s_I2c_Obj[2];     /* 0: I2C0  1: I2C3 */

static uint32_t Bsp_I2c_Now_Us(void)
{
    return (uint32_t) ((mchtmr_get_count(HPM_MCHTMR) * 1000000ULL) / BSP_I2C_MCHTMR_HZ);
}

static uint8_t Bsp_I2c_Instance_Of(const Bsp_I2c_t *self)
{
    if (self->cfg->base == (const I2C_Type *) BOARD_I2C_TOUCH_BASE) {
        return 0U;
    }
    if (self->cfg->base == (const I2C_Type *) BOARD_I2C_AUDIO_BASE) {
        return 1U;
    }
    return 0xFFU;
}

/* ------------------------------------------------------------------------ *
 * 收尾
 * ------------------------------------------------------------------------ */
static void Bsp_I2c_Finish(Bsp_I2c_t *self, Bsp_Status_t result, uint32_t events)
{
    I2C_Type *base = self->cfg->base;

    i2c_disable_irq(base, 0xFFFFFFFFUL);
    i2c_clear_status(base, 0xFFFFFFFFUL);

    self->busy = false;
    self->done = true;
    self->result = result;

    if (result == BSP_OK) {
        self->stats.transfers++;
        self->stats.bytes += self->len;
        if (self->on_done != NULL) {
            self->on_done(self, self->dev, self->user);
        }
    } else {
        self->stats.errors++;
        if (events == 0U) {
            events = BSP_I2C_EV_BUS;
        }
        if ((events & BSP_I2C_EV_NACK) != 0U) {
            self->stats.nacks++;
        }
        if (self->on_error != NULL) {
            self->on_error(self, events, self->user);
        }
    }
}

/* ------------------------------------------------------------------------ *
 * 中断
 * ------------------------------------------------------------------------ */
static void Bsp_I2c_Hpm_Isr(Bsp_I2c_t *self)
{
    I2C_Type *base = self->cfg->base;
    uint32_t status = i2c_get_status(base);
    uint32_t ier = i2c_get_irq_setting(base);

    /* 写：FIFO 空 -> 继续灌 */
    if (!self->is_read &&
        ((status & I2C_EVENT_FIFO_EMPTY) != 0U) && ((ier & I2C_EVENT_FIFO_EMPTY) != 0U)) {
        while (!i2c_fifo_is_full(base) && (self->tx_cnt < self->len)) {
            i2c_write_byte(base, self->tx[self->tx_cnt]);
            self->tx_cnt++;
        }
        if (self->tx_cnt >= self->len) {
            i2c_disable_irq(base, I2C_EVENT_FIFO_EMPTY);
        }
        i2c_clear_status(base, I2C_EVENT_FIFO_EMPTY);
    }

    /* 读：FIFO 满 -> 取走 */
    if (self->is_read &&
        ((status & I2C_EVENT_FIFO_FULL) != 0U) && ((ier & I2C_EVENT_FIFO_FULL) != 0U)) {
        while (!i2c_fifo_is_empty(base) && (self->rx_cnt < self->len)) {
            self->rx[self->rx_cnt] = i2c_read_byte(base);
            self->rx_cnt++;
        }
        if (self->rx_cnt >= self->len) {
            i2c_disable_irq(base, I2C_EVENT_FIFO_FULL);
        }
        i2c_clear_status(base, I2C_EVENT_FIFO_FULL);
    }

    /* 仲裁丢失 */
    if ((status & I2C_EVENT_LOSS_ARBITRATION) != 0U) {
        i2c_clear_status(base, I2C_EVENT_LOSS_ARBITRATION);
        Bsp_I2c_Finish(self, BSP_ERR_IO, BSP_I2C_EV_ARB_LOST);
        return;
    }

    /* 传输完成 */
    if ((status & I2C_EVENT_TRANSACTION_COMPLETE) != 0U) {
        i2c_clear_status(base, I2C_EVENT_TRANSACTION_COMPLETE);

        /* 把 RX FIFO 尾巴收干净 */
        if (self->is_read) {
            while (!i2c_fifo_is_empty(base) && (self->rx_cnt < self->len)) {
                self->rx[self->rx_cnt] = i2c_read_byte(base);
                self->rx_cnt++;
            }
        }

        /* 写方向：没有 ACK 说明从机没应答 */
        if (!self->is_read &&
            ((status & I2C_STATUS_ACK) == 0U) && (self->len > 0U)) {
            Bsp_I2c_Finish(self, BSP_ERR_IO, BSP_I2C_EV_NACK);
            return;
        }

        Bsp_I2c_Finish(self, BSP_OK, 0U);
    }
}

static void Bsp_I2c_Dispatch(uint8_t idx)
{
    if ((idx < 2U) && (s_I2c_Obj[idx] != NULL) && (s_I2c_Obj[idx]->ops != NULL) &&
        (s_I2c_Obj[idx]->ops->isr != NULL)) {
        s_I2c_Obj[idx]->ops->isr(s_I2c_Obj[idx]);
    }
}

SDK_DECLARE_EXT_ISR_M(IRQn_I2C0, Bsp_I2c0_Isr)
void Bsp_I2c0_Isr(void)
{
    Bsp_I2c_Dispatch(0U);
}

SDK_DECLARE_EXT_ISR_M(IRQn_I2C3, Bsp_I2c3_Isr)
void Bsp_I2c3_Isr(void)
{
    Bsp_I2c_Dispatch(1U);
}

/* ------------------------------------------------------------------------ *
 * 启动一次传输
 * ------------------------------------------------------------------------ */
static Bsp_Status_t Bsp_I2c_Start(Bsp_I2c_t *self, uint16_t dev, bool read,
                                  const uint8_t *tx, uint8_t *rx, uint32_t len)
{
    I2C_Type *base = self->cfg->base;

    if (!self->inited) {
        return BSP_ERR_STATE;
    }
    if (self->busy) {
        return BSP_ERR_BUSY;
    }
    if ((len == 0U) || (len > I2C_SOC_TRANSFER_COUNT_MAX)) {
        return BSP_ERR_PARAM;
    }

    self->dev = dev;
    self->is_read = read;
    self->tx = tx;
    self->rx = rx;
    self->len = len;
    self->tx_cnt = 0U;
    self->rx_cnt = 0U;
    self->done = false;
    self->result = BSP_OK;
    self->busy = true;

    i2c_disable_irq(base, 0xFFFFFFFFUL);
    i2c_clear_status(base, 0xFFFFFFFFUL);

    if (i2c_master_configure_transfer(base, dev, len, read) != status_success) {
        self->busy = false;
        return BSP_ERR_IO;
    }

    if (read) {
        i2c_enable_irq(base, I2C_EVENT_TRANSACTION_COMPLETE | I2C_EVENT_FIFO_FULL |
                             I2C_EVENT_LOSS_ARBITRATION);
    } else {
        i2c_enable_irq(base, I2C_EVENT_TRANSACTION_COMPLETE | I2C_EVENT_FIFO_EMPTY |
                             I2C_EVENT_LOSS_ARBITRATION);
    }

    return BSP_OK;
}

static Bsp_Status_t Bsp_I2c_Wait(Bsp_I2c_t *self, uint32_t timeout_ms)
{
    uint32_t start_us = Bsp_I2c_Now_Us();

    while (!self->done) {
        if ((timeout_ms != 0U) && ((Bsp_I2c_Now_Us() - start_us) >= (timeout_ms * 1000U))) {
            i2c_disable_irq(self->cfg->base, 0xFFFFFFFFUL);
            i2c_clear_status(self->cfg->base, 0xFFFFFFFFUL);
            self->busy = false;
            self->stats.errors++;
            if (self->on_error != NULL) {
                self->on_error(self, BSP_I2C_EV_TIMEOUT, self->user);
            }
            return BSP_ERR_TIMEOUT;
        }
    }

    return self->result;
}

/* ------------------------------------------------------------------------ *
 * 默认实现
 * ------------------------------------------------------------------------ */
static Bsp_Status_t Bsp_I2c_Hpm_Init(Bsp_I2c_t *self)
{
    const Bsp_I2c_Cfg_t *cfg = self->cfg;
    I2C_Type *base = cfg->base;
    i2c_config_t config = {0};
    uint32_t src_clk;
    uint8_t idx;

    if ((base == NULL) || (cfg->baudrate == 0U)) {
        return BSP_ERR_PARAM;
    }

    idx = Bsp_I2c_Instance_Of(self);
    if (idx >= 2U) {
        return BSP_ERR_PARAM;
    }

    board_i2c_init_pins(base);
    src_clk = board_i2c_init_clock(base);
    if (src_clk == 0U) {
        return BSP_ERR_PARAM;
    }

    config.is_10bit_addressing = cfg->addressing_10bit;
    /* HPM 的 I2C 时序按档位配置：100k / 400k / 1M */
    if (cfg->baudrate <= 100000U) {
        config.i2c_mode = i2c_mode_normal;
    } else if (cfg->baudrate <= 400000U) {
        config.i2c_mode = i2c_mode_fast;
    } else {
        config.i2c_mode = i2c_mode_fast_plus;
    }

    if (i2c_init_master(base, src_clk, &config) != status_success) {
        return BSP_ERR_IO;
    }

    i2c_disable_irq(base, 0xFFFFFFFFUL);
    i2c_clear_status(base, 0xFFFFFFFFUL);
    intc_m_enable_irq_with_priority(cfg->irq, (cfg->irq_priority == 0U) ? 1U : cfg->irq_priority);

    s_I2c_Obj[idx] = self;
    self->inited = true;
    self->busy = false;
    self->done = true;

    return BSP_OK;
}

static Bsp_Status_t Bsp_I2c_Hpm_Deinit(Bsp_I2c_t *self)
{
    uint8_t idx = Bsp_I2c_Instance_Of(self);

    i2c_disable_irq(self->cfg->base, 0xFFFFFFFFUL);
    intc_m_disable_irq((uint32_t) self->cfg->irq);

    if (idx < 2U) {
        s_I2c_Obj[idx] = NULL;
    }

    self->inited = false;
    self->busy = false;

    return BSP_OK;
}

static Bsp_Status_t Bsp_I2c_Hpm_Write(Bsp_I2c_t *self, uint16_t dev, const void *data,
                                      uint32_t len, uint32_t timeout_ms)
{
    Bsp_Status_t stat = Bsp_I2c_Start(self, dev, false, (const uint8_t *) data, NULL, len);

    if (stat != BSP_OK) {
        return stat;
    }

    return Bsp_I2c_Wait(self, timeout_ms);
}

static Bsp_Status_t Bsp_I2c_Hpm_Read(Bsp_I2c_t *self, uint16_t dev, void *data,
                                     uint32_t len, uint32_t timeout_ms)
{
    Bsp_Status_t stat = Bsp_I2c_Start(self, dev, true, NULL, (uint8_t *) data, len);

    if (stat != BSP_OK) {
        return stat;
    }

    return Bsp_I2c_Wait(self, timeout_ms);
}

static Bsp_Status_t Bsp_I2c_Hpm_Write_Async(Bsp_I2c_t *self, uint16_t dev, const void *data,
                                            uint32_t len)
{
    return Bsp_I2c_Start(self, dev, false, (const uint8_t *) data, NULL, len);
}

static Bsp_Status_t Bsp_I2c_Hpm_Read_Async(Bsp_I2c_t *self, uint16_t dev, void *data, uint32_t len)
{
    return Bsp_I2c_Start(self, dev, true, NULL, (uint8_t *) data, len);
}

const Bsp_I2c_Ops_t Bsp_I2c_Ops = {
    .init        = Bsp_I2c_Hpm_Init,
    .deinit      = Bsp_I2c_Hpm_Deinit,
    .write       = Bsp_I2c_Hpm_Write,
    .read        = Bsp_I2c_Hpm_Read,
    .write_async = Bsp_I2c_Hpm_Write_Async,
    .read_async  = Bsp_I2c_Hpm_Read_Async,
    .isr         = Bsp_I2c_Hpm_Isr,
};

/* ------------------------------------------------------------------------ *
 * 对象级 API
 * ------------------------------------------------------------------------ */
Bsp_Status_t Bsp_I2c_Attach(Bsp_I2c_t *self, const Bsp_I2c_Cfg_t *cfg)
{
    if ((self == NULL) || (cfg == NULL) || (cfg->base == NULL)) {
        return BSP_ERR_PARAM;
    }

    memset(self, 0, sizeof(*self));
    self->cfg = cfg;
    self->ops = &Bsp_I2c_Ops;

    return BSP_OK;
}

void Bsp_I2c_Detach(Bsp_I2c_t *self)
{
    if ((self != NULL) && self->inited) {
        (void) Bsp_I2c_Deinit(self);
    }
}

Bsp_Status_t Bsp_I2c_Init(Bsp_I2c_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->init == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->init(self);
}

Bsp_Status_t Bsp_I2c_Deinit(Bsp_I2c_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->deinit == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->deinit(self);
}

Bsp_Status_t Bsp_I2c_Write(Bsp_I2c_t *self, uint16_t dev, const void *data, uint32_t len,
                           uint32_t timeout_ms)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->write == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->write(self, dev, data, len, timeout_ms);
}

Bsp_Status_t Bsp_I2c_Read(Bsp_I2c_t *self, uint16_t dev, void *data, uint32_t len,
                          uint32_t timeout_ms)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->read == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->read(self, dev, data, len, timeout_ms);
}

Bsp_Status_t Bsp_I2c_Write_Read(Bsp_I2c_t *self, uint16_t dev,
                                const void *wdata, uint32_t wlen,
                                void *rdata, uint32_t rlen, uint32_t timeout_ms)
{
    Bsp_Status_t stat;

    stat = Bsp_I2c_Write(self, dev, wdata, wlen, timeout_ms);
    if (stat != BSP_OK) {
        return stat;
    }

    return Bsp_I2c_Read(self, dev, rdata, rlen, timeout_ms);
}

Bsp_Status_t Bsp_I2c_Probe(Bsp_I2c_t *self, uint16_t dev, uint32_t timeout_ms)
{
    uint8_t dummy = 0U;

    /* 发一个字节，看从机是否 ACK */
    return Bsp_I2c_Write(self, dev, &dummy, 1U, timeout_ms);
}

Bsp_Status_t Bsp_I2c_Write_Async(Bsp_I2c_t *self, uint16_t dev, const void *data, uint32_t len)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->write_async == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->write_async(self, dev, data, len);
}

Bsp_Status_t Bsp_I2c_Read_Async(Bsp_I2c_t *self, uint16_t dev, void *data, uint32_t len)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->read_async == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->read_async(self, dev, data, len);
}

bool Bsp_I2c_Is_Busy(Bsp_I2c_t *self)
{
    return (self != NULL) && self->busy;
}
