/*
 * UART BSP 实现（HPM6750 UART0/1/7/10）
 *
 * 说明：HPM6750 的 UART IP 没有 RX/TX 空闲检测（那是 HPM6E00 才有的
 * HPM_IP_FEATURE_UART_RX_IDLE_DETECT），也没有 IIR2/FIFO 计数寄存器，
 * 所以这里的实现是：
 *
 *   RX  : FIFO 中断（ERBI / ELSI）-> 环形缓冲 -> on_rx 回调
 *         帧间隔（idle）用软件时间戳判据，Bsp_Uart_Poll() 里触发 on_idle；
 *   TX  : DMA 搬运 + TC 中断置标志；"发送真正结束"用 LSR.TEMT（移位寄存器空）
 *         判定，在 Bsp_Uart_Poll()/Bsp_Uart_Write() 里完成收尾并释放 RS485 方向；
 *   RS485: 发送前拉 DE，TEMT 置位后释放 DE（等价于“最后一个停止位发完”）。
 *
 * 这样既保证方向切换点由硬件状态位决定（不是拍脑袋延时），又不会像
 * 纯中断轮询 TEMT 那样产生中断风暴。
 */

#include "bsp_uart.h"

#include "board.h"
#include "hpm_mchtmr_drv.h"

/* ------------------------------------------------------------------------ *
 * 内部工具
 * ------------------------------------------------------------------------ */
#define BSP_UART_INST_COUNT     (4U)
#define BSP_UART_MCHTMR_HZ      (24000000UL)
#define BSP_UART_RX_CHUNK       (32U)

static Bsp_Uart_t *s_Uart_Obj[BSP_UART_INST_COUNT];

static uint32_t Bsp_Uart_Now_Us(void)
{
    return (uint32_t) ((mchtmr_get_count(HPM_MCHTMR) * 1000000ULL) / BSP_UART_MCHTMR_HZ);
}

static void Bsp_Uart_Delay_Us(uint32_t us)
{
    uint32_t start = Bsp_Uart_Now_Us();
    while ((Bsp_Uart_Now_Us() - start) < us) {
    }
}

/** 对象 -> 实例序号（0:UART0 1:UART1 2:UART7 3:UART10），找不到返回 0xFF */
static uint8_t Bsp_Uart_Instance_Of(const Bsp_Uart_t *self)
{
    const UART_Type *base = self->cfg->base;

    if (base == (const UART_Type *) BOARD_CONSOLE_UART_BASE) {
        return 0U;
    }
    if (base == (const UART_Type *) BOARD_RS485_UART_BASE) {
        return 1U;
    }
    if (base == (const UART_Type *) BOARD_RS232B_UART_BASE) {
        return 2U;
    }
    if (base == (const UART_Type *) BOARD_RS232A_UART_BASE) {
        return 3U;
    }
    return 0xFFU;
}

static bool Bsp_Uart_Has_Tx_Dma(const Bsp_Uart_t *self)
{
    return self->cfg->tx_dma_ch != BSP_DMA_INVALID_CH;
}

static bool Bsp_Uart_Has_Rx_Dma(const Bsp_Uart_t *self)
{
    return (self->cfg->rx_mode == BSP_UART_RX_DMA) &&
           (self->cfg->rx_dma_ch != BSP_DMA_INVALID_CH) &&
           (self->dma_rx_area != NULL) && (self->dma_rx_half > 0U);
}

/* ------------------------------------------------------------------------ *
 * RS485 方向
 * ------------------------------------------------------------------------ */
static void Bsp_Uart_De_Write(Bsp_Uart_t *self, bool transmit)
{
    const Bsp_Uart_Cfg_t *cfg = self->cfg;

    if (cfg->rs485.mode != BSP_RS485_GPIO_DE) {
        return;     /* UART_DE 由控制器自动控制；NONE 不需要方向 */
    }

    uint8_t level = transmit ? (cfg->rs485.active_high ? 1U : 0U)
                             : (cfg->rs485.active_high ? 0U : 1U);

    gpio_write_pin(cfg->rs485.gpio, cfg->rs485.gpio_index, cfg->rs485.gpio_pin, level);
}

void Bsp_Uart_Rs485_Tx(Bsp_Uart_t *self, bool enable)
{
    if (self != NULL) {
        Bsp_Uart_De_Write(self, enable);
    }
}

/* ------------------------------------------------------------------------ *
 * 接收
 * ------------------------------------------------------------------------ */
static void Bsp_Uart_Rx_Push(Bsp_Uart_t *self, const uint8_t *data, uint32_t len)
{
    uint32_t written;

    if ((data == NULL) || (len == 0U)) {
        return;
    }

    self->rx_last_us = Bsp_Uart_Now_Us();

    BSP_ENTER_CRITICAL();
    written = Bsp_Ringbuf_Write(&self->rx_q, data, len);
    BSP_EXIT_CRITICAL();

    self->stats.rx_bytes += written;

    if (written != len) {
        self->stats.rx_drop += (len - written);
        if (self->on_error != NULL) {
            self->on_error(self, BSP_UART_EV_RX_DROP, self->user);
        }
    }

    if ((written > 0U) && (self->on_rx != NULL)) {
        self->on_rx(self, data, written, self->user);
    }
}

/** FIFO 中断模式：把 FIFO 里的数据搬进环形缓冲 */
static void Bsp_Uart_Rx_Drain_Fifo(Bsp_Uart_t *self)
{
    UART_Type *base = self->cfg->base;
    uint8_t chunk[BSP_UART_RX_CHUNK];
    uint32_t n = 0U;

    while (uart_check_status(base, uart_stat_data_ready) && (n < BSP_UART_RX_CHUNK)) {
        chunk[n++] = uart_read_byte(base);
    }

    if (n > 0U) {
        Bsp_Uart_Rx_Push(self, chunk, n);
    }
}

/** DMA 模式：交付当前半区里 [已交付, upto) 的数据 */
static void Bsp_Uart_Rx_Dma_Collect(Bsp_Uart_t *self, uint32_t upto)
{
    uint32_t half = self->dma_rx_half;
    uint8_t *area;

    if (upto > half) {
        upto = half;
    }
    if (upto <= self->dma_rx_delivered) {
        return;
    }

    area = (uint8_t *) self->dma_rx_area + (self->dma_rx_idx * half);
    Bsp_Uart_Rx_Push(self, area + self->dma_rx_delivered, upto - self->dma_rx_delivered);
    self->dma_rx_delivered = upto;
}

/** DMA 模式：切到另一半区继续接收 */
static void Bsp_Uart_Rx_Dma_Restart(Bsp_Uart_t *self)
{
    UART_Type *base = self->cfg->base;
    uint32_t half = self->dma_rx_half;
    uint8_t *area;

    self->dma_rx_idx ^= 1U;
    self->dma_rx_delivered = 0U;
    area = (uint8_t *) self->dma_rx_area + (self->dma_rx_idx * half);

    (void) Bsp_Dma_Periph_To_Mem(self->cfg->rx_dma_ch, &base->RBR, area, half,
                                 board_uart_get_rx_dma_req(base));
}

/** DMA 模式：当前半区已经搬了多少字节 */
static uint32_t Bsp_Uart_Rx_Dma_Progress(Bsp_Uart_t *self)
{
    uint32_t remain = Bsp_Dma_Remaining(self->cfg->rx_dma_ch);

    if (remain > self->dma_rx_half) {
        return 0U;
    }

    return self->dma_rx_half - remain;
}

/* ------------------------------------------------------------------------ *
 * 发送
 * ------------------------------------------------------------------------ */
static void Bsp_Uart_Tx_Release_Body(Bsp_Uart_t *self, bool non_blocking)
{
    (void) non_blocking;

    /* 方向脚翻回接收 */
    Bsp_Uart_De_Write(self, false);

    self->stats.tx_bytes += self->tx_len;
    self->tx_busy = false;

    if (self->on_tx_done != NULL) {
        self->on_tx_done(self, self->user);
    }
}

static Bsp_Status_t Bsp_Uart_Tx_Start(Bsp_Uart_t *self, const uint8_t *data, uint32_t len)
{
    UART_Type *base = self->cfg->base;

    self->tx_ptr = data;
    self->tx_len = len;
    self->tx_done = 0U;
    self->tx_dma_done = false;
    self->tx_busy = true;

    /* RS485：先拉方向，再发数据 */
    Bsp_Uart_De_Write(self, true);

    if (len == 0U) {
        Bsp_Uart_Tx_Release_Body(self, false);
        return BSP_OK;
    }

    if (Bsp_Uart_Has_Tx_Dma(self)) {
        if (Bsp_Dma_Mem_To_Periph(self->cfg->tx_dma_ch, data, &base->THR, len,
                                  board_uart_get_tx_dma_req(base)) != BSP_OK) {
            self->tx_busy = false;
            Bsp_Uart_De_Write(self, false);
            return BSP_ERR_IO;
        }
        self->tx_done = len;
        return BSP_OK;
    }

    /* 没有 DMA：走阻塞式 FIFO 发送（在调用者上下文完成） */
    if (uart_send_data(base, (uint8_t *) data, len) != status_success) {
        self->tx_busy = false;
        Bsp_Uart_De_Write(self, false);
        return BSP_ERR_IO;
    }
    self->tx_done = len;
    self->tx_dma_done = true;

    return BSP_OK;
}

/** 发送是否真正结束：LSR.TEMT（FIFO 与移位寄存器都空） */
static bool Bsp_Uart_Tx_Is_Air_Done(Bsp_Uart_t *self)
{
    if (!self->tx_busy || !self->tx_dma_done) {
        return false;
    }

    return uart_check_status(self->cfg->base, uart_stat_transmitter_empty);
}

/* ------------------------------------------------------------------------ *
 * DMA 完成回调（HDMA 通道，中断上下文）
 * ------------------------------------------------------------------------ */
static void Bsp_Uart_Dma_Cb(uint8_t ch, uint32_t events, void *user)
{
    Bsp_Uart_t *self = (Bsp_Uart_t *) user;

    if (self == NULL) {
        return;
    }

    if ((events & BSP_DMA_EV_ERROR) != 0U) {
        if (self->on_error != NULL) {
            self->on_error(self, BSP_UART_EV_OVERRUN, self->user);
        }
    }

    if ((events & BSP_DMA_EV_TC) == 0U) {
        return;
    }

    if (ch == self->cfg->tx_dma_ch) {
        /* 数据全部进了 FIFO；真正发完由 poll/write 里的 TEMT 判定 */
        self->tx_dma_done = true;
    } else if (ch == self->cfg->rx_dma_ch) {
        Bsp_Uart_Rx_Dma_Collect(self, self->dma_rx_half);
        Bsp_Uart_Rx_Dma_Restart(self);
    } else {
        /* 不是本对象的通道 */
    }
}

/* ------------------------------------------------------------------------ *
 * UART 中断：只处理接收与线路错误（HPM6750 没有 TX 空闲中断）
 * ------------------------------------------------------------------------ */
static void Bsp_Uart_Isr_Common(Bsp_Uart_t *self)
{
    UART_Type *base = self->cfg->base;
    uint32_t lsr = uart_get_status(base);       /* 读 LSR 同时清掉粘滞错误位 */

    if (!Bsp_Uart_Has_Rx_Dma(self) && ((lsr & uart_stat_data_ready) != 0U)) {
        Bsp_Uart_Rx_Drain_Fifo(self);
    }

    if ((lsr & (uart_stat_overrun_error | uart_stat_parity_error |
                uart_stat_framing_error | uart_stat_line_break)) != 0U) {
        uint32_t ev = 0U;

        if ((lsr & uart_stat_overrun_error) != 0U) {
            ev |= BSP_UART_EV_OVERRUN;
        }
        if ((lsr & uart_stat_parity_error) != 0U) {
            ev |= BSP_UART_EV_PARITY;
        }
        if ((lsr & uart_stat_framing_error) != 0U) {
            ev |= BSP_UART_EV_FRAMING;
        }
        if ((lsr & uart_stat_line_break) != 0U) {
            ev |= BSP_UART_EV_BREAK;
        }

        self->stats.err_events++;
        if ((ev != 0U) && (self->on_error != NULL)) {
            self->on_error(self, ev, self->user);
        }
    }
}

static void Bsp_Uart_Dispatch(uint8_t idx)
{
    if ((idx < BSP_UART_INST_COUNT) && (s_Uart_Obj[idx] != NULL) &&
        (s_Uart_Obj[idx]->ops != NULL) && (s_Uart_Obj[idx]->ops->isr != NULL)) {
        s_Uart_Obj[idx]->ops->isr(s_Uart_Obj[idx]);
    }
}

SDK_DECLARE_EXT_ISR_M(IRQn_UART0, Bsp_Uart0_Isr)
void Bsp_Uart0_Isr(void)
{
    Bsp_Uart_Dispatch(0U);
}

SDK_DECLARE_EXT_ISR_M(IRQn_UART1, Bsp_Uart1_Isr)
void Bsp_Uart1_Isr(void)
{
    Bsp_Uart_Dispatch(1U);
}

SDK_DECLARE_EXT_ISR_M(IRQn_UART7, Bsp_Uart7_Isr)
void Bsp_Uart7_Isr(void)
{
    Bsp_Uart_Dispatch(2U);
}

SDK_DECLARE_EXT_ISR_M(IRQn_UART10, Bsp_Uart10_Isr)
void Bsp_Uart10_Isr(void)
{
    Bsp_Uart_Dispatch(3U);
}

/* ------------------------------------------------------------------------ *
 * 默认实现
 * ------------------------------------------------------------------------ */
static Bsp_Status_t Bsp_Uart_Hpm_Init(Bsp_Uart_t *self)
{
    const Bsp_Uart_Cfg_t *cfg = self->cfg;
    UART_Type *base = cfg->base;
    uart_config_t config;
    uint32_t src_clk;
    uint8_t idx;

    if ((base == NULL) || (cfg->rx_buf == NULL) || (cfg->rx_buf_size < 2U) || (cfg->baudrate == 0U)) {
        return BSP_ERR_PARAM;
    }

    idx = Bsp_Uart_Instance_Of(self);
    if (idx >= BSP_UART_INST_COUNT) {
        return BSP_ERR_PARAM;
    }

    memset(&self->stats, 0, sizeof(self->stats));
    Bsp_Ringbuf_Init(&self->rx_q, cfg->rx_buf, cfg->rx_buf_size);

    /* DMA 乒乓区 */
    self->dma_rx_area = cfg->dma_rx_buf;
    self->dma_rx_half = cfg->dma_rx_half_size;
    self->dma_rx_idx = 0U;
    self->dma_rx_delivered = 0U;
    if ((cfg->rx_mode == BSP_UART_RX_DMA) &&
        ((cfg->dma_rx_buf == NULL) || (cfg->dma_rx_half_size == 0U))) {
        /* 没给 DMA 缓冲就自动退回中断模式 */
        self->dma_rx_area = NULL;
        self->dma_rx_half = 0U;
    }

    /* 帧间隔门限换算成 us：1 字节 = 起始位 + 8 数据位 + 校验 + 停止位 */
    uint32_t bits_per_byte = 1U + cfg->data_bits +
                             ((cfg->parity != BSP_UART_PARITY_NONE) ? 1U : 0U) + cfg->stop_bits;
    if (cfg->rx_idle_bits != 0U) {
        self->rx_idle_gap_us = (uint32_t) (((uint64_t) cfg->rx_idle_bits * bits_per_byte * 1000000ULL) /
                                           cfg->baudrate);
        if (self->rx_idle_gap_us == 0U) {
            self->rx_idle_gap_us = 1U;
        }
    } else {
        self->rx_idle_gap_us = 0U;
    }

    board_uart_init_pins(base);
    src_clk = board_uart_init_clock(base);
    if (src_clk == 0U) {
        return BSP_ERR_PARAM;
    }

    uart_default_config(base, &config);
    config.src_freq_in_hz = src_clk;
    config.baudrate = cfg->baudrate;
    config.word_length = (uint8_t) ((cfg->data_bits >= 5U && cfg->data_bits <= 8U)
                                    ? (cfg->data_bits - 5U) : (uint8_t) word_length_8_bits);
    config.parity = (uint8_t) cfg->parity;
    config.num_of_stop_bits = (cfg->stop_bits == 2U) ? (uint8_t) stop_bits_2 : (uint8_t) stop_bits_1;
    config.fifo_enable = cfg->fifo_enable;
    config.dma_enable = Bsp_Uart_Has_Tx_Dma(self) || Bsp_Uart_Has_Rx_Dma(self);
    config.tx_fifo_level = uart_tx_fifo_trg_not_full;
    config.rx_fifo_level = uart_rx_fifo_trg_not_empty;
    config.modem_config.auto_flow_ctrl_en = cfg->flow_control;
    config.modem_config.loop_back_en = false;
    config.modem_config.set_rts_high = false;

    if (uart_init(base, &config) != status_success) {
        return BSP_ERR_IO;
    }

    /* RS485 方向脚 */
    if (cfg->rs485.mode == BSP_RS485_GPIO_DE) {
        HPM_IOC->PAD[cfg->rs485.pad].FUNC_CTL = cfg->rs485.func_ctl;
        HPM_IOC->PAD[cfg->rs485.pad].PAD_CTL = cfg->rs485.pad_ctl;
        Bsp_Uart_De_Write(self, false);
    }

    /* DMA 通道 */
    if (Bsp_Uart_Has_Tx_Dma(self)) {
        if (Bsp_Dma_Attach(cfg->tx_dma_ch, Bsp_Uart_Dma_Cb, self) != BSP_OK) {
            return BSP_ERR_IO;
        }
    }
    if (Bsp_Uart_Has_Rx_Dma(self)) {
        if (Bsp_Dma_Attach(cfg->rx_dma_ch, Bsp_Uart_Dma_Cb, self) != BSP_OK) {
            return BSP_ERR_IO;
        }
        Bsp_Uart_Rx_Dma_Restart(self);
    }

    uart_enable_irq(base, uart_intr_rx_data_avail_or_timeout | uart_intr_rx_line_stat);
    intc_m_enable_irq_with_priority(cfg->irq, (cfg->irq_priority == 0U) ? 1U : cfg->irq_priority);

    s_Uart_Obj[idx] = self;
    self->inited = true;
    self->started = false;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Uart_Hpm_Deinit(Bsp_Uart_t *self)
{
    uint8_t idx = Bsp_Uart_Instance_Of(self);

    if (Bsp_Uart_Has_Tx_Dma(self)) {
        (void) Bsp_Dma_Detach(self->cfg->tx_dma_ch);
    }
    if (Bsp_Uart_Has_Rx_Dma(self)) {
        (void) Bsp_Dma_Detach(self->cfg->rx_dma_ch);
    }

    uart_disable_irq(self->cfg->base, 0xFFFFFFFFUL);
    intc_m_disable_irq((uint32_t) self->cfg->irq);

    if (idx < BSP_UART_INST_COUNT) {
        s_Uart_Obj[idx] = NULL;
    }

    self->inited = false;
    self->started = false;
    self->tx_busy = false;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Uart_Hpm_Start(Bsp_Uart_t *self)
{
    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    uart_enable_irq(self->cfg->base, uart_intr_rx_data_avail_or_timeout | uart_intr_rx_line_stat);
    self->started = true;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Uart_Hpm_Stop(Bsp_Uart_t *self)
{
    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    uart_disable_irq(self->cfg->base, uart_intr_rx_data_avail_or_timeout | uart_intr_rx_line_stat);
    self->started = false;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Uart_Hpm_Write(Bsp_Uart_t *self, const void *data, uint32_t len,
                                       uint32_t timeout_ms)
{
    uint32_t start_us;

    if ((data == NULL) || (len == 0U)) {
        return BSP_ERR_PARAM;
    }
    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    /* 等上一次发完 */
    start_us = Bsp_Uart_Now_Us();
    while (self->tx_busy) {
        Bsp_Uart_Poll(self);
        if ((timeout_ms != 0U) && ((Bsp_Uart_Now_Us() - start_us) >= (timeout_ms * 1000U))) {
            self->stats.tx_timeout++;
            return BSP_ERR_TIMEOUT;
        }
    }

    if (Bsp_Uart_Tx_Start(self, (const uint8_t *) data, len) != BSP_OK) {
        return BSP_ERR_IO;
    }

    /* 等“线路真正空闲”：TEMT 置位（最后一个停止位发完） */
    while (self->tx_busy) {
        Bsp_Uart_Poll(self);
        if ((timeout_ms != 0U) && ((Bsp_Uart_Now_Us() - start_us) >= (timeout_ms * 1000U))) {
            self->stats.tx_timeout++;
            return BSP_ERR_TIMEOUT;
        }
    }

    return BSP_OK;
}

static Bsp_Status_t Bsp_Uart_Hpm_Write_Async(Bsp_Uart_t *self, const void *data, uint32_t len)
{
    const uint8_t *src = (const uint8_t *) data;

    if ((data == NULL) || (len == 0U)) {
        return BSP_ERR_PARAM;
    }
    if (!self->inited) {
        return BSP_ERR_STATE;
    }
    if (self->tx_busy) {
        return BSP_ERR_BUSY;
    }
    if (!Bsp_Uart_Has_Tx_Dma(self)) {
        /* 没有 DMA 就没有异步语义，避免在调用者上下文里阻塞 */
        return BSP_ERR_NOTSUP;
    }

    /* 有镜像缓冲就拷一份，调用者可以立刻复用源内存 */
    if ((self->cfg->tx_buf != NULL) && (len <= self->cfg->tx_buf_size)) {
        memcpy(self->cfg->tx_buf, data, len);
        src = (const uint8_t *) self->cfg->tx_buf;
    }

    return Bsp_Uart_Tx_Start(self, src, len);
}

static uint32_t Bsp_Uart_Hpm_Read(Bsp_Uart_t *self, void *buf, uint32_t len)
{
    uint32_t n;

    if ((buf == NULL) || (len == 0U)) {
        return 0U;
    }

    BSP_ENTER_CRITICAL();
    n = Bsp_Ringbuf_Read(&self->rx_q, buf, len);
    BSP_EXIT_CRITICAL();

    return n;
}

static Bsp_Status_t Bsp_Uart_Hpm_Set_Baudrate(Bsp_Uart_t *self, uint32_t baudrate)
{
    uint32_t src;

    if (baudrate == 0U) {
        return BSP_ERR_PARAM;
    }

    src = board_uart_init_clock(self->cfg->base);
    if (src == 0U) {
        return BSP_ERR_IO;
    }

    return (uart_set_baudrate(self->cfg->base, baudrate, src) == status_success)
           ? BSP_OK : BSP_ERR_IO;
}

static void Bsp_Uart_Hpm_Isr(Bsp_Uart_t *self)
{
    Bsp_Uart_Isr_Common(self);
}

const Bsp_Uart_Ops_t Bsp_Uart_Ops = {
    .init         = Bsp_Uart_Hpm_Init,
    .deinit       = Bsp_Uart_Hpm_Deinit,
    .start        = Bsp_Uart_Hpm_Start,
    .stop         = Bsp_Uart_Hpm_Stop,
    .write        = Bsp_Uart_Hpm_Write,
    .write_async  = Bsp_Uart_Hpm_Write_Async,
    .read         = Bsp_Uart_Hpm_Read,
    .set_baudrate = Bsp_Uart_Hpm_Set_Baudrate,
    .isr          = Bsp_Uart_Hpm_Isr,
};

/* ------------------------------------------------------------------------ *
 * 对象级 API
 * ------------------------------------------------------------------------ */
Bsp_Status_t Bsp_Uart_Attach(Bsp_Uart_t *self, const Bsp_Uart_Cfg_t *cfg)
{
    if ((self == NULL) || (cfg == NULL) || (cfg->base == NULL)) {
        return BSP_ERR_PARAM;
    }

    memset(self, 0, sizeof(*self));
    self->cfg = cfg;
    self->ops = &Bsp_Uart_Ops;

    return BSP_OK;
}

void Bsp_Uart_Detach(Bsp_Uart_t *self)
{
    if ((self != NULL) && self->inited) {
        (void) Bsp_Uart_Deinit(self);
    }
}

Bsp_Status_t Bsp_Uart_Init(Bsp_Uart_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->init == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->init(self);
}

Bsp_Status_t Bsp_Uart_Deinit(Bsp_Uart_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->deinit == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->deinit(self);
}

Bsp_Status_t Bsp_Uart_Start(Bsp_Uart_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->start == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->start(self);
}

Bsp_Status_t Bsp_Uart_Stop(Bsp_Uart_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->stop == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->stop(self);
}

Bsp_Status_t Bsp_Uart_Write(Bsp_Uart_t *self, const void *data, uint32_t len, uint32_t timeout_ms)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->write == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->write(self, data, len, timeout_ms);
}

Bsp_Status_t Bsp_Uart_Write_Async(Bsp_Uart_t *self, const void *data, uint32_t len)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->write_async == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->write_async(self, data, len);
}

uint32_t Bsp_Uart_Read(Bsp_Uart_t *self, void *buf, uint32_t len)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->read == NULL)) {
        return 0U;
    }
    return self->ops->read(self, buf, len);
}

bool Bsp_Uart_Read_Byte(Bsp_Uart_t *self, uint8_t *byte)
{
    bool ok;

    if ((self == NULL) || (byte == NULL)) {
        return false;
    }

    BSP_ENTER_CRITICAL();
    ok = Bsp_Ringbuf_Get(&self->rx_q, byte);
    BSP_EXIT_CRITICAL();

    return ok;
}

void Bsp_Uart_Flush_Rx(Bsp_Uart_t *self)
{
    if (self == NULL) {
        return;
    }

    BSP_ENTER_CRITICAL();
    Bsp_Ringbuf_Reset(&self->rx_q);
    BSP_EXIT_CRITICAL();
}

Bsp_Status_t Bsp_Uart_Wait_Tx_Done(Bsp_Uart_t *self, uint32_t timeout_ms)
{
    uint32_t start_us;

    if (self == NULL) {
        return BSP_ERR_PARAM;
    }

    start_us = Bsp_Uart_Now_Us();
    while (self->tx_busy) {
        /* 这里不能调 poll（会重入回调），只做硬件状态收尾 */
        if (Bsp_Uart_Tx_Is_Air_Done(self)) {
            Bsp_Uart_Tx_Release_Body(self, false);
            break;
        }
        if ((timeout_ms != 0U) && ((Bsp_Uart_Now_Us() - start_us) >= (timeout_ms * 1000U))) {
            return BSP_ERR_TIMEOUT;
        }
        Bsp_Uart_Delay_Us(5U);
    }

    return BSP_OK;
}

Bsp_Status_t Bsp_Uart_Set_Baudrate(Bsp_Uart_t *self, uint32_t baudrate)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->set_baudrate == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->set_baudrate(self, baudrate);
}

void Bsp_Uart_Poll(Bsp_Uart_t *self)
{
    if ((self == NULL) || (!self->inited)) {
        return;
    }

    /* 1) DMA 接收：把当前半区已经搬好的数据交付出去 */
    if (Bsp_Uart_Has_Rx_Dma(self)) {
        Bsp_Uart_Rx_Dma_Collect(self, Bsp_Uart_Rx_Dma_Progress(self));
    }

    /* 2) 发送收尾：TEMT 置位说明最后一个停止位已经发完 */
    if (self->tx_busy && Bsp_Uart_Tx_Is_Air_Done(self)) {
        Bsp_Uart_Tx_Release_Body(self, false);
    }

    /* 3) 帧间隔：最后一个字节之后超过门限就通知一次 on_idle */
    if ((self->rx_idle_gap_us != 0U) && (self->rx_last_us != 0U)) {
        if ((Bsp_Uart_Now_Us() - self->rx_last_us) >= self->rx_idle_gap_us) {
            self->rx_last_us = 0U;
            self->stats.idle_events++;
            if (self->on_idle != NULL) {
                self->on_idle(self, self->user);
            }
        }
    }
}
