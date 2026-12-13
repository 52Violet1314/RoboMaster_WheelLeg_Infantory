/*
 * CAN BSP 实现（HPM6750 CAN2 @ 野火底板 J14）
 *
 * 中断向量：
 *   CAN0 -> IRQn_CAN0(47)   CAN1 -> 48
 *   CAN2 -> 49              CAN3 -> 50
 * 这里把 4 个中断全部强定义，运行时按对象是否存在决定是否处理，
 * 这样同一份 BSP 可以同时带起多路 CAN，也不会和 SDK 的弱符号冲突。
 */

#include "bsp_can.h"

#include "board.h"
#include "hpm_mchtmr_drv.h"

/* ------------------------------------------------------------------------ *
 * 内部工具
 * ------------------------------------------------------------------------ */
#define BSP_CAN_INST_COUNT      (4U)
#define BSP_CAN_MCHTMR_HZ       (24000000UL)

static Bsp_Can_t *s_Can_Obj[BSP_CAN_INST_COUNT];

static uint32_t Bsp_Can_Now_Us(void)
{
    return (uint32_t) ((mchtmr_get_count(HPM_MCHTMR) * 1000000ULL) / BSP_CAN_MCHTMR_HZ);
}

static void Bsp_Can_Delay_Us(uint32_t us)
{
    uint32_t start = Bsp_Can_Now_Us();
    while ((Bsp_Can_Now_Us() - start) < us) {
    }
}

/** 对象 -> 实例序号（找不到返回 0xFF） */
static uint8_t Bsp_Can_Instance_Of(const Bsp_Can_t *self)
{
    if (self->cfg->base == HPM_CAN0) {
        return 0U;
    }
    if (self->cfg->base == HPM_CAN1) {
        return 1U;
    }
    if (self->cfg->base == HPM_CAN2) {
        return 2U;
    }
    if (self->cfg->base == HPM_CAN3) {
        return 3U;
    }
    return 0xFFU;
}

/** 负载字节数 -> DLC 编码 */
static uint8_t Bsp_Can_Len_To_Dlc(uint8_t len)
{
    if (len <= 8U) {
        return len;
    }
    if (len <= 12U) {
        return 9U;
    }
    if (len <= 16U) {
        return 10U;
    }
    if (len <= 20U) {
        return 11U;
    }
    if (len <= 24U) {
        return 12U;
    }
    if (len <= 32U) {
        return 13U;
    }
    if (len <= 48U) {
        return 14U;
    }
    return 15U;
}

/* ------------------------------------------------------------------------ *
 * 中断分派：4 个强定义 ISR
 * ------------------------------------------------------------------------ */
static void Bsp_Can_Dispatch(uint8_t idx)
{
    if ((idx < BSP_CAN_INST_COUNT) && (s_Can_Obj[idx] != NULL) &&
        (s_Can_Obj[idx]->ops != NULL) && (s_Can_Obj[idx]->ops->isr != NULL)) {
        s_Can_Obj[idx]->ops->isr(s_Can_Obj[idx]);
    }
}

SDK_DECLARE_EXT_ISR_M(IRQn_CAN0, Bsp_Can0_Isr)
void Bsp_Can0_Isr(void)
{
    Bsp_Can_Dispatch(0U);
}

SDK_DECLARE_EXT_ISR_M(IRQn_CAN1, Bsp_Can1_Isr)
void Bsp_Can1_Isr(void)
{
    Bsp_Can_Dispatch(1U);
}

SDK_DECLARE_EXT_ISR_M(IRQn_CAN2, Bsp_Can2_Isr)
void Bsp_Can2_Isr(void)
{
    Bsp_Can_Dispatch(2U);
}

SDK_DECLARE_EXT_ISR_M(IRQn_CAN3, Bsp_Can3_Isr)
void Bsp_Can3_Isr(void)
{
    Bsp_Can_Dispatch(3U);
}

/* ------------------------------------------------------------------------ *
 * 默认实现
 * ------------------------------------------------------------------------ */
static Bsp_Status_t Bsp_Can_Hpm_Init(Bsp_Can_t *self)
{
    const Bsp_Can_Cfg_t *cfg = self->cfg;
    can_config_t config;
    can_filter_config_t filter;
    uint32_t src_clk;

    if (cfg->rx_queue_mem == NULL || cfg->rx_queue_bytes < sizeof(Bsp_Can_Msg_t)) {
        return BSP_ERR_PARAM;
    }

    Bsp_Ringbuf_Init(&self->rx_q, cfg->rx_queue_mem, cfg->rx_queue_bytes);
    /* 发送必须走软件队列：HPM 的 STB 只有一帧深度，连续 send 会互相覆盖
     * （实测 6 帧只出去 1 帧，见 docs/04）。队列由 TX 完成中断续发。 */
    if (cfg->tx_queue_mem == NULL || cfg->tx_queue_bytes < sizeof(Bsp_Can_Msg_t)) {
        return BSP_ERR_PARAM;
    }
    Bsp_Ringbuf_Init(&self->tx_q, cfg->tx_queue_mem, cfg->tx_queue_bytes);

    board_can_init_pins(cfg->base);
    src_clk = board_can_init_clock(cfg->base);
    if (src_clk == 0U) {
        return BSP_ERR_PARAM;
    }

    can_get_default_config(&config);
    config.mode = cfg->loopback ? can_mode_loopback_internal
                 : (cfg->listen_only ? can_mode_listen_only : can_mode_normal);
    config.baudrate = cfg->baudrate;
    config.enable_canfd = (cfg->baudrate_data != 0U);
    config.baudrate_fd = cfg->baudrate_data;
    config.enable_tdc = cfg->enable_tdc;
    config.disable_ptb_retransmission = cfg->disable_retransmit;
    config.disable_stb_retransmission = cfg->disable_retransmit;
    config.enable_can_fd_iso_mode = true;

    if (cfg->sample_point != 0U) {
        config.can20_samplepoint_min = cfg->sample_point;
        config.can20_samplepoint_max = cfg->sample_point;
        config.canfd_samplepoint_min = cfg->sample_point;
        config.canfd_samplepoint_max = cfg->sample_point;
    }

    /* 接收 / 发送 / 溢出 事件走中断；错误事件走 ERRINT */
    config.irq_txrx_enable_mask = CAN_EVENT_RECEIVE | CAN_EVENT_TX_SECONDARY_BUF |
                                  CAN_EVENT_RX_BUF_OVERRUN;
    /* 错误中断一律不开（关键修复）。
     *
     * 原因：上电时电机/收发器可能还没准备好，总线上没有 ACK，CAN 控制器会持续
     * 计错误；进入 bus-off 后 ERRINT 的错误标志会一直挂着，ISR 里清不掉，
     * 于是 CAN 中断反复重入 —— 优先级最高的控制任务被完全饿死，表现成
     * “调度器启动后整机没有任何输出、也没有任何任务在跑”。
     * 实测：打开这三个中断时，复位后 6s 内 task_default / app_control_step_1ms
     * 的断点一次都没命中；关掉后一切正常。
     *
     * bus-off / 错误计数改由任务态轮询（motor_bus_poll 1ms 调 can_is_in_bus_off_mode），
     * 既不会风暴，恢复时机也可控。
     */
    config.irq_error_enable_mask = 0U;

    if (cfg->filter_enable) {
        can_get_default_filter_config(&filter);
        if (cfg->filter_extended) {
            can_init_filter_extended_frames(&filter, 0U, cfg->filter_code, cfg->filter_mask, true);
        } else {
            can_init_filter_standard_frames(&filter, 0U, cfg->filter_code, cfg->filter_mask, true);
        }
        config.filter_list = &filter;
        config.filter_list_num = 1U;
    } else {
        config.filter_list = NULL;
        config.filter_list_num = 0U;
    }

    if (can_init(cfg->base, &config, src_clk) != status_success) {
        return BSP_ERR_IO;
    }

    /* 对象挂到实例表，供强定义 ISR 找到 */
    uint8_t idx = Bsp_Can_Instance_Of(self);
    if (idx >= BSP_CAN_INST_COUNT) {
        return BSP_ERR_PARAM;
    }
    s_Can_Obj[idx] = self;

    self->inited = true;
    self->started = false;

    intc_m_enable_irq_with_priority((uint32_t) cfg->irq,
                                    (cfg->irq_priority == 0U) ? 1U : cfg->irq_priority);

    return BSP_OK;
}

static Bsp_Status_t Bsp_Can_Hpm_Deinit(Bsp_Can_t *self)
{
    uint8_t idx = Bsp_Can_Instance_Of(self);

    if (idx < BSP_CAN_INST_COUNT) {
        s_Can_Obj[idx] = NULL;
    }

    can_deinit(self->cfg->base);
    intc_m_disable_irq((uint32_t) self->cfg->irq);

    self->inited = false;
    self->started = false;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Can_Hpm_Start(Bsp_Can_t *self)
{
    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    can_enable_tx_rx_irq(self->cfg->base, CAN_EVENT_RECEIVE | CAN_EVENT_TX_SECONDARY_BUF |
                                            CAN_EVENT_RX_BUF_OVERRUN);
    self->started = true;

    return BSP_OK;
}

static Bsp_Status_t Bsp_Can_Hpm_Stop(Bsp_Can_t *self)
{
    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    can_disable_tx_rx_irq(self->cfg->base, 0xFFU);
    self->started = false;

    return BSP_OK;
}

/**
 * @brief 从软件发送队列取一帧交给控制器
 *
 * 调用者负责临界区（发送队列与 tx_busy 被任务和 TX 中断同时访问）。
 */
static void Bsp_Can_Tx_Start_Next(Bsp_Can_t *self)
{
    CAN_Type *base = self->cfg->base;
    can_transmit_buf_t tx;
    Bsp_Can_Msg_t msg;
    uint8_t dlc;

    if (Bsp_Ringbuf_Read(&self->tx_q, &msg, sizeof(msg)) != (uint32_t)sizeof(msg)) {
        self->tx_busy = false;
        return;
    }

    dlc = Bsp_Can_Len_To_Dlc(msg.len);
    if ((msg.flags & BSP_CAN_F_EXT) != 0U) {
        if ((msg.flags & BSP_CAN_F_FD) != 0U) {
            can_init_tx_message_ext_fd(&tx, msg.id, dlc, (msg.flags & BSP_CAN_F_BRS) != 0U);
        } else {
            can_init_tx_message_ext(&tx, msg.id, dlc);
        }
    } else {
        if ((msg.flags & BSP_CAN_F_FD) != 0U) {
            can_init_tx_message_std_fd(&tx, (uint16_t) msg.id, dlc, (msg.flags & BSP_CAN_F_BRS) != 0U);
        } else {
            can_init_tx_message_std(&tx, (uint16_t) msg.id, dlc);
        }
    }

    if (can_set_tx_message_payload(&tx, msg.data, msg.len) != status_success) {
        self->tx_busy = false;
        self->stats.tx_fail++;
        return;
    }

    self->tx_busy = true;
    self->last_tx_id = msg.id;

    if (can_send_message_nonblocking(base, &tx) != status_success) {
        self->tx_busy = false;
        self->stats.tx_fail++;
    }
}

static Bsp_Status_t Bsp_Can_Hpm_Send(Bsp_Can_t *self, const Bsp_Can_Msg_t *msg, uint32_t timeout_ms)
{
    BSP_UNUSED(timeout_ms);   /* 队列化发送：入队即返回，不再阻塞调用者 */

    if ((msg == NULL) || (msg->len > BSP_CAN_MAX_PAYLOAD)) {
        return BSP_ERR_PARAM;
    }
    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    BSP_ENTER_CRITICAL();
    if (Bsp_Ringbuf_Space(&self->tx_q) < sizeof(*msg)) {
        BSP_EXIT_CRITICAL();
        self->stats.tx_fail++;
        return BSP_ERR_BUSY;
    }
    (void)Bsp_Ringbuf_Write(&self->tx_q, msg, sizeof(*msg));
    if (!self->tx_busy) {
        Bsp_Can_Tx_Start_Next(self);
    }
    BSP_EXIT_CRITICAL();

    return BSP_OK;
}


static Bsp_Status_t Bsp_Can_Hpm_Recv(Bsp_Can_t *self, Bsp_Can_Msg_t *msg, uint32_t timeout_ms)
{
    uint32_t start_us;

    if ((msg == NULL) || (!self->inited)) {
        return BSP_ERR_PARAM;
    }

    start_us = Bsp_Can_Now_Us();

    for (;;) {
        BSP_ENTER_CRITICAL();
        uint32_t n = Bsp_Ringbuf_Read(&self->rx_q, msg, sizeof(Bsp_Can_Msg_t));
        BSP_EXIT_CRITICAL();

        if (n == sizeof(Bsp_Can_Msg_t)) {
            return BSP_OK;
        }

        if ((timeout_ms == 0U) || ((Bsp_Can_Now_Us() - start_us) >= (timeout_ms * 1000U))) {
            return (timeout_ms == 0U) ? BSP_ERR_BUSY : BSP_ERR_TIMEOUT;
        }

        Bsp_Can_Delay_Us(10U);
    }
}

static Bsp_Status_t Bsp_Can_Hpm_Set_Filter(Bsp_Can_t *self, uint32_t code, uint32_t mask, bool extended)
{
    can_filter_config_t filter;

    if (!self->inited) {
        return BSP_ERR_STATE;
    }

    can_get_default_filter_config(&filter);
    if (extended) {
        can_init_filter_extended_frames(&filter, 0U, code, mask, true);
    } else {
        can_init_filter_standard_frames(&filter, 0U, code, mask, true);
    }

    return (can_set_filter(self->cfg->base, &filter) == status_success) ? BSP_OK : BSP_ERR_IO;
}

/** 把硬件 RX 缓冲里的帧搬进软件队列 */
static void Bsp_Can_Fetch_Rx(Bsp_Can_t *self)
{
    can_receive_buf_t rx;
    can_frame_info_t info;
    Bsp_Can_Msg_t msg;

    /* 一次中断尽量把 RX FIFO 排空 */
    while (can_receive_message_nonblocking(self->cfg->base, &rx) == status_success) {
        memset(&msg, 0, sizeof(msg));

        if (can_get_rx_message_info(&rx, &info) == status_success) {
            msg.id = info.id;
            msg.len = (info.payload_size > BSP_CAN_MAX_PAYLOAD) ? BSP_CAN_MAX_PAYLOAD
                                                                : info.payload_size;
            if (info.is_extended_id) {
                msg.flags |= BSP_CAN_F_EXT;
            }
            if (info.is_canfd_frame) {
                msg.flags |= BSP_CAN_F_FD;
            }
            if (info.enable_bitrate_switch) {
                msg.flags |= BSP_CAN_F_BRS;
            }
            if (info.is_remote_frame) {
                msg.flags |= BSP_CAN_F_RTR;
            }
            memcpy(msg.data, rx.data, msg.len);
        } else {
            /* 兜底：直接按裸字段解析 */
            msg.id = can_get_rx_message_id(&rx);
            msg.len = can_get_rx_message_payload_size(&rx);
            if (msg.len > BSP_CAN_MAX_PAYLOAD) {
                msg.len = BSP_CAN_MAX_PAYLOAD;
            }
            memcpy(msg.data, rx.data, msg.len);
        }

        self->stats.rx_ok++;

        /* 必须整帧写入：空间不足时宁可不写，否则 half-frame 会让后续读取全部错位 */
        BSP_ENTER_CRITICAL();
        uint32_t written = 0U;
        if (Bsp_Ringbuf_Space(&self->rx_q) >= sizeof(msg)) {
            written = Bsp_Ringbuf_Write(&self->rx_q, &msg, sizeof(msg));
        }
        BSP_EXIT_CRITICAL();

        if (written != sizeof(msg)) {
            self->stats.rx_drop++;
            if (self->on_error != NULL) {
                self->on_error(self, BSP_CAN_EV_RX_OVERRUN, self->user);
            }
        } else if (self->on_rx != NULL) {
            /* 回调在中断上下文：上层只做标记/拷贝，不要阻塞 */
            self->on_rx(self, &msg, self->user);
        }
    }
}

static void Bsp_Can_Hpm_Isr(Bsp_Can_t *self)
{
    CAN_Type *base = self->cfg->base;
    uint8_t flags = can_get_tx_rx_flags(base);

    if ((flags & CAN_EVENT_RECEIVE) != 0U) {
        Bsp_Can_Fetch_Rx(self);
    }

    if ((flags & CAN_EVENT_TX_SECONDARY_BUF) != 0U) {
        self->stats.tx_ok++;
        self->tx_busy = false;
        if (self->on_tx_done != NULL) {
            self->on_tx_done(self, self->last_tx_id, self->user);
        }
        /* 软件队列里还有帧就接着发，把 1ms 内要发的 6 帧串起来 */
        if (!Bsp_Ringbuf_Empty(&self->tx_q)) {
            Bsp_Can_Tx_Start_Next(self);
        }
    }

    if ((flags & CAN_EVENT_RX_BUF_OVERRUN) != 0U) {
        if (self->on_error != NULL) {
            self->on_error(self, BSP_CAN_EV_RX_OVERRUN, self->user);
        }
    }

    if ((flags & CAN_EVENT_ERROR) != 0U) {
        uint8_t err = can_get_error_interrupt_flags(base);
        uint32_t events = 0U;

        if ((err & CAN_ERROR_WARNING_LIMIT_FLAG) != 0U) {
            events |= BSP_CAN_EV_WARNING;
        }
        if ((err & CAN_ERROR_PASSIVE_MODE_ACTIVE_FLAG) != 0U) {
            events |= BSP_CAN_EV_PASSIVE;
        }
        if ((err & CAN_ERROR_ARBITRATION_LOST_INT_FLAG) != 0U) {
            events |= BSP_CAN_EV_ARB_LOST;
        }
        if ((err & CAN_ERROR_BUS_ERROR_INT_FLAG) != 0U) {
            events |= BSP_CAN_EV_BUS_ERROR;
        }

        can_clear_error_interrupt_flags(base, err);
        self->stats.err_events++;

        if (events != 0U && self->on_error != NULL) {
            self->on_error(self, events, self->user);
        }
    }

    /* 总线关闭单独上报，方便上层决定是否恢复 */
    if (can_is_in_bus_off_mode(base)) {
        self->stats.busoff++;
        if (self->on_busoff != NULL) {
            self->on_busoff(self, self->user);
        }
    }

    can_clear_tx_rx_flags(base, flags);
}

const Bsp_Can_Ops_t Bsp_Can_Ops = {
    .init       = Bsp_Can_Hpm_Init,
    .deinit     = Bsp_Can_Hpm_Deinit,
    .start      = Bsp_Can_Hpm_Start,
    .stop       = Bsp_Can_Hpm_Stop,
    .send       = Bsp_Can_Hpm_Send,
    .recv       = Bsp_Can_Hpm_Recv,
    .set_filter = Bsp_Can_Hpm_Set_Filter,
    .isr        = Bsp_Can_Hpm_Isr,
};

/* ------------------------------------------------------------------------ *
 * 对象级 API
 * ------------------------------------------------------------------------ */
Bsp_Status_t Bsp_Can_Attach(Bsp_Can_t *self, const Bsp_Can_Cfg_t *cfg)
{
    if ((self == NULL) || (cfg == NULL) || (cfg->base == NULL) || (cfg->baudrate == 0U)) {
        return BSP_ERR_PARAM;
    }

    memset(self, 0, sizeof(*self));
    self->cfg = cfg;
    self->ops = &Bsp_Can_Ops;

    return BSP_OK;
}

void Bsp_Can_Detach(Bsp_Can_t *self)
{
    if ((self != NULL) && (self->inited)) {
        (void) Bsp_Can_Deinit(self);
    }
}

Bsp_Status_t Bsp_Can_Init(Bsp_Can_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->init == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->init(self);
}

Bsp_Status_t Bsp_Can_Deinit(Bsp_Can_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->deinit == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->deinit(self);
}

Bsp_Status_t Bsp_Can_Start(Bsp_Can_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->start == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->start(self);
}

Bsp_Status_t Bsp_Can_Stop(Bsp_Can_t *self)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->stop == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->stop(self);
}

Bsp_Status_t Bsp_Can_Send(Bsp_Can_t *self, const Bsp_Can_Msg_t *msg, uint32_t timeout_ms)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->send == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->send(self, msg, timeout_ms);
}

Bsp_Status_t Bsp_Can_Recv(Bsp_Can_t *self, Bsp_Can_Msg_t *msg, uint32_t timeout_ms)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->recv == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->recv(self, msg, timeout_ms);
}

Bsp_Status_t Bsp_Can_Set_Filter(Bsp_Can_t *self, uint32_t code, uint32_t mask, bool extended)
{
    if ((self == NULL) || (self->ops == NULL) || (self->ops->set_filter == NULL)) {
        return BSP_ERR_PARAM;
    }
    return self->ops->set_filter(self, code, mask, extended);
}

Bsp_Status_t Bsp_Can_Recover(Bsp_Can_t *self)
{
    if ((self == NULL) || (!self->inited)) {
        return BSP_ERR_STATE;
    }

    return (can_recover_from_busoff(self->cfg->base) == status_success) ? BSP_OK : BSP_ERR_IO;
}

void Bsp_Can_Msg_Init(Bsp_Can_Msg_t *msg, uint32_t id, const void *data, uint8_t len, uint32_t flags)
{
    if (msg == NULL) {
        return;
    }

    memset(msg, 0, sizeof(*msg));
    msg->id = id;
    msg->flags = (uint8_t) flags;
    msg->len = (len > BSP_CAN_MAX_PAYLOAD) ? BSP_CAN_MAX_PAYLOAD : len;

    if ((data != NULL) && (msg->len > 0U)) {
        memcpy(msg->data, data, msg->len);
    }
}
