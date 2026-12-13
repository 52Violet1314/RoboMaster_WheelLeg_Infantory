/*
 * CAN BSP —— 面向对象封装（HPM6750 CAN2，野火底板 J14 + TJA1042T）
 *
 * 分层：
 *   Bsp_Can_t         对象：配置 + 函数指针表 + 回调 + 统计
 *   Bsp_Can_Ops_t     行为：init/start/stop/send/recv/set_filter/isr，可整体替换
 *   Bsp_Can_Cfg_t     配置：位率、FD、过滤器、接收队列
 *   回调              on_rx / on_tx_done / on_error / on_busoff（中断上下文）
 *
 * 中断模型：
 *   - 接收：CAN 接收中断 -> ISR 把帧搬进环形队列 -> on_rx 回调
 *   - 发送：主发送缓冲空中断 -> on_tx_done 回调
 *   - 错误：错误中断 / 总线关闭 -> on_error / on_busoff
 *   ISR 全部写在本文件里，用 SDK_DECLARE_EXT_ISR_M 强定义（覆盖 SDK 弱符号）。
 *
 * 用法：
 *   static Bsp_Can_t can;
 *   static uint8_t can_rxq[16 * sizeof(Bsp_Can_Msg_t)];
 *   const Bsp_Can_Cfg_t cfg = { .base = BOARD_CAN_BASE, ... .rx_queue_mem = can_rxq, ... };
 *   Bsp_Can_Attach(&can, &cfg);
 *   can.on_rx = my_on_rx;
 *   Bsp_Can_Init(&can);
 *   Bsp_Can_Send(&can, &msg, 10);
 */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "bsp_common.h"
#include "hpm_can_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_CAN_MAX_PAYLOAD     (64U)   /**< CAN FD 最大负载 */
#define BSP_CAN_MAX_FILTERS     (8U)

/* 帧标志 */
#define BSP_CAN_F_EXT           BSP_BIT(0)  /**< 29 位扩展帧 */
#define BSP_CAN_F_FD            BSP_BIT(1)  /**< CAN FD 帧 */
#define BSP_CAN_F_BRS           BSP_BIT(2)  /**< FD 数据段变速 */
#define BSP_CAN_F_RTR           BSP_BIT(3)  /**< 远程帧 */

/* 错误事件位（on_error 的 flags） */
#define BSP_CAN_EV_WARNING      BSP_BIT(0)  /**< 错误计数超过警告线 */
#define BSP_CAN_EV_PASSIVE      BSP_BIT(1)  /**< 进入被动错误 */
#define BSP_CAN_EV_ARB_LOST     BSP_BIT(2)  /**< 仲裁丢失 */
#define BSP_CAN_EV_BUS_ERROR    BSP_BIT(3)  /**< 总线错误 */
#define BSP_CAN_EV_RX_OVERRUN   BSP_BIT(4)  /**< 接收溢出 */
#define BSP_CAN_EV_BUS_OFF      BSP_BIT(5)  /**< 总线关闭 */

/** 一帧 CAN / CAN FD */
typedef struct {
    uint32_t id;                    /**< 11/29 位标识符 */
    uint8_t  len;                   /**< 数据字节数 0..64 */
    uint8_t  flags;                 /**< BSP_CAN_F_xxx */
    uint8_t  data[BSP_CAN_MAX_PAYLOAD];
    uint32_t timestamp_us;          /**< 预留：时间戳（当前实现填 0） */
} Bsp_Can_Msg_t;

typedef struct Bsp_Can Bsp_Can_t;

/** 配置（全部是常量数据，生命周期 >= 对象） */
typedef struct {
    CAN_Type *base;                 /**< HPM_CAN0..HPM_CAN3 */
    uint8_t   irq;                  /**< IRQn_CANx */
    uint8_t   irq_priority;         /**< PLIC 优先级 1..15 */

    uint32_t  baudrate;             /**< 仲裁段位率，如 500000 */
    uint32_t  baudrate_data;        /**< FD 数据段位率，0 表示只用经典 CAN */
    uint16_t  sample_point;         /**< 采样点千分比，0 用驱动默认(750) */
    bool      enable_tdc;           /**< FD 发送延迟补偿 */
    bool      loopback;             /**< 内部回环（自测用） */
    bool      listen_only;          /**< 只听模式（不 ACK） */
    bool      disable_retransmit;   /**< 关闭自动重发 */

    bool      filter_enable;        /**< 是否启用验收滤波 */
    bool      filter_extended;      /**< 滤波器按扩展帧解析 */
    uint32_t  filter_code;
    uint32_t  filter_mask;

    void     *rx_queue_mem;         /**< 接收队列存储（建议放 NONCACHEABLE） */
    uint32_t  rx_queue_bytes;       /**< 存储字节数，必须是 2 的幂且 >= sizeof(Bsp_Can_Msg_t) */

    void     *tx_queue_mem;         /**< 发送队列存储（控制器一次只能挂一帧，必须用软件队列） */
    uint32_t  tx_queue_bytes;       /**< 同上，必须是 2 的幂 */
} Bsp_Can_Cfg_t;

/** 函数指针表：换一套实现就换一个 ops，即可支持别的 CAN 控制器 */
typedef struct Bsp_Can_Ops {
    Bsp_Status_t (*init)(Bsp_Can_t *self);
    Bsp_Status_t (*deinit)(Bsp_Can_t *self);
    Bsp_Status_t (*start)(Bsp_Can_t *self);
    Bsp_Status_t (*stop)(Bsp_Can_t *self);
    Bsp_Status_t (*send)(Bsp_Can_t *self, const Bsp_Can_Msg_t *msg, uint32_t timeout_ms);
    Bsp_Status_t (*recv)(Bsp_Can_t *self, Bsp_Can_Msg_t *msg, uint32_t timeout_ms);
    Bsp_Status_t (*set_filter)(Bsp_Can_t *self, uint32_t code, uint32_t mask, bool extended);
    void         (*isr)(Bsp_Can_t *self);
} Bsp_Can_Ops_t;

struct Bsp_Can {
    const Bsp_Can_Cfg_t *cfg;       /**< 配置（指针，不拷贝） */
    const Bsp_Can_Ops_t *ops;       /**< 行为 */

    /* ---- 事件回调（上层赋值，可为 NULL） ---- */
    void (*on_rx)(Bsp_Can_t *self, const Bsp_Can_Msg_t *msg, void *user);
    void (*on_tx_done)(Bsp_Can_t *self, uint32_t id, void *user);
    void (*on_error)(Bsp_Can_t *self, uint32_t events, void *user);
    void (*on_busoff)(Bsp_Can_t *self, void *user);
    void *user;                     /**< 回调透传上下文 */

    /* ---- 运行状态 ---- */
    Bsp_Ringbuf_t rx_q;             /**< 接收帧队列 */
    Bsp_Ringbuf_t tx_q;             /**< 发送帧队列（TX 中断里续发下一帧） */
    volatile bool tx_busy;
    volatile uint32_t last_tx_id;
    bool inited;
    bool started;

    /* ---- 统计 ---- */
    struct {
        uint32_t tx_ok;
        uint32_t tx_fail;
        uint32_t rx_ok;
        uint32_t rx_drop;           /**< 队列满丢弃 */
        uint32_t err_events;
        uint32_t busoff;
    } stats;
};

/** 默认实现（HPM CAN 控制器） */
extern const Bsp_Can_Ops_t Bsp_Can_Ops;

/* ---------------------------------------------------------------------- *
 * 对象级 API：内部转发到 ops，调用者不用关心具体实现
 * ---------------------------------------------------------------------- */
/** 绑定配置与默认 ops（不碰硬件） */
Bsp_Status_t Bsp_Can_Attach(Bsp_Can_t *self, const Bsp_Can_Cfg_t *cfg);
/** 解绑 */
void         Bsp_Can_Detach(Bsp_Can_t *self);

/** 初始化硬件 + 打开中断（此时还不收帧） */
Bsp_Status_t Bsp_Can_Init(Bsp_Can_t *self);
/** 关闭外设 */
Bsp_Status_t Bsp_Can_Deinit(Bsp_Can_t *self);
/** 进入正常收发 */
Bsp_Status_t Bsp_Can_Start(Bsp_Can_t *self);
/** 停止收发（保持初始化状态） */
Bsp_Status_t Bsp_Can_Stop(Bsp_Can_t *self);

/** 发送一帧；timeout_ms = 0 表示不等待（忙就返回 BSP_ERR_BUSY） */
Bsp_Status_t Bsp_Can_Send(Bsp_Can_t *self, const Bsp_Can_Msg_t *msg, uint32_t timeout_ms);
/** 取一帧；timeout_ms = 0 表示纯轮询 */
Bsp_Status_t Bsp_Can_Recv(Bsp_Can_t *self, Bsp_Can_Msg_t *msg, uint32_t timeout_ms);

/** 重新配置验收滤波器（运行中可调用） */
Bsp_Status_t Bsp_Can_Set_Filter(Bsp_Can_t *self, uint32_t code, uint32_t mask, bool extended);

/** 从总线关闭中恢复（需要上层显式调用，便于记录故障） */
Bsp_Status_t Bsp_Can_Recover(Bsp_Can_t *self);

/** 便捷函数：组装一帧（std 帧） */
void Bsp_Can_Msg_Init(Bsp_Can_Msg_t *msg, uint32_t id, const void *data, uint8_t len, uint32_t flags);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN_H */
