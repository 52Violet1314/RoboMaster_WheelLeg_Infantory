/*
 * UART BSP —— 面向对象封装（HPM6750 UART1/UART0/UART7/UART10）
 *
 * 关键特性（对应需求：硬件流 485 + DMA + 中断 + 回调）：
 *   1. RS485 半双工方向控制：
 *        - BSP_RS485_GPIO_DE：DE 用 GPIO（野火底板 PB20），
 *          发送前置位、**发送线空闲(TXIDLE)中断**里释放 —— 由硬件事件决定，
 *          不靠软件延时；
 *        - BSP_RS485_UART_DE：DE 用 UART 的 DE 复用脚，控制器自动插入
 *          “DE 提前/滞后”延时（BSP_RS485_UART_DE 需要改板把 DE 接到 PB19/PB11 等）。
 *   2. 硬件流控：RTS/CTS 自动流控（cfg->flow_control）。
 *   3. DMA：TX 走 HDMA 内存->THR；RX 可走 HDMA RBR->内存（双半区乒乓），
 *      也可退回纯 FIFO 中断模式。
 *   4. 中断：RX 数据/超时、RX 空闲(帧间隔)、线路错误、TX 空闲，全部在 ISR 里处理，
 *      再把事件抛给回调。
 *
 * 回调全部在中断上下文调用：只做搬运/置标志，不要在里面 printf 或阻塞。
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include "bsp_common.h"
#include "bsp_dma.h"
#include "hpm_uart_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 错误事件位（on_error 的 err） */
#define BSP_UART_EV_OVERRUN     BSP_BIT(0)
#define BSP_UART_EV_PARITY      BSP_BIT(1)
#define BSP_UART_EV_FRAMING     BSP_BIT(2)
#define BSP_UART_EV_BREAK       BSP_BIT(3)
#define BSP_UART_EV_RX_DROP     BSP_BIT(4)   /**< 软件环形缓冲满，丢字节 */

typedef enum {
    BSP_UART_PARITY_NONE = 0,
    BSP_UART_PARITY_ODD,
    BSP_UART_PARITY_EVEN,
} Bsp_Uart_Parity_t;

typedef enum {
    BSP_UART_RX_IRQ = 0,    /**< FIFO 中断 + 软件环形缓冲 */
    BSP_UART_RX_DMA,        /**< DMA 乒乓 + 空闲中断补齐尾包 */
} Bsp_Uart_Rx_Mode_t;

typedef enum {
    BSP_RS485_NONE = 0,     /**< 普通全双工串口 */
    BSP_RS485_GPIO_DE,      /**< GPIO 控制 DE/RE（野火底板 PB20） */
    BSP_RS485_UART_DE,      /**< UART 硬件 DE 脚，自动方向 */
} Bsp_Rs485_Mode_t;

/** RS485 方向脚配置 */
typedef struct {
    Bsp_Rs485_Mode_t mode;
    GPIO_Type *gpio;        /**< 例如 HPM_GPIO0 */
    uint32_t   gpio_index;  /**< GPIO_DO_GPIOB */
    uint8_t    gpio_pin;    /**< 20 */
    uint16_t   pad;         /**< IOC_PAD_PB20 */
    uint32_t   func_ctl;    /**< IOC_PB20_FUNC_CTL_GPIO_B_20 */
    uint32_t   pad_ctl;     /**< 上下拉/驱动能力 */
    bool       active_high; /**< true: 高电平发送（MAX3485 就是高发送） */
} Bsp_Uart_Rs485_Cfg_t;

typedef struct Bsp_Uart Bsp_Uart_t;

/** 配置（常量，生命周期 >= 对象） */
typedef struct {
    UART_Type *base;
    uint8_t    irq;
    uint8_t    irq_priority;

    uint32_t   baudrate;
    uint8_t    data_bits;       /**< 5..8 */
    uint8_t    parity;          /**< Bsp_Uart_Parity_t */
    uint8_t    stop_bits;       /**< 1 或 2 */
    bool       fifo_enable;
    bool       flow_control;    /**< RTS/CTS 自动流控 */

    Bsp_Uart_Rx_Mode_t rx_mode;
    uint8_t    tx_dma_ch;       /**< BSP_DMA_INVALID_CH 表示不用 DMA */
    uint8_t    rx_dma_ch;
    uint8_t    rx_idle_bits;    /**< RX 空闲判定门限(bit)，0=关闭；建议 4~10 */

    void      *rx_buf;          /**< 接收环形缓冲 */
    uint32_t   rx_buf_size;
    void      *tx_buf;          /**< 异步发送镜像缓冲；NULL 则要求源内存常驻 */
    uint32_t   tx_buf_size;
    void      *dma_rx_buf;      /**< RX DMA 乒乓缓冲（2 个半区） */
    uint32_t   dma_rx_half_size;

    Bsp_Uart_Rs485_Cfg_t rs485;
} Bsp_Uart_Cfg_t;

/** 函数指针表 */
typedef struct Bsp_Uart_Ops {
    Bsp_Status_t (*init)(Bsp_Uart_t *self);
    Bsp_Status_t (*deinit)(Bsp_Uart_t *self);
    Bsp_Status_t (*start)(Bsp_Uart_t *self);
    Bsp_Status_t (*stop)(Bsp_Uart_t *self);
    Bsp_Status_t (*write)(Bsp_Uart_t *self, const void *data, uint32_t len, uint32_t timeout_ms);
    Bsp_Status_t (*write_async)(Bsp_Uart_t *self, const void *data, uint32_t len);
    uint32_t     (*read)(Bsp_Uart_t *self, void *buf, uint32_t len);
    Bsp_Status_t (*set_baudrate)(Bsp_Uart_t *self, uint32_t baudrate);
    void         (*isr)(Bsp_Uart_t *self);
} Bsp_Uart_Ops_t;

struct Bsp_Uart {
    const Bsp_Uart_Cfg_t *cfg;
    const Bsp_Uart_Ops_t *ops;

    /* 事件回调 */
    void (*on_rx)(Bsp_Uart_t *self, const uint8_t *data, uint32_t len, void *user);
    void (*on_idle)(Bsp_Uart_t *self, void *user);
    void (*on_tx_done)(Bsp_Uart_t *self, void *user);
    void (*on_error)(Bsp_Uart_t *self, uint32_t err, void *user);
    void *user;

    Bsp_Ringbuf_t rx_q;             /**< 接收环形缓冲 */

    const uint8_t *tx_ptr;          /**< 当前发送数据 */
    uint32_t       tx_len;
    uint32_t       tx_done;         /**< 已交给 FIFO/DMA 的字节数 */
    volatile bool  tx_busy;
    volatile bool  tx_dma_done;     /**< DMA 已经把数据全部塞进 FIFO */

    void    *dma_rx_area;           /**< DMA 乒乓区 */
    uint32_t dma_rx_half;           /**< 当前半区大小 */
    uint8_t  dma_rx_idx;            /**< 当前使用的半区 0/1 */
    uint32_t dma_rx_delivered;      /**< 当前半区已交付字节数 */

    uint32_t rx_last_us;            /**< 最后一个接收字节的时间戳 */
    uint32_t rx_idle_gap_us;        /**< 帧间隔门限（us），由 rx_idle_bits 换算 */

    bool inited;
    bool started;

    struct {
        uint32_t tx_bytes;
        uint32_t rx_bytes;
        uint32_t rx_drop;
        uint32_t err_events;
        uint32_t tx_timeout;
        uint32_t idle_events;
    } stats;
};

extern const Bsp_Uart_Ops_t Bsp_Uart_Ops;

/* ---------------------------------------------------------------------- *
 * 对象级 API
 * ---------------------------------------------------------------------- */
Bsp_Status_t Bsp_Uart_Attach(Bsp_Uart_t *self, const Bsp_Uart_Cfg_t *cfg);
void         Bsp_Uart_Detach(Bsp_Uart_t *self);

Bsp_Status_t Bsp_Uart_Init(Bsp_Uart_t *self);
Bsp_Status_t Bsp_Uart_Deinit(Bsp_Uart_t *self);
Bsp_Status_t Bsp_Uart_Start(Bsp_Uart_t *self);
Bsp_Status_t Bsp_Uart_Stop(Bsp_Uart_t *self);

/** 阻塞发送（内部用 DMA 或 FIFO），timeout_ms=0 表示一直等 */
Bsp_Status_t Bsp_Uart_Write(Bsp_Uart_t *self, const void *data, uint32_t len, uint32_t timeout_ms);
/** 非阻塞发送：拷贝到 cfg->tx_buf 后立刻返回，完成后回调 on_tx_done */
Bsp_Status_t Bsp_Uart_Write_Async(Bsp_Uart_t *self, const void *data, uint32_t len);

/** 从接收缓冲取数据 */
uint32_t     Bsp_Uart_Read(Bsp_Uart_t *self, void *buf, uint32_t len);
/** 取 1 字节 */
bool         Bsp_Uart_Read_Byte(Bsp_Uart_t *self, uint8_t *byte);
/** 丢弃接收缓冲 */
void         Bsp_Uart_Flush_Rx(Bsp_Uart_t *self);
/** 等发送真正结束 */
Bsp_Status_t Bsp_Uart_Wait_Tx_Done(Bsp_Uart_t *self, uint32_t timeout_ms);

Bsp_Status_t Bsp_Uart_Set_Baudrate(Bsp_Uart_t *self, uint32_t baudrate);

/** 手动控制 RS485 方向（调试/特殊时序用） */
void         Bsp_Uart_Rs485_Tx(Bsp_Uart_t *self, bool enable);

/**
 * @brief 轮询：DMA 接收交付、发送收尾、帧间隔(on_idle)判定
 *
 * HPM6750 的 UART 没有硬件空闲检测，`on_idle` 由这里按时间戳判定；
 * 主循环里周期调用（1ms 以内）即可获得近似“帧结束”事件。
 */
void         Bsp_Uart_Poll(Bsp_Uart_t *self);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
