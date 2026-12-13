/*
 * BSP 公共层：状态码、回调约定、环形缓冲、临界区
 *
 * 设计要点（对应需求里的“面向对象封装”）：
 *   1. 每个外设一个“对象”结构体 Bsp_Xxx_t，里面有：
 *        - cfg   : 初始化配置（数据）
 *        - ops   : 函数指针表（行为，可替换 -> 多态）
 *        - cb    : 回调函数集合（事件，向上层通知）
 *        - stats : 运行统计
 *        - priv  : 驱动私有数据
 *   2. 对象由调用者静态分配（嵌入式不玩 malloc），attach 时绑定 ops 与默认值；
 *   3. 中断服务函数写在对应 BSP 的 .c 里，用 SDK_DECLARE_EXT_ISR_M 强定义，
 *      只做“搬数据 + 置标志 + 回调”，业务逻辑一律留给上层；
 *   4. 所有回调都在中断上下文或明确标注的上下文里调用，禁止阻塞。
 */

#ifndef BSP_COMMON_H
#define BSP_COMMON_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "hpm_common.h"
#include "hpm_csr_drv.h"
#include "hpm_interrupt.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ======================================================================== *
 * 状态码
 * ======================================================================== */
typedef enum {
    BSP_OK          = 0,
    BSP_ERR_PARAM   = -1,   /**< 参数非法 */
    BSP_ERR_STATE   = -2,   /**< 状态机不允许（未初始化/正在忙） */
    BSP_ERR_TIMEOUT = -3,   /**< 超时 */
    BSP_ERR_BUSY    = -4,   /**< 忙（非阻塞接口的“请重试”） */
    BSP_ERR_IO      = -5,   /**< 总线错误 / NACK / 校验失败 */
    BSP_ERR_NOMEM   = -6,   /**< 缓冲区不够 */
    BSP_ERR_NOTSUP  = -7,   /**< 不支持的操作 */
    BSP_ERR_OVERRUN = -8,   /**< 溢出（丢数据） */
} Bsp_Status_t;

/* ======================================================================== *
 * 编译期工具
 * ======================================================================== */
#define BSP_WEAK                    __attribute__((weak))
#define BSP_ALIGN(x)                __attribute__((aligned(x)))
#define BSP_NONCACHE                ATTR_PLACE_AT_NONCACHEABLE
#define BSP_ARRAY_SIZE(a)           (sizeof(a) / sizeof((a)[0]))
#define BSP_CONTAINER_OF(ptr, type, member) \
        ((type *)((char *)(ptr) - offsetof(type, member)))
#define BSP_UNUSED(x)               ((void)(x))
#define BSP_BIT(n)                  (1UL << (n))

/* 环形缓冲长度向上取 2 的幂，方便用掩码代替取模 */
#define BSP_RB_SIZE_ALIGN(n)        Bsp_Rb_Align_Size(n)
static inline uint32_t Bsp_Rb_Align_Size(uint32_t n)
{
    uint32_t s = 1U;
    while (s < n) {
        s <<= 1U;
    }
    return s;
}

/* ======================================================================== *
 * 临界区（短小、只在读写共享索引时使用）
 * ======================================================================== */
#define BSP_ENTER_CRITICAL()    uint32_t __bsp_irq_key = disable_global_irq(CSR_MSTATUS_MIE_MASK)
#define BSP_EXIT_CRITICAL()     restore_global_irq(__bsp_irq_key)

/* ======================================================================== *
 * 环形缓冲（单生产者/单消费者，无锁；索引用掩码取模）
 *
 *   生产者：中断（RX）/ 任务（TX）
 *   消费者：任务（RX）/ 中断（TX）
 * ======================================================================== */
typedef struct {
    uint8_t *buf;           /**< 外部提供的存储 */
    uint32_t size;          /**< 必须是 2 的幂 */
    volatile uint32_t head; /**< 写入位置 */
    volatile uint32_t tail; /**< 读出位置 */
} Bsp_Ringbuf_t;

static inline void Bsp_Ringbuf_Init(Bsp_Ringbuf_t *rb, void *buf, uint32_t size)
{
    rb->buf  = (uint8_t *) buf;
    rb->size = Bsp_Rb_Align_Size(size == 0U ? 2U : size);
    rb->head = 0U;
    rb->tail = 0U;
}

static inline uint32_t Bsp_Ringbuf_Count(const Bsp_Ringbuf_t *rb)
{
    return rb->head - rb->tail;
}

static inline uint32_t Bsp_Ringbuf_Space(const Bsp_Ringbuf_t *rb)
{
    return rb->size - (rb->head - rb->tail);
}

static inline bool Bsp_Ringbuf_Empty(const Bsp_Ringbuf_t *rb)
{
    return rb->head == rb->tail;
}

static inline void Bsp_Ringbuf_Reset(Bsp_Ringbuf_t *rb)
{
    rb->head = 0U;
    rb->tail = 0U;
}

/** 写入 1 字节。返回 false 表示满了 */
static inline bool Bsp_Ringbuf_Put(Bsp_Ringbuf_t *rb, uint8_t byte)
{
    if ((rb->head - rb->tail) >= rb->size) {
        return false;
    }
    rb->buf[rb->head & (rb->size - 1U)] = byte;
    rb->head++;
    return true;
}

/** 读出 1 字节。返回 false 表示空 */
static inline bool Bsp_Ringbuf_Get(Bsp_Ringbuf_t *rb, uint8_t *byte)
{
    if (rb->head == rb->tail) {
        return false;
    }
    *byte = rb->buf[rb->tail & (rb->size - 1U)];
    rb->tail++;
    return true;
}

/** 批量写入，返回实际写入字节数 */
static inline uint32_t Bsp_Ringbuf_Write(Bsp_Ringbuf_t *rb, const void *data, uint32_t len)
{
    const uint8_t *src = (const uint8_t *) data;
    uint32_t space = Bsp_Ringbuf_Space(rb);
    uint32_t n = (len < space) ? len : space;

    for (uint32_t i = 0U; i < n; i++) {
        rb->buf[(rb->head + i) & (rb->size - 1U)] = src[i];
    }
    rb->head += n;

    return n;
}

/** 批量读出，返回实际读出字节数 */
static inline uint32_t Bsp_Ringbuf_Read(Bsp_Ringbuf_t *rb, void *data, uint32_t len)
{
    uint8_t *dst = (uint8_t *) data;
    uint32_t avail = Bsp_Ringbuf_Count(rb);
    uint32_t n = (len < avail) ? len : avail;

    for (uint32_t i = 0U; i < n; i++) {
        dst[i] = rb->buf[(rb->tail + i) & (rb->size - 1U)];
    }
    rb->tail += n;

    return n;
}

/** 预读（不消费） */
static inline uint32_t Bsp_Ringbuf_Peek(const Bsp_Ringbuf_t *rb, void *data, uint32_t len)
{
    uint8_t *dst = (uint8_t *) data;
    uint32_t avail = Bsp_Ringbuf_Count(rb);
    uint32_t n = (len < avail) ? len : avail;

    for (uint32_t i = 0U; i < n; i++) {
        dst[i] = rb->buf[(rb->tail + i) & (rb->size - 1U)];
    }

    return n;
}

/* ======================================================================== *
 * 回调类型（统一带 self 和 user，便于多实例与上下文）
 * ======================================================================== */
struct Bsp_Can;
struct Bsp_Uart;
struct Bsp_Spi;
struct Bsp_I2c;
struct Bsp_Ecat;

/** 通用错误回调：err 含义由各 BSP 定义 */
typedef void (*Bsp_Error_Cb_t)(void *self, uint32_t err, void *user);

#ifdef __cplusplus
}
#endif

#endif /* BSP_COMMON_H */
