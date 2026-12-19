/*
 * I2C BSP —— 面向对象封装（HPM6750 I2C0 / I2C3）
 *
 * 用途：
 *   I2C0 = GT911 电容触摸（RGB LCD 排线）
 *   I2C3 = WM8960 音频 codec / 摄像头 SCCB
 *
 * 中断驱动：
 *   - 写：FIFO_EMPTY 中断喂数据，CMPL 中断收尾
 *   - 读：FIFO_FULL  中断收数据，CMPL 中断收尾
 *   - 仲裁丢失 -> on_error
 *
 * 同步接口（write/read/write_read）内部就是“启动 + 等 done”，
 * 异步接口直接返回，结束时回调 on_done（中断上下文）。
 */

#ifndef BSP_I2C_H
#define BSP_I2C_H

#include "bsp_common.h"
#include "hpm_i2c_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 错误事件位 */
#define BSP_I2C_EV_NACK       BSP_BIT(0)    /**< 从机无应答 */
#define BSP_I2C_EV_ARB_LOST   BSP_BIT(1)    /**< 仲裁丢失 */
#define BSP_I2C_EV_TIMEOUT    BSP_BIT(2)
#define BSP_I2C_EV_BUS        BSP_BIT(3)

typedef struct Bsp_I2c Bsp_I2c_t;

typedef struct {
    I2C_Type *base;
    uint8_t   irq;
    uint8_t   irq_priority;
    uint32_t  baudrate;         /**< 100k / 400k / 1000k */
    bool      addressing_10bit;
} Bsp_I2c_Cfg_t;

typedef struct Bsp_I2c_Ops {
    Bsp_Status_t (*init)(Bsp_I2c_t *self);
    Bsp_Status_t (*deinit)(Bsp_I2c_t *self);
    Bsp_Status_t (*write)(Bsp_I2c_t *self, uint16_t dev, const void *data, uint32_t len,
                          uint32_t timeout_ms);
    Bsp_Status_t (*read)(Bsp_I2c_t *self, uint16_t dev, void *data, uint32_t len,
                         uint32_t timeout_ms);
    Bsp_Status_t (*write_async)(Bsp_I2c_t *self, uint16_t dev, const void *data, uint32_t len);
    Bsp_Status_t (*read_async)(Bsp_I2c_t *self, uint16_t dev, void *data, uint32_t len);
    void         (*isr)(Bsp_I2c_t *self);
} Bsp_I2c_Ops_t;

struct Bsp_I2c {
    const Bsp_I2c_Cfg_t *cfg;
    const Bsp_I2c_Ops_t *ops;

    void (*on_done)(Bsp_I2c_t *self, uint16_t dev, void *user);
    void (*on_error)(Bsp_I2c_t *self, uint32_t events, void *user);
    void *user;

    /* 当前传输 */
    uint16_t dev;
    bool     is_read;
    const uint8_t *tx;
    uint8_t       *rx;
    uint32_t       len;
    uint32_t       tx_cnt;
    uint32_t       rx_cnt;

    volatile bool busy;
    volatile bool done;
    volatile Bsp_Status_t result;
    bool inited;

    struct {
        uint32_t transfers;
        uint32_t nacks;
        uint32_t errors;
        uint32_t bytes;
    } stats;
};

extern const Bsp_I2c_Ops_t Bsp_I2c_Ops;

Bsp_Status_t Bsp_I2c_Attach(Bsp_I2c_t *self, const Bsp_I2c_Cfg_t *cfg);
void         Bsp_I2c_Detach(Bsp_I2c_t *self);

Bsp_Status_t Bsp_I2c_Init(Bsp_I2c_t *self);
Bsp_Status_t Bsp_I2c_Deinit(Bsp_I2c_t *self);

/* 同步接口 */
Bsp_Status_t Bsp_I2c_Write(Bsp_I2c_t *self, uint16_t dev, const void *data, uint32_t len,
                           uint32_t timeout_ms);
Bsp_Status_t Bsp_I2c_Read(Bsp_I2c_t *self, uint16_t dev, void *data, uint32_t len,
                          uint32_t timeout_ms);
/** 先写寄存器地址，再读数据（两次传输） */
Bsp_Status_t Bsp_I2c_Write_Read(Bsp_I2c_t *self, uint16_t dev,
                                const void *wdata, uint32_t wlen,
                                void *rdata, uint32_t rlen, uint32_t timeout_ms);
/** 探测从机是否应答 */
Bsp_Status_t Bsp_I2c_Probe(Bsp_I2c_t *self, uint16_t dev, uint32_t timeout_ms);

/* 异步接口（缓冲需常驻到 on_done） */
Bsp_Status_t Bsp_I2c_Write_Async(Bsp_I2c_t *self, uint16_t dev, const void *data, uint32_t len);
Bsp_Status_t Bsp_I2c_Read_Async(Bsp_I2c_t *self, uint16_t dev, void *data, uint32_t len);

bool         Bsp_I2c_Is_Busy(Bsp_I2c_t *self);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_H */
