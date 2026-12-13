/*
 * app_remote.c —— SBUS 接收实现
 *
 * 帧格式（25 字节，100000 8E2，反相）：
 *   [0]     0x0F 帧头
 *   [1..22] 16 个 11 bit 通道（小端位拼接）
 *   [23]    标志位：bit2 = Frame lost，bit3 = failsafe
 *   [24]    0x00 帧尾
 *
 * 硬件注意：SBUS 是反相串口。野火底板 J13 的 MAX3232 不反相，所以要么外接
 * 一级三极管/MOS 反相，要么直接用接收机的 TTL(DBUS) 输出接 J5 排针。
 * 在没接遥控器时本模块保持 Online=false，控制逻辑会自动停留在禁用态。
 */
#include "app_remote.h"

#include <string.H>

#include "board.h"
#include "app_state.h"

#define SBUS_FRAME_SIZE       25U
#define SBUS_HEAD             0x0FU
#define SBUS_END              0x00U
#define SBUS_FLAG_FRAME_LOST  0x04U
#define SBUS_FLAG_FAILSAFE    0x08U
#define SBUS_FLAG_INVALID     (SBUS_FLAG_FRAME_LOST | SBUS_FLAG_FAILSAFE)

#define SBUS_STICK_SPAN       783.0f     /* ±783 原始值约等于摇杆满行程 [STM32] */
#define SBUS_STICK_DEADBAND   5.0f       /* 原始值死区 [STM32] */

BSP_NONCACHE static uint8_t s_Rxq[APP_REMOTE_RXQ_BYTES];

static Bsp_Uart_t     s_Uart;
static Bsp_Uart_Cfg_t s_Cfg;
static int16_t        s_Channels[16];
static int16_t        s_Offsets[16];
static volatile bool  s_Online;
static volatile uint32_t s_Last_Rx_Ms;
static uint32_t s_Frames;
static uint32_t s_Errors;

/* 解析缓冲 */
static uint8_t  s_Frame[SBUS_FRAME_SIZE];
static uint16_t s_Frame_Index;

Bsp_Status_t App_Remote_Init(void)
{
    Bsp_Status_t St;

    s_Cfg.base          = BOARD_RS232B_UART_BASE;    /* UART7 */
    s_Cfg.irq           = BOARD_RS232B_UART_IRQ;
    s_Cfg.irq_priority  = 2U;
    s_Cfg.baudrate      = APP_REMOTE_BAUD;
    s_Cfg.data_bits     = 8U;
    s_Cfg.parity        = BSP_UART_PARITY_EVEN;      /* SBUS: 8E2 */
    s_Cfg.stop_bits     = 2U;
    s_Cfg.fifo_enable   = true;
    s_Cfg.flow_control  = false;
    s_Cfg.rx_mode       = BSP_UART_RX_IRQ;
    s_Cfg.tx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_idle_bits  = 0U;
    s_Cfg.rx_buf        = s_Rxq;
    s_Cfg.rx_buf_size   = sizeof(s_Rxq);
    s_Cfg.tx_buf        = NULL;
    s_Cfg.tx_buf_size   = 0U;
    s_Cfg.dma_rx_buf    = NULL;
    s_Cfg.dma_rx_half_size = 0U;
    s_Cfg.rs485.mode    = BSP_RS485_NONE;

    memset(s_Channels, 0, sizeof(s_Channels));
    s_Frame_Index = 0U;

    St = Bsp_Uart_Attach(&s_Uart, &s_Cfg);
    if (St != BSP_OK) {
        return St;
    }
    St = Bsp_Uart_Init(&s_Uart);
    if (St != BSP_OK) {
        return St;
    }
    return Bsp_Uart_Start(&s_Uart);
}

/* ------------------------------------------------------------------------- *
 * 解包
 * ------------------------------------------------------------------------- */
static void Remote_Decode(const uint8_t *f)
{
    s_Channels[0]  = (int16_t)((((uint16_t)f[1] | ((uint16_t)f[2] << 8)) & 0x07FFU) - 1024);
    s_Channels[1]  = (int16_t)(((((uint16_t)f[2] >> 3) | ((uint16_t)f[3] << 5)) & 0x07FFU) - 1024);
    s_Channels[2]  = (int16_t)(((((uint16_t)f[3] >> 6) | ((uint16_t)f[4] << 2) |
                                 ((uint16_t)f[5] << 10)) & 0x07FFU) - 1024);
    s_Channels[3]  = (int16_t)(((((uint16_t)f[5] >> 1) | ((uint16_t)f[6] << 7)) & 0x07FFU) - 1024);
    s_Channels[4]  = (int16_t)(((((uint16_t)f[6] >> 4) | ((uint16_t)f[7] << 4)) & 0x07FFU) - 1024);
    s_Channels[5]  = (int16_t)(((((uint16_t)f[7] >> 7) | ((uint16_t)f[8] << 1) |
                                 ((uint16_t)f[9] << 9)) & 0x07FFU) - 1024);
    s_Channels[6]  = (int16_t)(((((uint16_t)f[9] >> 2) | ((uint16_t)f[10] << 6)) & 0x07FFU) - 1024);
    s_Channels[7]  = (int16_t)(((((uint16_t)f[10] >> 5) | ((uint16_t)f[11] << 3)) & 0x07FFU) - 1024);
    s_Channels[8]  = (int16_t)((((uint16_t)f[12] | ((uint16_t)f[13] << 8)) & 0x07FFU) - 1024);
    s_Channels[9]  = (int16_t)(((((uint16_t)f[13] >> 3) | ((uint16_t)f[14] << 5)) & 0x07FFU) - 1024);
    s_Channels[10] = (int16_t)(((((uint16_t)f[14] >> 6) | ((uint16_t)f[15] << 2) |
                                 ((uint16_t)f[16] << 10)) & 0x07FFU) - 1024);
    s_Channels[11] = (int16_t)(((((uint16_t)f[16] >> 1) | ((uint16_t)f[17] << 7)) & 0x07FFU) - 1024);
    s_Channels[12] = (int16_t)(((((uint16_t)f[17] >> 4) | ((uint16_t)f[18] << 4)) & 0x07FFU) - 1024);
    s_Channels[13] = (int16_t)(((((uint16_t)f[18] >> 7) | ((uint16_t)f[19] << 1) |
                                 ((uint16_t)f[20] << 9)) & 0x07FFU) - 1024);
    s_Channels[14] = (int16_t)(((((uint16_t)f[20] >> 2) | ((uint16_t)f[21] << 6)) & 0x07FFU) - 1024);
    s_Channels[15] = (int16_t)(((((uint16_t)f[21] >> 5) | ((uint16_t)f[22] << 3)) & 0x07FFU) - 1024);

    /* 中位标定：把安装偏差扣掉，控制算法只看到“以中位为 0”的摇杆值 */
    for (uint32_t I = 0U; I < 16U; I++) {
        s_Channels[I] = (int16_t)(s_Channels[I] - s_Offsets[I]);
    }
}

static float Stick_Norm(int16_t Raw)
{
    float V;

    if ((float)Raw > -SBUS_STICK_DEADBAND && (float)Raw < SBUS_STICK_DEADBAND) {
        return 0.0f;
    }
    V = (float)Raw / SBUS_STICK_SPAN;
    if (V > 1.0f)  { V = 1.0f; }
    if (V < -1.0f) { V = -1.0f; }
    return V;
}

/** 旋钮 0~1：原始值 0..2047，两端各留死区 [STM32] */
static float Knob_Norm(int16_t raw_signed)
{
    const int32_t Raw = (int32_t)raw_signed + 1024;   /* 还原 0..2047 */

    if (Raw <= 250) {
        return 0.0f;
    }
    if (Raw >= 1800) {
        return 1.0f;
    }
    return ((float)Raw - 250.0f) / (1800.0f - 250.0f);
}

static void Remote_Apply(void)
{
    const uint32_t Now = App_Tick_Ms();
    App_Remote_t *Rc = &g_App.Remote;

    Rc->Ch[0] = Stick_Norm(s_Channels[0]);
    Rc->Ch[1] = Stick_Norm(s_Channels[1]);
    Rc->Ch[2] = Stick_Norm(s_Channels[2]);
    Rc->Ch[3] = Stick_Norm(s_Channels[3]);
    Rc->Ch[4] = Stick_Norm(s_Channels[4]);
    Rc->Leg_Knob = Knob_Norm(s_Channels[5]);

    /* 开关：CH9 三档（下 = 急停），CH4 拨杆（拨弹） */
    Rc->Sw_Down = (s_Channels[9] < -100);
    Rc->Sw_Up   = (s_Channels[9] > 100);
    Rc->S1      = (s_Channels[4] > 100);

    Rc->Tick_Ms = Now;
    Rc->Online  = true;

    /* 目标速度：与 STM32 RemoteTask 完全一致的换算 */
    const float Yaw_Vel = Rc->Ch[0] * 4.0f;
    const float X_Vel   = Rc->Ch[1] * 4.0f - Yaw_Vel * 0.240f;
    g_App.Target.W_Set_Rad_S = Yaw_Vel;
    g_App.Target.V_Set_M_S   = X_Vel;
    g_App.Target.Enable      = Rc->Sw_Up;   /* 与 STM32 total_enable = CH9 >= 100 一致 */
    g_App.Target.Leg_Length_M = LEG_LEN_MIN_M +
            (LEG_LEN_MAX_M - LEG_LEN_MIN_M) * Rc->Leg_Knob;
}

/* ------------------------------------------------------------------------- *
 * 周期调用
 * ------------------------------------------------------------------------- */
void App_Remote_Poll(void)
{
    uint8_t Chunk[32];
    uint32_t N;
    const uint32_t Now = App_Tick_Ms();

    for (uint32_t Round = 0U; Round < 4U; Round++) {
        N = Bsp_Uart_Read(&s_Uart, Chunk, sizeof(Chunk));
        if (N == 0U) {
            break;
        }
        for (uint32_t I = 0U; I < N; I++) {
            const uint8_t B = Chunk[I];

            if (s_Frame_Index == 0U) {
                if (B == SBUS_HEAD) {
                    s_Frame[0] = B;
                    s_Frame_Index = 1U;
                }
                continue;
            }

            s_Frame[s_Frame_Index++] = B;

            if (s_Frame_Index == SBUS_FRAME_SIZE) {
                s_Frame_Index = 0U;
                if ((s_Frame[0] == SBUS_HEAD) && (s_Frame[SBUS_FRAME_SIZE - 1U] == SBUS_END)) {
                    if ((s_Frame[23] & SBUS_FLAG_INVALID) != 0U) {
                        s_Errors++;
                    } else {
                        Remote_Decode(s_Frame);
                        Remote_Apply();
                        s_Frames++;
                        s_Last_Rx_Ms = Now;
                        s_Online = true;
                    }
                } else {
                    s_Errors++;
                }
            }
        }
    }

    if (s_Online && App_Elapsed_Ms(Now, s_Last_Rx_Ms) > APP_REMOTE_TIMEOUT_MS) {
        s_Online = false;
        g_App.Remote.Online = false;
        g_App.Target.Enable = false;
        g_App.Target.V_Set_M_S = 0.0f;
        g_App.Target.W_Set_Rad_S = 0.0f;
    }
}

bool App_Remote_Online(void)
{
    return s_Online;
}

const int16_t *App_Remote_Channels(void)
{
    return s_Channels;
}

void App_Remote_Calibrate(void)
{
    /* 中位标定：把当前读数累加进偏移（摇杆回中后调用，可重复调用） */
    for (uint32_t I = 0U; I < 16U; I++) {
        if (I == 5U) {
            continue;      /* 旋钮是绝对位置，不做中位标定 */
        }
        s_Offsets[I] = (int16_t)(s_Offsets[I] + s_Channels[I]);
        s_Channels[I] = 0;
    }
}

uint32_t App_Remote_Frames(void)
{
    return s_Frames;
}

uint32_t App_Remote_Errors(void)
{
    return s_Errors;
}
