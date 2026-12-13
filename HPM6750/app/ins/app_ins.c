/*
 * app_ins.c —— 惯导采集实现
 *
 * 单位与符号一律在“写进 g_App.Imu”这一层处理完，控制算法只看到
 * rad / rad/s / M/s²。口径与 STM32 工程 APP_Task/app_INSTask.cpp 完全一致：
 *   roll  = +hi14.Roll_Deg
 *   pitch = -hi14.Pitch_Deg        （STM32 侧就是取反后整定的）
 *   yaw   = +hi14.Yaw_Deg
 *   d_roll = +gyro_y, d_pitch = -Gyro_X, d_yaw = +gyro_z
 *   acc   = hi14 原始 M/s²（HI91 协议输出就是 M/s²，不要再乘 9.8）
 */
#include "app_ins.h"

#include <math.H>

#include "board.h"
#include "app_state.h"

#define D2R (0.0174532925199433f)

BSP_NONCACHE static uint8_t s_Rxq[APP_INS_RXQ_BYTES];

static Bsp_Uart_t     s_Uart;
static Bsp_Uart_Cfg_t s_Cfg;
static Hi14_t         s_Hi14;
static volatile bool  s_Online;
static volatile uint32_t s_Last_Frame_Ms;

static float s_Roll_Zero;
static float s_Pitch_Zero;
static float s_Yaw_Zero;

Bsp_Status_t App_Ins_Init(void)
{
    Bsp_Status_t St;

    s_Cfg.base          = BOARD_RS232A_UART_BASE;    /* UART10 */
    s_Cfg.irq           = BOARD_RS232A_UART_IRQ;
    s_Cfg.irq_priority  = 2U;
    s_Cfg.baudrate      = APP_INS_BAUD;
    s_Cfg.data_bits     = 8U;
    s_Cfg.parity        = BSP_UART_PARITY_NONE;
    s_Cfg.stop_bits     = 1U;
    s_Cfg.fifo_enable   = true;
    s_Cfg.flow_control  = false;
    s_Cfg.rx_mode       = BSP_UART_RX_IRQ;           /* FIFO 中断直接进环形缓冲 */
    s_Cfg.tx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_idle_bits  = 0U;                        /* 解析器自带状态机，不需要帧间隔 */
    s_Cfg.rx_buf        = s_Rxq;
    s_Cfg.rx_buf_size   = sizeof(s_Rxq);
    s_Cfg.tx_buf        = NULL;
    s_Cfg.tx_buf_size   = 0U;
    s_Cfg.dma_rx_buf    = NULL;
    s_Cfg.dma_rx_half_size = 0U;
    s_Cfg.rs485.mode    = BSP_RS485_NONE;

    Hi14_Reset(&s_Hi14);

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

void App_Ins_Poll(void)
{
    uint8_t Chunk[64];
    uint32_t N;
    bool Got_Frame = false;
    const uint32_t Now = App_Tick_Ms();

    /* 一次最多取 4 块，防止异常流量把 1ms 任务拖长 */
    for (uint32_t Round = 0U; Round < 4U; Round++) {
        N = Bsp_Uart_Read(&s_Uart, Chunk, sizeof(Chunk));
        if (N == 0U) {
            break;
        }
        for (uint32_t I = 0U; I < N; I++) {
            if (Hi14_Input(&s_Hi14, Chunk[I])) {
                Got_Frame = true;
            }
        }
    }

    if (Got_Frame) {
        const Hi14_Data_t *D = &s_Hi14.Data;

        g_App.Imu.Roll_Rad  = (D->Roll_Deg  - s_Roll_Zero)  * D2R;
        g_App.Imu.Pitch_Rad = -(D->Pitch_Deg - s_Pitch_Zero) * D2R;
        g_App.Imu.Yaw_Rad   = (D->Yaw_Deg   - s_Yaw_Zero)   * D2R;

        g_App.Imu.Gyro_X = D->Gyr_Dps[0] * D2R;   /* rad/s */
        g_App.Imu.gyro_y = D->Gyr_Dps[1] * D2R;
        g_App.Imu.gyro_z = D->Gyr_Dps[2] * D2R;

        /* 与 STM32 的 delta_* 口径一致（USE_HIPNUC_GYRO_RATE = 1） */
        g_App.Imu.D_Roll_Rad_S  =  g_App.Imu.gyro_y;
        g_App.Imu.D_Pitch_Rad_S = -g_App.Imu.Gyro_X;
        g_App.Imu.D_Yaw_Rad_S   =  g_App.Imu.gyro_z;

        g_App.Imu.Acc_X = D->Acc_G[0];            /* 已经是 M/s² */
        g_App.Imu.acc_y = D->Acc_G[1];
        g_App.Imu.acc_z = D->Acc_G[2];

        g_App.Imu.Tick_Ms = Now;
        g_App.Imu.Online = true;
        s_Last_Frame_Ms = Now;
        s_Online = true;
        app_fault_clear(APP_FAULT_IMU_TIMEOUT);
    }

    if (s_Online && App_Elapsed_Ms(Now, s_Last_Frame_Ms) > APP_INS_TIMEOUT_MS) {
        s_Online = false;
        g_App.Imu.Online = false;
        app_fault_set(APP_FAULT_IMU_TIMEOUT);
    }
}

const Hi14_Data_t *App_Ins_Data(void)
{
    return &s_Hi14.Data;
}

void App_Ins_Zero(void)
{
    /* 记录“当前姿态”为零点：必须是赋值，累加会导致第二次标定后带上上次的偏置 */
    s_Roll_Zero  = s_Hi14.Data.Roll_Deg;
    s_Pitch_Zero = s_Hi14.Data.Pitch_Deg;
    s_Yaw_Zero   = s_Hi14.Data.Yaw_Deg;
}

bool App_Ins_Online(void)
{
    return s_Online;
}

uint32_t App_Ins_Frames(void)
{
    return s_Hi14.Frames;
}

uint32_t App_Ins_Crc_Errors(void)
{
    return s_Hi14.Crc_Errors;
}

const Bsp_Uart_t *App_Ins_Uart(void)
{
    return &s_Uart;
}
