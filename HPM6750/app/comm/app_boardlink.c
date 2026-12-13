/*
 * app_boardlink.c —— 板间 RS485 通信实现
 *
 * 解析用逐字节状态机（SOF → 头 → payload → CRC），而不是“一次读整帧”：
 * 2 Mbps 下 UART 环形缓冲可能把一帧拆成多次交付，按长度驱动才不会丢帧。
 */
#include "app_boardlink.h"

#include <string.H>

#include "board.h"
#include "app_state.h"
#include "motor_bus.h"
#include "balance.h"

/* ------------------------------------------------------------------------- *
 * 缓冲 / 对象
 * ------------------------------------------------------------------------- */
BSP_NONCACHE static uint8_t s_Rxq[APP_LINK_RXQ_BYTES];
BSP_NONCACHE static uint8_t s_Txq[APP_LINK_TXQ_BYTES];

static Bsp_Uart_t     s_Uart;
static Bsp_Uart_Cfg_t s_Cfg;

static BoardLink_GimbalState_t s_Gimbal;
static volatile bool     s_Online;
static volatile uint32_t s_Last_Rx_Ms;
static volatile uint32_t s_Tx_Seq;

/* 解析状态机 */
typedef enum {
    LINK_RX_SOF0 = 0,
    LINK_RX_SOF1,
    LINK_RX_HEADER,
    LINK_RX_PAYLOAD,
} Link_Rx_State_t;

static struct {
    Link_Rx_State_t State;
    uint16_t Index;          /* 已收字节（含 SOF） */
    uint16_t Payload_Len;
    uint16_t Frame_Len;
    uint8_t  Buf[BOARD_LINK_MAX_FRAME_SIZE];
} s_Rx;

/* ------------------------------------------------------------------------- *
 * 初始化
 * ------------------------------------------------------------------------- */
Bsp_Status_t App_Boardlink_Init(void)
{
    Bsp_Status_t St;

    s_Cfg.base          = BOARD_RS485_UART_BASE;     /* UART1 */
    s_Cfg.irq           = BOARD_RS485_UART_IRQ;
    s_Cfg.irq_priority  = 3U;
    s_Cfg.baudrate      = APP_LINK_BAUD;
    s_Cfg.data_bits     = 8U;
    s_Cfg.parity        = BSP_UART_PARITY_NONE;
    s_Cfg.stop_bits     = 1U;
    s_Cfg.fifo_enable   = true;
    s_Cfg.flow_control  = false;                     /* RTS/CTS 未引出 */
    s_Cfg.rx_mode       = BSP_UART_RX_IRQ;
    s_Cfg.tx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_idle_bits  = APP_LINK_IDLE_BITS;
    s_Cfg.rx_buf        = s_Rxq;
    s_Cfg.rx_buf_size   = sizeof(s_Rxq);
    s_Cfg.tx_buf        = s_Txq;
    s_Cfg.tx_buf_size   = sizeof(s_Txq);
    s_Cfg.dma_rx_buf    = NULL;
    s_Cfg.dma_rx_half_size = 0U;
    s_Cfg.rs485 = (Bsp_Uart_Rs485_Cfg_t){
        .mode        = BSP_RS485_GPIO_DE,
        .gpio        = BOARD_RS485_DE_GPIO,
        .gpio_index  = BOARD_RS485_DE_GPIO_INDEX,
        .gpio_pin    = BOARD_RS485_DE_GPIO_PIN,
        .pad         = BOARD_RS485_DE_PAD,
        .func_ctl    = BOARD_RS485_DE_FUNC,
        .pad_ctl     = BOARD_PADCTL_OUT_SLOW,
        .active_high = true,
    };

    memset(&s_Rx, 0, sizeof(s_Rx));
    s_Rx.State = LINK_RX_SOF0;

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
 * 组帧发送
 * ------------------------------------------------------------------------- */
static void Boardlink_Fill_Chassis(BoardLink_ChassisState_t *St)
{
    memset(St, 0, sizeof(*St));

    St->timestamp_us = (uint32_t)(mchtmr_get_count(HPM_MCHTMR) / 24U);   /* 24MHz -> us */
    St->roll  = g_App.Imu.Roll_Rad;
    St->pitch = g_App.Imu.Pitch_Rad;
    St->yaw   = g_App.Imu.Yaw_Rad;
    St->delta_pitch = g_App.Imu.D_Pitch_Rad_S;
    St->delta_yaw   = g_App.Imu.D_Yaw_Rad_S;
    St->leg_length_l      = g_App.Leg[LEG_L].L0_M;
    St->leg_length_r      = g_App.Leg[LEG_R].L0_M;
    /* 轮端线速度：与平衡环同一口径（含右侧镜像符号），单位 M/s */
    St->wheel_velocity_l  = Balance_Wheel_Velocity(LEG_L);
    St->wheel_velocity_r  = Balance_Wheel_Velocity(LEG_R);
    St->target_x_velocity = g_App.Target.V_Set_M_S;
    St->target_yaw_velocity = g_App.Target.W_Set_Rad_S;
    St->control_flags = (uint8_t)((g_App.Mode & 0x0FU) |
                                  (app_fault_any() ? 0x80U : 0x00U));
}

void App_Boardlink_Send_Now(void)
{
    BoardLink_ChassisState_t Chassis;
    uint8_t Frame[BOARD_LINK_MAX_FRAME_SIZE];
    uint16_t Len;

    Boardlink_Fill_Chassis(&Chassis);
    Len = BoardLink_Build(Frame, BOARD_LINK_SENDER_CHASSIS,
                          BOARD_LINK_TYPE_CHASSIS_STATE, s_Tx_Seq++,
                          &Chassis, (uint16_t)sizeof(Chassis));
    if (Len == 0U) {
        return;
    }

    if (Bsp_Uart_Write(&s_Uart, Frame, Len, APP_CAN_TX_TIMEOUT_MS * 5U) == BSP_OK) {
        g_App.Link.Tx_Frames++;
    }
}

/* ------------------------------------------------------------------------- *
 * 接收状态机
 * ------------------------------------------------------------------------- */
static void Boardlink_On_Frame(const uint8_t *Frame, uint16_t Len)
{
    uint16_t Payload_Len = 0U;

    if (!BoardLink_Validate(Frame, Len, BOARD_LINK_SENDER_GIMBAL,
                            BOARD_LINK_TYPE_GIMBAL_STATE, &Payload_Len)) {
        g_App.Link.Crc_Errors++;
        return;
    }
    if (Payload_Len == sizeof(BoardLink_GimbalState_t)) {
        memcpy(&s_Gimbal, Frame + BOARD_LINK_HEADER_SIZE, sizeof(s_Gimbal));
        s_Online = true;
        s_Last_Rx_Ms = App_Tick_Ms();
        g_App.Link.Rx_Frames++;
        g_App.Link.Tick_Ms = s_Last_Rx_Ms;
        g_App.Link.Online = true;
        app_fault_clear(APP_FAULT_LINK);
        /* 链路策略（刻意）：底盘在云台板掉线时**不停机**。
         * 轮腿底盘的平衡不依赖云台数据，掉线只影响云台姿态转发与目标 pitch，
         * 因此这里只做状态上报（shell `Link`、board_link 状态位），不进故障链；
         * APP_FAULT_LINK 位保留给后续“必须联锁”的场景使用。 */
    }
}

static void Boardlink_Feed_Byte(uint8_t Byte)
{
    switch (s_Rx.State) {
    case LINK_RX_SOF0:
        if (Byte == BOARD_LINK_SOF0) {
            s_Rx.Buf[0] = Byte;
            s_Rx.Index = 1U;
            s_Rx.State = LINK_RX_SOF1;
        }
        break;

    case LINK_RX_SOF1:
        if (Byte == BOARD_LINK_SOF1) {
            s_Rx.Buf[1] = Byte;
            s_Rx.Index = 2U;
            s_Rx.State = LINK_RX_HEADER;
        } else if (Byte != BOARD_LINK_SOF0) {
            s_Rx.State = LINK_RX_SOF0;
        }
        break;

    case LINK_RX_HEADER:
        s_Rx.Buf[s_Rx.Index++] = Byte;
        if (s_Rx.Index == BOARD_LINK_HEADER_SIZE) {
            s_Rx.Payload_Len = (uint16_t)s_Rx.Buf[5] | ((uint16_t)s_Rx.Buf[6] << 8U);
            if (s_Rx.Payload_Len > BOARD_LINK_MAX_PAYLOAD) {
                s_Rx.State = LINK_RX_SOF0;
                break;
            }
            s_Rx.Frame_Len = (uint16_t)(BOARD_LINK_HEADER_SIZE + s_Rx.Payload_Len + 2U);
            s_Rx.State = LINK_RX_PAYLOAD;
        }
        break;

    case LINK_RX_PAYLOAD:
    default:
        s_Rx.Buf[s_Rx.Index++] = Byte;
        if (s_Rx.Index >= s_Rx.Frame_Len) {
            Boardlink_On_Frame(s_Rx.Buf, s_Rx.Frame_Len);
            s_Rx.State = LINK_RX_SOF0;
            s_Rx.Index = 0U;
        }
        break;
    }
}

/* ------------------------------------------------------------------------- *
 * 周期调用
 * ------------------------------------------------------------------------- */
void App_Boardlink_Step(void)
{
    uint8_t Chunk[64];
    uint32_t N;
    const uint32_t Now = App_Tick_Ms();

    /* 1) 收：把环形缓冲里的字节喂进状态机（一次最多 4 块） */
    for (uint32_t Round = 0U; Round < 4U; Round++) {
        N = Bsp_Uart_Read(&s_Uart, Chunk, sizeof(Chunk));
        if (N == 0U) {
            break;
        }
        g_App.Link.Rx_Bytes += N;
        for (uint32_t I = 0U; I < N; I++) {
            Boardlink_Feed_Byte(Chunk[I]);
        }
    }

    /* 2) 掉线判定 */
    if (s_Online && App_Elapsed_Ms(Now, s_Last_Rx_Ms) > APP_LINK_TIMEOUT_MS) {
        s_Online = false;
        g_App.Link.Online = false;
    }

    /* 3) 驱动串口层收尾（帧间隔事件 / 发送完成） */
    Bsp_Uart_Poll(&s_Uart);

    /* 4) 发一帧 */
    App_Boardlink_Send_Now();
}

bool App_Boardlink_Online(void)
{
    return s_Online;
}

const BoardLink_GimbalState_t *App_Boardlink_Gimbal(void)
{
    return &s_Gimbal;
}

uint32_t App_Boardlink_Rx_Frames(void)
{
    return g_App.Link.Rx_Frames;
}

uint32_t App_Boardlink_Crc_Errors(void)
{
    return g_App.Link.Crc_Errors;
}
