/*
 * motor_bus.c —— 达妙电机总线实现
 *
 * 中断里只做“入队”，解码与业务统计都在 Motor_Bus_Poll()（控制任务上下文）完成：
 *   - Bsp_Can 的 ISR 已经把帧拷进环形缓冲；
 *   - 控制任务每 1ms 排空队列，再按 ID 分发给 Dm_Motor_t；
 *   - 这样 ISR 里没有浮点运算，控制周期读到的一定是最新的反馈。
 */
#include "motor_bus.h"

#include <string.H>

#include "board.h"
#include "app_state.h"

/* ------------------------------------------------------------------------- *
 * 缓冲（DMA/外设缓冲放到 noncacheable 段，避免 cache 行脏数据）
 * ------------------------------------------------------------------------- */
/* 注意：Bsp_Ringbuf_Init() 会把容量向上取整到 2 的幂，并按 size-1 掩码读写；
 * 所以这里必须直接给 2 的幂的字节数，否则第 N 帧起会写出数组外（踩坏邻居变量）。 */
BSP_NONCACHE static uint8_t s_Can_Rxq[APP_CAN_RXQ_BYTES];
BSP_NONCACHE static uint8_t s_Can_Txq[APP_CAN_TXQ_BYTES];
_Static_assert((APP_CAN_RXQ_BYTES & (APP_CAN_RXQ_BYTES - 1U)) == 0U,
               "APP_CAN_RXQ_BYTES 必须是 2 的幂（bsp_ringbuf 用掩码取模）");
/* 2048 B ≈ 26 帧（1 帧 76 B）；整帧写入的原子性由 Bsp_Can 的 space 检查保证 */

static Bsp_Can_t     s_Can;
static Bsp_Can_Cfg_t s_Can_Cfg;          /* 非 const：运行时改波特率要重新 attach */
static Dm_Motor_t    s_Motors[MOT_ROLE_COUNT];
static uint32_t      s_Online_Mask;
static uint32_t      s_Offline_Ms[MOT_ROLE_COUNT];   /* 连续无反馈时长，做掉线去抖 */
static uint32_t      s_Last_Busoff_Recover_Ms;
static volatile bool s_Loopback_Req;
static volatile bool s_Loopback_Done;
static Motor_Bus_Loopback_t s_Loopback_Result;
static float         s_Test_Nm[MOT_ROLE_COUNT];      /* 台架单电机力矩测试目标 */
static uint32_t      s_Test_Until_Ms[MOT_ROLE_COUNT];
static volatile uint32_t s_Isr_Busoff;
static volatile uint32_t s_Isr_Error;

static const char *const s_role_names[MOT_ROLE_COUNT] = {
    "HIP_L1", "HIP_L2", "HIP_R1", "HIP_R2", "WHEEL_L", "WHEEL_R",
};

const char *Motor_Role_Name(Motor_Role_t role)
{
    return (role < MOT_ROLE_COUNT) ? s_role_names[role] : "?";
}

Dm_Motor_t *Motor_Bus_Get(Motor_Role_t role)
{
    return (role < MOT_ROLE_COUNT) ? &s_Motors[role] : NULL;
}

const Bsp_Can_t *Motor_Bus_Can(void)
{
    return &s_Can;
}

/* ------------------------------------------------------------------------- *
 * CAN 回调（中断上下文：只置标志）
 * ------------------------------------------------------------------------- */
static void Motor_Bus_Can_On_Error(Bsp_Can_t *self, uint32_t events, void *user)
{
    BSP_UNUSED(self);
    BSP_UNUSED(user);
    s_Isr_Error++;
    if ((events & BSP_CAN_EV_BUS_OFF) != 0U) {
        s_Isr_Busoff++;
    }
}

static void Motor_Bus_Can_On_Busoff(Bsp_Can_t *self, void *user)
{
    BSP_UNUSED(self);
    BSP_UNUSED(user);
    s_Isr_Busoff++;
}

/* ------------------------------------------------------------------------- *
 * 初始化
 * ------------------------------------------------------------------------- */
static void Motor_Bus_Fill_Cfg(uint32_t baud_arb, uint32_t baud_data)
{
    s_Can_Cfg.base               = BOARD_CAN_BASE;
    s_Can_Cfg.irq                = BOARD_CAN_IRQ;
    s_Can_Cfg.irq_priority       = 1U;
    s_Can_Cfg.baudrate           = baud_arb;
    s_Can_Cfg.baudrate_data      = baud_data;
    s_Can_Cfg.sample_point       = APP_CAN_SAMPLE_POINT_PERMILLE;
    s_Can_Cfg.enable_tdc         = true;      /* 5 Mbps 数据段必须开发送延迟补偿 */
    s_Can_Cfg.loopback           = false;     /* 台架回环用 shell: can loopback 1 */
    s_Can_Cfg.listen_only        = false;
    s_Can_Cfg.disable_retransmit = true;      /* 1kHz 控制，丢帧由下一周期补，重传会堵 FIFO [STM32] */
    s_Can_Cfg.filter_enable      = false;     /* 总线上还有其他节点，全收最省事 */
    s_Can_Cfg.filter_extended    = false;
    s_Can_Cfg.filter_code        = 0U;
    s_Can_Cfg.filter_mask        = 0U;
    s_Can_Cfg.rx_queue_mem       = s_Can_Rxq;
    s_Can_Cfg.rx_queue_bytes     = sizeof(s_Can_Rxq);
    s_Can_Cfg.tx_queue_mem       = s_Can_Txq;
    s_Can_Cfg.tx_queue_bytes     = sizeof(s_Can_Txq);
}

static Bsp_Status_t Motor_Bus_Apply(void)
{
    Bsp_Status_t St;

    St = Bsp_Can_Attach(&s_Can, &s_Can_Cfg);
    if (St != BSP_OK) {
        return St;
    }
    s_Can.on_error  = Motor_Bus_Can_On_Error;
    s_Can.on_busoff = Motor_Bus_Can_On_Busoff;

    St = Bsp_Can_Init(&s_Can);
    if (St != BSP_OK) {
        return St;
    }
    return Bsp_Can_Start(&s_Can);
}

Bsp_Status_t Motor_Bus_Init(void)
{
    uint32_t I;
    Bsp_Status_t St;

    Motor_Bus_Fill_Cfg(APP_CAN_BAUD_ARB, APP_CAN_BAUD_DATA);
    St = Motor_Bus_Apply();
    if (St != BSP_OK) {
        return St;
    }

    /* 电机表：ID 沿用已经写进电机里的值，不做任何重映射 */
    Dm_Motor_Bind(&s_Motors[MOT_ROLE_HIP_L1],  "hip_L1",  DM_MODEL_8009, MOT_ID_HIP_L1,  DM_MODE_MIT, &s_Can);
    Dm_Motor_Bind(&s_Motors[MOT_ROLE_HIP_L2],  "hip_L2",  DM_MODEL_8009, MOT_ID_HIP_L2,  DM_MODE_MIT, &s_Can);
    Dm_Motor_Bind(&s_Motors[MOT_ROLE_HIP_R1],  "hip_R1",  DM_MODEL_8009, MOT_ID_HIP_R1,  DM_MODE_MIT, &s_Can);
    Dm_Motor_Bind(&s_Motors[MOT_ROLE_HIP_R2],  "hip_R2",  DM_MODEL_8009, MOT_ID_HIP_R2,  DM_MODE_MIT, &s_Can);
    Dm_Motor_Bind(&s_Motors[MOT_ROLE_WHEEL_L], "wheel_L", DM_MODEL_3519, MOT_ID_WHEEL_L, DM_MODE_MIT, &s_Can);
    Dm_Motor_Bind(&s_Motors[MOT_ROLE_WHEEL_R], "wheel_R", DM_MODEL_3519, MOT_ID_WHEEL_R, DM_MODE_MIT, &s_Can);

    for (I = 0U; I < MOT_ROLE_COUNT; I++) {
        s_Motors[I].Mode = DM_MODE_MIT;
    }

    return BSP_OK;
}

/* ------------------------------------------------------------------------- *
 * 收包分发
 * ------------------------------------------------------------------------- */
void Motor_Bus_Poll(void)
{
    Bsp_Can_Msg_t Msg;
    const uint32_t Now = App_Tick_Ms();
    uint32_t Drained = 0U;
    uint32_t Online = 0U;
    uint32_t I;

    /* 一帧一帧排空；上限防止控制周期被异常流量拖长 */
    while ((Drained < 32U) && (Bsp_Can_Recv(&s_Can, &Msg, 0U) == BSP_OK)) {
        Drained++;
        g_App.Bus.Rx_Frames++;
        for (I = 0U; I < MOT_ROLE_COUNT; I++) {
            if (s_Motors[I].Id == Msg.id) {
                (void)Dm_Motor_On_Frame(&s_Motors[I], &Msg);
                break;
            }
        }
    }

    /* 在线判定 + 掉线去抖
     *
     * 达妙反馈帧首字节高 4 bit 是驱动器状态码（0=失能 / 1=使能 / 8..D=过压/欠压/
     * 过流/过温/通信丢失/过载）。STM32 侧明确只把它当诊断数据，不擅自判故障
     * （未见型号-固件版对应的故障码表前，判错会把整机锁死），这里保持同一口径：
     * 状态码只记录在 Fb.Err 里供 shell 查看，不参与安全判据。
     */
    for (I = 0U; I < MOT_ROLE_COUNT; I++) {
        if (Dm_Motor_Online(&s_Motors[I], Now)) {
            Online |= (1UL << I);
            s_Offline_Ms[I] = 0U;
            if (s_Motors[I].Rx_Count != 0U) {
                /* 恢复在线：撤掉自己置的掉线故障（其它故障位由各自模块管理） */
                app_fault_clear(APP_FAULT_MOTOR_TIMEOUT);
            }
        } else {
            if (s_Motors[I].Rx_Count != 0U) {
                s_Offline_Ms[I] += APP_PERIOD_CTRL_MS;
                if (s_Offline_Ms[I] == APP_PERIOD_CTRL_MS) {
                    g_App.Bus.Fbk_Timeout++;
                }
                if (s_Offline_Ms[I] > APP_CAN_FBK_TIMEOUT_MS * 3U) {
                    app_fault_set(APP_FAULT_MOTOR_TIMEOUT);
                }
            }
        }
    }

    s_Online_Mask = Online;
    g_App.Bus.Online_Mask = Online;

    /* Bus-off：任务态轮询（错误中断已关闭，不会风暴），并且限速恢复，
     * 避免“恢复→再 Bus-off→再恢复”把 1ms 周期吃满。
     * 真实总线上通常是上电瞬间电机未就绪导致，恢复正常后 Fault 位自动撤掉。 */
    if (can_is_in_bus_off_mode(s_Can.cfg->base)) {
        app_fault_set(APP_FAULT_CAN_BUSOFF);
        if (App_Elapsed_Ms(Now, s_Last_Busoff_Recover_Ms) > APP_CAN_BUSOFF_RECOVER_MS) {
            s_Last_Busoff_Recover_Ms = Now;
            g_App.Bus.Busoff++;
            (void)Bsp_Can_Recover(&s_Can);
        }
    } else {
        app_fault_clear(APP_FAULT_CAN_BUSOFF);
    }
    s_Isr_Busoff = 0U;
    if (s_Isr_Error != 0U) {
        s_Isr_Error = 0U;
    }
}

uint32_t Motor_Bus_Online_Mask(void)
{
    return s_Online_Mask;
}

/* ------------------------------------------------------------------------- *
 * 批量操作
 * ------------------------------------------------------------------------- */
void Motor_Bus_Enable_All(bool Enable)
{
    uint32_t I;

    for (I = 0U; I < MOT_ROLE_COUNT; I++) {
        if (Enable) {
            (void)Dm_Motor_Enable(&s_Motors[I]);
        } else {
            (void)Dm_Motor_Disable(&s_Motors[I]);
            s_Motors[I].cmd.Torque_Nm = 0.0f;
            s_Motors[I].cmd.Vel_Rad_S = 0.0f;
        }
    }
}

void Motor_Bus_Zero_Output(void)
{
    const uint32_t Now = App_Tick_Ms();
    uint32_t I;

    for (I = 0U; I < MOT_ROLE_COUNT; I++) {
        Dm_Motor_t *M = &s_Motors[I];
        float Torque = 0.0f;

        /* 台架测试：只有显式设置过、且未超时的通道才给力矩 */
        if ((int32_t)(s_Test_Until_Ms[I] - Now) > 0) {
            Torque = s_Test_Nm[I];
        } else {
            s_Test_Nm[I] = 0.0f;
        }
        (void)Dm_Motor_Set_Mit(M, 0.0f, 0.0f, M->Fb.Pos_Rad, 0.0f, Torque);
    }
}

void Motor_Bus_Set_Test_Torque(Motor_Role_t role, float Torque_Nm, uint32_t duration_ms)
{
    if (role >= MOT_ROLE_COUNT) {
        return;
    }
    s_Test_Nm[role] = Torque_Nm;
    s_Test_Until_Ms[role] = App_Tick_Ms() + duration_ms;
}

/* ------------------------------------------------------------------------- *
 * 运行时配置
 * ------------------------------------------------------------------------- */
Bsp_Status_t Motor_Bus_Set_Bitrate(uint32_t baud_arb, uint32_t baud_data)
{
    const uint32_t Old_Arb  = s_Can_Cfg.baudrate;
    const uint32_t Old_Data = s_Can_Cfg.baudrate_data;

    (void)Bsp_Can_Stop(&s_Can);
    (void)Bsp_Can_Deinit(&s_Can);

    Motor_Bus_Fill_Cfg(baud_arb, baud_data);
    if (Motor_Bus_Apply() == BSP_OK) {
        return BSP_OK;
    }

    /* 回滚 */
    (void)Bsp_Can_Deinit(&s_Can);
    Motor_Bus_Fill_Cfg(Old_Arb, Old_Data);
    (void)Motor_Bus_Apply();
    return BSP_ERR_PARAM;
}

uint32_t Motor_Bus_Bitrate_Arb(void)
{
    return s_Can_Cfg.baudrate;
}

uint32_t Motor_Bus_Bitrate_Data(void)
{
    return s_Can_Cfg.baudrate_data;
}

/* ------------------------------------------------------------------------- *
 * CAN 内部回环自检（只在控制任务上下文执行，独占 CAN 外设）
 * ------------------------------------------------------------------------- */
void Motor_Bus_Loopback_Request(void)
{
    s_Loopback_Done = false;
    memset(&s_Loopback_Result, 0, sizeof(s_Loopback_Result));
    s_Loopback_Req = true;
}

bool Motor_Bus_Loopback_Done(void)
{
    return s_Loopback_Done;
}

const Motor_Bus_Loopback_t *Motor_Bus_Loopback_Result(void)
{
    return &s_Loopback_Result;
}

static void Motor_Bus_Loopback_Run(void)
{
    Motor_Bus_Loopback_t R;
    const bool Saved_Loopback = s_Can_Cfg.loopback;
    uint32_t Saved_Rx_Count[MOT_ROLE_COUNT];
    uint32_t Saved_Last_Rx_Ms[MOT_ROLE_COUNT];
    uint32_t I;

    memset(&R, 0, sizeof(R));

    /* 自检会往电机对象里灌合成反馈，先存现场，结束后还原，
     * 否则“没接电机”的台架会被误判成电机掉线（FAULT 0x04）。*/
    for (I = 0U; I < MOT_ROLE_COUNT; I++) {
        Saved_Rx_Count[I]   = s_Motors[I].Rx_Count;
        Saved_Last_Rx_Ms[I] = s_Motors[I].Last_Rx_Ms;
    }

    /* 切到内部回环 */
    (void)Bsp_Can_Stop(&s_Can);
    (void)Bsp_Can_Deinit(&s_Can);
    s_Can_Cfg.loopback = true;
    if (Motor_Bus_Apply() != BSP_OK) {
        s_Can_Cfg.loopback = Saved_Loopback;
        (void)Motor_Bus_Apply();
        s_Loopback_Result = R;
        s_Loopback_Done = true;
        return;
    }

    /* 发 6 帧“合成达妙反馈”：状态码=1(使能) + 低 4 位电机 ID，必须能过 Dm 的校验 */
    for (I = 0U; I < MOT_ROLE_COUNT; I++) {
        Bsp_Can_Msg_t Msg;
        uint8_t Buf[8];
        const uint16_t Id = s_Motors[I].Id;

        Buf[0] = (uint8_t)((1U << 4) | (Id & 0x0FU));
        Buf[1] = 0x7FU;  Buf[2] = 0x00U;      /* 位置 */
        Buf[3] = 0x80U;  Buf[4] = 0x08U;  Buf[5] = 0x00U;   /* 速度/力矩 */
        Buf[6] = (uint8_t)(30U + I);           /* Tmos */
        Buf[7] = (uint8_t)(31U + I);           /* Tcoil */
        Bsp_Can_Msg_Init(&Msg, Id, Buf, sizeof(Buf), BSP_CAN_F_FD | BSP_CAN_F_BRS);
        if (Bsp_Can_Send(&s_Can, &Msg, 10U) == BSP_OK) {
            R.Sent++;
        } else {
            R.Errors++;
        }
    }

    /* 收：内部回环下帧会立刻进 RX FIFO；5ms 窗口足够 */
    {
        const uint32_t T0 = App_Tick_Ms();
        while (App_Elapsed_Ms(App_Tick_Ms(), T0) < 10U) {
            Bsp_Can_Msg_t Msg;
            if (Bsp_Can_Recv(&s_Can, &Msg, 1U) != BSP_OK) {
                continue;
            }
            R.Received++;
            for (I = 0U; I < MOT_ROLE_COUNT; I++) {
                if (s_Motors[I].Id == Msg.id) {
                    if (Dm_Motor_On_Frame(&s_Motors[I], &Msg)) {
                        R.Decoded++;
                    }
                    break;
                }
            }
        }
    }

    /* 把 BSP 层统计带出去：这些数才能区分“没发出去”和“发了没收回来” */
    R.Tx_Ok  = s_Can.stats.tx_ok;
    R.Rx_Ok  = s_Can.stats.rx_ok;
    R.Rx_Drop = s_Can.stats.rx_drop;
    R.Busoff = can_is_in_bus_off_mode(s_Can.cfg->base) ? 1U : 0U;

    R.Ok = (R.Sent == MOT_ROLE_COUNT) && (R.Received >= MOT_ROLE_COUNT) &&
           (R.Decoded >= MOT_ROLE_COUNT) && (R.Errors == 0U);

    /* 恢复现场 */
    (void)Bsp_Can_Stop(&s_Can);
    (void)Bsp_Can_Deinit(&s_Can);
    s_Can_Cfg.loopback = Saved_Loopback;
    (void)Motor_Bus_Apply();
    for (I = 0U; I < MOT_ROLE_COUNT; I++) {
        s_Motors[I].Rx_Count   = Saved_Rx_Count[I];
        s_Motors[I].Last_Rx_Ms = Saved_Last_Rx_Ms[I];
    }
    /* 不在这里重发使能帧：空总线上发帧会直接把控制器打到 bus-off，
     * 而电机本身没有被复位，不需要重新使能。 */

    s_Loopback_Result = R;
    s_Loopback_Done = true;
}

void Motor_Bus_Loopback_Poll_From_Ctrl(void)
{
    if (s_Loopback_Req) {
        s_Loopback_Req = false;
        Motor_Bus_Loopback_Run();
    }
}
Bsp_Status_t Motor_Bus_Send_Raw(uint32_t Id, const uint8_t *Data, uint8_t Len,
                                bool Fd, bool brs)
{
    Bsp_Can_Msg_t Msg;
    uint32_t Flags = 0U;

    if (Fd) {
        Flags |= BSP_CAN_F_FD;
    }
    if (brs) {
        Flags |= BSP_CAN_F_BRS;
    }
    Bsp_Can_Msg_Init(&Msg, Id, Data, Len, Flags);

    if (Bsp_Can_Send(&s_Can, &Msg, APP_CAN_TX_TIMEOUT_MS) == BSP_OK) {
        g_App.Bus.Tx_Frames++;
        return BSP_OK;
    }
    g_App.Bus.Tx_Fail++;
    return BSP_ERR_TIMEOUT;
}
