/*
 * dm_motor.c —— 达妙电机协议实现
 *
 * 单位约定（与 STM32 工程一致）：
 *   位置 rad、速度 rad/s（**减速箱输出端**，DM 固件已换算）、力矩 N·M
 * MIT 帧里的位域用的是“电机侧满量程”，与输出端限幅（OUT_*）的区分见 app_config.H。
 */
#include "dm_motor.h"

#include <string.H>
#include <math.H>

#include "app_state.h"

/* 型号参数表：{位置满量程, 速度满量程, 力矩满量程, 输出速度限幅, 输出力矩限幅} */
typedef struct {
    float p_Max;
    float V_Max;
    float T_Max;
    float Out_V_Max;
    float Out_T_Max;
} Dm_Profile_t;

static const Dm_Profile_t s_profiles[DM_MODEL_COUNT] = {
    [DM_MODEL_8009] = { DM_8009_P_MAX_RAD, DM_8009_V_MAX_RAD_S, DM_8009_T_MAX_NM,
                        DM_8009_OUT_V_MAX_RAD_S, DM_8009_OUT_T_MAX_NM },
    [DM_MODEL_3519] = { DM_3519_P_MAX_RAD, DM_3519_V_MAX_RAD_S, DM_3519_T_MAX_NM,
                        DM_3519_OUT_V_MAX_RAD_S, DM_3519_OUT_T_MAX_NM },
    [DM_MODEL_3507] = { DM_3507_P_MAX_RAD, DM_3507_V_MAX_RAD_S, DM_3507_T_MAX_NM,
                        DM_3507_OUT_V_MAX_RAD_S, DM_3507_OUT_T_MAX_NM },
    [DM_MODEL_4310] = { DM_4310_P_MAX_RAD, DM_4310_V_MAX_RAD_S, DM_4310_T_MAX_NM,
                        DM_4310_OUT_V_MAX_RAD_S, DM_4310_OUT_T_MAX_NM },
};

static const char *const s_model_names[DM_MODEL_COUNT] = {
    "DM8009", "DM3519", "DM3507", "DM4310",
};

const char *Dm_Model_Name(Dm_Model_t Model)
{
    return (Model < DM_MODEL_COUNT) ? s_model_names[Model] : "DM?";
}

/* ------------------------------------------------------------------------- *
 * 定点/浮点互转
 * ------------------------------------------------------------------------- */
static float Clampf(float V, float lo, float hi)
{
    if (V < lo) { return lo; }
    if (V > hi) { return hi; }
    return V;
}

static uint16_t Float_To_Uint(float x, float x_min, float x_max, uint32_t bits)
{
    const float Span = x_max - x_min;
    const float Max_Code = (float)((1UL << bits) - 1UL);
    float Norm = (Clampf(x, x_min, x_max) - x_min) / Span;

    if (Norm < 0.0f) { Norm = 0.0f; }
    if (Norm > 1.0f) { Norm = 1.0f; }
    return (uint16_t)(Norm * Max_Code);
}

static float Uint_To_Float(uint32_t x, float x_min, float x_max, uint32_t bits)
{
    const float Max_Code = (float)((1UL << bits) - 1UL);
    return x_min + (x_max - x_min) * (float)x / Max_Code;
}

/* ------------------------------------------------------------------------- *
 * 发送辅助
 * ------------------------------------------------------------------------- */
/**
 * @param wait true  = 等发送缓冲空（使能/失能这类只发一次的帧）
 *             false = 不等（1kHz 周期帧，丢一帧由下一周期补，绝不阻塞控制任务）
 */
static bool Dm_Send(Dm_Motor_t *motor, uint16_t can_id, const uint8_t *Data,
                    uint8_t Len, bool wait)
{
    Bsp_Can_Msg_t Msg;
    uint32_t Flags;

    if ((motor == NULL) || (motor->Bus == NULL)) {
        return false;
    }

    /* 与 STM32 侧一致：FD 帧 + BRS（达妙电机按 FD 配置，1M/5M）
     * 若电机是经典 CAN，把 APP_CAN_USE_FD 置 0 即可，不用改这里 */
    Flags = (APP_CAN_USE_FD != 0) ? (BSP_CAN_F_FD | BSP_CAN_F_BRS) : 0U;
    Bsp_Can_Msg_Init(&Msg, can_id, Data, Len, Flags);

    return (Bsp_Can_Send(motor->Bus, &Msg, wait ? APP_CAN_TX_TIMEOUT_MS : 0U) == BSP_OK);
}

/* ------------------------------------------------------------------------- *
 * 对象
 * ------------------------------------------------------------------------- */
void Dm_Motor_Bind(Dm_Motor_t *motor, const char *Name, Dm_Model_t Model,
                   uint16_t Id, uint8_t Mode, Bsp_Can_t *Bus)
{
    if (motor == NULL) {
        return;
    }

    memset(motor, 0, sizeof(*motor));
    motor->Name = Name;
    motor->Model = Model;
    motor->Id = Id;
    motor->Mode = Mode;
    motor->Bus = Bus;
    motor->Enabled = false;
}

bool Dm_Motor_Enable(Dm_Motor_t *motor)
{
    static const uint8_t cmd[8] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU };
    uint16_t can_id;
    bool Ok;

    if (motor == NULL) {
        return false;
    }

    switch (motor->Mode) {
    case DM_MODE_MIT:       can_id = motor->Id;          break;
    case DM_MODE_POS_SPEED: can_id = motor->Id | 0x100U; break;
    case DM_MODE_SPEED:     can_id = motor->Id | 0x200U; break;
    default:                return false;
    }

    Ok = Dm_Send(motor, can_id, cmd, sizeof(cmd), true);
    if (Ok) {
        motor->Enabled = true;
    }
    return Ok;
}

bool Dm_Motor_Disable(Dm_Motor_t *motor)
{
    static const uint8_t cmd[8] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFDU };
    uint16_t can_id;
    bool Ok;

    if (motor == NULL) {
        return false;
    }

    switch (motor->Mode) {
    case DM_MODE_MIT:       can_id = motor->Id;          break;
    case DM_MODE_POS_SPEED: can_id = motor->Id | 0x100U; break;
    case DM_MODE_SPEED:     can_id = motor->Id | 0x200U; break;
    default:                return false;
    }

    Ok = Dm_Send(motor, can_id, cmd, sizeof(cmd), true);
    motor->Enabled = false;
    return Ok;
}

bool Dm_Motor_Clear_Error(Dm_Motor_t *motor)
{
    static const uint8_t cmd[8] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFBU };
    uint16_t can_id;

    if (motor == NULL) {
        return false;
    }

    switch (motor->Mode) {
    case DM_MODE_MIT:       can_id = motor->Id;          break;
    case DM_MODE_POS_SPEED: can_id = motor->Id | 0x100U; break;
    case DM_MODE_SPEED:     can_id = motor->Id | 0x200U; break;
    default:                return false;
    }

    return Dm_Send(motor, can_id, cmd, sizeof(cmd), true);
}

bool Dm_Motor_Set_Mit(Dm_Motor_t *motor, float Kp, float Kd,
                      float Pos_Rad, float Vel_Rad_S, float Torque_Nm)
{
    const Dm_Profile_t *P;
    uint8_t Buf[8];
    uint16_t Code_P, code_v, code_kp, code_kd, code_t;

    if ((motor == NULL) || (motor->Model >= DM_MODEL_COUNT)) {
        return false;
    }
    P = &s_profiles[motor->Model];

    /* 输出端限幅：超过电机能力会让驱动器直接报错/抖动 */
    Vel_Rad_S  = Clampf(Vel_Rad_S,  -P->Out_V_Max, P->Out_V_Max);
    Torque_Nm  = Clampf(Torque_Nm,  -P->Out_T_Max, P->Out_T_Max);
    Kp         = Clampf(Kp, 0.0f, DM_MIT_KP_MAX);
    Kd         = Clampf(Kd, 0.0f, DM_MIT_KD_MAX);

    Code_P  = Float_To_Uint(Pos_Rad,    -DM_MIT_POS_MAX_RAD, DM_MIT_POS_MAX_RAD, 16U);
    code_v  = Float_To_Uint(Vel_Rad_S,  -P->V_Max, P->V_Max, 12U);
    code_kp = Float_To_Uint(Kp,          0.0f, DM_MIT_KP_MAX, 12U);
    code_kd = Float_To_Uint(Kd,          0.0f, DM_MIT_KD_MAX, 12U);
    code_t  = Float_To_Uint(Torque_Nm,  -P->T_Max, P->T_Max, 12U);

    Buf[0] = (uint8_t)(Code_P >> 8);
    Buf[1] = (uint8_t)(Code_P & 0xFFU);
    Buf[2] = (uint8_t)(code_v >> 4);
    Buf[3] = (uint8_t)(((code_v & 0x0FU) << 4) | (code_kp >> 8));
    Buf[4] = (uint8_t)(code_kp & 0xFFU);
    Buf[5] = (uint8_t)(code_kd >> 4);
    Buf[6] = (uint8_t)(((code_kd & 0x0FU) << 4) | (code_t >> 8));
    Buf[7] = (uint8_t)(code_t & 0xFFU);

    motor->cmd.Pos_Rad    = Pos_Rad;
    motor->cmd.Vel_Rad_S  = Vel_Rad_S;
    motor->cmd.Torque_Nm  = Torque_Nm;
    motor->cmd.Kp         = Kp;
    motor->cmd.Kd         = Kd;

    return Dm_Send(motor, motor->Id, Buf, sizeof(Buf), false);
}

bool Dm_Motor_Set_Speed(Dm_Motor_t *motor, float Vel_Rad_S)
{
    const Dm_Profile_t *P;
    uint8_t Buf[4];

    if ((motor == NULL) || (motor->Model >= DM_MODEL_COUNT)) {
        return false;
    }
    P = &s_profiles[motor->Model];

    Vel_Rad_S = Clampf(Vel_Rad_S, -P->Out_V_Max, P->Out_V_Max);
    memcpy(Buf, &Vel_Rad_S, sizeof(Buf));      /* DM 要求 float32 原始位模式，小端 */

    motor->cmd.Vel_Rad_S = Vel_Rad_S;
    return Dm_Send(motor, (uint16_t)(motor->Id | 0x200U), Buf, sizeof(Buf), false);
}

bool Dm_Motor_Set_Pos_Speed(Dm_Motor_t *motor, float Pos_Rad, float Vel_Rad_S)
{
    const Dm_Profile_t *P;
    uint8_t Buf[8];

    if ((motor == NULL) || (motor->Model >= DM_MODEL_COUNT)) {
        return false;
    }
    P = &s_profiles[motor->Model];

    Vel_Rad_S = Clampf(Vel_Rad_S, -P->Out_V_Max, P->Out_V_Max);
    memcpy(&Buf[0], &Pos_Rad, 4U);
    memcpy(&Buf[4], &Vel_Rad_S, 4U);

    motor->cmd.Pos_Rad   = Pos_Rad;
    motor->cmd.Vel_Rad_S = Vel_Rad_S;
    return Dm_Send(motor, (uint16_t)(motor->Id | 0x100U), Buf, sizeof(Buf), false);
}

/* ------------------------------------------------------------------------- *
 * 反馈
 * ------------------------------------------------------------------------- */
static void Dm_Feedback_Decode(Dm_Motor_t *motor, const uint8_t *Data)
{
    const Dm_Profile_t *P = &s_profiles[motor->Model];
    const uint32_t Pos_Raw = ((uint32_t)Data[1] << 8) | (uint32_t)Data[2];
    const uint32_t Vel_Raw = ((uint32_t)Data[3] << 4) | ((uint32_t)Data[4] >> 4);
    const uint32_t Tor_Raw = (((uint32_t)Data[4] & 0x0FU) << 8) | (uint32_t)Data[5];

    motor->Fb.Err          = (uint8_t)(Data[0] >> 4);
    motor->Fb.Pos_Rad      = Uint_To_Float(Pos_Raw, -P->p_Max, P->p_Max, 16U);
    motor->Fb.Vel_Rad_S    = Uint_To_Float(Vel_Raw, -P->V_Max, P->V_Max, 12U);
    motor->Fb.Torque_Nm    = Uint_To_Float(Tor_Raw, -P->T_Max, P->T_Max, 12U);
    motor->Fb.Temp_Mos_C   = (float)Data[6];
    motor->Fb.Temp_Coil_C  = (float)Data[7];
}

bool Dm_Motor_On_Frame(Dm_Motor_t *motor, const Bsp_Can_Msg_t *Msg)
{
    if ((motor == NULL) || (Msg == NULL)) {
        return false;
    }
    if (Msg->len < 8U) {
        motor->Err_Count++;
        return false;
    }
    /* 反馈帧 ID 必须等于电机 ID；低 4 位必须是电机 ID 的低 4 位（DM 固件行为） */
    if ((Msg->id != motor->Id) || ((Msg->data[0] & 0x0FU) != (uint8_t)(motor->Id & 0x0FU))) {
        motor->Err_Count++;
        return false;
    }

    Dm_Feedback_Decode(motor, Msg->data);
    motor->Rx_Count++;
    motor->Last_Rx_Ms = App_Tick_Ms();
    return true;
}

bool Dm_Motor_Online(const Dm_Motor_t *motor, uint32_t now_ms)
{
    if (motor == NULL || motor->Rx_Count == 0U) {
        return false;
    }
    return App_Elapsed_Ms(now_ms, motor->Last_Rx_Ms) <= APP_CAN_FBK_TIMEOUT_MS;
}
