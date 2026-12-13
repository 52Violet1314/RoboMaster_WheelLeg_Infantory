/*
 * leg_ctrl.c —— 腿长闭环实现
 */
#include "leg_ctrl.h"

#include <math.H>

#include "pid.h"
#include "app_config.h"

static App_Pid_t s_Pid[LEG_COUNT];
static float     s_Last_Target[LEG_COUNT];

static float Clipf(float V, float lo, float hi)
{
    return (V < lo) ? lo : ((V > hi) ? hi : V);
}

void Leg_Ctrl_Init(void)
{
    for (uint32_t Side = 0U; Side < LEG_COUNT; Side++) {
        App_Pid_Init(&s_Pid[Side], LEG_LEN_PID_KP, LEG_LEN_PID_KI, LEG_LEN_PID_KD);
        s_Last_Target[Side] = 0.0f;
    }
}

void Leg_Ctrl_Reset(void)
{
    for (uint32_t Side = 0U; Side < LEG_COUNT; Side++) {
        App_Pid_Reset(&s_Pid[Side]);
        s_Last_Target[Side] = 0.0f;
    }
}

float Leg_Ctrl_Knob_To_Length(float knob, bool stand_up)
{
    float Len;

    knob = Clipf(knob, 0.0f, 1.0f);
    Len = LEG_LEN_MIN_M + (LEG_LEN_MAX_M - LEG_LEN_MIN_M) * knob;

    /* 起身后两端多余行程裁成死区，中间段目标不突变 [STM32] */
    if (stand_up) {
        Len = Clipf(Len, LEG_LEN_STAND_MIN_M, LEG_LEN_STAND_MAX_M);
    }
    return Len;
}

float Leg_Ctrl_Update(Leg_Side_t Side, const App_Leg_t *Leg,
                      float Target_M, bool stand_up, bool Enabled, float dt_s)
{
    App_Pid_t *Pid;
    float Err;
    float Current;
    float Ki;
    float Out;

    if (Leg == 0) {
        return 0.0f;
    }
    if (Side >= LEG_COUNT) {
        return 0.0f;
    }
    Pid = &s_Pid[Side];

    Err = Target_M - Leg->L0_M;

    /* 目标换挡：保留积分，只清微分历史，避免旋钮连调时抖 [STM32] */
    if (fabsf(Target_M - s_Last_Target[Side]) > 0.001f) {
        Pid->Last_Error = Err;
        Pid->Last_Dout = 0.0f;
        s_Last_Target[Side] = Target_M;
    }

    /* 误差死区内不给新的修正，但不清积分，保持已有持力 [STM32] */
    Current = Leg->L0_M;
    if (fabsf(Err) <= LEG_LEN_PID_DEADBAND_M) {
        Current = Target_M;
    }

    /* 未使能：冻结积分（把 Ki 临时置 0 让 PID 跳过积分累加） */
    Ki = Pid->Ki;
    if (!Enabled) {
        Pid->Err_Int = 0.0f;
        Pid->Ki = 0.0f;
    }

    Out = App_Pid_Step(Pid, Target_M, Current,
                       Enabled ? LEG_LEN_PID_I_LIMIT_N : 0.0f,
                       Enabled ? LEG_LEN_PID_OUT_LIMIT_N : 0.0f,
                       dt_s);
    Pid->Ki = Ki;

    if (!Enabled) {
        Pid->Err_Int = 0.0f;
        return 0.0f;
    }

    if (stand_up) {
        Out += LEG_STAND_F0_OFFSET_N;
    }

    return Clipf(Out, -LEG_LEN_PID_OUT_LIMIT_N, LEG_LEN_PID_OUT_LIMIT_N);
}
