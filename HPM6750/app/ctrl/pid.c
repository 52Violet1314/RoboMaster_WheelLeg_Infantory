/*
 * Pid.c —— 浮点 PID 实现（与 STM32 版本逐行等价）
 */
#include "pid.h"

static inline float Clipf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

void App_Pid_Init(App_Pid_t *Pid, float Kp, float Ki, float Kd)
{
    if (Pid == 0) {
        return;
    }
    Pid->Kp = Kp;
    Pid->Ki = Ki;
    Pid->Kd = Kd;
    Pid->Target = 0.0f;
    Pid->Current = 0.0f;
    Pid->Error = 0.0f;
    Pid->Last_Error = 0.0f;
    Pid->Err_Int = 0.0f;
    Pid->Dout = 0.0f;
    Pid->Last_Dout = 0.0f;
    Pid->Res = 0.0f;
}

void App_Pid_Reset(App_Pid_t *Pid)
{
    if (Pid == 0) {
        return;
    }
    Pid->Error = 0.0f;
    Pid->Last_Error = 0.0f;
    Pid->Err_Int = 0.0f;
    Pid->Dout = 0.0f;
    Pid->Last_Dout = 0.0f;
    Pid->Res = 0.0f;
}

float App_Pid_Step(App_Pid_t *Pid, float Target, float Current,
                   float Iout_Max, float res_max, float Dt)
{
    if ((Pid == 0) || (Dt <= 0.0f)) {
        return 0.0f;
    }

    Pid->Target = Target;
    Pid->Current = Current;
    Pid->Error = Target - Current;

    if (Pid->Ki > 0.0f) {
        float Iout;
        Pid->Err_Int += Pid->Error * Dt;
        Iout = Pid->Ki * Pid->Err_Int;
        Iout = Clipf(Iout, -Iout_Max, Iout_Max);
        Pid->Err_Int = Iout / Pid->Ki;
    }

    const float Error_Rate = (Pid->Error - Pid->Last_Error) / Dt;
    Pid->Dout = Pid->Kd * 0.6f * Error_Rate + 0.4f * Pid->Last_Dout;
    Pid->Last_Error = Pid->Error;
    Pid->Last_Dout = Pid->Dout;

    Pid->Res = Pid->Kp * Pid->Error + Pid->Ki * Pid->Err_Int + Pid->Dout;
    Pid->Res = Clipf(Pid->Res, -res_max, res_max);
    return Pid->Res;
}
