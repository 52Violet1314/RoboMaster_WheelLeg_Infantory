/*
 * balance.c —— 轮端平衡环（PD 形式，增益待整定）
 *
 * 符号约定（与 STM32 侧一致）：
 *   pitch > 0 表示车体前倾（抬头为负），此时轮子应该往前“追”；
 *   Fw_L 向右为正（推车前进），右轮在输出端取负号（镜像安装）。
 */
#include "balance.h"

#include <math.H>

#include "app_config.h"
#include "motor_bus.h"

void Balance_Init(void)
{
    /* 预留：LQR 表初始化、轮速滤波状态清零 */
}

/* 轮速口径（与 STM32 CalculateTask.cpp:277-282 完全一致）：
 *   左轮前向 = -(v_L /15.8 *19.2)      右轮前向 = +(v_R /15.8 *19.2)
 * 两侧电机镜像安装，反馈速度符号相反，所以左轮取负、右轮取正；
 * 19.2/15.8 是 STM32 侧已经标定过的换算系数，不要擅自换成轮径。 */
float Balance_Wheel_Velocity(Leg_Side_t Side)
{
    const float K = WHEEL_VEL_TO_MPS;

    if (Side == LEG_L) {
        return -(dm_motor_vel(Motor_Bus_Get(MOT_ROLE_WHEEL_L)) * K);
    }
    return +(dm_motor_vel(Motor_Bus_Get(MOT_ROLE_WHEEL_R)) * K);
}

float Balance_Wheel_Speed(const App_Leg_t legs[LEG_COUNT])
{
    (void)legs;
    return 0.5f * (Balance_Wheel_Velocity(LEG_L) + Balance_Wheel_Velocity(LEG_R));
}

static float Clipf(float V, float lo, float hi)
{
    return (V < lo) ? lo : ((V > hi) ? hi : V);
}

void Balance_Update(App_Ctrl_Out_t Out[LEG_COUNT], const App_Imu_t *Imu,
                    const App_Target_t *Target,
                    float V_Meas_M_S, float w_meas_rad_s, bool Enabled)
{
    float Pitch_Err;
    float Fw;
    float Turn;

    if ((Out == 0) || (Imu == 0) || (Target == 0)) {
        return;
    }

    if (!Enabled) {
        Out[LEG_L].Fw_N = 0.0f;
        Out[LEG_R].Fw_N = 0.0f;
        return;
    }

    Pitch_Err = Imu->Pitch_Rad - Target->Pitch_Ref_Rad;

    /* 俯仰 PD + 轮速前馈（全部增益默认 0，上板整定后才能出力） */
    Fw = BAL_PITCH_KP * Pitch_Err
       + BAL_PITCH_KD * Imu->D_Pitch_Rad_S
       + BAL_WHEEL_VEL_KP * (Target->V_Set_M_S - V_Meas_M_S);

    /* 转向差动 */
    Turn = BAL_YAW_KP * (Target->W_Set_Rad_S - w_meas_rad_s);

    Out[LEG_L].Fw_N = Clipf(Fw - Turn, -BAL_WHEEL_FORCE_LIMIT_N, BAL_WHEEL_FORCE_LIMIT_N);
    Out[LEG_R].Fw_N = Clipf(Fw + Turn, -BAL_WHEEL_FORCE_LIMIT_N, BAL_WHEEL_FORCE_LIMIT_N);
}
