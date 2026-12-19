/*
 * control.c —— 1ms 控制主流水线实现
 *
 * 电机 <-> 腿 的映射（来自 [STM32] CalculateTask.cpp / ControlTask.cpp，是有符号的！）：
 *
 *   左腿  Phi1 = pos(P1 0x091) + π        Phi4 = pos(P2 0x092) + 2π
 *   右腿  Phi1 = -pos(P4 0x094) - π       Phi4 = -pos(P3 0x093)
 *
 *   出力  P1(0x091) =  T1_L        P2(0x092) =  T2_L
 *         P4(0x094) = -T1_R        P3(0x093) = -T2_R
 *   轮    WHEEL_L   =  Fw_L /15.8*19.2
 *         WHEEL_R   = -(Fw_R /15.8*19.2)
 *
 * 也就是说：右腿的“大腿”是 0x094(P4)，“髋臂”是 0x093(P3)，与电机 ID 顺序相反。
 * 这是实车镜像安装的结果，改线/改 ID 时必须同步改这里。
 */
#include "control.h"

#include <math.H>

#include "app_config.h"
#include "hpm_mchtmr_drv.h"
#include "motor_bus.h"
#include "vmc.h"
#include "leg_ctrl.h"
#include "balance.h"

#define PI_F      3.1415926f
#define TWO_PI_F  6.2831853f

static uint32_t s_Last_Tick_Ms;      /* 用整型：float 存 ms 在运行 4.6 H 后精度会掉 */
static uint32_t s_Last_Us;
static bool     s_Enabled;
static bool     s_Fault_Latched;     /* 故障锁存：只有 shell `ctrl reset` 能清 */

/* ------------------------------------------------------------------------- *
 * 初始化
 * ------------------------------------------------------------------------- */
void App_Control_Init(void)
{
    Leg_Ctrl_Init();
    Balance_Init();

    s_Last_Tick_Ms = App_Tick_Ms();
    s_Last_Us = 0U;
    s_Enabled = false;
    s_Fault_Latched = false;

    g_App.Mode = APP_MODE_DISABLED;

    /* 上电即使能电机，但只下发 0 力矩：与 STM32 的 DM_Motor_Init 行为一致 */
    Motor_Bus_Enable_All(true);
}

/* ------------------------------------------------------------------------- *
 * 读腿角（含安装符号）
 * ------------------------------------------------------------------------- */
static void Control_Read_Leg_Angles(float Phi1[LEG_COUNT], float Phi4[LEG_COUNT])
{
    const float P1 = dm_motor_pos(Motor_Bus_Get(MOT_ROLE_HIP_L1));
    const float P2 = dm_motor_pos(Motor_Bus_Get(MOT_ROLE_HIP_L2));
    const float P3 = dm_motor_pos(Motor_Bus_Get(MOT_ROLE_HIP_R1));   /* 右髋臂 */
    const float P4 = dm_motor_pos(Motor_Bus_Get(MOT_ROLE_HIP_R2));   /* 右大腿 */

    Phi1[LEG_L] = P1 + PI_F;
    Phi4[LEG_L] = P2 + TWO_PI_F;

    Phi1[LEG_R] = -P4 - PI_F;
    Phi4[LEG_R] = -P3;
}

/* ------------------------------------------------------------------------- *
 * 安全判定
 * ------------------------------------------------------------------------- */
static bool Control_Safety_Check(bool Want_Enable)
{
    /* 1) 姿态超限：只在实际出力时判定，避免上电摆姿势就锁死 */
    if (Want_Enable) {
        if ((fabsf(g_App.Imu.Pitch_Rad) > SAFE_PITCH_MAX_RAD) ||
            (fabsf(g_App.Imu.Roll_Rad) > SAFE_ROLL_MAX_RAD)) {
            app_fault_set(APP_FAULT_ATTITUDE);
        }
        /* 2) 六台电机必须全部在线 */
        if (Motor_Bus_Online_Mask() != ((1UL << MOT_ROLE_COUNT) - 1UL)) {
            app_fault_set(APP_FAULT_MOTOR_TIMEOUT);
        }
    }

    /* 3) 总线关闭是高优先级故障，任何时刻都锁存 */
    if ((g_App.Fault & APP_FAULT_CAN_BUSOFF) != 0UL) {
        return false;
    }
    return !app_fault_any();
}

/* ------------------------------------------------------------------------- *
 * 主流水线
 * ------------------------------------------------------------------------- */
void App_Control_Step_1ms(void)
{
    /* 台架 CAN 回环自检：由 shell 下请求，在这个任务里独占执行，
     * 避免重配 CAN 外设与 1kHz 发送并发（未定义行为）。 */
    Motor_Bus_Loopback_Poll_From_Ctrl();

    const uint32_t T0 = mchtmr_get_count(HPM_MCHTMR);
    const uint32_t Now = App_Tick_Ms();
    float Dt;
    float Phi1[LEG_COUNT];
    float Phi4[LEG_COUNT];
    App_Mode_t Next_Mode;
    bool Want_Enable;
    bool Ok;

    /* ---- 0) 周期 ---- */
    {
        const uint32_t Elapsed = App_Elapsed_Ms(Now, s_Last_Tick_Ms);
        Dt = (Elapsed == 0U) ? ((float)APP_PERIOD_CTRL_MS * 0.001f)
                             : ((float)Elapsed * 0.001f);
        if (Dt > 0.1f) {                    /* 调度长时间被抢占：按名义周期算，避免积分跳变 */
            Dt = (float)APP_PERIOD_CTRL_MS * 0.001f;
        }
    }
    s_Last_Tick_Ms = Now;

    /* ---- 1) 收电机反馈（保证本周期用的是最新数据） ---- */
    Motor_Bus_Poll();

    /* ---- 2) 四连杆解算 ---- */
    Control_Read_Leg_Angles(Phi1, Phi4);
    Vmc_Update(g_App.Leg, Phi1, Phi4, Dt);

    /* ---- 3) 模式 / 安全 ---- */
    Want_Enable = g_App.Remote.Online && g_App.Target.Enable &&
                  ((g_App.Fault & (APP_FAULT_MOTOR_DRIVER | APP_FAULT_CAN_BUSOFF)) == 0UL);
    Ok = Control_Safety_Check(Want_Enable);

    /* 一旦安全判定失败就锁存：即使故障源短暂消失（例如抖了一帧反馈），
     * 也不允许自动恢复出力，必须由操作者确认后 shell `ctrl reset`。 */
    if (!Ok) {
        s_Fault_Latched = true;
    }

    if (s_Fault_Latched) {
        Next_Mode = APP_MODE_FAULT;
    } else if (!Want_Enable) {
        Next_Mode = APP_MODE_DISABLED;
    } else {
        Next_Mode = APP_MODE_BALANCE;
    }

    if (Next_Mode == APP_MODE_BALANCE && !s_Enabled) {
        Motor_Bus_Enable_All(true);
        Leg_Ctrl_Reset();
    }
    if (Next_Mode != APP_MODE_BALANCE && s_Enabled) {
        Leg_Ctrl_Reset();
        Motor_Bus_Zero_Output();
    }
    s_Enabled = (Next_Mode == APP_MODE_BALANCE);
    g_App.Mode = Next_Mode;

    if (Next_Mode != APP_MODE_BALANCE) {
        g_App.Out[LEG_L].F0_N = 0.0f;
        g_App.Out[LEG_R].F0_N = 0.0f;
        g_App.Out[LEG_L].Tp_Nm = 0.0f;
        g_App.Out[LEG_R].Tp_Nm = 0.0f;
        g_App.Out[LEG_L].Fw_N = 0.0f;
        g_App.Out[LEG_R].Fw_N = 0.0f;
        Motor_Bus_Zero_Output();
        goto Done;
    }

    /* ---- 4) 腿长闭环（起身后钳在 150~350 mm） ---- */
    {
        const float Target = Leg_Ctrl_Knob_To_Length(g_App.Remote.Leg_Knob, true);
        g_App.Target.Leg_Length_M = Target;
        g_App.Out[LEG_L].F0_N = Leg_Ctrl_Update(LEG_L, &g_App.Leg[LEG_L], Target, true, true, Dt);
        g_App.Out[LEG_R].F0_N = Leg_Ctrl_Update(LEG_R, &g_App.Leg[LEG_R], Target, true, true, Dt);
    }

    /* ---- 5) 轮端平衡 ---- */
    {
        const float V_Meas = Balance_Wheel_Speed(g_App.Leg);
        Balance_Update(g_App.Out, &g_App.Imu, &g_App.Target, V_Meas, g_App.Imu.D_Yaw_Rad_S, true);
    }

    /* ---- 6) VMC 映射到关节力矩 ----
     * 注意：Out[].Tp_Nm（虚拟髋力矩/摆腿）目前恒 0 —— 摆腿 PID 还没接线，
     * 见 docs/03 Phase 3。腿长 F0 与轮端 Fw 已闭环，机体俯仰目前只能靠轮子追。 */
    Vmc_Map_Force(&g_App.Leg[LEG_L], g_App.Out[LEG_L].F0_N, g_App.Out[LEG_L].Tp_Nm,
                  &g_App.Out[LEG_L].T1_Nm, &g_App.Out[LEG_L].T2_Nm);
    Vmc_Map_Force(&g_App.Leg[LEG_R], g_App.Out[LEG_R].F0_N, g_App.Out[LEG_R].Tp_Nm,
                  &g_App.Out[LEG_R].T1_Nm, &g_App.Out[LEG_R].T2_Nm);

    g_App.Out[LEG_L].T1_Nm = Vmc_Clamp_Symmetric(g_App.Out[LEG_L].T1_Nm, VMC_JOINT_TORQUE_LIMIT_NM);
    g_App.Out[LEG_L].T2_Nm = Vmc_Clamp_Symmetric(g_App.Out[LEG_L].T2_Nm, VMC_JOINT_TORQUE_LIMIT_NM);
    g_App.Out[LEG_R].T1_Nm = Vmc_Clamp_Symmetric(g_App.Out[LEG_R].T1_Nm, VMC_JOINT_TORQUE_LIMIT_NM);
    g_App.Out[LEG_R].T2_Nm = Vmc_Clamp_Symmetric(g_App.Out[LEG_R].T2_Nm, VMC_JOINT_TORQUE_LIMIT_NM);

    /* ---- 7) 下发 ---- */
    {
        const float Torque_L = Vmc_Clamp_Symmetric(g_App.Out[LEG_L].Fw_N * WHEEL_FW_TO_TORQUE,
                                                   WHEEL_TORQUE_LIMIT_NM);
        const float Torque_R = Vmc_Clamp_Symmetric(-g_App.Out[LEG_R].Fw_N * WHEEL_FW_TO_TORQUE,
                                                   WHEEL_TORQUE_LIMIT_NM);

        (void)Dm_Motor_Set_Mit(Motor_Bus_Get(MOT_ROLE_HIP_L1), 0.0f, 0.0f, 0.0f, 0.0f,
                               g_App.Out[LEG_L].T1_Nm);
        (void)Dm_Motor_Set_Mit(Motor_Bus_Get(MOT_ROLE_HIP_L2), 0.0f, 0.0f, 0.0f, 0.0f,
                               g_App.Out[LEG_L].T2_Nm);
        (void)Dm_Motor_Set_Mit(Motor_Bus_Get(MOT_ROLE_HIP_R1), 0.0f, 0.0f, 0.0f, 0.0f,
                               -g_App.Out[LEG_R].T2_Nm);
        (void)Dm_Motor_Set_Mit(Motor_Bus_Get(MOT_ROLE_HIP_R2), 0.0f, 0.0f, 0.0f, 0.0f,
                               -g_App.Out[LEG_R].T1_Nm);
        (void)Dm_Motor_Set_Mit(Motor_Bus_Get(MOT_ROLE_WHEEL_L), 0.0f, 0.0f, 0.0f, 0.0f, Torque_L);
        (void)Dm_Motor_Set_Mit(Motor_Bus_Get(MOT_ROLE_WHEEL_R), 0.0f, 0.0f, 0.0f, 0.0f, Torque_R);
    }

Done:
    /* ---- 8) 周期统计 ---- */
    s_Last_Us = (uint32_t)((mchtmr_get_count(HPM_MCHTMR) - T0) / 24U);   /* 24MHz -> us */
    if (s_Last_Us > g_App.Ctrl_Max_Us) {
        g_App.Ctrl_Max_Us = s_Last_Us;
    }
    if (s_Last_Us > (APP_PERIOD_CTRL_MS * 1000U)) {
        g_App.Ctrl_Overrun++;
    }
    g_App.Ctrl_Cycles++;
}

/* ------------------------------------------------------------------------- *
 * 外部控制
 * ------------------------------------------------------------------------- */
void App_Control_Reset_Fault(void)
{
    g_App.Fault = APP_FAULT_NONE;
    g_App.Mode = APP_MODE_DISABLED;
    s_Enabled = false;
    s_Fault_Latched = false;
    Leg_Ctrl_Reset();
    Motor_Bus_Zero_Output();
}

bool App_Control_Enabled(void)
{
    return s_Enabled;
}

uint32_t App_Control_Last_Us(void)
{
    return s_Last_Us;
}
