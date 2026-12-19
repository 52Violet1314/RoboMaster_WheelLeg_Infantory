#include "app_leg_control.hpp"

#include "app_leg_force_compensation.hpp"
#include "app_pid.h"
#include "app_roll_stability.hpp"
#include "app_roll_geometry.hpp"
#include "app_step_climb_demo.hpp"
#include <cmath>
#include <cstdint>

#if ROLL_GEOMETRY_ENABLE && ROLL_ANGLE_LENGTH_PID_ENABLE
#error "Select roll geometry or the roll angle loop; do not enable both."
#endif

/* 腿长力闭环：L0 由四连杆正运动学计算得到，PID 输出为腿向力修正量。 */
static Float_PID_Typedef leg_length_pid_l;
static Float_PID_Typedef leg_length_pid_r;
static Float_PID_Typedef leg_swing_pid_l;
static Float_PID_Typedef leg_swing_pid_r;
static float length_pid_force_l_n = 0.0f;
static float length_pid_force_r_n = 0.0f;
static float length_target_l_m = 0.0f;
static float length_target_r_m = 0.0f;

static void LegControl_SetLengthPidGains(Float_PID_Typedef *pid, bool step_mode, bool stand_up) {
    const bool geometry_mode = ROLL_GEOMETRY_ENABLE && stand_up;
    const float kp = step_mode ? STEP_LEG_LENGTH_PID_KP :
            (geometry_mode ? GEOMETRY_LEG_LENGTH_PID_KP : LEG_LENGTH_PID_KP);
    const float ki = step_mode ? STEP_LEG_LENGTH_PID_KI :
            (geometry_mode ? GEOMETRY_LEG_LENGTH_PID_KI : LEG_LENGTH_PID_KI);
    const float kd = step_mode ? STEP_LEG_LENGTH_PID_KD :
            (geometry_mode ? GEOMETRY_LEG_LENGTH_PID_KD : LEG_LENGTH_PID_KD);
    if (pid->Ki != ki) {
        pid->Err_Int = ki > 0.0f ? pid->Ki * pid->Err_Int / ki : 0.0f;
    }
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
}

void LegControl_GetLengthPidForce(float *left_n, float *right_n) {
    *left_n = length_pid_force_l_n;
    *right_n = length_pid_force_r_n;
}

void LegControl_GetLengthTargets(float *left_m, float *right_m) {
    *left_m = length_target_l_m;
    *right_m = length_target_r_m;
}

void LegControl_Init(void) {
    length_pid_force_l_n = 0.0f;
    length_pid_force_r_n = 0.0f;
    length_target_l_m = 0.0f;
    length_target_r_m = 0.0f;
#if LEG_CONTROL_TEST_MODE
    Float_PID_Init(&leg_length_pid_l, 0.0f, 0.0f, 0.0f);
#else
    Float_PID_Init(&leg_length_pid_l, LEG_LENGTH_PID_KP,
                   LEG_LENGTH_PID_KI, LEG_LENGTH_PID_KD);
#endif
    Float_PID_Init(&leg_length_pid_r, LEG_LENGTH_PID_KP,
                   LEG_LENGTH_PID_KI, LEG_LENGTH_PID_KD);
    Float_PID_Init(&leg_swing_pid_l, LEG_SWING_PID_KP, LEG_SWING_PID_KI, LEG_SWING_PID_KD);
    Float_PID_Init(&leg_swing_pid_r, LEG_SWING_PID_KP, LEG_SWING_PID_KI, LEG_SWING_PID_KD);
    RollStability_Init();
}

void LegControl_Update(Classic_Data_t *pClassicData, float dt,
                       bool stand_up, bool leg_pid_enabled, bool lqr_enabled, bool airborne, bool step_height_mode,
                       int16_t leg_knob_channel, bool override_leg_target,
                       float override_leg_target_m, bool force_min_leg_target,
                       bool override_left_length, float left_length_target_m, bool step_length_pid,
                       bool swing_left_enable, bool swing_right_enable,
                       bool swing_joint_capacity_limit,
                       float swing_target_rad, float leg_target_offset_m) {
    float spring_preload_f0_l = 0.0f;
    float spring_preload_f0_r = 0.0f;
#if LEG_CONTROL_TEST_MODE
#if LEG_CONTROL_TEST_ENABLE_SPRING_COMPENSATION
    spring_preload_f0_r =
            LegForceCompensation_GetFittedF0(pClassicData->Leg_Data.L0_R);
#endif
#else
    spring_preload_f0_l =
            LegForceCompensation_GetFittedF0(pClassicData->Leg_Data.L0_L);
    spring_preload_f0_r =
            LegForceCompensation_GetFittedF0(pClassicData->Leg_Data.L0_R);
#endif

    /* 腿长旋钮控制：VrB=云台 CH6=底盘 Channel[5]。
     * SBUS 解包后的 Channel[5] 是 raw-1024；此处恢复原始 0~2047 值。
     * 实测旋钮最低端约 raw=240、最高端约 raw=1814：0~250 为低端死区。
     *
     * 旋钮位置始终先按同一条 140~340 mm 标尺换算。进入起身状态后只将
     * 140~150 mm 的行程裁为 150 mm 死区，不重新映射中段。因而例如 250 mm 对应的旋钮位置，在
     * 起身前后目标仍严格为 250 mm，不会发生目标突变。 */
    constexpr int32_t leg_knob_raw_min = 0;
    constexpr int32_t leg_knob_raw_max = 2047;
    constexpr int32_t leg_knob_low_deadband_raw = 250;
    constexpr int32_t leg_knob_high_deadband_raw = 1800;
    constexpr int32_t leg_knob_active_min_raw = leg_knob_low_deadband_raw + 1;
    constexpr int32_t leg_knob_active_max_raw = leg_knob_high_deadband_raw - 1;
    constexpr float leg_knob_active_span_raw =
            (float)(leg_knob_active_max_raw - leg_knob_active_min_raw);
    int32_t leg_knob_raw = (int32_t)leg_knob_channel + 1024;
    if (leg_knob_raw < leg_knob_raw_min) {
        leg_knob_raw = leg_knob_raw_min;
    } else if (leg_knob_raw > leg_knob_raw_max) {
        leg_knob_raw = leg_knob_raw_max;
    }
    constexpr float leg_knob_full_min_m = 0.140f;
    constexpr float leg_knob_full_max_m = 0.340f;
    constexpr float leg_knob_stand_min_m = 0.150f;
    constexpr float leg_knob_stand_max_m = 0.340f;
    float leg_knob_full_target_m = leg_knob_full_min_m;
    if (leg_knob_raw <= leg_knob_low_deadband_raw) {
        leg_knob_full_target_m = leg_knob_full_min_m;
    } else if (leg_knob_raw >= leg_knob_high_deadband_raw) {
        leg_knob_full_target_m = leg_knob_full_max_m;
    } else {
        const float leg_knob_ratio =
                (float)(leg_knob_raw - leg_knob_active_min_raw) / leg_knob_active_span_raw;
        leg_knob_full_target_m = leg_knob_full_min_m +
                (leg_knob_full_max_m - leg_knob_full_min_m) * leg_knob_ratio;
    }
    float leg_knob_target_m = leg_knob_full_target_m;
    /* 起身前可用 140~340 mm；起身后将 140~150 mm 裁为 150 mm 死区。
     * 二者均基于同一条旋钮标尺，不会因起身切换重映射中段目标。 */
    if (stand_up && !LEG_CONTROL_TEST_MODE) {
        /* 起身可用行程之外的旋钮位置直接视为端点死区。 */
        if (leg_knob_target_m < leg_knob_stand_min_m) {
            leg_knob_target_m = leg_knob_stand_min_m;
        } else if (leg_knob_target_m > leg_knob_stand_max_m) {
            leg_knob_target_m = leg_knob_stand_max_m;
        }
    }
    if (override_leg_target) leg_knob_target_m = override_leg_target_m;
    leg_knob_target_m += leg_target_offset_m;
    // 旋钮标尺不变，只限基础平均目标；roll单腿仍可使用340mm行程。
    if (!LEG_CONTROL_TEST_MODE && !force_min_leg_target && !step_height_mode) {
        leg_knob_target_m = fminf(leg_knob_target_m, 0.330f);
    }
    if (stand_up && !LEG_CONTROL_TEST_MODE && !force_min_leg_target) {
        leg_knob_target_m = fminf(fmaxf(leg_knob_target_m, leg_knob_stand_min_m),
                                  leg_knob_stand_max_m);
    }
    pClassicData->Target_Data.Target_LegLong = leg_knob_target_m;

    const bool roll_stability_enabled =
            leg_pid_enabled && !LEG_CONTROL_TEST_MODE && !force_min_leg_target;
    const RollStabilityLegState_t roll_legs = {
        leg_knob_target_m, pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.L0_R,
        leg_knob_stand_min_m, leg_knob_stand_max_m
    };
    const RollStabilityOutput_t roll_output = RollStability_Update(
            pClassicData->IMU_Data.roll,
            pClassicData->IMU_Data.delta_roll,
            dt, roll_stability_enabled, stand_up, &roll_legs);
#if ROLL_GEOMETRY_ENABLE
    const RollGeometryLegState_t geometry_legs = {
        leg_knob_target_m, pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.L0_R
    };
    const RollGeometryOutput_t geometry_output = RollGeometry_Update(
        pClassicData->IMU_Data.roll, dt, roll_stability_enabled, stand_up, true, airborne,
        &geometry_legs, &ROLL_GEOMETRY_DEFAULT_CONFIG);
#endif

    /* 腿长 PID。积分按输出限幅，避免长期悬空时累积。 */
    const float roll_mean_target_m = pClassicData->Target_Data.Target_LegLong +
                                    roll_output.leg_length_mean_offset_m;
    float leg_target_l = roll_mean_target_m +
                         roll_output.leg_length_delta_m;
    float leg_target_r = roll_mean_target_m -
                         roll_output.leg_length_delta_m;
#if ROLL_GEOMETRY_ENABLE
    if (geometry_output.active) {
        leg_target_l = geometry_output.left_target_m;
        leg_target_r = geometry_output.right_target_m;
    }
#endif
    // Roll行程保护由算法完成；非站立工况继续沿用原有完整行程保护。
    if (!stand_up || LEG_CONTROL_TEST_MODE || force_min_leg_target) {
        if (leg_target_l < leg_knob_full_min_m) leg_target_l = leg_knob_full_min_m;
        if (leg_target_l > leg_knob_full_max_m) leg_target_l = leg_knob_full_max_m;
        if (leg_target_r < leg_knob_full_min_m) leg_target_r = leg_knob_full_min_m;
        if (leg_target_r > leg_knob_full_max_m) leg_target_r = leg_knob_full_max_m;
    }
    if (override_left_length) {
        leg_target_l = fminf(fmaxf(left_length_target_m, leg_knob_full_min_m),
                             leg_knob_full_max_m);
    }
    length_target_l_m = leg_target_l;
    length_target_r_m = leg_target_r;
    const float leg_err_l = leg_target_l - pClassicData->Leg_Data.L0_L;
    const float leg_err_r = leg_target_r - pClassicData->Leg_Data.L0_R;
    /* 死区内误差置零，保留已有积分维持力；D 仍按实际腿速提供阻尼。 */
    constexpr float leg_pid_deadband_m = LEG_LENGTH_PID_DEADBAND_M;
    float leg_pid_current_r = pClassicData->Leg_Data.L0_R;
#if !LEG_CONTROL_TEST_MODE
    float leg_pid_current_l = pClassicData->Leg_Data.L0_L;
    if (fabsf(leg_err_l) <= leg_pid_deadband_m) {
        leg_pid_current_l = leg_target_l;
    }
#endif
    if (fabsf(leg_err_r) <= leg_pid_deadband_m) {
        leg_pid_current_r = leg_target_r;
    }
    /* 总使能前禁止积分；限幅直接使用积分输出单位 N。 */
    constexpr float leg_pid_iout_limit_n = LEG_LENGTH_PID_I_OUTPUT_LIMIT_N;
#if !LEG_CONTROL_TEST_MODE
    LegControl_SetLengthPidGains(&leg_length_pid_l, step_length_pid, stand_up);
#endif
    LegControl_SetLengthPidGains(&leg_length_pid_r, step_length_pid, stand_up);
    const float leg_r_iout_limit_n = leg_pid_enabled ? leg_pid_iout_limit_n : 0.0f;
    const float leg_r_out_limit = leg_pid_enabled ? INFINITY : 0.0f;
#if !LEG_CONTROL_TEST_MODE
    const float leg_l_iout_limit_n = leg_pid_enabled ? leg_pid_iout_limit_n : 0.0f;
    const float leg_l_out_limit = leg_pid_enabled ? INFINITY : 0.0f;
#endif
    /* PID_Max_Float 由 Ki 是否为正决定是否累加积分；失能时临时置零，调用后恢复参数，避免未使能期间产生任何积分项。 */
    const float leg_l_ki = leg_length_pid_l.Ki;
    const float leg_r_ki = leg_length_pid_r.Ki;
    if (!leg_pid_enabled) {
        leg_length_pid_l.Err_Int = 0.0f;
        leg_length_pid_r.Err_Int = 0.0f;
        leg_length_pid_l.Ki = 0.0f;
        leg_length_pid_r.Ki = 0.0f;
    }
    float leg_l_out = 0.0f;
#if LEG_CONTROL_TEST_MODE
    leg_length_pid_l.Err_Int = 0.0f;
    leg_length_pid_l.Last_Error = 0.0f;
    leg_length_pid_l.Last_Dout = 0.0f;
#else
    leg_l_out = PID_Max_Float_Measurement_Dt(
            &leg_length_pid_l, leg_target_l, leg_pid_current_l,
            leg_l_iout_limit_n, leg_l_out_limit, dt, pClassicData->Leg_Data.d_L0_L);
#endif
    float leg_r_out = PID_Max_Float_Measurement_Dt(
            &leg_length_pid_r, leg_target_r, leg_pid_current_r,
            leg_r_iout_limit_n, leg_r_out_limit, dt, pClassicData->Leg_Data.d_L0_R);
    leg_length_pid_l.Ki = leg_l_ki;
    leg_length_pid_r.Ki = leg_r_ki;
    length_pid_force_l_n = leg_l_out;
    length_pid_force_r_n = leg_r_out;
    /* 双腿确认离地后暂停车重偏置，接地后恢复。 */
    const bool body_weight_enabled = stand_up && lqr_enabled && !LEG_CONTROL_TEST_MODE &&
                                     !airborne;
    const float stand_offset_l = body_weight_enabled ? 72.0f : 0.0f;
    const float stand_offset_r = body_weight_enabled ? 72.0f : 0.0f;
    pClassicData->Contronller_Data.F0_L = leg_l_out + spring_preload_f0_l
            + stand_offset_l
            + roll_output.support_force_delta_n;
    pClassicData->Contronller_Data.F0_R = leg_r_out + spring_preload_f0_r
            + stand_offset_r
            - roll_output.support_force_delta_n;
#if STEP_CLIMB_CONTROL_ENABLE || STEP_CLIMB_SWING_TEST_ENABLE || LEG_SWING_CONTROL_TEST_ENABLE
    const float swing_output_limit = swing_joint_capacity_limit
            ? INFINITY : LEG_SWING_PID_OUTPUT_LIMIT_NM;
    const auto swing_torque = [&](Float_PID_Typedef &pid, bool enabled,
                                  float angle_rad, float rate_rad_s) {
        if (!LEG_CONTROL_TEST_MODE && leg_pid_enabled && enabled) {
            return LEG_SWING_PID_OUTPUT_SIGN * PID_Angle_Float_Measurement_Dt(
                    &pid, swing_target_rad, angle_rad, LEG_SWING_PID_I_OUTPUT_LIMIT_NM,
                    swing_output_limit, dt, rate_rad_s);
        }
        pid.Err_Int = 0.0f;
        pid.Last_Error = 0.0f;
        pid.Last_Dout = 0.0f;
        return 0.0f;
    };
    pClassicData->Contronller_Data.Tp_L += swing_torque(
            leg_swing_pid_l, swing_left_enable, pClassicData->States_Data.theta_L,
            pClassicData->States_Data.d_theta_L);
    pClassicData->Contronller_Data.Tp_R += swing_torque(
            leg_swing_pid_r, swing_right_enable, pClassicData->States_Data.theta_R,
            pClassicData->States_Data.d_theta_R);
#else
    (void)swing_left_enable;
    (void)swing_right_enable;
    (void)swing_joint_capacity_limit;
    (void)swing_target_rad;
    leg_swing_pid_l.Err_Int = leg_swing_pid_r.Err_Int = 0.0f;
    leg_swing_pid_l.Last_Error = leg_swing_pid_r.Last_Error = 0.0f;
    leg_swing_pid_l.Last_Dout = leg_swing_pid_r.Last_Dout = 0.0f;
#endif

    if (!leg_pid_enabled) {
        /* 总使能关闭时不保留任何腿向力输出。
         * PID 积分同时清零，下一次使能从当前腿长重新建立。 */
        leg_length_pid_l.Err_Int = 0.0f;
        leg_length_pid_r.Err_Int = 0.0f;
        pClassicData->Contronller_Data.F0_L = 0.0f;
        pClassicData->Contronller_Data.F0_R = 0.0f;
    }

}
