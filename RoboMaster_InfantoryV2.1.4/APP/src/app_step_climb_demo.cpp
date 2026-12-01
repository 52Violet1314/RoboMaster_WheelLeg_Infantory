#include "app_step_climb_demo.hpp"
#include <math.h>

static StepClimbState_t s_state = STEP_CLIMB_IDLE;
static float s_action_time_s = 0.0f;
static float s_detect_time_s = 0.0f;
static float s_release_time_s = 0.0f;
static float s_arrival_time_s = 0.0f;
static float s_swing_leg_target_m = 0.140f;
static bool s_step_length_pid = false;

void StepClimb_Init(void) {
    s_state = STEP_CLIMB_IDLE;
    s_action_time_s = 0.0f;
    s_detect_time_s = 0.0f;
    s_release_time_s = 0.0f;
    s_arrival_time_s = 0.0f;
    s_swing_leg_target_m = STEP_CLIMB_TARGET_LENGTH_M;
    s_step_length_pid = false;
}
StepClimbState_t StepClimb_GetState(void) { return s_state; }

StepClimbCommand_t StepClimb_Update(float dt, bool ch6, bool enabled, bool lqr_switch,
                                    bool stand_up, float l0_l, float l0_r,
                                    float theta_l, float theta_r, float current_leg_target_m,
                                    bool swing_test_only, bool no_lqr_test) {
    StepClimbCommand_t cmd = {};
    cmd.allow_lqr = true;
    if (!ch6 || !enabled || !lqr_switch) {
        StepClimb_Init();
        return cmd;
    }
    if (s_state == STEP_CLIMB_IDLE) {
        s_state = STEP_CLIMB_ARMED;
    }
    if (s_state == STEP_CLIMB_ARMED) {
        const bool angle_detected =
                theta_l <= STEP_CLIMB_DETECT_REAR_ANGLE_RAD &&
                theta_r <= STEP_CLIMB_DETECT_REAR_ANGLE_RAD;
        if (enabled && stand_up && angle_detected) {
            s_detect_time_s += dt;
            if (s_detect_time_s >= STEP_CLIMB_DETECT_CONFIRM_S) {
                s_state = STEP_CLIMB_SWING_REAR;
                s_action_time_s = 0.0f;
                s_detect_time_s = 0.0f;
                s_arrival_time_s = 0.0f;
                s_swing_leg_target_m = isfinite(current_leg_target_m)
                        ? current_leg_target_m : STEP_CLIMB_TARGET_LENGTH_M;
            }
        } else {
            s_detect_time_s = 0.0f;
        }
    }
    if (s_state == STEP_CLIMB_SWING_REAR) {
        s_action_time_s += dt;
        cmd.force_not_up = true;
        cmd.override_leg_length = !swing_test_only;
        cmd.leg_length_target_m = s_swing_leg_target_m;
        cmd.swing_pid_enable = enabled;
        cmd.allow_lqr = false;
        cmd.swing_target_rad = STEP_CLIMB_TARGET_REAR_ANGLE_RAD;
        const bool angle_ok =
                fabsf(remainderf(theta_l - cmd.swing_target_rad, 6.283185307179586f)) <=
                        STEP_CLIMB_ANGLE_TOLERANCE_RAD &&
                fabsf(remainderf(theta_r - cmd.swing_target_rad, 6.283185307179586f)) <=
                        STEP_CLIMB_ANGLE_TOLERANCE_RAD;
        s_arrival_time_s = angle_ok ? s_arrival_time_s + dt : 0.0f;
        if (s_arrival_time_s >= STEP_CLIMB_ARRIVAL_CONFIRM_S) {
            s_state = swing_test_only ? STEP_CLIMB_TEST_HOLD : STEP_CLIMB_RETRACT;
            s_step_length_pid = !swing_test_only;
            s_action_time_s = 0.0f;
            s_arrival_time_s = 0.0f;
        } else if (s_action_time_s >= STEP_CLIMB_ACTION_TIMEOUT_S) {
            s_state = STEP_CLIMB_FAULT_HOLD;
        }
    } else if (s_state == STEP_CLIMB_TEST_HOLD) {
        cmd.force_not_up = true;
        cmd.swing_pid_enable = enabled;
        cmd.allow_lqr = false;
        cmd.swing_target_rad = STEP_CLIMB_TARGET_REAR_ANGLE_RAD;
    } else if (s_state == STEP_CLIMB_RETRACT) {
        s_action_time_s += dt;
        cmd.force_not_up = true;
        cmd.override_leg_length = true;
        cmd.step_length_pid = true;
        cmd.swing_pid_enable = enabled;
        cmd.allow_lqr = false;
        cmd.leg_length_target_m = STEP_CLIMB_TARGET_LENGTH_M;
        cmd.swing_target_rad = STEP_CLIMB_TARGET_REAR_ANGLE_RAD;
        const bool length_ok =
                fabsf(l0_l - cmd.leg_length_target_m) <=
                        STEP_CLIMB_LENGTH_TOLERANCE_M &&
                fabsf(l0_r - cmd.leg_length_target_m) <=
                        STEP_CLIMB_LENGTH_TOLERANCE_M;
        s_arrival_time_s = length_ok ? s_arrival_time_s + dt : 0.0f;
        if (s_arrival_time_s >= STEP_CLIMB_ARRIVAL_CONFIRM_S) {
            s_state = no_lqr_test ? STEP_CLIMB_TEST_COMPLETE : STEP_CLIMB_RECOVER;
            s_action_time_s = 0.0f;
            s_arrival_time_s = 0.0f;
        } else if (s_action_time_s >= STEP_CLIMB_ACTION_TIMEOUT_S) {
            s_state = STEP_CLIMB_FAULT_HOLD;
        }
    } else if (s_state == STEP_CLIMB_TEST_COMPLETE) {
        s_step_length_pid = false;
        /* 动作完成后停止摆腿并释放腿长，直到退出测试始终禁止 LQR。 */
        cmd.force_not_up = true;
        cmd.allow_lqr = false;
    } else if (s_state == STEP_CLIMB_RECOVER) {
        s_step_length_pid = false;
        /* 放行 LQR 起身，双腿稳定在竖直附近前保持最短腿长。 */
        cmd.allow_lqr = enabled && lqr_switch;
        cmd.override_leg_length = true;
        cmd.leg_length_target_m = STEP_CLIMB_TARGET_LENGTH_M;
        if (fabsf(theta_l) < STEP_CLIMB_RELEASE_ANGLE_RAD &&
            fabsf(theta_r) < STEP_CLIMB_RELEASE_ANGLE_RAD) {
            s_release_time_s += dt;
        } else {
            s_release_time_s = 0.0f;
        }
        if (s_release_time_s >= STEP_CLIMB_RELEASE_CONFIRM_S) {
            s_state = STEP_CLIMB_ARMED;
            s_action_time_s = 0.0f;
            s_release_time_s = 0.0f;
            cmd = {};
            cmd.allow_lqr = true;
        }
    }
    if (s_state == STEP_CLIMB_FAULT_HOLD) {
        cmd.force_not_up = true;
        cmd.override_leg_length = !swing_test_only;
        cmd.step_length_pid = s_step_length_pid;
        cmd.swing_pid_enable = enabled;
        cmd.allow_lqr = false;
        cmd.leg_length_target_m = STEP_CLIMB_TARGET_LENGTH_M;
        cmd.swing_target_rad = STEP_CLIMB_TARGET_REAR_ANGLE_RAD;
    }
    return cmd;
}
