#include "app_lqr_startup.hpp"
#include "app_leg_angle_target.hpp"
#include "app_stand_state.hpp"
#include <cmath>

namespace {
enum class Phase { Idle, WaitUpright, Retract, Align, Balance, Ready, TimedOut, Blocked };

/* 起身参数初值沿用台阶收腿范围，独立于台阶动作调参。 */
constexpr float kShortLengthM = 0.140f;
constexpr float kShortToleranceM = 0.005f;
constexpr float kLengthMinM = 0.128f;
constexpr float kLengthMaxM = 0.170f;
constexpr float kAngleToleranceRad = 0.08726646f;
constexpr float kReleaseAngleRad = 0.34906585f;
constexpr float kConfirmS = 0.010f;
constexpr float kTimeoutS = 3.0f;
constexpr float kPi = 3.14159265358979323846f;
constexpr float kHalfPi = 0.5f * kPi;
constexpr float kTwoPi = 2.0f * kPi;

struct SwingPath {
    float previous_angle_rad;
    float remaining_rad;

    void Start(float angle_rad, float target_rad) {
        previous_angle_rad = angle_rad;
        remaining_rad = std::remainder(target_rad - angle_rad, kTwoPi);
        /* 0~+90° 走最短路径，其余区间沿地面系腿角增大方向到达目标。 */
        if ((angle_rad < 0.0f || angle_rad > kHalfPi) && remaining_rad < 0.0f) {
            remaining_rad += kTwoPi;
        }
    }

    void Update(float angle_rad) {
        remaining_rad -= std::remainder(angle_rad - previous_angle_rad, kTwoPi);
        previous_angle_rad = angle_rad;
    }
};

Phase s_phase = Phase::Idle;
bool s_switch_previous = false;
float s_elapsed_s = 0.0f;
float s_confirmed_s = 0.0f;
float s_swing_target_rad = 0.0f;
SwingPath s_swing_l = {};
SwingPath s_swing_r = {};

void Enter(Phase next) {
    s_phase = next;
    s_elapsed_s = 0.0f;
    s_confirmed_s = 0.0f;
}
}

void LqrStartup_Init(void) {
    LqrStartup_Cancel(false);
    s_swing_target_rad = LegAngleTarget_GetTheta(kShortLengthM);
}

void LqrStartup_Cancel(bool lqr_switch) {
    Enter(Phase::Idle);
    s_switch_previous = lqr_switch;
}

LqrStartupCommand_t LqrStartup_Update(float dt_s, bool lqr_switch, bool enabled,
                                     float pitch_rad, float roll_rad,
                                     float l0_l, float l0_r, float theta_l, float theta_r) {
    if (!lqr_switch || !enabled) {
        LqrStartup_Cancel(lqr_switch);
        return {};
    }
    if (!s_switch_previous) {
        Enter(Phase::WaitUpright);
        s_switch_previous = true;
    }

    /* 欧拉 pitch 可能在车身倒扣时折回，roll 用于同时确认车身朝上。 */
    const bool upright = std::fabs(pitch_rad) < kHalfPi && std::fabs(roll_rad) < kHalfPi;
    if (s_phase == Phase::WaitUpright) {
        s_elapsed_s += dt_s;
        s_confirmed_s = upright ? s_confirmed_s + dt_s : 0.0f;
        if (s_confirmed_s >= kConfirmS) {
            Enter(Phase::Retract);
        } else if (s_elapsed_s >= kTimeoutS) {
            Enter(Phase::Blocked);
        }
    }
    if (!upright && s_phase != Phase::WaitUpright &&
        s_phase != Phase::Idle && s_phase != Phase::Ready) {
        Enter(Phase::Blocked);
    }
    if (s_phase == Phase::Idle || s_phase == Phase::WaitUpright || s_phase == Phase::Blocked) {
        return {};
    }

    const bool length_short = std::fabs(l0_l - kShortLengthM) <= kShortToleranceM &&
                              std::fabs(l0_r - kShortLengthM) <= kShortToleranceM;
    if (s_phase == Phase::Retract || s_phase == Phase::Align || s_phase == Phase::Balance) {
        const bool angles_valid = std::isfinite(theta_l) && std::isfinite(theta_r);
        /* 收腿到位计时只看腿长。完成后才读取有效腿角来规划摆腿路径。 */
        bool arrived = length_short;
        Phase next = Phase::Align;
        if (s_phase == Phase::Align) {
            if (!angles_valid) {
                Enter(Phase::TimedOut);
                return {false, true, false, kShortLengthM, 0.0f, 0.0f};
            }
            s_swing_l.Update(theta_l);
            s_swing_r.Update(theta_r);
            arrived = arrived &&
                    std::fabs(s_swing_l.remaining_rad) <= kAngleToleranceRad &&
                    std::fabs(s_swing_r.remaining_rad) <= kAngleToleranceRad &&
                    std::fabs(theta_l) < STAND_UP_ENTER_ANGLE_ABS_RAD &&
                    std::fabs(theta_r) < STAND_UP_ENTER_ANGLE_ABS_RAD;
            next = Phase::Balance;
        } else if (s_phase == Phase::Balance) {
            arrived = l0_l >= kLengthMinM && l0_l <= kLengthMaxM &&
                      l0_r >= kLengthMinM && l0_r <= kLengthMaxM &&
                      std::fabs(theta_l) < kReleaseAngleRad &&
                      std::fabs(theta_r) < kReleaseAngleRad;
            next = Phase::Ready;
        }
        s_elapsed_s += dt_s;
        s_confirmed_s = arrived ? s_confirmed_s + dt_s : 0.0f;
        if (s_confirmed_s >= kConfirmS && (next != Phase::Align || angles_valid)) {
            if (next == Phase::Align) {
                s_swing_l.Start(theta_l, s_swing_target_rad);
                s_swing_r.Start(theta_r, s_swing_target_rad);
            }
            Enter(next);
        } else if (s_elapsed_s >= kTimeoutS) {
            Enter(Phase::TimedOut);
        }
    }

    /* 摆动时任一侧离开短腿窗口，暂停两侧摆腿，短腿目标继续保持。 */
    const bool aligning = s_phase == Phase::Align && length_short;
    return {s_phase == Phase::Balance || s_phase == Phase::Ready,
            s_phase != Phase::Ready, aligning, kShortLengthM,
            aligning ? std::fmax(-kPi, std::fmin(s_swing_l.remaining_rad, kPi)) : 0.0f,
            aligning ? std::fmax(-kPi, std::fmin(s_swing_r.remaining_rad, kPi)) : 0.0f};
}
