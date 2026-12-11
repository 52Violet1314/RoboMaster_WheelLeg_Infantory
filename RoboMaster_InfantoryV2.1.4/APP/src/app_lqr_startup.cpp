#include "app_lqr_startup.hpp"
#include "app_startup_swing.hpp"
#include <cmath>

#if STARTUP_SWING_CONTROL_ENABLE
namespace {
enum class Phase { Idle, WaitUpright, PositionLegs, Balance, Ready, TimedOut, Blocked };

/* 起身参数初值沿用台阶收腿范围，独立于台阶动作调参。 */
constexpr float kShortLengthM = 0.140f;
constexpr float kShortToleranceM = 0.005f;
constexpr float kLengthMinM = 0.128f;
constexpr float kLengthMaxM = 0.170f;
constexpr float kAngleToleranceRad = 0.08726646f;
constexpr float kReleaseAngleRad = 0.34906585f;
constexpr float kConfirmS = 0.010f;
constexpr float kTimeoutS = 3.0f;
constexpr float kPositionTimeoutS = 2.0f * kTimeoutS;
constexpr float kPi = 3.14159265358979323846f;
constexpr float kHalfPi = 0.5f * kPi;
constexpr float kTwoPi = 2.0f * kPi;
/* 起身摆腿交接角。LQR 接手后使用正常的腿长—平衡角表。 */
constexpr float kSwingTargetRad = -0.25f * kPi;

struct SwingPath {
    float previous_angle_rad = 0.0f;
    float remaining_rad = 0.0f;
    float short_time_s = 0.0f;
    bool started = false;

    bool Update(float dt_s, float length_m, float angle_rad, float target_rad) {
        /* 收腿计时只看本侧腿长，到位后才读取腿角。 */
        if (std::fabs(length_m - kShortLengthM) <= kShortToleranceM) {
            if (short_time_s < kConfirmS) short_time_s += dt_s;
        } else {
            short_time_s = 0.0f;
        }
        if (!std::isfinite(angle_rad)) return false;

        if (started) {
            remaining_rad -= std::remainder(angle_rad - previous_angle_rad, kTwoPi);
        } else if (short_time_s >= kConfirmS) {
            remaining_rad = std::remainder(target_rad - angle_rad, kTwoPi);
            /* 0~+90° 走最短路径，其余区间沿腿角增大方向摆动。 */
            if ((angle_rad < 0.0f || angle_rad > kHalfPi) && remaining_rad < 0.0f) {
                remaining_rad += kTwoPi;
            }
            started = true;
        }
        previous_angle_rad = angle_rad;
        return started && short_time_s >= kConfirmS;
    }

    bool IsAligned() const {
        return std::fabs(remaining_rad) <= kAngleToleranceRad;
    }

    float ErrorForPid() const {
        return std::fmax(-kPi, std::fmin(remaining_rad, kPi));
    }
};

Phase s_phase = Phase::Idle;
bool s_switch_previous = false;
float s_elapsed_s = 0.0f;
float s_confirmed_s = 0.0f;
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
            s_swing_l = {};
            s_swing_r = {};
            Enter(Phase::PositionLegs);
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

    bool swing_l = false;
    bool swing_r = false;
    if (s_phase == Phase::PositionLegs) {
        swing_l = s_swing_l.Update(dt_s, l0_l, theta_l, kSwingTargetRad);
        swing_r = s_swing_r.Update(dt_s, l0_r, theta_r, kSwingTargetRad);
        const bool arrived = swing_l && swing_r &&
                s_swing_l.IsAligned() && s_swing_r.IsAligned();
        s_elapsed_s += dt_s;
        s_confirmed_s = arrived ? s_confirmed_s + dt_s : 0.0f;
        if (s_confirmed_s >= kConfirmS) {
            Enter(Phase::Balance);
        } else if (s_elapsed_s >= kPositionTimeoutS) {
            Enter(Phase::TimedOut);
        }
    } else if (s_phase == Phase::Balance) {
        const bool arrived = l0_l >= kLengthMinM && l0_l <= kLengthMaxM &&
                             l0_r >= kLengthMinM && l0_r <= kLengthMaxM &&
                             std::fabs(theta_l) < kReleaseAngleRad &&
                             std::fabs(theta_r) < kReleaseAngleRad;
        s_elapsed_s += dt_s;
        s_confirmed_s = arrived ? s_confirmed_s + dt_s : 0.0f;
        if (s_confirmed_s >= kConfirmS) {
            Enter(Phase::Ready);
        } else if (s_elapsed_s >= kTimeoutS) {
            Enter(Phase::TimedOut);
        }
    }

    swing_l = swing_l && s_phase == Phase::PositionLegs;
    swing_r = swing_r && s_phase == Phase::PositionLegs;
    return {s_phase == Phase::Balance || s_phase == Phase::Ready,
            s_phase != Phase::Ready, swing_l, swing_r, kShortLengthM,
            swing_l ? s_swing_l.ErrorForPid() : 0.0f,
            swing_r ? s_swing_r.ErrorForPid() : 0.0f};
}
#else
namespace {
constexpr float kEnableMaxLegLengthM = 0.200f;
bool s_switch_previous = false;
bool s_length_qualified = false;
}

void LqrStartup_Init(void) {
    LqrStartup_Cancel(false);
}

void LqrStartup_Cancel(bool lqr_switch) {
    s_switch_previous = lqr_switch;
    s_length_qualified = false;
}

LqrStartupCommand_t LqrStartup_Update(float dt_s, bool lqr_switch, bool enabled,
                                     float pitch_rad, float roll_rad,
                                     float l0_l, float l0_r, float theta_l, float theta_r) {
    (void)dt_s;
    (void)pitch_rad;
    (void)roll_rad;
    (void)theta_l;
    (void)theta_r;
    const bool rising = lqr_switch && !s_switch_previous;
    s_switch_previous = lqr_switch;
    if (!lqr_switch || !enabled) {
        s_length_qualified = false;
        return {};
    }
    // 正常流程沿用9251fbc：只在开关上升沿确认短腿，不主动收腿或摆腿。
    if (rising && std::isfinite(l0_l) && std::isfinite(l0_r) &&
        l0_l > 0.0f && l0_r > 0.0f &&
        l0_l < kEnableMaxLegLengthM && l0_r < kEnableMaxLegLengthM) {
        s_length_qualified = true;
    }
    LqrStartupCommand_t command = {};
    command.allow_lqr = s_length_qualified;
    return command;
}
#endif
