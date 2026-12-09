#include "app_startup_swing.hpp"
#include "app_leg_control.hpp"
#include <cmath>

namespace {
#if STARTUP_SWING_CONTROL_ENABLE
/* 外环将沿选定路径的剩余角度换算为目标速度，接近目标时自然减速。 */
constexpr float kAngleKpPerS = 2.0f;
constexpr float kMaxSpeedRadS = 1.5f;
/* 内环 P：单位角速度误差对应的摆腿力矩，调参不影响台阶摆腿。 */
constexpr float kSpeedKpNmPerRadS = 10.0f;
#endif

#if STARTUP_SWING_SPEED_TEST_ENABLE
constexpr float kTestStickDeadband = 0.05f;
constexpr float kTestMaxSpeedRadS = 0.60f;
constexpr float kTestSpeedKpNmPerRadS = 4.0f;

float ClampSymmetric(float value, float limit) {
    return std::fmax(-limit, std::fmin(limit, value));
}
#endif
}

#if STARTUP_SWING_CONTROL_ENABLE
float StartupSwing_CalculateTp(bool enabled, float remaining_rad, float angular_rate_rad_s) {
    if (!enabled || !std::isfinite(remaining_rad) || !std::isfinite(angular_rate_rad_s)) {
        return 0.0f;
    }
    const float target_rate_rad_s = std::fmax(-kMaxSpeedRadS,
            std::fmin(kMaxSpeedRadS, kAngleKpPerS * remaining_rad));
    return LEG_SWING_PID_OUTPUT_SIGN * (kSpeedKpNmPerRadS * (target_rate_rad_s - angular_rate_rad_s));
}
#endif

#if STARTUP_SWING_SPEED_TEST_ENABLE
float StartupSwing_TestTargetRate(float normalized_stick) {
    if (!std::isfinite(normalized_stick)) return 0.0f;
    const float stick = ClampSymmetric(normalized_stick, 1.0f);
    const float travel = std::fmax(0.0f, std::fabs(stick) - kTestStickDeadband);
    return std::copysign(kTestMaxSpeedRadS * travel / (1.0f - kTestStickDeadband), stick);
}

float StartupSwing_TestTp(float target_rate_rad_s, float angular_rate_rad_s) {
    if (!std::isfinite(target_rate_rad_s) || !std::isfinite(angular_rate_rad_s)) return 0.0f;
    /* 初始只用 P，Ki 和 Kd 为零。关节力矩限幅由 VMC 统一处理。 */
    return LEG_SWING_PID_OUTPUT_SIGN * (kTestSpeedKpNmPerRadS * (target_rate_rad_s - angular_rate_rad_s));
}
#endif
