#include "app_startup_swing.hpp"
#include <cmath>

namespace {
/* 外环将沿选定路径的剩余角度换算为目标速度，接近目标时自然减速。 */
constexpr float kAngleKpPerS = 2.0f;
constexpr float kMaxSpeedRadS = 1.5f;
/* 内环 P：单位角速度误差对应的摆腿力矩，调参不影响台阶摆腿。 */
constexpr float kSpeedKpNmPerRadS = 10.0f;
}

float StartupSwing_CalculateTorque(bool enabled, float remaining_rad, float angular_rate_rad_s) {
    if (!enabled || !std::isfinite(remaining_rad) || !std::isfinite(angular_rate_rad_s)) {
        return 0.0f;
    }
    const float target_rate_rad_s = std::fmax(-kMaxSpeedRadS,
            std::fmin(kMaxSpeedRadS, kAngleKpPerS * remaining_rad));
    return kSpeedKpNmPerRadS * (target_rate_rad_s - angular_rate_rad_s);
}
