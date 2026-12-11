#include "app_roll_geometry.hpp"

#include <cmath>

#if ROLL_GEOMETRY_ENABLE
static bool PositiveFinite(float value) {
    return std::isfinite(value) && value > 0.0f;
}

static float ClampSymmetric(float value, float limit) {
    return fminf(fmaxf(value, -limit), limit);
}
#endif

RollGeometryOutput_t RollGeometry_Update(float roll_rad, float dt_s,
                                        bool enabled, bool stand_up, bool feedback_fresh, bool airborne,
                                        const RollGeometryLegState_t *legs,
                                        const RollGeometryConfig_t *config) {
    RollGeometryOutput_t output = {};
#if ROLL_GEOMETRY_ENABLE
    constexpr float kHalfPi = 1.57079632679f;
    if (!enabled || !stand_up || !feedback_fresh || config == nullptr || legs == nullptr ||
        !std::isfinite(roll_rad) || !PositiveFinite(dt_s) ||
        !std::isfinite(legs->mean_target_m) ||
        legs->mean_target_m < ROLL_GEOMETRY_MIN_LEG_LENGTH_M ||
        legs->mean_target_m > ROLL_GEOMETRY_MAX_LEG_LENGTH_M ||
        !PositiveFinite(legs->left_length_m) || !PositiveFinite(legs->right_length_m) ||
        !PositiveFinite(config->hip_spacing_m) ||
        !PositiveFinite(config->max_abs_roll_rad) ||
        config->max_abs_roll_rad >= kHalfPi ||
        !PositiveFinite(config->max_dt_s) || dt_s > config->max_dt_s) {
        return output;
    }

    const float solve_roll_rad = ClampSymmetric(roll_rad, config->max_abs_roll_rad);
    // Airborne: level the wheel line; right-down roll needs left extension/right retraction.
    const float requested_slope_rad = airborne ? -solve_roll_rad : solve_roll_rad +
            atan2f(legs->right_length_m - legs->left_length_m, config->hip_spacing_m);
    const float delta_limit_m = 0.5f * (ROLL_GEOMETRY_MAX_LEG_LENGTH_M -
                                       ROLL_GEOMETRY_MIN_LEG_LENGTH_M);
    // Bound the required slope by the full leg travel before tan(), avoiding a singular target.
    const float slope_limit_rad = atan2f(2.0f * delta_limit_m, config->hip_spacing_m);
    const float target_slope_rad = ClampSymmetric(requested_slope_rad, slope_limit_rad);
    const float target_delta_m = ClampSymmetric(
            0.5f * config->hip_spacing_m * tanf(target_slope_rad), delta_limit_m);
    const float half_difference_m = fabsf(target_delta_m);
    // Preserve the roll length difference first; shift the mean only when travel requires it.
    const float target_mean_m = airborne
            ? ROLL_GEOMETRY_MAX_LEG_LENGTH_M - half_difference_m
            : fminf(fmaxf(legs->mean_target_m,
                                          ROLL_GEOMETRY_MIN_LEG_LENGTH_M + half_difference_m),
                                      ROLL_GEOMETRY_MAX_LEG_LENGTH_M - half_difference_m);
    output.left_target_m = target_mean_m - target_delta_m;
    output.right_target_m = target_mean_m + target_delta_m;
    output.active = true;
    output.limited = solve_roll_rad != roll_rad || target_slope_rad != requested_slope_rad ||
                     target_mean_m != legs->mean_target_m;
#else
    (void)roll_rad;
    (void)dt_s;
    (void)enabled;
    (void)stand_up;
    (void)feedback_fresh;
    (void)airborne;
    (void)legs;
    (void)config;
#endif
    return output;
}
