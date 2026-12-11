#include "app_roll_geometry.hpp"

#include <cmath>

static float s_single_side_delta_m = 0.0f;

#if ROLL_GEOMETRY_ENABLE
static bool PositiveFinite(float value) {
    return std::isfinite(value) && value > 0.0f;
}

static float ClampSymmetric(float value, float limit) {
    return fminf(fmaxf(value, -limit), limit);
}
#endif

void RollGeometry_Init(void) {
    s_single_side_delta_m = 0.0f;
}

RollGeometryOutput_t RollGeometry_Update(float roll_rad, float dt_s,
                                        bool enabled, bool stand_up, bool feedback_fresh,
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
        !PositiveFinite(config->max_dt_s) || dt_s > config->max_dt_s ||
        fabsf(roll_rad) > config->max_abs_roll_rad) {
        RollGeometry_Init();
        return output;
    }

    const float geometry_delta_m = 0.5f * config->hip_spacing_m * tanf(roll_rad);
    if (!std::isfinite(geometry_delta_m)) {
        RollGeometry_Init();
        return output;
    }
    const float delta_limit_m = fminf(legs->mean_target_m - ROLL_GEOMETRY_MIN_LEG_LENGTH_M,
                                       ROLL_GEOMETRY_MAX_LEG_LENGTH_M - legs->mean_target_m);
    const float previous_delta_m = ClampSymmetric(s_single_side_delta_m, delta_limit_m);
    float increment_m = geometry_delta_m;
    // 正补偿左缩右伸；负补偿左伸右缩。一侧受限时整对差分停止，保持平均目标。
    const bool blocked =
        (increment_m > 0.0f &&
         (legs->left_length_m <= ROLL_GEOMETRY_MIN_LEG_LENGTH_M ||
          legs->right_length_m >= ROLL_GEOMETRY_MAX_LEG_LENGTH_M)) ||
        (increment_m < 0.0f &&
         (legs->left_length_m >= ROLL_GEOMETRY_MAX_LEG_LENGTH_M ||
          legs->right_length_m <= ROLL_GEOMETRY_MIN_LEG_LENGTH_M));
    if (blocked) increment_m = 0.0f;
    const float next_delta_m = previous_delta_m + increment_m;
    if (!std::isfinite(next_delta_m)) {
        RollGeometry_Init();
        return output;
    }
    // 直接保存限幅后的累加值，避免饱和后继续积累隐藏误差。
    output.limited = blocked || previous_delta_m != s_single_side_delta_m;
    s_single_side_delta_m = ClampSymmetric(next_delta_m, delta_limit_m);
    output.single_side_delta_m = s_single_side_delta_m;
    output.left_offset_m = -s_single_side_delta_m;
    output.right_offset_m = s_single_side_delta_m;
    output.active = true;
    output.limited = output.limited || next_delta_m != s_single_side_delta_m;
#else
    (void)roll_rad;
    (void)dt_s;
    (void)enabled;
    (void)stand_up;
    (void)feedback_fresh;
    (void)legs;
    (void)config;
    RollGeometry_Init();
#endif
    return output;
}
