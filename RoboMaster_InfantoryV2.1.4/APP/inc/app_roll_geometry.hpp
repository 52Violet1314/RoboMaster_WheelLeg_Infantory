#ifndef __APP_ROLL_GEOMETRY_HPP__
#define __APP_ROLL_GEOMETRY_HPP__

#include <stdbool.h>

/* 实验算法选择；打开时由LegControl接入，禁止同时打开旧roll角度环。 */
#ifndef ROLL_GEOMETRY_ENABLE
#define ROLL_GEOMETRY_ENABLE 0
#endif

/* 本模块仅用于起立运行工况，单位m。 */
constexpr float ROLL_GEOMETRY_MIN_LEG_LENGTH_M = 0.150f;
constexpr float ROLL_GEOMETRY_MAX_LEG_LENGTH_M = 0.340f;

typedef struct {
    float hip_spacing_m;             // 左右髋间距D，必须使用实测值。
    float max_abs_roll_rad;          // 解算角度限幅；超出后按边界角继续计算，不退出。
    float max_dt_s;                  // 可接受的更新间隔；超时须复位，不补积旧误差。
} RollGeometryConfig_t;

/* 每周期从实际腿长和roll重新求解目标，不累加旧目标。 */
constexpr RollGeometryConfig_t ROLL_GEOMETRY_DEFAULT_CONFIG = {
    0.4661f,  // 髋间距466.1mm。
    0.600f,   // 解算roll限幅约±34.4deg；超出仍输出受限目标。
    0.020f    // 单次更新间隔最多20ms。
};

typedef struct {
    float mean_target_m;             // 未叠加roll差分的平均腿长目标。
    float left_length_m;             // 当前实际左腿长度。
    float right_length_m;            // 当前实际右腿长度。
} RollGeometryLegState_t;

typedef struct {
    float left_target_m;            // 左腿完整长度目标。
    float right_target_m;           // 右腿完整长度目标。
    bool active;
    bool limited;                    // Roll angle or leg target limit reached.
} RollGeometryOutput_t;

/* Rear view: positive roll is right-down; lengths in m, roll in rad, dt in s.
 * Assume legs point down along the body in the rear-view plane and the wheel
 * contacts lie on one plane whose slope stays unchanged; lateral contact motion is allowed.
 * Clamp finite roll to +/-max_abs_roll_rad before solving; do not deactivate on excess angle.
 * ground_slope = roll + atan2(right_length-left_length, D).
 * delta = D*tan(ground_slope)/2; bound slope by available travel before tan().
 * Limit delta to +/-(0.340-0.150)/2, giving the full available length difference.
 * Clamp the requested mean to [0.150+abs(delta), 0.340-abs(delta)].
 * left_target = adjusted_mean-delta; right_target = adjusted_mean+delta.
 * Split the difference equally around the requested mean when possible. At a travel
 * limit, transfer the remaining correction to the other leg by shifting the mean.
 * Airborne: delta = -D*tan(roll)/2, with the same travel bound.
 * Set adjusted_mean = 0.340-abs(delta), keeping the longer target at 0.340 m.
 * This levels the wheel line for landing; it does not assume ground contact or correct body roll in flight.
 * Stateless: recompute complete targets each cycle, without accumulation.
 * enabled && stand_up && feedback_fresh is required; invalid input returns inactive.
 * feedback_fresh must cover both attitude and leg feedback.
 * The caller uses its normal mean target when this output is inactive.
 */
RollGeometryOutput_t RollGeometry_Update(float roll_rad, float dt_s,
                                        bool enabled, bool stand_up, bool feedback_fresh, bool airborne,
                                        const RollGeometryLegState_t *legs,
                                        const RollGeometryConfig_t *config);

#endif
