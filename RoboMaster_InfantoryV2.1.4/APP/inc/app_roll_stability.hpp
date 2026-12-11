#ifndef __APP_ROLL_STABILITY_HPP__
#define __APP_ROLL_STABILITY_HPP__

#include <stdbool.h>

/* roll 角度环：输出左右腿长目标差。单位为 rad、m、s。 */
#define ROLL_ANGLE_LENGTH_PID_ENABLE              1
#define ROLL_ANGLE_LENGTH_PID_KP_M_PER_RAD        0.700f
#define ROLL_ANGLE_LENGTH_PID_KI_M_PER_RAD_S      0.200f
#define ROLL_ANGLE_LENGTH_PID_KD_M_S_PER_RAD      0.080f

/* roll 角速度环：输出左右腿 F0 支持力差。 */
#define ROLL_RATE_FORCE_PID_ENABLE                 0
#define ROLL_RATE_FORCE_PID_KP_N_PER_RAD_S         0.000f
#define ROLL_RATE_FORCE_PID_KI_N_PER_RAD           0.000f
#define ROLL_RATE_FORCE_PID_KD_N_S2_PER_RAD        1.000f
#define ROLL_RATE_FORCE_PID_I_LIMIT_N             20.000f
#define ROLL_RATE_FORCE_PID_OUTPUT_LIMIT_N        20.000f
#define ROLL_RATE_D_FILTER_ALPHA                   0.100f

typedef struct {
    float leg_length_delta_m;
    float support_force_delta_n;
    float leg_length_mean_offset_m; // 限位时移动平均目标，优先保留roll腿长差。
} RollStabilityOutput_t;

void RollStability_Init(void);
/* 角度环和角速度环共用enabled && stand_up许可；不满足时复位两个环。
 * enabled由腿控提供：leg_pid_enabled && !LEG_CONTROL_TEST_MODE && !force_min_leg_target。
 * 不额外要求LQR开启，保持旧角度环的使用条件。 */
/* 算法内部优先保留腿长差；一腿到限位后移动平均目标由另一腿补足。
 * 仅当两腿都到该纠正方向的极限时禁止继续同向积分，反向仍允许。 */
typedef struct {
    float mean_target_m;
    float left_length_m;
    float right_length_m;
    float min_length_m;
    float max_length_m;
} RollStabilityLegState_t;

RollStabilityOutput_t RollStability_Update(float roll_rad,
                                           float roll_rate_rad_s,
                                           float dt_s,
                                           bool enabled,
                                           bool stand_up,
                                           const RollStabilityLegState_t *legs);

#endif
