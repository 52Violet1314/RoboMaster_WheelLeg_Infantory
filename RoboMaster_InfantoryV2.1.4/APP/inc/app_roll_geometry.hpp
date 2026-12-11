#ifndef __APP_ROLL_GEOMETRY_HPP__
#define __APP_ROLL_GEOMETRY_HPP__

#include <stdbool.h>

/* 实验算法选择；打开时由LegControl接入，禁止同时打开旧roll角度环。 */
#ifndef ROLL_GEOMETRY_ENABLE
#define ROLL_GEOMETRY_ENABLE 1
#endif

/* 本模块仅用于起立运行工况，单位m。 */
constexpr float ROLL_GEOMETRY_MIN_LEG_LENGTH_M = 0.150f;
constexpr float ROLL_GEOMETRY_MAX_LEG_LENGTH_M = 0.340f;

typedef struct {
    float hip_spacing_m;             // 左右髋间距D，必须使用实测值。
    float max_abs_roll_rad;          // 可接受的roll范围，必须小于pi/2。
    float max_dt_s;                  // 可接受的更新间隔；超时须复位，不补积旧误差。
} RollGeometryConfig_t;

/* Measured hip spacing; accumulate the full correction each cycle. */
constexpr RollGeometryConfig_t ROLL_GEOMETRY_DEFAULT_CONFIG = {
    0.4661f,  // 髋间距466.1mm。
    0.600f,   // 超过约34.4deg视为本试验算法的无效工况。
    0.020f    // 单次更新间隔最多20ms。
};

typedef struct {
    float mean_target_m;             // 未叠加roll差分的平均腿长目标。
    float left_length_m;             // 当前实际左腿长度。
    float right_length_m;            // 当前实际右腿长度。
} RollGeometryLegState_t;

typedef struct {
    float single_side_delta_m;       // 正值表示左减右加，已累加并限幅。
    float left_offset_m;             // -single_side_delta_m。
    float right_offset_m;            // +single_side_delta_m。
    bool active;
    bool limited;                    // Leg target or measured travel limit reached.
} RollGeometryOutput_t;

/* 清除累加值；不访问硬件，不改变原roll稳定算法。 */
void RollGeometry_Init(void);

/* 从后方看，右滚为正，roll单位rad，dt单位s。
 * Each cycle: delta += (D/2)*tan(roll); no dt scaling or rate limit.
 * roll归零时保留累加值；反向roll使累加值回退。
 * 与旧roll角度环同许可：enabled由腿控调用方传入
 * leg_pid_enabled && !LEG_CONTROL_TEST_MODE && !force_min_leg_target，另需stand_up。
 * enabled/stand_up/fresh为false、输入非法或间隔超限时清零并返回非active零偏移。
 * feedback_fresh须由未来调用方的反馈时间戳判断，不能仅凭数值未变化判断。
 * 输出仅是左右对称偏移，不处理基础平均腿长、腿长PID、LQR或支持力。
 * 自动按mean_target_m到150/340mm的较小余量限制对称偏移，不改变平均目标。
 * 实际任一腿到限位时阻止继续向该方向累加；可反向回退，不积累隐藏补偿。
 * feedback_fresh需同时覆盖姿态和左右腿反馈；目标限位不替代底层机械保护。
 * Init/Update应由同一控制任务调用，本模块无并发访问接口。
 */
RollGeometryOutput_t RollGeometry_Update(float roll_rad, float dt_s,
                                        bool enabled, bool stand_up, bool feedback_fresh,
                                        const RollGeometryLegState_t *legs,
                                        const RollGeometryConfig_t *config);

#endif
