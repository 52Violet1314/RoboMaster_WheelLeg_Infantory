#ifndef __GIMBAL_H
#define __GIMBAL_H

#include "message_types.h"

/** @brief ControlTask的1kHz闭环入口；状态100Hz发布。 */
/** @note 两轴速度取IMU；角度也取IMU，仅Yaw回中使用电机角度。 */
void Gimbal_Update(void);

#include "Gimbal_Config.h"

enum Enum_Gimbal_Status
{
    Gimbal_Status_DISABLE,
    Gimbal_Status_ENABLING,
    Gimbal_Status_READY,
    Gimbal_Status_FAULT,
    Gimbal_Status_CONFIG_ERROR,
};

/**
 * @brief 启动阶段复制两轴配置并注册驱动，不等待应答、不置零、不切换电机模式。
 * @param config 电机、坐标映射及两轴控制参数；未标定轴control_enabled保持false。
 * @return 参数有效且需要控制的轴注册成功时为true；仅启动阶段调用一次。
 */
bool Gimbal_Init(const Struct_Gimbal_Config& config = Gimbal_Default_Config());
/** @brief 返回应用状态，忽略配置为不参与控制的轴；仅供同一任务上下文读取。 */
Enum_Gimbal_Status Gimbal_GetStatus(void);

struct Struct_Gimbal_Axis_Diagnostic
{
    bool registered;
    bool requested;
    bool submitted;
    bool online;
    uint8_t state;
    bool ready;
    uint32_t feedback_count;
    uint32_t feedback_gaps_over_5ms;
    uint32_t max_feedback_gap_us;
    uint32_t last_feedback_gap_ms;
    uint32_t feedback_state_changes;
    uint32_t offline_transitions;
    uint32_t last_offline_transition_ms;
    uint32_t enable_requests;
    uint32_t disable_requests;
    uint32_t enable_submits;
    uint32_t disable_submits;
};

struct Struct_Gimbal_Recenter_Diagnostic
{
    float yaw_position_rad;
    float yaw_velocity_rad_s;
    float pitch_position_rad;
    float pitch_velocity_rad_s;
    float imu_pitch_rad;
    float imu_pitch_velocity_rad_s;
    bool manual_unlocked;
    bool ins_valid;
};

/** 仅供控制任务在 Gimbal_Update 后读取。 */
Struct_Gimbal_Recenter_Diagnostic Gimbal_GetRecenterDiagnostics();

/** 仅供 ControlTask 在 Gimbal_Update 后读取，不访问总线。 */
void Gimbal_GetAxisDiagnostics(Struct_Gimbal_Axis_Diagnostic& yaw, Struct_Gimbal_Axis_Diagnostic& pitch);

/** 供 SWD Live Watch 读取的 Pitch 控制快照，角度/速度/转矩使用 SI。 */
struct Struct_Gimbal_Pitch_Trace
{
    uint32_t cycle;
    uint32_t mode;
    uint32_t flags; // bit0 INS有效，1 已解锁，2 电机在线，3 ready，4 调用SetTorque，5 提交成功。
    uint32_t motor_state;
    float motor_angle;
    float motor_speed;
    float motor_torque;
    float imu_angle;
    float imu_speed;
    float command_angle;
    float command_speed;
    float target_angle;
    float target_speed;
    float motor_target;
    float angle_error;
    float pitch_min;
    float pitch_max;
    float angle_torque;
    float speed_torque;
    float gravity_torque;
    float moving_friction_torque;
    float assist_torque;
    float command_torque;
};

extern volatile Struct_Gimbal_Pitch_Trace g_pitch_trace;

#endif
