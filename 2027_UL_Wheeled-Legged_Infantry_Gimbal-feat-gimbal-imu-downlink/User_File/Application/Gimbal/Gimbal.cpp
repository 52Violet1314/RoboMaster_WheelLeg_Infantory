#include "Gimbal.h"

#include "dmmotor.h"
#include "message_center.h"
#include <cmath>

volatile Struct_Gimbal_Pitch_Trace g_pitch_trace{};

namespace
{
constexpr uint64_t INS_MAX_AGE_US = 20000U; // 用户确认的惯性快照时效，20ms。
constexpr float CONTROL_PERIOD_S = 0.001f;
constexpr float TWO_PI = 6.283185307179586f;
constexpr float STATIC_FRICTION_RANGE_RAD = 0.05235987755982989f; // Pitch到位辅助的3°连续区间。
constexpr float PITCH_LIMIT_SLOWDOWN_RAD = 0.05235987756f; // 距离同向限位3°内线性降速。
constexpr float PITCH_FRICTION_START_RAD_S = 0.04f;
constexpr float PITCH_FRICTION_FULL_RAD_S = 0.30f;
struct AxisContext
{
    Class_DMMotor motor;
    Struct_DMMotor_Snapshot snapshot{};
    bool registered = false;
    bool enable_requested = false;
    bool request_submitted = false;
    bool was_ready = false;
    GimbalMode last_mode = GimbalMode::DISABLED;
    float target_angle_rad = 0.0f;
    float target_speed_rad_s = 0.0f;
};
struct GimbalContext
{
    Struct_Gimbal_Config config{};
    AxisContext yaw;
    AxisContext pitch;
    INS_State ins{};
    GimbalCmd command{};
    bool initialized = false;
    bool ins_valid = false;
    bool manual_unlocked = false;
    uint32_t recenter_sequence = 0U;
    float pitch_recenter_angle_rad = 0.0f; // 电机机械零位对应的 IMU 角度。
    uint8_t feedback_divider = 0U;
};
GimbalContext ctx;

float Clamp(float value, float minimum, float maximum)
{
    return value < minimum ? minimum : (value > maximum ? maximum : value);
}

bool AxisConfigValid(const Struct_Gimbal_Axis_Config& config)
{
    const float nonnegative[] = {config.k_angle, config.k_speed, config.moving_friction, config.static_friction};
    for (float value : nonnegative)
    {
        if (!std::isfinite(value) || value < 0.0f)
        {
            return false;
        }
    }
    return config.angle_axis <= GimbalAngleAxis::Yaw && config.gyro_axis <= GimbalGyroAxis::Z &&
           (config.angle_sign == 1.0f || config.angle_sign == -1.0f) &&
           (config.gyro_sign == 1.0f || config.gyro_sign == -1.0f) &&
           (config.torque_sign == 1.0f || config.torque_sign == -1.0f) &&
           std::isfinite(config.motor_per_axis) && config.motor_per_axis != 0.0f &&
           std::isfinite(config.gravity_constant) && std::isfinite(config.gravity_linear) &&
           std::isfinite(config.torque_limit) && config.torque_limit > 0.0f &&
           config.torque_limit <= config.motor.torque_max;
}

float Angle(const Struct_Gimbal_Axis_Config& config)
{
    return Gimbal_AxisAngle(config, ctx.ins);
}

float MotorSpeed(const AxisContext& axis, const Struct_Gimbal_Axis_Config& config)
{
    return axis.snapshot.feedback.velocity / config.motor_per_axis;
}

bool InitAxis(AxisContext& axis, const Struct_Gimbal_Axis_Config& config)
{
    const auto& motor = config.motor;
    axis.motor.SetFeedbackStateCodes(motor.disabled_state, motor.enabled_state, motor.feedback_state_mask);
    axis.registered = axis.motor.Init(motor.bus, motor.id, motor.feedback_id, Enum_DMMotor_Mode::MIT,
                                      motor.reverse, motor.position_max, motor.velocity_max, motor.torque_max);
    return axis.registered;
}

// 控制目标属于Gimbal；旧RATE路径每1ms积分，新手动Yaw路径在松手时捕获保持角。
void UpdateTarget(AxisContext& axis, float measured, float angle, float speed,
                  bool yaw)
{
    if (!axis.snapshot.ready || !axis.was_ready ||
        (ctx.command.mode == GimbalMode::LOCK && axis.last_mode != GimbalMode::LOCK))
    {
        axis.target_angle_rad = measured;
        axis.target_speed_rad_s = 0.0f;
    }
    else if (ctx.command.mode == GimbalMode::RATE)
    {
#if H7_GIMBAL_YAW_MANUAL_RATE_HOLD
        if (yaw && ctx.manual_unlocked)
        {
            // 运动期间不累计角度；归零沿捕获当前姿态，后续零速周期保持该角度。
            if (speed != 0.0f || axis.target_speed_rad_s != 0.0f || axis.last_mode != GimbalMode::RATE)
            {
                axis.target_angle_rad = std::remainder(measured, TWO_PI);
            }
        }
        else
#endif
        {
            if (axis.last_mode == GimbalMode::IMU)
            {
                // 自瞄退出从实测姿态接回手动，不继续追赶最后视觉目标。
                axis.target_angle_rad = measured;
            }
            axis.target_angle_rad += speed * CONTROL_PERIOD_S;
            if (yaw)
            {
                axis.target_angle_rad = std::remainder(axis.target_angle_rad, TWO_PI);
            }
        }
        axis.target_speed_rad_s = speed;
    }
    // 已就绪时每周期应用绝对目标，同值目标及恢复后的目标不依赖消息序号。
    if (axis.snapshot.ready && ctx.command.mode == GimbalMode::IMU)
    {
        axis.target_angle_rad = angle;
        axis.target_speed_rad_s = speed;
    }
    axis.was_ready = axis.snapshot.ready;
    axis.last_mode = ctx.command.mode;
}

// 两轴速度取 IMU；仅 Yaw 回中角度取电机反馈。
void ControlAxis(AxisContext& axis, const Struct_Gimbal_Axis_Config& config, bool yaw)
{
    const float measured_angle = Angle(config);
    float error = yaw && !ctx.manual_unlocked ? -axis.snapshot.feedback.position / config.motor_per_axis :
                                                axis.target_angle_rad - measured_angle;
    if (yaw)
    {
        error = std::remainder(error, TWO_PI);
    }
    float motor_target = axis.snapshot.feedback.position + config.motor_per_axis * error;
    if (!yaw)
    {
        const float limited_target = Clamp(motor_target, ctx.config.pitch_min, ctx.config.pitch_max);
        if (limited_target != motor_target)
        {
            // 将裁剪结果写回积分目标，避免持续向外操作后需要长时间反向“退积分”。
            axis.target_angle_rad = measured_angle +
                                    (limited_target - axis.snapshot.feedback.position) / config.motor_per_axis;
        }
        motor_target = limited_target;
        error = (motor_target - axis.snapshot.feedback.position) / config.motor_per_axis;
        const float reference_speed = config.motor_per_axis * axis.target_speed_rad_s;
        if ((motor_target >= ctx.config.pitch_max && reference_speed > 0.0f) ||
            (motor_target <= ctx.config.pitch_min && reference_speed < 0.0f))
        {
            // 位置目标停在边界时，速度反馈项和运动摩擦前馈也停止继续向外推动。
            axis.target_speed_rad_s = 0.0f;
        }
    }
    const float motor_reference_speed = config.motor_per_axis * axis.target_speed_rad_s;
    const float direction = motor_reference_speed > 0.0f ? 1.0f : (motor_reference_speed < 0.0f ? -1.0f : 0.0f);
    const float measured_speed = Gimbal_AxisSpeed(config, ctx.ins);
    float angle_effort = config.k_angle * error;
#if H7_GIMBAL_YAW_MANUAL_RATE_HOLD
    if (yaw && ctx.manual_unlocked && ctx.command.mode == GimbalMode::RATE && axis.target_speed_rad_s != 0.0f)
    {
        angle_effort = 0.0f;
    }
#endif
    const float speed_effort = config.k_speed * (axis.target_speed_rad_s - measured_speed);
    const float feedback_torque = config.torque_sign * (angle_effort + speed_effort);
    // 静止参考复用实验到位辅助公式；运动时不保留静态方向力矩。
    const float static_friction = !yaw && axis.target_speed_rad_s == 0.0f ?
        config.torque_sign * config.static_friction * Clamp(error / STATIC_FRICTION_RANGE_RAD, -1.0f, 1.0f) : 0.0f;
    const float gravity_torque = config.gravity_constant + config.gravity_linear * motor_target;
    float moving_friction_torque = config.moving_friction * direction;
    if (!yaw)
    {
        const float reference_speed = std::fabs(axis.target_speed_rad_s);
        const float friction_scale = (reference_speed - PITCH_FRICTION_START_RAD_S) /
                                     (PITCH_FRICTION_FULL_RAD_S - PITCH_FRICTION_START_RAD_S);
        moving_friction_torque *= Clamp(friction_scale, 0.0f, 1.0f);
    }
    const float feedforward = gravity_torque + moving_friction_torque;
    const float torque = Clamp(feedback_torque + feedforward + static_friction, -config.torque_limit, config.torque_limit);
    const bool submitted = axis.motor.SetTorque(torque);
    if (!yaw)
    {
        g_pitch_trace.flags = g_pitch_trace.flags | 0x10U | (submitted ? 0x20U : 0U);
        g_pitch_trace.motor_target = motor_target;
        g_pitch_trace.angle_error = error;
        g_pitch_trace.angle_torque = config.torque_sign * angle_effort;
        g_pitch_trace.speed_torque = config.torque_sign * speed_effort;
        g_pitch_trace.gravity_torque = gravity_torque;
        g_pitch_trace.moving_friction_torque = moving_friction_torque;
        g_pitch_trace.assist_torque = static_friction;
        g_pitch_trace.command_torque = torque;
    }
}

void UpdateAxis(AxisContext& axis, const Struct_Gimbal_Axis_Config& config,
                bool yaw)
{
    const bool enabled = ctx.initialized && config.control_enabled && ctx.ins_valid &&
                         ctx.command.mode != GimbalMode::DISABLED;
    axis.enable_requested = axis.registered && enabled;
    axis.request_submitted = axis.registered && axis.motor.RequestEnabled(enabled);
    if (enabled)
    {
        float speed = yaw ? ctx.command.yaw_speed_rad_s : ctx.command.pitch_speed_rad_s;
        if (!yaw && speed != 0.0f)
        {
            const float position = axis.snapshot.feedback.position;
            const bool toward_upper_limit = config.motor_per_axis * speed > 0.0f;
            float distance = toward_upper_limit ? ctx.config.pitch_max - position :
                                                 position - ctx.config.pitch_min;
            if (ctx.manual_unlocked && axis.was_ready && ctx.command.mode == GimbalMode::RATE &&
                axis.last_mode == GimbalMode::RATE)
            {
                // 积分目标先于实测位置接近边界时，也随剩余目标行程减速。
                const float motor_target = position + config.motor_per_axis * (axis.target_angle_rad - Angle(config));
                const float target_distance = toward_upper_limit ? ctx.config.pitch_max - motor_target :
                                                                   motor_target - ctx.config.pitch_min;
                distance = std::fmin(distance, target_distance);
            }
            speed *= Clamp(distance / PITCH_LIMIT_SLOWDOWN_RAD, 0.0f, 1.0f);
        }
        const float measured_angle = Angle(config);
        if (!yaw && !ctx.manual_unlocked && axis.snapshot.ready && !axis.was_ready)
        {
            ctx.pitch_recenter_angle_rad = measured_angle - axis.snapshot.feedback.position / config.motor_per_axis;
        }
        UpdateTarget(axis, measured_angle,
                     yaw ? ctx.command.yaw_angle_rad : ctx.command.pitch_angle_rad,
                     speed, yaw);
        if (!ctx.manual_unlocked)
        {
            axis.target_speed_rad_s = 0.0f;
            if (!yaw)
            {
                axis.target_angle_rad = ctx.pitch_recenter_angle_rad;
            }
        }
        // 先请求使能，再等待驱动ready；两轴分别捕获/恢复，未配置Yaw不阻塞Pitch。
        if (axis.snapshot.ready)
        {
            ControlAxis(axis, config, yaw);
        }
    }
    else
    {
        axis.was_ready = false;
        axis.last_mode = GimbalMode::DISABLED;
    }
}

void PublishFeedback()
{
    if (++ctx.feedback_divider < 10U)
    {
        return;
    }
    ctx.feedback_divider = 0U;
    GimbalFeedback feedback{};
    if (ctx.ins_valid)
    {
        feedback.yaw_rad = Angle(ctx.config.yaw);
        feedback.pitch_rad = Angle(ctx.config.pitch);
        feedback.yaw_speed_rad_s = MotorSpeed(ctx.yaw, ctx.config.yaw);
        feedback.pitch_speed_rad_s = MotorSpeed(ctx.pitch, ctx.config.pitch);
    }
    feedback.ins_valid = ctx.ins_valid;
    feedback.yaw_ready = ctx.yaw.was_ready;
    feedback.pitch_ready = ctx.pitch.was_ready;
    feedback.enabled = (ctx.config.yaw.control_enabled || ctx.config.pitch.control_enabled) &&
                       (!ctx.config.yaw.control_enabled || ctx.yaw.was_ready) &&
                       (!ctx.config.pitch.control_enabled || ctx.pitch.was_ready);
    MessageCenter::Gimbal_Feedback_Topic.Publish(feedback);
}
} // namespace

bool Gimbal_Init(const Struct_Gimbal_Config& config)
{
    if (!AxisConfigValid(config.yaw) || !AxisConfigValid(config.pitch) ||
        !std::isfinite(config.pitch_min) || !std::isfinite(config.pitch_max) || config.pitch_min >= config.pitch_max ||
        (config.yaw.motor.bus == config.pitch.motor.bus &&
         (config.yaw.motor.id == config.pitch.motor.id || config.yaw.motor.feedback_id == config.pitch.motor.feedback_id)))
    {
        return false;
    }
    ctx.config = config;
    const bool yaw = InitAxis(ctx.yaw, config.yaw);
    const bool pitch = InitAxis(ctx.pitch, config.pitch);
    ctx.initialized = (!config.yaw.control_enabled || yaw) && (!config.pitch.control_enabled || pitch);
    return ctx.initialized;
}

Enum_Gimbal_Status Gimbal_GetStatus()
{
    if (!ctx.initialized)
    {
        return Gimbal_Status_CONFIG_ERROR;
    }
    if (ctx.command.mode == GimbalMode::DISABLED ||
        (!ctx.config.yaw.control_enabled && !ctx.config.pitch.control_enabled))
    {
        return Gimbal_Status_DISABLE;
    }
    if (!ctx.ins_valid || (ctx.config.yaw.control_enabled && ctx.yaw.snapshot.fault) ||
        (ctx.config.pitch.control_enabled && ctx.pitch.snapshot.fault))
    {
        return Gimbal_Status_FAULT;
    }
    return (!ctx.config.yaw.control_enabled || ctx.yaw.was_ready) &&
                   (!ctx.config.pitch.control_enabled || ctx.pitch.was_ready)
               ? Gimbal_Status_READY
               : Gimbal_Status_ENABLING;
}

Struct_Gimbal_Recenter_Diagnostic Gimbal_GetRecenterDiagnostics()
{
    return {ctx.yaw.snapshot.feedback.position, ctx.yaw.snapshot.feedback.velocity,
            ctx.pitch.snapshot.feedback.position, ctx.pitch.snapshot.feedback.velocity,
            Gimbal_AxisAngle(ctx.config.pitch, ctx.ins), Gimbal_AxisSpeed(ctx.config.pitch, ctx.ins),
            ctx.manual_unlocked, ctx.ins_valid};
}

void Gimbal_GetAxisDiagnostics(Struct_Gimbal_Axis_Diagnostic& yaw, Struct_Gimbal_Axis_Diagnostic& pitch)
{
    const auto yaw_diagnostics = ctx.yaw.motor.GetDiagnostics();
    const auto pitch_diagnostics = ctx.pitch.motor.GetDiagnostics();
    yaw = {ctx.yaw.registered, ctx.yaw.enable_requested, ctx.yaw.request_submitted,
           ctx.yaw.snapshot.online, ctx.yaw.snapshot.feedback.state, ctx.yaw.was_ready,
           yaw_diagnostics.feedback_count, yaw_diagnostics.feedback_gap_over_5ms_count,
           yaw_diagnostics.max_feedback_gap_us, yaw_diagnostics.last_feedback_gap_ms,
           yaw_diagnostics.feedback_state_change_count,
           yaw_diagnostics.offline_transition_count, yaw_diagnostics.last_offline_transition_ms,
           yaw_diagnostics.enable_request_count, yaw_diagnostics.disable_request_count,
           yaw_diagnostics.enable_submit_count,
           yaw_diagnostics.disable_submit_count};
    pitch = {ctx.pitch.registered, ctx.pitch.enable_requested, ctx.pitch.request_submitted,
             ctx.pitch.snapshot.online, ctx.pitch.snapshot.feedback.state, ctx.pitch.was_ready,
             pitch_diagnostics.feedback_count, pitch_diagnostics.feedback_gap_over_5ms_count,
             pitch_diagnostics.max_feedback_gap_us, pitch_diagnostics.last_feedback_gap_ms,
             pitch_diagnostics.feedback_state_change_count,
             pitch_diagnostics.offline_transition_count, pitch_diagnostics.last_offline_transition_ms,
             pitch_diagnostics.enable_request_count, pitch_diagnostics.disable_request_count,
             pitch_diagnostics.enable_submit_count,
             pitch_diagnostics.disable_submit_count};
}

void Gimbal_Update()
{
    auto& ins_topic = ctx.config.external_imu ? MessageCenter::Gimbal_INS_State_Topic : MessageCenter::INS_State_Topic;
    ctx.ins_valid = ins_topic.ReadFresh(ctx.ins, INS_MAX_AGE_US);
    const auto message = MessageCenter::Gimbal_Command_Topic.ReadWithMeta();
    ctx.command = message.valid ? message.data : GimbalCmd{};
    // IMU 暂时失效由 UpdateAxis 停止输出，不重开本次使能的回中流程。
    if (ctx.command.mode == GimbalMode::DISABLED || !ctx.initialized)
    {
        ctx.manual_unlocked = false;
    }
    else if (ctx.command.recenter_sequence != ctx.recenter_sequence)
    {
        // 重新使能或切换手动来源时，重新捕获Pitch回中目标并启动两轴回中。
        ctx.recenter_sequence = ctx.command.recenter_sequence;
        ctx.manual_unlocked = false;
        ctx.yaw.was_ready = false;
        ctx.pitch.was_ready = false;
    }
    // 视觉跟随或等待锁定均结束本次使能的回中，避免覆盖绝对角与保持目标。
    else if (!ctx.manual_unlocked && ctx.ins_valid &&
             (ctx.command.remote_rate_active || ctx.command.mode == GimbalMode::IMU ||
              ctx.command.mode == GimbalMode::LOCK))
    {
        ctx.manual_unlocked = true;
        ctx.yaw.was_ready = false;
        ctx.pitch.was_ready = false;
    }
    ctx.yaw.snapshot = ctx.yaw.motor.GetFeedbackSnapshot();
    ctx.pitch.snapshot = ctx.pitch.motor.GetFeedbackSnapshot();
    if (ctx.yaw.snapshot.online)
    {
        MessageCenter::Gimbal_Yaw_Motor_Position_Topic.Publish(
            {.angle_rad = ctx.yaw.snapshot.feedback.position});
    }
    UpdateAxis(ctx.yaw, ctx.config.yaw, true);
    const auto& pitch = ctx.pitch.snapshot;
    g_pitch_trace.flags = (ctx.ins_valid ? 1U : 0U) | (ctx.manual_unlocked ? 2U : 0U) |
                          (pitch.online ? 4U : 0U) | (pitch.ready ? 8U : 0U);
    g_pitch_trace.mode = static_cast<uint32_t>(ctx.command.mode);
    g_pitch_trace.motor_state = pitch.feedback.state;
    g_pitch_trace.motor_angle = pitch.feedback.position;
    g_pitch_trace.motor_speed = MotorSpeed(ctx.pitch, ctx.config.pitch);
    g_pitch_trace.motor_torque = pitch.feedback.torque;
    g_pitch_trace.imu_angle = Angle(ctx.config.pitch);
    g_pitch_trace.imu_speed = Gimbal_AxisSpeed(ctx.config.pitch, ctx.ins);
    g_pitch_trace.command_angle = ctx.command.pitch_angle_rad;
    g_pitch_trace.command_speed = ctx.command.pitch_speed_rad_s;
    g_pitch_trace.pitch_min = ctx.config.pitch_min;
    g_pitch_trace.pitch_max = ctx.config.pitch_max;
    g_pitch_trace.motor_target = 0.0f;
    g_pitch_trace.angle_error = 0.0f;
    g_pitch_trace.angle_torque = 0.0f;
    g_pitch_trace.speed_torque = 0.0f;
    g_pitch_trace.gravity_torque = 0.0f;
    g_pitch_trace.moving_friction_torque = 0.0f;
    g_pitch_trace.assist_torque = 0.0f;
    g_pitch_trace.command_torque = 0.0f;
    UpdateAxis(ctx.pitch, ctx.config.pitch, false);
    g_pitch_trace.target_angle = ctx.pitch.target_angle_rad;
    g_pitch_trace.target_speed = ctx.pitch.target_speed_rad_s;
    g_pitch_trace.cycle = g_pitch_trace.cycle + 1U;
    PublishFeedback();
}
