#ifndef APP_GIMBAL_CONFIG_HPP
#define APP_GIMBAL_CONFIG_HPP

#include "app_message_types.hpp"
#include "fdcan.h"

enum class GimbalGyroAxis : uint8_t { X = 0, Y = 1, Z = 2 };
enum class GimbalAngleAxis : uint8_t { Roll = 0, Pitch = 1, Yaw = 2 };

struct GimbalMotorConfig
{
    FDCAN_HandleTypeDef *Bus = nullptr;
    uint8_t Id = 0x03U;
    uint16_t FeedbackId = 0x13U;
    bool Reverse = false;
    float PositionMax = 12.5f; // protocol range rad, rad/s, N.m
    float VelocityMax = 30.0f;
    float TorqueMax = 10.0f;
};

/** LQR + feed-forward parameters for one gimbal axis. */
struct GimbalAxisConfig
{
    GimbalMotorConfig Motor{};
    bool ControlEnabled = false;
    GimbalAngleAxis AngleAxis = GimbalAngleAxis::Yaw;
    GimbalGyroAxis GyroAxis = GimbalGyroAxis::Z;
    float AngleSign = 1.0f;
    float GyroSign = 1.0f;
    float TorqueSign = 1.0f;
    float MotorPerAxis = 1.0f;
    float KAngle = 0.0f;          // N.m/rad
    float KSpeed = 0.0f;          // N.m.s/rad
    float GravityConstant = 0.0f; // N.m
    float GravityLinear = 0.0f;   // N.m/rad
    float MovingFriction = 0.0f;  // N.m
    float StaticFriction = 0.0f;  // N.m
    float TorqueLimit = 3.0f;     // N.m
};

struct GimbalConfig
{
    GimbalAxisConfig Yaw{};
    GimbalAxisConfig Pitch{};
    bool ExternalImu = true;
    float PitchMin = -0.25f; // GimbalV1.0 mechanical range rad
    float PitchMax = 0.40f;
};

inline float Gimbal_AxisAngle(const GimbalAxisConfig &Config, const INS_State &State)
{
    const float Values[] = {State.RollRad, State.PitchRad, State.YawRad};
    return Config.AngleSign * Values[static_cast<unsigned>(Config.AngleAxis)];
}

inline float Gimbal_AxisSpeed(const GimbalAxisConfig &Config, const INS_State &State)
{
    const float Values[] = {State.GyroXRadS, State.GyroYRadS, State.GyroZRadS};
    return Config.GyroSign * Values[static_cast<unsigned>(Config.GyroAxis)];
}

/**
 * default configuration for the GimbalV1.0 board:
 * - Pitch: DM-J4310 on FDCAN1, id 0x03 / feedback 0x13, external HI14 (UART7).
 * - Yaw: disabled (no Yaw motor on this board); configuration kept for later hardware.
 * Gains are the 2027 LQR bench values; signs and torque limit must be validated
 * on the real mechanism, so the initial torque limit is intentionally conservative.
 */
inline GimbalConfig Gimbal_Default_Config()
{
    GimbalConfig Config;
    Config.ExternalImu = true;

    Config.Yaw.Motor.Bus = &hfdcan2;
    Config.Yaw.Motor.Id = 0x61U;
    Config.Yaw.Motor.FeedbackId = 0x71U;
    Config.Yaw.Motor.PositionMax = 3.14159f;
    Config.Yaw.Motor.VelocityMax = 30.0f;
    Config.Yaw.Motor.TorqueMax = 25.0f;
    Config.Yaw.ControlEnabled = false;
    Config.Yaw.AngleAxis = GimbalAngleAxis::Yaw;
    Config.Yaw.GyroAxis = GimbalGyroAxis::Z;
    Config.Yaw.KAngle = 20.1618111699f;
    Config.Yaw.KSpeed = 0.8091097432f;
    Config.Yaw.MovingFriction = 0.18005f;
    Config.Yaw.TorqueLimit = 3.0f;

    Config.Pitch.Motor.Bus = &hfdcan1;
    Config.Pitch.Motor.Id = 0x03U;
    Config.Pitch.Motor.FeedbackId = 0x13U;
    Config.Pitch.Motor.PositionMax = 12.5f;
    Config.Pitch.Motor.VelocityMax = 30.0f;
    Config.Pitch.Motor.TorqueMax = 10.0f;
    Config.Pitch.ControlEnabled = true;
    Config.Pitch.AngleAxis = GimbalAngleAxis::Pitch;
    Config.Pitch.GyroAxis = GimbalGyroAxis::X;
    Config.Pitch.AngleSign = -1.0f;
    Config.Pitch.GyroSign = -1.0f;
    Config.Pitch.KAngle = 5.572786450f;
    Config.Pitch.KSpeed = 0.488656503f;
    Config.Pitch.MovingFriction = 0.19388f;
    Config.Pitch.GravityConstant = 0.210217638139f;
    Config.Pitch.GravityLinear = -0.714052927197f;
    Config.Pitch.StaticFriction = 0.15f;
    Config.Pitch.TorqueLimit = 3.0f;

    Config.PitchMin = -0.25f;
    Config.PitchMax = 0.40f;
    return Config;
}

#endif
