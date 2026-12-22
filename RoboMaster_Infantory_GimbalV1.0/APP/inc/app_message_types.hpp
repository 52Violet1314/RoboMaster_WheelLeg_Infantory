#ifndef APP_MESSAGE_TYPES_HPP
#define APP_MESSAGE_TYPES_HPP

#include <cstdint>

enum class GimbalMode : uint8_t
{
    DISABLED = 0,
    IMU,
    LOCK,
    RATE,
};

enum class ShootMode : uint8_t
{
    OFF = 0,
    ON,
};

enum class FrictionMode : uint8_t
{
    OFF = 0,
    ON,
};

enum class LoaderMode : uint8_t
{
    STOP = 0,
    REVERSE,
    BURST,
};

enum class ShootEventType : uint8_t
{
    ShootSingle = 0,
    ShootTriple,
};

struct ShootEvent
{
    ShootEventType Type = ShootEventType::ShootSingle;
};

enum class ChassisMode : uint8_t
{
    ZERO_FORCE = 0,
    NO_FOLLOW,
    FOLLOW_GIMBAL_YAW,
    ROTATE,
};

/** SI attitude of the gimbal IMU (rad, rad/s). */
struct INS_State
{
    float YawRad = 0.0f;
    float PitchRad = 0.0f;
    float RollRad = 0.0f;
    float GyroXRadS = 0.0f;
    float GyroYRadS = 0.0f;
    float GyroZRadS = 0.0f;
};

struct GimbalCmd
{
    float YawAngleRad = 0.0f;
    float PitchAngleRad = 0.0f;
    float YawSpeedRadS = 0.0f;
    float PitchSpeedRadS = 0.0f;
    GimbalMode Mode = GimbalMode::DISABLED;
    bool RemoteRateActive = false;
    uint32_t RecenterSequence = 0U;
};

struct GimbalFeedback
{
    float YawRad = 0.0f;
    float PitchRad = 0.0f;
    float YawSpeedRadS = 0.0f;
    float PitchSpeedRadS = 0.0f;
    bool InsValid = false;
    bool Enabled = false;
    bool YawReady = false;
    bool PitchReady = false;
};

struct ChassisCmd
{
    float VelocityXMS = 0.0f;
    float VelocityYMS = 0.0f;
    float AngularVelocityRadS = 0.0f;
    ChassisMode Mode = ChassisMode::ZERO_FORCE;
};

struct ChassisFeedback
{
    float VelocityXMS = 0.0f;
    float VelocityYMS = 0.0f;
    float AngularVelocityRadS = 0.0f;
    bool Enabled = false;
    bool Online = false;
};

struct ShootCmd
{
    float FrictionSpeedRadS = 0.0f;
    float LoaderSpeedRadS = 0.0f;
    float ShootRateHz = 0.0f;
    ShootMode ShootModeCmd = ShootMode::OFF;
    FrictionMode FrictionModeCmd = FrictionMode::OFF;
    LoaderMode LoaderModeCmd = LoaderMode::STOP;
};

struct ShootFeedback
{
    float FrictionLeftSpeedRadS = 0.0f;
    float FrictionRightSpeedRadS = 0.0f;
    float LoaderAngleRad = 0.0f;
    float LoaderSpeedRadS = 0.0f;
    bool LoaderReady = false;
    bool LoaderTargetFault = false;
    bool LoaderCommandSubmitted = false;
    bool Enabled = false;
    bool Online = false;
};

struct GimbalRateInput
{
    float YawSpeedRadS = 0.0f;
    float PitchSpeedRadS = 0.0f;
    bool Enabled = false;
    bool AutoaimRequested = false;
    bool FrictionRequested = false;
};

struct GimbalYawState
{
    float YawRad = 0.0f;
    float YawSpeedRadS = 0.0f;
};

#endif
