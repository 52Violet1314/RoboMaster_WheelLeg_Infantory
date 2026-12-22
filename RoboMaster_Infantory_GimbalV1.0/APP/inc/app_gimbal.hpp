#ifndef APP_GIMBAL_HPP
#define APP_GIMBAL_HPP

#include "app_gimbal_config.hpp"
#include "app_message_types.hpp"

#include <cstdint>

enum class GimbalStatus : uint8_t
{
    DISABLE = 0,
    ENABLING,
    READY,
    FAULT,
    CONFIG_ERROR,
};

struct MotorSnapshot
{
    bool Registered = false;
    bool Online = false;
    bool Ready = false;
    bool Fault = false;
    uint8_t State = 0U;
    float PositionRad = 0.0f;
    float VelocityRadS = 0.0f;
    float TorqueNm = 0.0f;
    float MosTemperatureC = 0.0f;
    float CoilTemperatureC = 0.0f;
    uint32_t FrameCount = 0U;
};

/** Motor abstraction used by the gimbal controller. */
class IGimbalMotor
{
public:
    virtual ~IGimbalMotor() = default;
    virtual bool Init(const GimbalMotorConfig &Config) = 0;
    virtual bool RequestEnabled(bool Enabled) = 0;
    virtual bool SetTorque(float TorqueNm) = 0;
    virtual MotorSnapshot GetSnapshot() = 0;
};

/**
 * Adapter for the legacy FDCAN1 DM pitch motor driver (Can_Motor.c).
 * It keeps the existing enable/timeout/bus-off recovery state machine while
 * exposing the torque-command interface expected by the 2027 LQR controller.
 */
class LegacyPitchMotor : public IGimbalMotor
{
public:
    bool Init(const GimbalMotorConfig &Config) override;
    bool RequestEnabled(bool Enabled) override;
    bool SetTorque(float TorqueNm) override;
    MotorSnapshot GetSnapshot() override;

private:
    bool Initialized_ = false;
    uint32_t LastZeroTickMs_ = 0U;
};

struct GimbalAxisDiagnostic
{
    bool Registered = false;
    bool Requested = false;
    bool Submitted = false;
    bool Online = false;
    uint8_t State = 0U;
    bool Ready = false;
    uint32_t FeedbackCount = 0U;
};

struct GimbalRecenterDiagnostic
{
    float YawPositionRad = 0.0f;
    float YawVelocityRadS = 0.0f;
    float PitchPositionRad = 0.0f;
    float PitchVelocityRadS = 0.0f;
    float ImuPitchRad = 0.0f;
    float ImuPitchVelocityRadS = 0.0f;
    bool ManualUnlocked = false;
    bool InsValid = false;
};

/** Live-watch trace of the pitch axis (SI units). */
struct Struct_Gimbal_Pitch_Trace
{
    uint32_t Cycle;
    uint32_t Mode;
    uint32_t Flags;
    uint32_t MotorState;
    float MotorAngle;
    float MotorSpeed;
    float MotorTorque;
    float ImuAngle;
    float ImuSpeed;
    float CommandAngle;
    float CommandSpeed;
    float TargetAngle;
    float TargetSpeed;
    float MotorTarget;
    float AngleError;
    float PitchMin;
    float PitchMax;
    float AngleTorque;
    float SpeedTorque;
    float GravityTorque;
    float MovingFrictionTorque;
    float AssistTorque;
    float CommandTorque;
};

extern "C" volatile Struct_Gimbal_Pitch_Trace GPitchTrace;

/** Dual-axis gimbal LQR controller ported from the 2027 Gimbal application. */
class GimbalController
{
public:
    bool Init(const GimbalConfig &Config = Gimbal_Default_Config());

    /**
     * Run the 1 kHz control cycle.
     * @param ins latest attitude sample from the IMU task
     * @param ins_timestamp_us TIM7 timestamp of the sample (microseconds)
     * @param ins_sample_valid true once at least one valid IMU frame was received
     * @param command latest arbitrated gimbal command
     */
    void Update(const INS_State &Ins, uint32_t InsTimestampUs,
                bool InsSampleValid, const GimbalCmd &Command);

    GimbalStatus GetStatus() const;
    GimbalFeedback GetFeedback() const;
    const GimbalConfig &Config() const { return Config_; }
    bool IsManualUnlocked() const { return ManualUnlocked_; }
    void GetAxisDiagnostics(GimbalAxisDiagnostic &Yaw,
                            GimbalAxisDiagnostic &Pitch) const;
    GimbalRecenterDiagnostic GetRecenterDiagnostics() const;

private:
    struct Axis
    {
        IGimbalMotor *Motor = nullptr;
        MotorSnapshot Snapshot{};
        bool Registered = false;
        bool EnableRequested = false;
        bool RequestSubmitted = false;
        bool WasReady = false;
        GimbalMode LastMode = GimbalMode::DISABLED;
        float TargetAngleRad = 0.0f;
        float TargetSpeedRadS = 0.0f;
    };

    static float Clamp(float Value, float Minimum, float Maximum);
    bool AxisConfigValid(const GimbalAxisConfig &Config) const;
    float Angle(const GimbalAxisConfig &Config) const;
    static float MotorSpeed(const Axis &AxisRef, const GimbalAxisConfig &Config);
    bool InitAxis(Axis &AxisRef, const GimbalAxisConfig &Config);
    void UpdateTarget(Axis &AxisRef, float MeasuredAngle, float Angle,
                      float Speed, bool Yaw);
    void ControlAxis(Axis &AxisRef, const GimbalAxisConfig &Config, bool Yaw);
    void UpdateAxis(Axis &AxisRef, const GimbalAxisConfig &Config, bool Yaw);
    void PublishFeedback();

    GimbalConfig Config_{};
    Axis Yaw_{};
    Axis Pitch_{};
    LegacyPitchMotor PitchMotor_{};
    INS_State Ins_{};
    GimbalCmd Command_{};
    GimbalFeedback Feedback_{};
    bool Initialized_ = false;
    bool InsValid_ = false;
    bool ManualUnlocked_ = false;
    uint32_t RecenterSequence_ = 0U;
    float PitchRecenterAngleRad_ = 0.0f;
    uint8_t FeedbackDivider_ = 0U;
};

#endif
