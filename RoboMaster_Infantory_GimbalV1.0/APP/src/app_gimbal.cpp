#include "app_gimbal.hpp"

#include "Can_Motor.h"
#include "tim.h"

#include "app_math.hpp"

extern "C" { volatile Struct_Gimbal_Pitch_Trace GPitchTrace{}; }

namespace
{
constexpr uint32_t INS_MAX_AGE_US = 20000U; // 20 ms attitude freshness confirmed by user
constexpr float CONTROL_PERIOD_S = 0.001f;
constexpr float TWO_PI = 6.283185307179586f;
constexpr float STATIC_FRICTION_RANGE_RAD = 0.05235987755982989f; // 3 degrees
constexpr float PITCH_LIMIT_SLOWDOWN_RAD = 0.05235987756f;        // 3 degrees
constexpr float PITCH_FRICTION_START_RAD_S = 0.04f;
constexpr float PITCH_FRICTION_FULL_RAD_S = 0.30f;
} // namespace

// ---------------------------------------------------------------------------
// Legacy pitch motor adapter
// ---------------------------------------------------------------------------
bool LegacyPitchMotor::Init(const GimbalMotorConfig &Config)
{
    // Can_Motor_Init() has already started FDCAN1 before Gimbal_Init().
    Initialized_ = (Config.Bus == &hfdcan1) &&
                   (Config.Id == DM_MOTOR_PITCH_ID) &&
                   (Config.FeedbackId == DM_MOTOR_PITCH_FB_ID);
    LastZeroTickMs_ = 0U;
    return Initialized_;
}

bool LegacyPitchMotor::RequestEnabled(bool Enabled)
{
    if (!Initialized_)
    {
        return false;
    }
    if (Enabled)
    {
        // The legacy driver performs enable/recovery autonomously.
        return true;
    }
    const uint32_t Now = HAL_GetTick();
    if ((uint32_t)(Now - LastZeroTickMs_) >= 3U)
    {
        LastZeroTickMs_ = Now;
        if (Can_Motor_IsPitchCommandReady() != 0U)
        {
            (void)Can_Motor_PitchMIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        return true;
    }
    return false;
}

bool LegacyPitchMotor::SetTorque(float TorqueNm)
{
    if (!Initialized_ || (Can_Motor_IsPitchCommandReady() == 0U) ||
        !AppMath::IsFinite(TorqueNm))
    {
        return false;
    }
    return Can_Motor_PitchMIT(0.0f, 0.0f, 0.0f, 0.0f, TorqueNm) == 0U;
}

MotorSnapshot LegacyPitchMotor::GetSnapshot()
{
    MotorSnapshot Snapshot{};
    Snapshot.Registered = Initialized_;
    if (!Initialized_)
    {
        return Snapshot;
    }
    DM_Motor_Feedback_t Feedback{};
    const uint8_t HasFeedback = Can_Motor_GetPitchFeedback(&Feedback) == 0U ? 1U : 0U;
    const uint32_t Health = Can_Motor_GetHealthFlags();
    const Can_Motor_Link_State_t Link = Can_Motor_GetLinkState();
    Snapshot.Online = (Link == CAN_MOTOR_LINK_ONLINE) && (HasFeedback != 0U);
    Snapshot.Ready = Can_Motor_IsPitchCommandReady() != 0U;
    Snapshot.Fault = (Health & (CAN_MOTOR_HEALTH_PITCH_TIMEOUT |
                                CAN_MOTOR_HEALTH_PITCH_DRIVER_FAULT |
                                CAN_MOTOR_HEALTH_PITCH_DATA_FAULT |
                                CAN_MOTOR_HEALTH_BUS_OFF)) != 0U;
    Snapshot.State = Feedback.driver_status;
    Snapshot.PositionRad = Feedback.position_rad;
    Snapshot.VelocityRadS = Feedback.velocity_rad_s;
    Snapshot.TorqueNm = Feedback.torque_nm;
    Snapshot.MosTemperatureC = Feedback.mos_temperature_c;
    Snapshot.CoilTemperatureC = Feedback.coil_temperature_c;
    Snapshot.FrameCount = Feedback.frame_count;
    return Snapshot;
}

// ---------------------------------------------------------------------------
// GimbalController
// ---------------------------------------------------------------------------
float GimbalController::Clamp(float Value, float Minimum, float Maximum)
{
    return Value < Minimum ? Minimum : (Value > Maximum ? Maximum : Value);
}

bool GimbalController::AxisConfigValid(const GimbalAxisConfig &Config) const
{
    if (!Config.ControlEnabled)
    {
        return true;
    }
    const float Nonnegative[] = {Config.KAngle, Config.KSpeed,
                                 Config.MovingFriction, Config.StaticFriction};
    for (float Value : Nonnegative)
    {
        if (!AppMath::IsFinite(Value) || Value < 0.0f)
        {
            return false;
        }
    }
    return Config.Motor.Bus != nullptr &&
           Config.AngleAxis <= GimbalAngleAxis::Yaw &&
           Config.GyroAxis <= GimbalGyroAxis::Z &&
           (Config.AngleSign == 1.0f || Config.AngleSign == -1.0f) &&
           (Config.GyroSign == 1.0f || Config.GyroSign == -1.0f) &&
           (Config.TorqueSign == 1.0f || Config.TorqueSign == -1.0f) &&
           AppMath::IsFinite(Config.MotorPerAxis) && Config.MotorPerAxis != 0.0f &&
           AppMath::IsFinite(Config.GravityConstant) && AppMath::IsFinite(Config.GravityLinear) &&
           AppMath::IsFinite(Config.TorqueLimit) && Config.TorqueLimit > 0.0f &&
           Config.TorqueLimit <= Config.Motor.TorqueMax;
}

float GimbalController::Angle(const GimbalAxisConfig &Config) const
{
    return Gimbal_AxisAngle(Config, Ins_);
}

float GimbalController::MotorSpeed(const Axis &AxisRef, const GimbalAxisConfig &Config)
{
    return AxisRef.Snapshot.VelocityRadS / Config.MotorPerAxis;
}

bool GimbalController::InitAxis(Axis &AxisRef, const GimbalAxisConfig &Config)
{
    if (!Config.ControlEnabled)
    {
        AxisRef.Registered = false;
        AxisRef.Motor = nullptr;
        return true;
    }
    if (AxisRef.Motor == nullptr)
    {
        return false;
    }
    AxisRef.Registered = AxisRef.Motor->Init(Config.Motor);
    return AxisRef.Registered;
}

void GimbalController::UpdateTarget(Axis &AxisRef, float MeasuredAngle, float Angle,
                                    float Speed, bool Yaw)
{
    if (!AxisRef.Snapshot.Ready || !AxisRef.WasReady ||
        (Command_.Mode == GimbalMode::LOCK && AxisRef.LastMode != GimbalMode::LOCK))
    {
        AxisRef.TargetAngleRad = MeasuredAngle;
        AxisRef.TargetSpeedRadS = 0.0f;
    }
    else if (Command_.Mode == GimbalMode::RATE)
    {
        if (Yaw && ManualUnlocked_)
        {
            if (Speed != 0.0f || AxisRef.TargetSpeedRadS != 0.0f ||
                AxisRef.LastMode != GimbalMode::RATE)
            {
                AxisRef.TargetAngleRad = AppMath::Remainder(MeasuredAngle, TWO_PI);
            }
        }
        else
        {
            if (AxisRef.LastMode == GimbalMode::IMU)
            {
                AxisRef.TargetAngleRad = MeasuredAngle;
            }
            AxisRef.TargetAngleRad += Speed * CONTROL_PERIOD_S;
            if (Yaw)
            {
                AxisRef.TargetAngleRad = AppMath::Remainder(AxisRef.TargetAngleRad, TWO_PI);
            }
        }
        AxisRef.TargetSpeedRadS = Speed;
    }
    if (AxisRef.Snapshot.Ready && Command_.Mode == GimbalMode::IMU)
    {
        AxisRef.TargetAngleRad = Angle;
        AxisRef.TargetSpeedRadS = Speed;
    }
    AxisRef.WasReady = AxisRef.Snapshot.Ready;
    AxisRef.LastMode = Command_.Mode;
}

void GimbalController::ControlAxis(Axis &AxisRef, const GimbalAxisConfig &Config, bool Yaw)
{
    const float MeasuredAngle = Angle(Config);
    float Error = (Yaw && !ManualUnlocked_)
                      ? -AxisRef.Snapshot.PositionRad / Config.MotorPerAxis
                      : AxisRef.TargetAngleRad - MeasuredAngle;
    if (Yaw)
    {
        Error = AppMath::Remainder(Error, TWO_PI);
    }
    else
    {
        // Limit the desired attitude itself (IMU frame) so an arbitrary motor
        // zero offset on the legacy mechanism cannot defeat the pitch stop.
        const float LimitedAngle = Clamp(AxisRef.TargetAngleRad,
                                          Config_.PitchMin, Config_.PitchMax);
        if (LimitedAngle != AxisRef.TargetAngleRad)
        {
            AxisRef.TargetAngleRad = LimitedAngle;
        }
        Error = AxisRef.TargetAngleRad - MeasuredAngle;
        const float ReferenceSpeed = AxisRef.TargetSpeedRadS;
        if ((AxisRef.TargetAngleRad >= Config_.PitchMax && ReferenceSpeed > 0.0f) ||
            (AxisRef.TargetAngleRad <= Config_.PitchMin && ReferenceSpeed < 0.0f))
        {
            AxisRef.TargetSpeedRadS = 0.0f;
        }
    }
    float MotorTarget = AxisRef.Snapshot.PositionRad + Config.MotorPerAxis * Error;
    const float MotorReferenceSpeed = Config.MotorPerAxis * AxisRef.TargetSpeedRadS;
    const float Direction = MotorReferenceSpeed > 0.0f
                                ? 1.0f
                                : (MotorReferenceSpeed < 0.0f ? -1.0f : 0.0f);
    const float MeasuredSpeed = Gimbal_AxisSpeed(Config, Ins_);
    float AngleEffort = Config.KAngle * Error;
    if (Yaw && ManualUnlocked_ && Command_.Mode == GimbalMode::RATE &&
        AxisRef.TargetSpeedRadS != 0.0f)
    {
        AngleEffort = 0.0f;
    }
    const float SpeedEffort = Config.KSpeed * (AxisRef.TargetSpeedRadS - MeasuredSpeed);
    const float FeedbackTorque = Config.TorqueSign * (AngleEffort + SpeedEffort);
    const float StaticFriction = (!Yaw && AxisRef.TargetSpeedRadS == 0.0f)
                                      ? Config.TorqueSign * Config.StaticFriction *
                                            Clamp(Error / STATIC_FRICTION_RANGE_RAD, -1.0f, 1.0f)
                                      : 0.0f;
    const float GravityTorque = Config.GravityConstant + Config.GravityLinear * MotorTarget;
    float MovingFrictionTorque = Config.MovingFriction * Direction;
    if (!Yaw)
    {
        const float ReferenceSpeed = AppMath::Abs(AxisRef.TargetSpeedRadS);
        const float FrictionScale =
            (ReferenceSpeed - PITCH_FRICTION_START_RAD_S) /
            (PITCH_FRICTION_FULL_RAD_S - PITCH_FRICTION_START_RAD_S);
        MovingFrictionTorque *= Clamp(FrictionScale, 0.0f, 1.0f);
    }
    const float Feedforward = GravityTorque + MovingFrictionTorque;
    const float Torque = Clamp(FeedbackTorque + Feedforward + StaticFriction,
                               -Config.TorqueLimit, Config.TorqueLimit);
    const bool Submitted = (AxisRef.Motor != nullptr) && AxisRef.Motor->SetTorque(Torque);
    if (!Yaw)
    {
        GPitchTrace.Flags = GPitchTrace.Flags | (0x10U) | (Submitted ? 0x20U : 0U);
        GPitchTrace.MotorTarget = MotorTarget;
        GPitchTrace.AngleError = Error;
        GPitchTrace.AngleTorque = Config.TorqueSign * AngleEffort;
        GPitchTrace.SpeedTorque = Config.TorqueSign * SpeedEffort;
        GPitchTrace.GravityTorque = GravityTorque;
        GPitchTrace.MovingFrictionTorque = MovingFrictionTorque;
        GPitchTrace.AssistTorque = StaticFriction;
        GPitchTrace.CommandTorque = Torque;
    }
}

void GimbalController::UpdateAxis(Axis &AxisRef, const GimbalAxisConfig &Config, bool Yaw)
{
    const bool Enabled = Initialized_ && Config.ControlEnabled && InsValid_ &&
                         (Command_.Mode != GimbalMode::DISABLED);
    AxisRef.EnableRequested = AxisRef.Registered && Enabled;
    AxisRef.RequestSubmitted =
        AxisRef.Registered && (AxisRef.Motor != nullptr) && AxisRef.Motor->RequestEnabled(Enabled);
    if (Enabled)
    {
        float Speed = Yaw ? Command_.YawSpeedRadS : Command_.PitchSpeedRadS;
        const float MeasuredAngle = Angle(Config);
        if (!Yaw && Speed != 0.0f)
        {
            const bool TowardUpperLimit = Speed > 0.0f;
            float Distance = TowardUpperLimit
                                 ? Config_.PitchMax - MeasuredAngle
                                 : MeasuredAngle - Config_.PitchMin;
            if (ManualUnlocked_ && AxisRef.WasReady && Command_.Mode == GimbalMode::RATE &&
                AxisRef.LastMode == GimbalMode::RATE)
            {
                const float TargetDistance =
                    TowardUpperLimit ? Config_.PitchMax - AxisRef.TargetAngleRad
                                       : AxisRef.TargetAngleRad - Config_.PitchMin;
                Distance = AppMath::Min(Distance, TargetDistance);
            }
            Speed *= Clamp(Distance / PITCH_LIMIT_SLOWDOWN_RAD, 0.0f, 1.0f);
        }
        if (!Yaw && !ManualUnlocked_ && AxisRef.Snapshot.Ready && !AxisRef.WasReady)
        {
            PitchRecenterAngleRad_ =
                MeasuredAngle - AxisRef.Snapshot.PositionRad / Config.MotorPerAxis;
        }
        UpdateTarget(AxisRef, MeasuredAngle,
                     Yaw ? Command_.YawAngleRad : Command_.PitchAngleRad,
                     Speed, Yaw);
        if (!ManualUnlocked_)
        {
            AxisRef.TargetSpeedRadS = 0.0f;
            if (!Yaw)
            {
                AxisRef.TargetAngleRad = PitchRecenterAngleRad_;
            }
        }
        if (AxisRef.Snapshot.Ready)
        {
            ControlAxis(AxisRef, Config, Yaw);
        }
    }
    else
    {
        AxisRef.WasReady = false;
        AxisRef.LastMode = GimbalMode::DISABLED;
    }
}

void GimbalController::PublishFeedback()
{
    if (++FeedbackDivider_ < 10U)
    {
        return;
    }
    FeedbackDivider_ = 0U;
    GimbalFeedback Feedback{};
    if (InsValid_)
    {
        if (Config_.Yaw.ControlEnabled)
        {
            Feedback.YawRad = Angle(Config_.Yaw);
            Feedback.YawSpeedRadS = MotorSpeed(Yaw_, Config_.Yaw);
        }
        else
        {
            // No Yaw motor: publish IMU yaw so vision feedback remains meaningful.
            Feedback.YawRad = Angle(Config_.Yaw);
            Feedback.YawSpeedRadS = Gimbal_AxisSpeed(Config_.Yaw, Ins_);
        }
        Feedback.PitchRad = Angle(Config_.Pitch);
        Feedback.PitchSpeedRadS = MotorSpeed(Pitch_, Config_.Pitch);
    }
    Feedback.InsValid = InsValid_;
    Feedback.YawReady = Config_.Yaw.ControlEnabled ? Yaw_.WasReady : true;
    Feedback.PitchReady = Config_.Pitch.ControlEnabled ? Pitch_.WasReady : true;
    Feedback.Enabled =
        (Config_.Yaw.ControlEnabled || Config_.Pitch.ControlEnabled) &&
        (!Config_.Yaw.ControlEnabled || Yaw_.WasReady) &&
        (!Config_.Pitch.ControlEnabled || Pitch_.WasReady);
    Feedback_ = Feedback;
}

bool GimbalController::Init(const GimbalConfig &Config)
{
    if (!AxisConfigValid(Config.Yaw) || !AxisConfigValid(Config.Pitch) ||
        !AppMath::IsFinite(Config.PitchMin) || !AppMath::IsFinite(Config.PitchMax) ||
        Config.PitchMin >= Config.PitchMax ||
        (Config.Yaw.ControlEnabled && Config.Pitch.ControlEnabled &&
         Config.Yaw.Motor.Bus == Config.Pitch.Motor.Bus &&
         (Config.Yaw.Motor.Id == Config.Pitch.Motor.Id ||
          Config.Yaw.Motor.FeedbackId == Config.Pitch.Motor.FeedbackId)))
    {
        Initialized_ = false;
        return false;
    }
    // this board has no Yaw motor adapter yet; reject an accidentally enabled Yaw axis.
    if (Config.Yaw.ControlEnabled)
    {
        Initialized_ = false;
        return false;
    }
    Config_ = Config;
    Yaw_ = {};
    Pitch_ = {};
    Pitch_.Motor = &PitchMotor_;
    const bool PitchOk = InitAxis(Pitch_, Config.Pitch);
    Initialized_ = PitchOk;
    InsValid_ = false;
    ManualUnlocked_ = false;
    RecenterSequence_ = 0U;
    PitchRecenterAngleRad_ = 0.0f;
    FeedbackDivider_ = 0U;
    Feedback_ = {};
    Command_ = {};
    Ins_ = {};
    return Initialized_;
}

GimbalStatus GimbalController::GetStatus() const
{
    if (!Initialized_)
    {
        return GimbalStatus::CONFIG_ERROR;
    }
    if (Command_.Mode == GimbalMode::DISABLED ||
        (!Config_.Yaw.ControlEnabled && !Config_.Pitch.ControlEnabled))
    {
        return GimbalStatus::DISABLE;
    }
    if (!InsValid_ ||
        (Config_.Yaw.ControlEnabled && Yaw_.Snapshot.Fault) ||
        (Config_.Pitch.ControlEnabled && Pitch_.Snapshot.Fault))
    {
        return GimbalStatus::FAULT;
    }
    return (!Config_.Yaw.ControlEnabled || Yaw_.WasReady) &&
                   (!Config_.Pitch.ControlEnabled || Pitch_.WasReady)
               ? GimbalStatus::READY
               : GimbalStatus::ENABLING;
}

GimbalFeedback GimbalController::GetFeedback() const
{
    return Feedback_;
}

void GimbalController::GetAxisDiagnostics(GimbalAxisDiagnostic &YawOut,
                                          GimbalAxisDiagnostic &PitchOut) const
{
    YawOut = {Yaw_.Registered, Yaw_.EnableRequested, Yaw_.RequestSubmitted,
               Yaw_.Snapshot.Online, Yaw_.Snapshot.State, Yaw_.WasReady,
               Yaw_.Snapshot.FrameCount};
    PitchOut = {Pitch_.Registered, Pitch_.EnableRequested, Pitch_.RequestSubmitted,
                 Pitch_.Snapshot.Online, Pitch_.Snapshot.State, Pitch_.WasReady,
                 Pitch_.Snapshot.FrameCount};
}

GimbalRecenterDiagnostic GimbalController::GetRecenterDiagnostics() const
{
    return {Yaw_.Snapshot.PositionRad, Yaw_.Snapshot.VelocityRadS,
            Pitch_.Snapshot.PositionRad, Pitch_.Snapshot.VelocityRadS,
            Gimbal_AxisAngle(Config_.Pitch, Ins_),
            Gimbal_AxisSpeed(Config_.Pitch, Ins_),
            ManualUnlocked_, InsValid_};
}

void GimbalController::Update(const INS_State &Ins, uint32_t InsTimestampUs,
                              bool InsSampleValid, const GimbalCmd &Command)
{
    const uint32_t NowUs = TIM7_GetTimestampUs();
    const uint32_t AgeUs = NowUs - InsTimestampUs;
    InsValid_ = Initialized_ && InsSampleValid &&
                 (AgeUs <= INS_MAX_AGE_US);
    if (InsValid_)
    {
        Ins_ = Ins;
    }

    Command_ = Command;
    if (Command_.Mode == GimbalMode::DISABLED || !Initialized_)
    {
        ManualUnlocked_ = false;
    }
    else if (Command_.RecenterSequence != RecenterSequence_)
    {
        RecenterSequence_ = Command_.RecenterSequence;
        ManualUnlocked_ = false;
        Yaw_.WasReady = false;
        Pitch_.WasReady = false;
    }
    else if (!ManualUnlocked_ && InsValid_ &&
             (Command_.RemoteRateActive || Command_.Mode == GimbalMode::IMU ||
              Command_.Mode == GimbalMode::LOCK))
    {
        ManualUnlocked_ = true;
        Yaw_.WasReady = false;
        Pitch_.WasReady = false;
    }

    if (Pitch_.Motor != nullptr)
    {
        Pitch_.Snapshot = Pitch_.Motor->GetSnapshot();
    }
    if (Yaw_.Motor != nullptr)
    {
        Yaw_.Snapshot = Yaw_.Motor->GetSnapshot();
    }
    if (Yaw_.Snapshot.Online)
    {
        // Future Yaw motor position can be published to the transport layer here.
    }

    UpdateAxis(Yaw_, Config_.Yaw, true);
    const MotorSnapshot &Pitch = Pitch_.Snapshot;
    GPitchTrace.Flags = (InsValid_ ? 1U : 0U) |
                          (ManualUnlocked_ ? 2U : 0U) |
                          (Pitch.Online ? 4U : 0U) |
                          (Pitch.Ready ? 8U : 0U);
    GPitchTrace.Mode = static_cast<uint32_t>(Command_.Mode);
    GPitchTrace.MotorState = Pitch.State;
    GPitchTrace.MotorAngle = Pitch.PositionRad;
    GPitchTrace.MotorSpeed = MotorSpeed(Pitch_, Config_.Pitch);
    GPitchTrace.MotorTorque = Pitch.TorqueNm;
    GPitchTrace.ImuAngle = Angle(Config_.Pitch);
    GPitchTrace.ImuSpeed = Gimbal_AxisSpeed(Config_.Pitch, Ins_);
    GPitchTrace.CommandAngle = Command_.PitchAngleRad;
    GPitchTrace.CommandSpeed = Command_.PitchSpeedRadS;
    GPitchTrace.PitchMin = Config_.PitchMin;
    GPitchTrace.PitchMax = Config_.PitchMax;
    GPitchTrace.MotorTarget = 0.0f;
    GPitchTrace.AngleError = 0.0f;
    GPitchTrace.AngleTorque = 0.0f;
    GPitchTrace.SpeedTorque = 0.0f;
    GPitchTrace.GravityTorque = 0.0f;
    GPitchTrace.MovingFrictionTorque = 0.0f;
    GPitchTrace.AssistTorque = 0.0f;
    GPitchTrace.CommandTorque = 0.0f;
    UpdateAxis(Pitch_, Config_.Pitch, false);
    GPitchTrace.TargetAngle = Pitch_.TargetAngleRad;
    GPitchTrace.TargetSpeed = Pitch_.TargetSpeedRadS;
    GPitchTrace.Cycle = GPitchTrace.Cycle + 1U;
    PublishFeedback();
}
