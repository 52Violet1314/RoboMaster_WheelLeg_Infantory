#include "app_debug.hpp"

#include "Log.h"
#include "main.h"

#include "app_math.hpp"
#include <cstdio>
#include <cstring>

namespace
{
int Milli(float Value)
{
    if (!AppMath::IsFinite(Value))
    {
        return 0;
    }
    return (int)AppMath::RoundToInt(Value * 1000.0f);
}
} // namespace

namespace
{
DebugSnapshot GSharedSnapshot;
volatile bool GSharedSnapshotReady = false;
}

void DebugSnapshot_Publish(const DebugSnapshot &Snapshot)
{
    const uint32_t Primask = __get_PRIMASK();
    __disable_irq();
    GSharedSnapshot = Snapshot;
    GSharedSnapshotReady = true;
    __DMB();
    __set_PRIMASK(Primask);
}

bool DebugSnapshot_Read(DebugSnapshot &Snapshot)
{
    const uint32_t Primask = __get_PRIMASK();
    __disable_irq();
    Snapshot = GSharedSnapshot;
    const bool Ready = GSharedSnapshotReady;
    __DMB();
    __set_PRIMASK(Primask);
    return Ready;
}

DebugLogger &DebugLogger::Instance()
{
    static DebugLogger Logger;
    return Logger;
}

void DebugLogger::Init(DebugMode Mode)
{
    Mode_ = Mode;
    LastPrintMs_ = 0U;
    CategoryMask_ = 0xFFU;
    FaultLatched_ = 0U;
    TimeoutLatched_ = 0U;
    DriverLatched_ = 0U;
    PrintedFrames_ = 0U;
    FormatDropped_ = 0U;
}

void DebugLogger::SetMode(DebugMode Mode)
{
    if (Mode <= DebugMode::FireWater)
    {
        Mode_ = Mode;
        LastPrintMs_ = 0U;
    }
}

void DebugLogger::SetCategoryEnabled(DebugCategory Category, bool Enabled)
{
    const uint8_t Bit = static_cast<uint8_t>(Category);
    if (Bit >= static_cast<uint8_t>(DebugCategory::Count))
    {
        return;
    }
    if (Enabled)
    {
        CategoryMask_ |= (1UL << Bit);
    }
    else
    {
        CategoryMask_ &= ~(1UL << Bit);
    }
}

bool DebugLogger::CategoryEnabled(DebugCategory Category) const
{
    const uint8_t Bit = static_cast<uint8_t>(Category);
    if (Bit >= static_cast<uint8_t>(DebugCategory::Count))
    {
        return false;
    }
    return (CategoryMask_ & (1UL << Bit)) != 0U;
}

bool DebugLogger::WriteLine(const char *Line, int Length)
{
    if ((Line == nullptr) || (Length <= 0))
    {
        FormatDropped_++;
        return false;
    }
    if (!Log_TryPrint(Line, (uint16_t)Length))
    {
        return false;
    }
    PrintedFrames_++;
    return true;
}

void DebugLogger::Run(uint32_t NowMs, const DebugSnapshot &Snapshot)
{
    if (Mode_ == DebugMode::Off)
    {
        return;
    }
    if ((LastPrintMs_ != 0U) && ((uint32_t)(NowMs - LastPrintMs_) < PeriodMs_))
    {
        return;
    }
    LastPrintMs_ = NowMs;

    switch (Mode_)
    {
    case DebugMode::Health:
        PrintHealth(Snapshot);
        break;
    case DebugMode::Imu:
        PrintImu(Snapshot);
        break;
    case DebugMode::Input:
        PrintInput(Snapshot);
        break;
    case DebugMode::Motor:
        PrintMotor(Snapshot);
        break;
    case DebugMode::Gimbal:
        PrintGimbal(Snapshot);
        break;
    case DebugMode::Shoot:
        PrintShoot(Snapshot);
        break;
    case DebugMode::Transport:
        PrintTransport(Snapshot);
        break;
    case DebugMode::FireWater:
        PrintFireWater(Snapshot);
        break;
    default:
        break;
    }
}

void DebugLogger::PrintHealth(const DebugSnapshot &S)
{
    char Line[512];
    const int N = snprintf(
        Line, sizeof(Line),
        "health,%lu,mode=%lu,st=%u,ins=%u,%lu,armed=%u,src=%u,kb=%u,vis=%u,pit=%u/%u/%u,rp=%d,rr=%d,cmd=%d,%d,fb=%d,%d,sh=%u%u%u,tr=%u,%lu,f=%lu,t=%lu,d=%lu,drop=%lu\r\n",
        (unsigned long)S.NowMs, (unsigned long)S.GimbalCmdData.Mode,
        (unsigned)S.GimbalStatusValue, S.InsValid ? 1U : 0U,
        (unsigned long)S.InsAgeMs, S.InputArmed ? 1U : 0U,
        (unsigned)S.SelectedSource, S.KeyboardEnabled ? 1U : 0U,
        S.VisionEnabled ? 1U : 0U,
        S.PitchDiag.Online ? 1U : 0U, S.PitchDiag.Ready ? 1U : 0U,
        S.Transport.Online ? 1U : 0U,
        Milli(S.GimbalFeedbackData.PitchRad),
        Milli(S.GimbalFeedbackData.YawRad),
        Milli(S.GimbalCmdData.PitchSpeedRadS),
        Milli(S.GimbalCmdData.YawSpeedRadS),
        Milli(S.GimbalFeedbackData.PitchRad),
        Milli(S.GimbalFeedbackData.YawRad),
        S.ShootOnline ? 1U : 0U, S.ShootEnabled ? 1U : 0U,
        S.ShootFrictionReady ? 1U : 0U, S.TransportOnline,
        (unsigned long)S.Transport.LastValidRxMs,
        (unsigned long)(FaultLatched_ | TimeoutLatched_),
        (unsigned long)TimeoutLatched_,
        (unsigned long)DriverLatched_,
        (unsigned long)Log_GetDroppedCount());
    if (N > 0)
    {
        WriteLine(Line, (N >= (int)sizeof(Line)) ? (int)sizeof(Line) - 1 : N);
    }
}

void DebugLogger::PrintImu(const DebugSnapshot &S)
{
    char Line[256];
    const int N = snprintf(
        Line, sizeof(Line),
        "imu,%lu,%u,%lu,%d,%d,%d,%d,%d,%d,%d,age=%lu,frames=%lu\r\n",
        (unsigned long)S.NowMs, S.InsValid ? 1U : 0U,
        (unsigned long)S.InsAgeMs,
        Milli(S.Ins.RollRad), Milli(S.Ins.PitchRad), Milli(S.Ins.YawRad),
        Milli(S.Ins.GyroXRadS), Milli(S.Ins.GyroYRadS), Milli(S.Ins.GyroZRadS),
        Milli(S.GimbalFeedbackData.PitchSpeedRadS),
        (unsigned long)S.InsAgeMs, (unsigned long)S.InsValidFrames);
    if (N > 0)
    {
        WriteLine(Line, (N >= (int)sizeof(Line)) ? (int)sizeof(Line) - 1 : N);
    }
}

void DebugLogger::PrintInput(const DebugSnapshot &S)
{
    char Line[256];
    const int N = snprintf(
        Line, sizeof(Line),
        "input,%lu,armed=%u,src=%u,sel=%u,kb=%u,vis=%u,vaim=%u,cmd=%lu,rate=%d,%d,recenter=%lu\r\n",
        (unsigned long)S.NowMs, S.InputArmed ? 1U : 0U,
        (unsigned)S.InputSourceCode, (unsigned)S.SelectedSource,
        S.KeyboardEnabled ? 1U : 0U, S.VisionEnabled ? 1U : 0U,
        S.VisionAimValid ? 1U : 0U,
        (unsigned long)S.GimbalCmdData.Mode,
        Milli(S.GimbalCmdData.YawSpeedRadS), Milli(S.GimbalCmdData.PitchSpeedRadS),
        (unsigned long)S.GimbalCmdData.RecenterSequence);
    if (N > 0)
    {
        WriteLine(Line, (N >= (int)sizeof(Line)) ? (int)sizeof(Line) - 1 : N);
    }
}

void DebugLogger::PrintMotor(const DebugSnapshot &S)
{
    char Line[384];
    const int N = snprintf(
        Line, sizeof(Line),
        "motor,%lu,pit=%u/%u/%u/%u,pos=%d,vel=%d,trq=%d,yaw=%u/%u/%u,shL=%u,shR=%u,sL=%d,sR=%d,f=%lu,t=%lu,d=%lu\r\n",
        (unsigned long)S.NowMs,
        S.PitchDiag.Online ? 1U : 0U, S.PitchDiag.Ready ? 1U : 0U,
        S.PitchDiag.Submitted ? 1U : 0U, S.PitchDiag.State,
        Milli(GPitchTrace.MotorAngle), Milli(GPitchTrace.MotorSpeed),
        Milli(GPitchTrace.MotorTorque),
        S.YawDiag.Online ? 1U : 0U, S.YawDiag.Ready ? 1U : 0U,
        S.YawDiag.Registered ? 1U : 0U,
        S.ShootOnline ? 1U : 0U, S.ShootEnabled ? 1U : 0U,
        Milli(S.ShootFeedbackData.FrictionLeftSpeedRadS),
        Milli(S.ShootFeedbackData.FrictionRightSpeedRadS),
        (unsigned long)FaultLatched_, (unsigned long)TimeoutLatched_,
        (unsigned long)DriverLatched_);
    if (N > 0)
    {
        WriteLine(Line, (N >= (int)sizeof(Line)) ? (int)sizeof(Line) - 1 : N);
    }
}

void DebugLogger::PrintGimbal(const DebugSnapshot &S)
{
    char Line[512];
    const int N = snprintf(
        Line, sizeof(Line),
        "gimbal,%lu,st=%u,mode=%lu,flags=%lu,imu=%d/%d,cmd=%d/%d,trg=%d/%d,mt=%d,err=%d,tq=%d/%d/%d/%d/%d,fb=%d/%d,rdy=%u%u\r\n",
        (unsigned long)S.NowMs, (unsigned)S.GimbalStatusValue,
        (unsigned long)GPitchTrace.Mode, (unsigned long)GPitchTrace.Flags,
        Milli(GPitchTrace.ImuAngle), Milli(GPitchTrace.ImuSpeed),
        Milli(GPitchTrace.CommandAngle), Milli(GPitchTrace.CommandSpeed),
        Milli(GPitchTrace.TargetAngle), Milli(GPitchTrace.TargetSpeed),
        Milli(GPitchTrace.MotorTarget), Milli(GPitchTrace.AngleError),
        Milli(GPitchTrace.AngleTorque), Milli(GPitchTrace.SpeedTorque),
        Milli(GPitchTrace.GravityTorque), Milli(GPitchTrace.MovingFrictionTorque),
        Milli(GPitchTrace.CommandTorque),
        Milli(S.GimbalFeedbackData.PitchRad), Milli(S.GimbalFeedbackData.PitchSpeedRadS),
        S.GimbalFeedbackData.PitchReady ? 1U : 0U,
        S.GimbalFeedbackData.YawReady ? 1U : 0U);
    if (N > 0)
    {
        WriteLine(Line, (N >= (int)sizeof(Line)) ? (int)sizeof(Line) - 1 : N);
    }
}

void DebugLogger::PrintShoot(const DebugSnapshot &S)
{
    char Line[256];
    const int N = snprintf(
        Line, sizeof(Line),
        "shoot,%lu,cmd=%u/%u/%u,tgt=%d,fb=%d,%d,rdy=%u,on=%u,en=%u,loader=%u\r\n",
        (unsigned long)S.NowMs, (unsigned)S.ShootCmdData.ShootModeCmd,
        (unsigned)S.ShootCmdData.FrictionModeCmd, (unsigned)S.ShootCmdData.LoaderModeCmd,
        Milli(S.ShootCmdData.FrictionSpeedRadS),
        Milli(S.ShootFeedbackData.FrictionLeftSpeedRadS),
        Milli(S.ShootFeedbackData.FrictionRightSpeedRadS),
        S.ShootFrictionReady ? 1U : 0U, S.ShootOnline ? 1U : 0U,
        S.ShootEnabled ? 1U : 0U, S.ShootFeedbackData.LoaderReady ? 1U : 0U);
    if (N > 0)
    {
        WriteLine(Line, (N >= (int)sizeof(Line)) ? (int)sizeof(Line) - 1 : N);
    }
}

void DebugLogger::PrintTransport(const DebugSnapshot &S)
{
    const GimbalTransport::Diagnostics &D = S.Transport;
    char Line[384];
    const int N = snprintf(
        Line, sizeof(Line),
        "transport,%lu,online=%u,last=%lu,rate=%lu,ch=%lu,inv=%lu,dup=%lu,tyaw=%lu,tch=%lu,tmouse=%lu,tdrop=%lu,rseq=%u,cseq=%u,chassis=%d/%d/%d,%u/%u\r\n",
        (unsigned long)S.NowMs, D.Online ? 1U : 0U,
        (unsigned long)D.LastValidRxMs, (unsigned long)D.RxRateFrames,
        (unsigned long)D.RxChassisFrames, (unsigned long)D.RxInvalidFrames,
        (unsigned long)D.RxDuplicateFrames, (unsigned long)D.TxYawFrames,
        (unsigned long)D.TxChassisFrames, (unsigned long)D.TxMouseFrames,
        (unsigned long)D.TxDropFrames, (unsigned)D.LastRateSequence,
        (unsigned)D.LastChassisSequence,
        Milli(S.Chassis.VelocityXMS), Milli(S.Chassis.VelocityYMS),
        Milli(S.Chassis.AngularVelocityRadS),
        S.Chassis.Enabled ? 1U : 0U, S.Chassis.Online ? 1U : 0U);
    if (N > 0)
    {
        WriteLine(Line, (N >= (int)sizeof(Line)) ? (int)sizeof(Line) - 1 : N);
    }
}

void DebugLogger::PrintFireWater(const DebugSnapshot &S)
{
    // justfloat frame: 6 floats + tail 0x7f800000, binary, little endian.
    struct
    {
        float Reference;
        float Measured;
        float PitchRad;
        float YawRad;
        float Torque;
        float Reserved;
        uint32_t Tail;
    } __attribute__((packed)) Frame;
    Frame.Reference = S.GimbalCmdData.PitchSpeedRadS;
    Frame.Measured = S.Ins.GyroXRadS;
    Frame.PitchRad = S.GimbalFeedbackData.PitchRad;
    Frame.YawRad = S.GimbalFeedbackData.YawRad;
    Frame.Torque = GPitchTrace.CommandTorque;
    Frame.Reserved = static_cast<float>(S.GimbalCmdData.Mode);
    Frame.Tail = 0x7f800000U;
    (void)Log_TryPrint((const char *)&Frame, (uint16_t)sizeof(Frame));
}
