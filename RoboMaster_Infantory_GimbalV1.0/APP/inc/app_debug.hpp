#ifndef APP_DEBUG_HPP
#define APP_DEBUG_HPP

#include "app_gimbal.hpp"
#include "app_input.hpp"
#include "app_message_types.hpp"
#include "app_shoot.hpp"
#include "app_transport.hpp"

#include <cstdint>

enum class DebugMode : uint32_t
{
    Off = 0,
    Health = 1,
    Imu = 2,
    Input = 3,
    Motor = 4,
    Gimbal = 5,
    Shoot = 6,
    Transport = 7,
    FireWater = 8,
};

enum class DebugCategory : uint8_t
{
    System = 0,
    Imu,
    Input,
    Motor,
    Gimbal,
    Shoot,
    Transport,
    Count,
};

/** Plain-old-data snapshot filled in control context and printed in DebugTask. */
struct DebugSnapshot
{
    uint32_t NowMs = 0U;
    GimbalFeedback GimbalFeedbackData{};
    GimbalStatus GimbalStatusValue = GimbalStatus::CONFIG_ERROR;
    GimbalAxisDiagnostic YawDiag{};
    GimbalAxisDiagnostic PitchDiag{};
    GimbalRecenterDiagnostic Recenter{};
    GimbalCmd GimbalCmdData{};
    INS_State Ins{};
    bool InsValid = false;
    uint32_t InsAgeMs = 0U;
    uint32_t InsValidFrames = 0U;
    ShootFeedback ShootFeedbackData{};
    ShootCmd ShootCmdData{};
    bool ShootFrictionReady = false;
    bool ShootOnline = false;
    bool ShootEnabled = false;
    GimbalTransport::Diagnostics Transport{};
    ChassisFeedback Chassis{};
    bool InputArmed = false;
    uint8_t InputSourceCode = 0U;
    bool KeyboardEnabled = false;
    bool VisionEnabled = false;
    InputSource SelectedSource = InputSource::Remote;
    bool VisionAimValid = false;
    uint8_t TransportOnline = 0U;
    uint32_t LogDropped = 0U;
};

void DebugSnapshot_Publish(const DebugSnapshot &Snapshot);
bool DebugSnapshot_Read(DebugSnapshot &Snapshot);

/**
 * Encapsulated application debug output.
 * Control tasks never print: they only fill the POD snapshot and call Note*()
 * latches. DebugTask calls Run() at 10 ms to format/rate-limit the output.
 */
class DebugLogger
{
public:
    static DebugLogger &Instance();

    void Init(DebugMode Mode = DebugMode::Health);
    void SetMode(DebugMode Mode);
    DebugMode Mode() const { return Mode_; }
    void SetCategoryEnabled(DebugCategory Category, bool Enabled);
    bool CategoryEnabled(DebugCategory Category) const;
    void SetPeriod(uint32_t PeriodMs) { PeriodMs_ = PeriodMs; }
    uint32_t GetPeriod() const { return PeriodMs_; }
    void NoteFault(uint32_t Bits) { FaultLatched_ |= Bits; }
    void NoteTimeout(uint32_t Mask) { TimeoutLatched_ |= Mask; }
    void NoteDriver(uint32_t Mask) { DriverLatched_ |= Mask; }
    uint32_t FaultLatched() const { return FaultLatched_; }
    uint32_t TimeoutLatched() const { return TimeoutLatched_; }
    uint32_t DriverLatched() const { return DriverLatched_; }

    /** Called by DebugTask at a fixed cadence. */
    void Run(uint32_t NowMs, const DebugSnapshot &Snapshot);

private:
    DebugLogger() = default;

    void PrintHealth(const DebugSnapshot &S);
    void PrintImu(const DebugSnapshot &S);
    void PrintInput(const DebugSnapshot &S);
    void PrintMotor(const DebugSnapshot &S);
    void PrintGimbal(const DebugSnapshot &S);
    void PrintShoot(const DebugSnapshot &S);
    void PrintTransport(const DebugSnapshot &S);
    void PrintFireWater(const DebugSnapshot &S);
    bool WriteLine(const char *Line, int Length);

    DebugMode Mode_ = DebugMode::Health;
    uint32_t PeriodMs_ = 100U;
    uint32_t LastPrintMs_ = 0U;
    uint32_t CategoryMask_ = 0xFFU;
    uint32_t FaultLatched_ = 0U;
    uint32_t TimeoutLatched_ = 0U;
    uint32_t DriverLatched_ = 0U;
    uint32_t PrintedFrames_ = 0U;
    uint32_t FormatDropped_ = 0U;
};

#endif
