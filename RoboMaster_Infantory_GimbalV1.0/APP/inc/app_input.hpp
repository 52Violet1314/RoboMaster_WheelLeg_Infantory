#ifndef APP_INPUT_HPP
#define APP_INPUT_HPP

#include "app_message_types.hpp"
#include "Referee_VTM.h"
#include "Remote.h"

#include <cstdint>

class ShootController;
class GimbalTransport;

constexpr float INPUT_MAX_TRANSLATION_M_S = 0.5f;
constexpr float INPUT_MAX_ROTATION_RAD_S = 1.0f;
constexpr uint32_t INPUT_REMOTE_MAX_AGE_MS = 50U;
constexpr uint32_t INPUT_KEYBOARD_MAX_AGE_MS = 100U;

enum class InputSource : uint8_t
{
    Remote,
    Vtm,
    Keyboard,
};

struct ControlInput
{
    ChassisCmd Chassis{};
    GimbalCmd Gimbal{};
    ShootCmd Shoot{};
    uint32_t ReceivedMs = 0U;
    bool Valid = false;
};

struct VisionAimInput
{
    float YawAngleRad = 0.0f;
    float PitchAngleRad = 0.0f;
    uint32_t ReceivedMs = 0U;
    bool Valid = false;
};

struct InputDecision
{
    ChassisCmd Chassis{};
    GimbalCmd Gimbal{};
    ShootCmd Shoot{};
    InputSource Source = InputSource::Remote;
    bool Armed = false;
};

/** Latest SI control input state, written and read by the control task. */
class InputState
{
public:
    void Reset();
    void SetTime(uint32_t NowMs);
    void SubmitRemote(const ControlInput &Input) { Remote = Input; }
    void SubmitVtm(const ControlInput &Input) { Vtm = Input; }
    void SubmitKeyboard(const ControlInput &Input) { Keyboard = Input; }
    void SubmitVision(const VisionAimInput &Input) { Vision = Input; }
    void Select(InputSource Source, bool VisionEnabled, uint32_t NowMs);
    void EnableGimbalRateSources(uint32_t VisionMaxAgeMs = 1000U);
    void SetKeyboardEnabled(bool Enabled) { KeyboardEnabled = Enabled; }
    InputState Read() const { return *this; }

    ControlInput Remote{};
    ControlInput Vtm{};
    ControlInput Keyboard{};
    VisionAimInput Vision{};
    InputSource Selected = InputSource::Remote;
    uint32_t SelectedAtMs = 0U;
    uint32_t NowMs = 0U;
    uint32_t VisionMaxAgeMs = 100U;
    bool VisionEnabled = false;
    bool GimbalRateSources = false;
    bool KeyboardEnabled = false;
};

/** Source arbitration with 2027 semantics (remote/keyboard/vision freshness). */
class SourceArbiter
{
public:
    static InputDecision Resolve(const InputState &State);
    static bool VisionReady(const InputState &State);
};

/** Hardware input reception/parsing service (SBUS, VTM, UART vision). */
class InputService
{
public:
    void Update();
    Remote_Data_t GetRemote() const;
    Referee_VtmInput_t GetReferee() const;

private:
    mutable Remote_Mode_Input_t Remote_{};
    mutable Referee_VtmInput_t Referee_{};
};

extern InputService GInputService;

struct GimbalInputConfig
{
    float PitchRadPerCount = 0.0002f;
    float YawRadPerCount = 0.0002f;
    float MouseFramePeriodS = 1.0f / 30.0f;
    uint32_t VisionTargetMaxAgeMs = 1000U;
};

/** Converts local SBUS/keyboard/vision/CAN inputs into InputState commands. */
class GimbalInput
{
public:
    void Init(const GimbalInputConfig &Config = {});
    void Update(uint32_t NowMs, uint32_t NowUs,
                const Remote_Data_t &RemoteRaw,
                const Referee_VtmKeyboardMouse_t *KeyboardRaw,
                const GimbalRateInput *TransportRate, bool TransportRateFresh,
                InputState &State);
    void SendMouseCommand(uint32_t NowMs, bool FrictionReady,
                          GimbalTransport *Transport);

private:
    struct KeyboardCache
    {
        bool Received = false;
        uint32_t Sequence = 0U;
        uint32_t ReceivedMs = 0U;
        uint16_t Keyboard = 0U;
        int16_t MouseX = 0;
        int16_t MouseY = 0;
        uint8_t MouseLeft = 0U;
        uint8_t MouseRight = 0U;
    };

    GimbalInputConfig Config_{};
    bool RemoteSawDisabled_ = false;
    uint32_t VisionAfterMs_ = 0U;
    bool KeyboardEnabled_ = false;
    bool KeyboardAutoaimEnabled_ = false;
    bool ComboPressed_ = false;
    bool FrictionEnabled_ = false;
    bool FPressed_ = false;
    bool RightPressed_ = false;
    uint32_t RightStartedMs_ = 0U;
    bool KeyboardNew_ = false;
    KeyboardCache KeyboardCache_{};
    bool LeftPressed_ = false;
    bool LeftAccepted_ = false;
    bool LeftLong_ = false;
    uint32_t LeftStartedMs_ = 0U;
    uint8_t MouseCommand_ = 0U;
    uint32_t MouseSentMs_ = 0U;

    void CancelLeft();
};

/** Sole owner/dispatcher of arbitrated application commands. */
class RobotCmd
{
public:
    void Init(bool ShootAvailable = true);
    void Update(const InputState &State);
    void SetGimbalFeedback(const GimbalFeedback &Feedback) { GimbalFeedback_ = Feedback; FeedbackValid_ = true; }
    void SetShootFeedback(const ShootFeedback &Feedback) { ShootFeedback_ = Feedback; }
    bool GetGimbalFeedback(GimbalFeedback &Feedback) const;
    bool GetShootFeedback(ShootFeedback &Feedback) const;
    const GimbalCmd &GimbalCommand() const { return GimbalCommand_; }
    const ShootCmd &ShootCommand() const { return ShootCommand_; }
    const ChassisCmd &ChassisCommand() const { return ChassisCommand_; }
    bool Armed() const { return InputArmed_; }
    uint32_t RecenterSequence() const { return RecenterSequence_; }

private:
    static bool GimbalChanged(const GimbalCmd &A, const GimbalCmd &B);
    static bool ShootChanged(const ShootCmd &A, const ShootCmd &B);
    void SetInputArmed(bool Armed);

    GimbalCmd GimbalCommand_{};
    ChassisCmd ChassisCommand_{};
    ShootCmd ShootCommand_{};
    GimbalFeedback GimbalFeedback_{};
    ShootFeedback ShootFeedback_{};
    bool FeedbackValid_ = false;
    bool InputArmed_ = true;
    bool ShootAvailable_ = false;
    InputSource LastInputSource_ = InputSource::Remote;
    uint32_t RecenterSequence_ = 0U;
    uint8_t ChassisPublishDivider_ = 0U;
};

#endif
