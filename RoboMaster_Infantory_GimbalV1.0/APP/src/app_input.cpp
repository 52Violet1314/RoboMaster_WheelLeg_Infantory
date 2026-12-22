#include "app_input.hpp"

#include "app_gimbal_config.hpp"
#include "app_shoot.hpp"
#include "app_transport.hpp"
#include "Referee_VTM.h"
#include "FreeRTOS.h"
#include "bsp_Interrupt.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include "tim.h"

#include "app_math.hpp"
#include <cstring>

extern QueueHandle_t Mode_Remote_QueueHandle;
extern QueueHandle_t Mode_Referee_QueueHandle;

namespace
{
constexpr int16_t KRemoteDeadband = 10;
constexpr float KRemoteFullScale = 783.0f;
constexpr float KGimbalYawMaxRateRadS = 2.5f;
constexpr float KPitchMaxRateRadS = 2.5f;
constexpr int16_t KNeutralThreshold = 50;
constexpr uint32_t KRemoteRecoveryMs = 200U;
constexpr uint32_t KButtonHoldMs = 300U;
constexpr uint32_t KMouseSendPeriodMs = 10U;

bool Fresh(bool Valid, uint32_t Timestamp, uint32_t Now, uint32_t MaxAge)
{
    return Valid && (uint32_t)(Now - Timestamp) <= MaxAge;
}

bool AtOrAfter(uint32_t Timestamp, uint32_t Boundary)
{
    return (uint32_t)(Timestamp - Boundary) < 0x80000000U;
}

bool CommandValid(const ControlInput &Input)
{
    const ChassisCmd &C = Input.Chassis;
    const GimbalCmd &G = Input.Gimbal;
    const ShootCmd &S = Input.Shoot;
    return (C.Mode == ChassisMode::ZERO_FORCE || C.Mode == ChassisMode::NO_FOLLOW ||
            C.Mode == ChassisMode::FOLLOW_GIMBAL_YAW || C.Mode == ChassisMode::ROTATE) &&
           AppMath::IsFinite(C.VelocityXMS) &&
           AppMath::Abs(C.VelocityXMS) <= INPUT_MAX_TRANSLATION_M_S &&
           AppMath::IsFinite(C.VelocityYMS) &&
           AppMath::Abs(C.VelocityYMS) <= INPUT_MAX_TRANSLATION_M_S &&
           AppMath::IsFinite(C.AngularVelocityRadS) &&
           AppMath::Abs(C.AngularVelocityRadS) <= INPUT_MAX_ROTATION_RAD_S &&
           (G.Mode == GimbalMode::DISABLED || G.Mode == GimbalMode::IMU ||
            G.Mode == GimbalMode::LOCK || G.Mode == GimbalMode::RATE) &&
           AppMath::IsFinite(G.YawAngleRad) && AppMath::IsFinite(G.PitchAngleRad) &&
           AppMath::IsFinite(G.YawSpeedRadS) && AppMath::IsFinite(G.PitchSpeedRadS) &&
           (S.ShootModeCmd == ShootMode::OFF || S.ShootModeCmd == ShootMode::ON) &&
           (S.FrictionModeCmd == FrictionMode::OFF || S.FrictionModeCmd == FrictionMode::ON) &&
           (S.LoaderModeCmd == LoaderMode::STOP || S.LoaderModeCmd == LoaderMode::REVERSE ||
            S.LoaderModeCmd == LoaderMode::BURST) &&
           AppMath::IsFinite(S.FrictionSpeedRadS) &&
           AppMath::IsFinite(S.LoaderSpeedRadS) && AppMath::IsFinite(S.ShootRateHz);
}

float Clamp(float Value, float Minimum, float Maximum)
{
    return Value < Minimum ? Minimum : (Value > Maximum ? Maximum : Value);
}

float Axis(int16_t Channel)
{
    if (Channel > -KRemoteDeadband && Channel < KRemoteDeadband)
    {
        return 0.0f;
    }
    return Clamp(static_cast<float>(Channel) / KRemoteFullScale, -1.0f, 1.0f);
}

} // namespace

// ---------------------------------------------------------------------------
// InputState
// ---------------------------------------------------------------------------
void InputState::Reset()
{
    *this = InputState{};
}

void InputState::SetTime(uint32_t NowMsValue)
{
    NowMs = NowMsValue;
}

void InputState::Select(InputSource Source, bool VisionOn, uint32_t NowMsValue)
{
    if (Source != InputSource::Remote && Source != InputSource::Vtm &&
        Source != InputSource::Keyboard)
    {
        return;
    }
    if (Source != Selected || VisionOn != VisionEnabled)
    {
        SelectedAtMs = NowMsValue;
    }
    Selected = Source;
    VisionEnabled = VisionOn;
}

void InputState::EnableGimbalRateSources(uint32_t VisionMaxAge)
{
    GimbalRateSources = true;
    VisionMaxAgeMs = VisionMaxAge;
}

// ---------------------------------------------------------------------------
// SourceArbiter
// ---------------------------------------------------------------------------
bool SourceArbiter::VisionReady(const InputState &State)
{
    const VisionAimInput &Vision = State.Vision;
    return Vision.Valid &&
           (State.VisionMaxAgeMs == 0U ||
            (uint32_t)(State.NowMs - Vision.ReceivedMs) <= State.VisionMaxAgeMs) &&
           AtOrAfter(Vision.ReceivedMs, State.SelectedAtMs) &&
           AppMath::IsFinite(Vision.YawAngleRad) && AppMath::IsFinite(Vision.PitchAngleRad);
}

InputDecision SourceArbiter::Resolve(const InputState &State)
{
    InputDecision Decision{};
    if (State.GimbalRateSources)
    {
        Decision.Source = State.KeyboardEnabled ? InputSource::Keyboard : InputSource::Remote;
        const ControlInput &Input = State.KeyboardEnabled ? State.Keyboard : State.Remote;
        if (Fresh(Input.Valid, Input.ReceivedMs, State.NowMs,
                  State.KeyboardEnabled ? INPUT_KEYBOARD_MAX_AGE_MS : INPUT_REMOTE_MAX_AGE_MS) &&
            CommandValid(Input))
        {
            Decision.Chassis = Input.Chassis;
            Decision.Gimbal = Input.Gimbal;
            Decision.Shoot = Input.Shoot;
            Decision.Armed = Input.Gimbal.Mode != GimbalMode::DISABLED;
        }
        else if (State.KeyboardEnabled)
        {
            Decision.Gimbal.Mode = GimbalMode::RATE;
            Decision.Armed = true;
        }
        if (Decision.Armed && State.VisionEnabled)
        {
            Decision.Gimbal.Mode = GimbalMode::LOCK;
            Decision.Gimbal.YawSpeedRadS = 0.0f;
            Decision.Gimbal.PitchSpeedRadS = 0.0f;
            Decision.Gimbal.RemoteRateActive = false;
            if (VisionReady(State))
            {
                Decision.Gimbal.Mode = GimbalMode::IMU;
                Decision.Gimbal.YawAngleRad = State.Vision.YawAngleRad;
                Decision.Gimbal.PitchAngleRad = State.Vision.PitchAngleRad;
            }
        }
        return Decision;
    }

    Decision.Source = State.Selected;
    if (!Fresh(State.Remote.Valid, State.Remote.ReceivedMs, State.NowMs,
               INPUT_REMOTE_MAX_AGE_MS) || !CommandValid(State.Remote))
    {
        return Decision;
    }
    const ControlInput *Selected = &State.Remote;
    if (State.Selected == InputSource::Vtm)
    {
        Selected = &State.Vtm;
    }
    else if (State.Selected == InputSource::Keyboard)
    {
        Selected = &State.Keyboard;
    }
    else if (State.Selected != InputSource::Remote)
    {
        return Decision;
    }
    if (!Fresh(Selected->Valid, Selected->ReceivedMs, State.NowMs,
               Selected == &State.Remote ? INPUT_REMOTE_MAX_AGE_MS : INPUT_KEYBOARD_MAX_AGE_MS) ||
        !AtOrAfter(Selected->ReceivedMs, State.SelectedAtMs) || !CommandValid(*Selected))
    {
        return Decision;
    }
    Decision.Chassis = Selected->Chassis;
    Decision.Gimbal = Selected->Gimbal;
    Decision.Shoot = Selected->Shoot;
    Decision.Armed = true;
    if (State.VisionEnabled && Decision.Gimbal.Mode != GimbalMode::DISABLED)
    {
        const VisionAimInput &Vision = State.Vision;
        if (Fresh(Vision.Valid, Vision.ReceivedMs, State.NowMs, INPUT_KEYBOARD_MAX_AGE_MS) &&
            AtOrAfter(Vision.ReceivedMs, State.SelectedAtMs) &&
            AppMath::IsFinite(Vision.YawAngleRad) && AppMath::IsFinite(Vision.PitchAngleRad))
        {
            Decision.Gimbal.Mode = GimbalMode::IMU;
            Decision.Gimbal.YawAngleRad = Vision.YawAngleRad;
            Decision.Gimbal.PitchAngleRad = Vision.PitchAngleRad;
            Decision.Gimbal.YawSpeedRadS = 0.0f;
            Decision.Gimbal.PitchSpeedRadS = 0.0f;
        }
        else
        {
            Decision.Gimbal = {};
            Decision.Gimbal.Mode = GimbalMode::LOCK;
        }
    }
    return Decision;
}

// ---------------------------------------------------------------------------
// InputService
// ---------------------------------------------------------------------------
InputService GInputService;

void InputService::Update()
{
    Communication_Uart_Service();
    Remote_Process();
    Referee_VTM_Process();

    if (Mode_Remote_QueueHandle != nullptr)
    {
        Remote_Mode_Input_t Item;
        while (xQueueReceive(Mode_Remote_QueueHandle, &Item, 0U) == pdTRUE)
        {
            portENTER_CRITICAL();
            Remote_ = Item;
            portEXIT_CRITICAL();
        }
    }
    if (Mode_Referee_QueueHandle != nullptr)
    {
        Referee_VtmInput_t Item;
        while (xQueueReceive(Mode_Referee_QueueHandle, &Item, 0U) == pdTRUE)
        {
            portENTER_CRITICAL();
            Referee_ = Item;
            portEXIT_CRITICAL();
        }
    }
}

Remote_Data_t InputService::GetRemote() const
{
    portENTER_CRITICAL();
    Remote_Data_t Copy = Remote_.data;
    portEXIT_CRITICAL();
    return Copy;
}

Referee_VtmInput_t InputService::GetReferee() const
{
    portENTER_CRITICAL();
    Referee_VtmInput_t Copy = Referee_;
    portEXIT_CRITICAL();
    return Copy;
}

// ---------------------------------------------------------------------------
// GimbalInput
// ---------------------------------------------------------------------------
void GimbalInput::CancelLeft()
{
    LeftAccepted_ = false;
    LeftLong_ = false;
}

void GimbalInput::Init(const GimbalInputConfig &Config)
{
    Config_ = Config;
    RemoteSawDisabled_ = false;
    VisionAfterMs_ = 0U;
    KeyboardEnabled_ = false;
    KeyboardAutoaimEnabled_ = false;
    ComboPressed_ = false;
    FrictionEnabled_ = false;
    FPressed_ = false;
    RightPressed_ = false;
    RightStartedMs_ = 0U;
    KeyboardNew_ = false;
    KeyboardCache_ = {};
    LeftPressed_ = false;
    LeftAccepted_ = false;
    LeftLong_ = false;
    LeftStartedMs_ = 0U;
    MouseCommand_ = 0U;
    MouseSentMs_ = HAL_GetTick();
}

void GimbalInput::Update(uint32_t NowMs, uint32_t NowUs,
                         const Remote_Data_t &RemoteRaw,
                         const Referee_VtmKeyboardMouse_t *KeyboardRaw,
                         const GimbalRateInput *TransportRate, bool TransportRateFresh,
                         InputState &State)
{
    State.SetTime(NowMs);

    bool RemoteFresh = false;
    GimbalRateInput Rate{};
    uint32_t RemoteReceivedMs = NowMs;

    if ((TransportRate != nullptr) && TransportRateFresh)
    {
        Rate = *TransportRate;
        RemoteFresh = true;
        RemoteReceivedMs = NowMs;
    }
    else
    {
        const bool Healthy = (RemoteRaw.frame_valid != 0U) &&
                             (RemoteRaw.failsafe == 0U) &&
                             ((uint32_t)(NowMs - RemoteRaw.update_tick) <= INPUT_REMOTE_MAX_AGE_MS);
        if (Healthy)
        {
            Rate.YawSpeedRadS = Axis(RemoteRaw.channel[3]) * KGimbalYawMaxRateRadS;
            Rate.PitchSpeedRadS = Axis(RemoteRaw.channel[2]) * KPitchMaxRateRadS;
            Rate.AutoaimRequested = RemoteRaw.channel[7] > 0;   // CH8 vision
            Rate.Enabled = RemoteRaw.channel[8] > 0;             // CH9 gimbal enable
            Rate.FrictionRequested = RemoteRaw.channel[6] > 0;  // CH7 friction
            RemoteFresh = true;
            RemoteReceivedMs = RemoteRaw.update_tick;
        }
    }

    ControlInput RemoteInput{};
    if (!RemoteFresh)
    {
        RemoteSawDisabled_ = false;
    }
    else
    {
        if (!Rate.Enabled)
        {
            RemoteSawDisabled_ = true;
        }
        const bool Enabled = Rate.Enabled && RemoteSawDisabled_;
        RemoteInput.Gimbal.Mode = Enabled ? GimbalMode::RATE : GimbalMode::DISABLED;
        RemoteInput.Gimbal.YawSpeedRadS = Rate.YawSpeedRadS;
        RemoteInput.Gimbal.PitchSpeedRadS = Rate.PitchSpeedRadS;
        if (TransportRate == nullptr || !TransportRateFresh)
        {
            RemoteInput.Chassis.Mode = ChassisMode::NO_FOLLOW;
            RemoteInput.Chassis.VelocityXMS =
                Axis(RemoteRaw.channel[1]) * INPUT_MAX_TRANSLATION_M_S;
            RemoteInput.Chassis.VelocityYMS =
                -Axis(RemoteRaw.channel[0]) * INPUT_MAX_TRANSLATION_M_S;
            if (RemoteRaw.channel[9] < 0)
            {
                RemoteInput.Chassis.AngularVelocityRadS =
                    Axis(RemoteRaw.channel[9]) * INPUT_MAX_ROTATION_RAD_S;
            }
        }
        RemoteInput.Shoot.ShootModeCmd = Enabled ? ShootMode::ON : ShootMode::OFF;
        if (Enabled && (Rate.FrictionRequested || Rate.AutoaimRequested))
        {
            RemoteInput.Shoot.FrictionModeCmd = FrictionMode::ON;
            RemoteInput.Shoot.FrictionSpeedRadS = KShootDefaultFrictionSpeedRadS;
            RemoteInput.Shoot.LoaderModeCmd = LoaderMode::BURST;
        }
        RemoteInput.ReceivedMs = RemoteReceivedMs;
        RemoteInput.Valid = true;
    }
    State.SubmitRemote(RemoteInput);

    // Keyboard / mouse source from referee VTM 0x0304.
    KeyboardNew_ = false;
    if (!KeyboardCache_.Received ||
        (uint32_t)(NowMs - KeyboardCache_.ReceivedMs) > INPUT_KEYBOARD_MAX_AGE_MS)
    {
        FrictionEnabled_ = false;
        KeyboardAutoaimEnabled_ = false;
        RightPressed_ = false;
        CancelLeft();
    }
    if ((KeyboardRaw != nullptr) && (KeyboardRaw->frame_count != KeyboardCache_.Sequence))
    {
        KeyboardCache_.Sequence = KeyboardRaw->frame_count;
        KeyboardCache_.Received = true;
        KeyboardCache_.ReceivedMs = KeyboardRaw->update_tick;
        KeyboardCache_.Keyboard = KeyboardRaw->keyboard_value;
        KeyboardCache_.MouseX = KeyboardRaw->mouse_x;
        KeyboardCache_.MouseY = KeyboardRaw->mouse_y;
        KeyboardCache_.MouseLeft = KeyboardRaw->left_button_down;
        KeyboardCache_.MouseRight = KeyboardRaw->right_button_down;
        KeyboardNew_ = true;

        constexpr uint16_t KCtrlS = (1U << 5U) | (1U << 1U);
        const bool Pressed = (KeyboardCache_.Keyboard & KCtrlS) == KCtrlS;
        if (Fresh(true, KeyboardCache_.ReceivedMs, NowMs, INPUT_KEYBOARD_MAX_AGE_MS))
        {
            if (Pressed && !ComboPressed_)
            {
                KeyboardEnabled_ = !KeyboardEnabled_;
            }
            ComboPressed_ = Pressed;
        }
        const bool FreshInput = Fresh(true, KeyboardCache_.ReceivedMs, NowMs, INPUT_KEYBOARD_MAX_AGE_MS);
        const bool FDown = (KeyboardCache_.Keyboard & REFEREE_KEY_F) != 0U;
        if (FreshInput && KeyboardEnabled_)
        {
            if (FDown && !FPressed_)
            {
                FrictionEnabled_ = !FrictionEnabled_;
            }
            const bool RightDown = KeyboardCache_.MouseRight != 0U;
            if (RightDown && !RightPressed_)
            {
                RightStartedMs_ = KeyboardCache_.ReceivedMs;
            }
            RightPressed_ = RightDown;
            KeyboardAutoaimEnabled_ =
                RightDown && (uint32_t)(KeyboardCache_.ReceivedMs - RightStartedMs_) >= KButtonHoldMs;
        }
        else
        {
            FrictionEnabled_ = false;
            KeyboardAutoaimEnabled_ = false;
            RightPressed_ = false;
        }
        FPressed_ = FDown;

        ControlInput Input{};
        Input.Gimbal.Mode = GimbalMode::RATE;
        Input.Gimbal.PitchSpeedRadS = Clamp(
            static_cast<float>(KeyboardCache_.MouseY) * Config_.PitchRadPerCount /
                Config_.MouseFramePeriodS,
            -KPitchMaxRateRadS, KPitchMaxRateRadS);
        Input.Gimbal.YawSpeedRadS = Clamp(
            -static_cast<float>(KeyboardCache_.MouseX) * Config_.YawRadPerCount /
                Config_.MouseFramePeriodS,
            -KGimbalYawMaxRateRadS, KGimbalYawMaxRateRadS);
        Input.Shoot.ShootModeCmd = FrictionEnabled_ ? ShootMode::ON : ShootMode::OFF;
        Input.Shoot.FrictionModeCmd = FrictionEnabled_ ? FrictionMode::ON : FrictionMode::OFF;
        Input.Shoot.FrictionSpeedRadS = KShootDefaultFrictionSpeedRadS;
        Input.ReceivedMs = KeyboardCache_.ReceivedMs;
        Input.Valid = true;
        State.SubmitKeyboard(Input);
    }
    State.SetKeyboardEnabled(KeyboardEnabled_);

    const bool RemoteAutoaim = RemoteInput.Valid &&
                                RemoteInput.Gimbal.Mode == GimbalMode::RATE &&
                                Rate.AutoaimRequested;
    const bool Requested = KeyboardEnabled_ ? KeyboardAutoaimEnabled_ : RemoteAutoaim;
    const InputSource Source = KeyboardEnabled_ ? InputSource::Keyboard : InputSource::Remote;
    if (Requested != State.VisionEnabled || Source != State.Selected)
    {
        VisionAfterMs_ = NowMs;
    }
    State.Select(Source, Requested, NowMs);

    // No vision UART on this board; the vision request still enters LOCK hold.
    VisionAimInput Aim{};
    State.SubmitVision(Aim);
}

void GimbalInput::SendMouseCommand(uint32_t NowMs, bool FrictionReady,
                                   GimbalTransport *Transport)
{
    if (Transport == nullptr)
    {
        return;
    }
    const bool Active = KeyboardEnabled_ && KeyboardCache_.Received &&
                        (uint32_t)(NowMs - KeyboardCache_.ReceivedMs) <= INPUT_KEYBOARD_MAX_AGE_MS &&
                        FrictionEnabled_ && !KeyboardAutoaimEnabled_;
    const bool Ready = Active && FrictionReady;
    uint8_t Next = 0U;
    if (!Active)
    {
        CancelLeft();
    }
    if (KeyboardNew_)
    {
        const bool Down = KeyboardCache_.MouseLeft != 0U;
        if (Down && !LeftPressed_)
        {
            LeftAccepted_ = Ready;
            LeftStartedMs_ = KeyboardCache_.ReceivedMs;
            LeftLong_ = false;
        }
        if (Down && LeftAccepted_ &&
            (uint32_t)(KeyboardCache_.ReceivedMs - LeftStartedMs_) >= KButtonHoldMs)
        {
            LeftLong_ = true;
        }
        if (!Down)
        {
            if (LeftPressed_ && LeftAccepted_ && !LeftLong_ && Ready &&
                (uint32_t)(KeyboardCache_.ReceivedMs - LeftStartedMs_) < KButtonHoldMs)
            {
                Next = 1U;
            }
            CancelLeft();
        }
        LeftPressed_ = Down;
    }
    if (Ready && LeftAccepted_ && LeftLong_)
    {
        Next = 2U;
    }
    if (Next == 1U || Next != MouseCommand_ ||
        (uint32_t)(NowMs - MouseSentMs_) >= KMouseSendPeriodMs)
    {
        (void)Transport->SendMouseCommand(Next);
        MouseSentMs_ = NowMs;
    }
    MouseCommand_ = (Next == 1U) ? 0U : Next;
}

// ---------------------------------------------------------------------------
// RobotCmd
// ---------------------------------------------------------------------------
bool RobotCmd::GimbalChanged(const GimbalCmd &A, const GimbalCmd &B)
{
    return A.Mode != B.Mode || A.YawAngleRad != B.YawAngleRad ||
           A.PitchAngleRad != B.PitchAngleRad ||
           A.YawSpeedRadS != B.YawSpeedRadS ||
           A.PitchSpeedRadS != B.PitchSpeedRadS ||
           A.RemoteRateActive != B.RemoteRateActive ||
           A.RecenterSequence != B.RecenterSequence;
}

bool RobotCmd::ShootChanged(const ShootCmd &A, const ShootCmd &B)
{
    return A.ShootModeCmd != B.ShootModeCmd || A.FrictionModeCmd != B.FrictionModeCmd ||
           A.LoaderModeCmd != B.LoaderModeCmd ||
           A.FrictionSpeedRadS != B.FrictionSpeedRadS ||
           A.LoaderSpeedRadS != B.LoaderSpeedRadS ||
           A.ShootRateHz != B.ShootRateHz;
}

void RobotCmd::Init(bool ShootAvailable)
{
    GimbalCommand_ = {};
    ChassisCommand_ = {};
    ShootCommand_ = {};
    GimbalCommand_.Mode = GimbalMode::LOCK;
    InputArmed_ = true;
    ShootAvailable_ = ShootAvailable;
    LastInputSource_ = InputSource::Remote;
    ChassisPublishDivider_ = 0U;
    RecenterSequence_ = 0U;
    ++RecenterSequence_;
    FeedbackValid_ = false;
}

void RobotCmd::SetInputArmed(bool Armed)
{
    if (Armed == InputArmed_)
    {
        return;
    }
    InputArmed_ = Armed;
    if (!Armed)
    {
        GimbalCommand_ = {};
        ChassisCommand_ = {};
        ShootCommand_ = {};
    }
}

void RobotCmd::Update(const InputState &State)
{
    const InputDecision Decision = SourceArbiter::Resolve(State);
    GimbalCommand_.RemoteRateActive = false;
    GimbalCmd NextGimbal = Decision.Gimbal;
    NextGimbal.RemoteRateActive =
        Decision.Armed && Decision.Gimbal.Mode == GimbalMode::RATE &&
        (Decision.Gimbal.YawSpeedRadS != 0.0f ||
         Decision.Gimbal.PitchSpeedRadS != 0.0f);
    const bool SourceChanged = Decision.Source != LastInputSource_;
    if (Decision.Armed && (!InputArmed_ || SourceChanged))
    {
        ++RecenterSequence_;
    }
    NextGimbal.RecenterSequence = RecenterSequence_;
    SetInputArmed(Decision.Armed);

    if (Decision.Armed)
    {
        if (SourceChanged)
        {
            ChassisCommand_ = {};
        }
        if (GimbalChanged(GimbalCommand_, NextGimbal))
        {
            GimbalCommand_ = NextGimbal;
        }
        else
        {
            GimbalCommand_.RecenterSequence = RecenterSequence_;
            GimbalCommand_.RemoteRateActive = NextGimbal.RemoteRateActive;
        }
        ChassisCommand_ = Decision.Chassis;
        if (ShootChanged(ShootCommand_, Decision.Shoot))
        {
            ShootCommand_ = Decision.Shoot;
        }
    }
    LastInputSource_ = Decision.Source;
    ChassisPublishDivider_ = (uint8_t)((ChassisPublishDivider_ + 1U) % 10U);
}

bool RobotCmd::GetGimbalFeedback(GimbalFeedback &Feedback) const
{
    if (!FeedbackValid_)
    {
        return false;
    }
    Feedback = GimbalFeedback_;
    return true;
}

bool RobotCmd::GetShootFeedback(ShootFeedback &Feedback) const
{
    Feedback = ShootFeedback_;
    return true;
}
