#include "ControlTask.hpp"
#include "app_Task.hpp"
#include "app_Data_Task.hpp"
#include "app_debug.hpp"
#include "app_gimbal.hpp"
#include "app_input.hpp"
#include "app_shoot.hpp"
#include "app_transport.hpp"
#include "Can_Motor.h"
#include "Log.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "tim.h"

namespace
{
class GimbalControlTaskController
{
public:
    void Run();

private:
    void Init();
    void UpdateImuSnapshot();
    void FillDebugSnapshot(uint32_t NowMs, uint32_t NowUs);

    GimbalTransport Transport_{};
    GimbalController Gimbal_{};
    ShootController Shoot_{};
    InputState InputState_{};
    GimbalInput GimbalInput_{};
    RobotCmd RobotCmd_{};
    GimbalInputConfig InputConfig_{};
    INS_ControlSnapshot_t ImuSnapshot_{};
};

void GimbalControlTaskController::Init()
{
    (void)Transport_.Init();
    InputState_.Reset();
    InputState_.SetTime(HAL_GetTick());
    InputState_.EnableGimbalRateSources(InputConfig_.VisionTargetMaxAgeMs);
    GimbalInput_.Init(InputConfig_);

    const GimbalConfig Config = Gimbal_Default_Config();
    (void)Gimbal_.Init(Config);
    RobotCmd_.Init(true);
    (void)Shoot_.Init();
}

void GimbalControlTaskController::UpdateImuSnapshot()
{
    if (IMU_ControlQueueHandle == NULL)
    {
        return;
    }
    INS_ControlSnapshot_t NewSnapshot{};
    if (xQueueReceive(IMU_ControlQueueHandle, &NewSnapshot, 0U) == pdTRUE)
    {
        ImuSnapshot_ = NewSnapshot;
    }
}

void GimbalControlTaskController::FillDebugSnapshot(uint32_t NowMs, uint32_t NowUs)
{
    DebugSnapshot Snapshot{};
    Snapshot.NowMs = NowMs;
    Snapshot.GimbalFeedbackData = Gimbal_.GetFeedback();
    Snapshot.GimbalStatusValue = Gimbal_.GetStatus();
    Gimbal_.GetAxisDiagnostics(Snapshot.YawDiag, Snapshot.PitchDiag);
    Snapshot.Recenter = Gimbal_.GetRecenterDiagnostics();
    Snapshot.GimbalCmdData = RobotCmd_.GimbalCommand();
    Snapshot.Ins = ImuSnapshot_.State;
    Snapshot.InsValid = ImuSnapshot_.Valid;
    const uint32_t AgeUs = NowUs - ImuSnapshot_.TimestampUs;
    Snapshot.InsAgeMs = (ImuSnapshot_.Valid && AgeUs < 0x80000000U)
                            ? (AgeUs / 1000U) : UINT32_MAX;
    Snapshot.InsValidFrames = ImuSnapshot_.Sequence;
    Snapshot.ShootFeedbackData = Shoot_.GetFeedback();
    Snapshot.ShootCmdData = RobotCmd_.ShootCommand();
    Snapshot.ShootFrictionReady = Shoot_.FrictionReady();
    Snapshot.ShootOnline = Snapshot.ShootFeedbackData.Online;
    Snapshot.ShootEnabled = Snapshot.ShootFeedbackData.Enabled;
    Snapshot.Transport = Transport_.GetDiagnostics();
    (void)Transport_.ReadChassisFeedback(Snapshot.Chassis, NowMs);
    Snapshot.InputArmed = RobotCmd_.Armed();
    Snapshot.KeyboardEnabled = InputState_.KeyboardEnabled;
    Snapshot.VisionEnabled = InputState_.VisionEnabled;
    Snapshot.SelectedSource = InputState_.Selected;
    Snapshot.InputSourceCode = static_cast<uint8_t>(InputState_.Selected);
    Snapshot.VisionAimValid = InputState_.Vision.Valid;
    Snapshot.TransportOnline = Transport_.IsOnline() ? 1U : 0U;
    Snapshot.LogDropped = Log_GetDroppedCount();
    DebugSnapshot_Publish(Snapshot);

    const uint32_t Health = Can_Motor_GetHealthFlags();
    const uint32_t TimeoutBits = CAN_MOTOR_HEALTH_LEFT_TIMEOUT |
                                 CAN_MOTOR_HEALTH_RIGHT_TIMEOUT |
                                 CAN_MOTOR_HEALTH_PITCH_TIMEOUT;
    const uint32_t DriverBits = CAN_MOTOR_HEALTH_LEFT_DRIVER_FAULT |
                                CAN_MOTOR_HEALTH_RIGHT_DRIVER_FAULT |
                                CAN_MOTOR_HEALTH_PITCH_DRIVER_FAULT |
                                CAN_MOTOR_HEALTH_LEFT_DATA_FAULT |
                                CAN_MOTOR_HEALTH_RIGHT_DATA_FAULT |
                                CAN_MOTOR_HEALTH_PITCH_DATA_FAULT |
                                CAN_MOTOR_HEALTH_BUS_OFF;
    DebugLogger::Instance().NoteTimeout(Health & TimeoutBits);
    DebugLogger::Instance().NoteDriver(Health & DriverBits);
    if (!ImuSnapshot_.Valid || Snapshot.InsAgeMs > 20U)
    {
        DebugLogger::Instance().NoteFault(1UL << 0U);
    }
    if (Snapshot.GimbalStatusValue == GimbalStatus::FAULT)
    {
        DebugLogger::Instance().NoteFault(1UL << 1U);
    }
    if (!Snapshot.InputArmed)
    {
        DebugLogger::Instance().NoteFault(1UL << 2U);
    }
}

void GimbalControlTaskController::Run()
{
    Init();
    TickType_t LastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        const uint32_t NowMs = HAL_GetTick();
        const uint32_t NowUs = TIM7_GetTimestampUs();

        UpdateImuSnapshot();
        Transport_.Poll(NowMs);

        const Remote_Data_t Remote = GInputService.GetRemote();
        const Referee_VtmInput_t Referee = GInputService.GetReferee();
        const Referee_VtmKeyboardMouse_t *Keyboard =
            (Referee.keyboard_mouse.frame_count != 0U) ? &Referee.keyboard_mouse : nullptr;
        GimbalRateInput RateInput{};
        const bool RateFresh = Transport_.ReadRateInput(RateInput, NowMs);
        GimbalInput_.Update(NowMs, NowUs, Remote, Keyboard,
                            RateFresh ? &RateInput : nullptr, RateFresh,
                            InputState_);

        RobotCmd_.Update(InputState_);

        const INS_State &Ins = ImuSnapshot_.State;
        const bool InsValid = ImuSnapshot_.Valid;
        Gimbal_.Update(Ins, ImuSnapshot_.TimestampUs, InsValid,
                       RobotCmd_.GimbalCommand());
        const GimbalFeedback Feedback = Gimbal_.GetFeedback();
        RobotCmd_.SetGimbalFeedback(Feedback);

        Shoot_.Update(RobotCmd_.ShootCommand());
        RobotCmd_.SetShootFeedback(Shoot_.GetFeedback());

        GimbalInput_.SendMouseCommand(NowMs, Shoot_.FrictionReady(), &Transport_);
        (void)Transport_.SendChassisCommand(RobotCmd_.ChassisCommand(), NowMs);

        const uint32_t AgeUs = NowUs - ImuSnapshot_.TimestampUs;
        const bool InsFresh = InsValid && (AgeUs <= 20000U);
        if (InsFresh)
        {
            const GimbalConfig Config = Gimbal_.Config();
            const float Yaw = Gimbal_AxisAngle(Config.Yaw, Ins);
            const float YawSpeed = Gimbal_AxisSpeed(Config.Yaw, Ins);
            (void)Transport_.SendYawState(Yaw, YawSpeed);
        }

        FillDebugSnapshot(NowMs, NowUs);
        vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(1U));
    }
}
} // namespace

void App_GimbalControlTask(void *Argument)
{
    (void)Argument;
    static GimbalControlTaskController Controller;
    Controller.Run();
}

void App_CanTask(void *Argument)
{
    (void)Argument;
    TickType_t LastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        Can_Motor_Process();
        vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(1U));
    }
}
