#include "app_shoot.hpp"

#include "Can_Motor.h"
#include "main.h"

#include "app_math.hpp"

bool ShootController::Init()
{
    Command_ = {};
    Feedback_ = {};
    Initialized_ = true;
    FrictionReady_ = false;
    FeedbackDivider_ = 0U;
    return Initialized_;
}

void ShootController::Update(const ShootCmd &Command)
{
    Command_ = Command;
    if (!Initialized_)
    {
        return;
    }

    const uint32_t Health = Can_Motor_GetHealthFlags();
    const bool LinkOk = Can_Motor_GetLinkState() == CAN_MOTOR_LINK_ONLINE;
    DM_Motor_Feedback_t LeftFb{};
    DM_Motor_Feedback_t RightFb{};
    const bool LeftHasFb = Can_Motor_GetFeedback(DM_MOTOR_LEFT, &LeftFb) == 0U;
    const bool RightHasFb = Can_Motor_GetFeedback(DM_MOTOR_RIGHT, &RightFb) == 0U;
    const bool LeftFault = (Health & (CAN_MOTOR_HEALTH_LEFT_TIMEOUT |
                                       CAN_MOTOR_HEALTH_LEFT_DRIVER_FAULT |
                                       CAN_MOTOR_HEALTH_LEFT_DATA_FAULT |
                                       CAN_MOTOR_HEALTH_BUS_OFF)) != 0U;
    const bool RightFault = (Health & (CAN_MOTOR_HEALTH_RIGHT_TIMEOUT |
                                        CAN_MOTOR_HEALTH_RIGHT_DRIVER_FAULT |
                                        CAN_MOTOR_HEALTH_RIGHT_DATA_FAULT |
                                        CAN_MOTOR_HEALTH_BUS_OFF)) != 0U;
    const bool LeftOnline = LinkOk && LeftHasFb && !LeftFault;
    const bool RightOnline = LinkOk && RightHasFb && !RightFault;

    const bool Enabled = Command.ShootModeCmd == ShootMode::ON;
    const bool FrictionRequested = Enabled && Command.FrictionModeCmd == FrictionMode::ON;
    const float Target = Command.FrictionSpeedRadS > 0.0f
                             ? Command.FrictionSpeedRadS
                             : KShootDefaultFrictionSpeedRadS;
    const float MinimumSpeed =
        Target * (FrictionReady_ ? KFrictionReadyHoldRatio : KFrictionReadyStartRatio);

    FrictionReady_ = FrictionRequested && LeftOnline && RightOnline &&
                      AppMath::Abs(LeftFb.velocity_rad_s) >= MinimumSpeed &&
                      AppMath::Abs(RightFb.velocity_rad_s) >= MinimumSpeed;

    // Preserve the legacy direction convention: left negative, right positive.
    const Can_Motor_Link_State_t Link = Can_Motor_GetLinkState();
    const bool BusReady = (Link != CAN_MOTOR_LINK_INIT) &&
                           (Link != CAN_MOTOR_LINK_INITIALIZING);
    if (BusReady)
    {
        const uint32_t NowMs = HAL_GetTick();
        const bool LeftActive = FrictionRequested && LeftOnline;
        const bool RightActive = FrictionRequested && RightOnline;
        if (LeftActive)
        {
            (void)Can_Motor_LeftFrictionSpeed(-Target);
        }
        if (RightActive)
        {
            (void)Can_Motor_RightFrictionSpeed(Target);
        }
        // Sending zero while disabled/faulted is rate-limited like the old Fric task.
        if ((!LeftActive || !RightActive) &&
            ((uint32_t)(NowMs - LastZeroTxMs_) >= 3U))
        {
            LastZeroTxMs_ = NowMs;
            if (!LeftActive)
            {
                (void)Can_Motor_LeftFrictionSpeed(0.0f);
            }
            if (!RightActive)
            {
                (void)Can_Motor_RightFrictionSpeed(0.0f);
            }
        }
    }

    Feedback_.FrictionLeftSpeedRadS = LeftFb.velocity_rad_s;
    Feedback_.FrictionRightSpeedRadS = RightFb.velocity_rad_s;
    Feedback_.LoaderAngleRad = 0.0f;
    Feedback_.LoaderSpeedRadS = 0.0f;
    Feedback_.LoaderReady = false;
    Feedback_.LoaderTargetFault = false;
    Feedback_.LoaderCommandSubmitted = false;
    Feedback_.Enabled = Enabled && LeftOnline && RightOnline;
    Feedback_.Online = LeftOnline && RightOnline;

    if (++FeedbackDivider_ >= 10U)
    {
        FeedbackDivider_ = 0U; // 100 Hz snapshot cadence is sampled by DebugTask.
    }
}
