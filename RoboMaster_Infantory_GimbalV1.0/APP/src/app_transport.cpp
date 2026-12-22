#include "app_transport.hpp"

#include "fdcan.h"
#include "stm32h7xx_hal.h"

#include "app_math.hpp"
#include <cstring>

namespace
{
struct RxSlot
{
    uint8_t Data[GIMBAL_LINK_PAYLOAD_SIZE] = {};
    uint32_t TickMs = 0U;
    uint32_t Sequence = 0U;
    bool Pending = false;
};

RxSlot GRateSlot;
RxSlot GChassisSlot;
volatile uint32_t GIsrRxCount = 0U;
volatile uint32_t GIsrInvalidCount = 0U;
volatile bool GBusoffPending = false;
} // namespace

void GimbalTransport::OnCanRxFromISR(uint32_t Id, const uint8_t *Data, uint8_t Length)
{
    if ((Id != GIMBAL_LINK_UPLINK_ID) || (Data == nullptr) ||
        (Length != GIMBAL_LINK_PAYLOAD_SIZE))
    {
        return;
    }
    GIsrRxCount++;
    uint8_t Type = 0U;
    if (!GimbalLink_GetMessageType(Data, Length, &Type))
    {
        GIsrInvalidCount++;
        return;
    }
    RxSlot *Slot = nullptr;
    if (Type == GIMBAL_LINK_RATE_INPUT)
    {
        Slot = &GRateSlot;
    }
    else if (Type == GIMBAL_LINK_CHASSIS_FEEDBACK)
    {
        Slot = &GChassisSlot;
    }
    if (Slot == nullptr)
    {
        return;
    }
    for (uint8_t I = 0U; I < GIMBAL_LINK_PAYLOAD_SIZE; ++I)
    {
        Slot->Data[I] = Data[I];
    }
    Slot->TickMs = HAL_GetTick();
    Slot->Sequence++;
    Slot->Pending = true;
}

extern "C" void GimbalTransport_OnCanRxFromISR(uint32_t Id, const uint8_t *Data, uint8_t Length)
{
    GimbalTransport::OnCanRxFromISR(Id, Data, Length);
}

extern "C" void GimbalTransport_OnCanErrorFromISR(void)
{
    GBusoffPending = true;
}

bool GimbalTransport::Init()
{
    Initialized_ = false;
    Online_ = false;
    LastValidRxMs_ = 0U;
    DownlinkSequence_ = 0U;
    LastChassisTxMs_ = 0U;
    RateInput_ = {};
    RateValid_ = false;
    RateHasSequence_ = false;
    ChassisFeedback_ = {};
    ChassisValid_ = false;
    ChassisHasSequence_ = false;
    Diagnostics_ = {};
    GRateSlot = {};
    GChassisSlot = {};

    FDCAN_FilterTypeDef Filter = {};
    Filter.IdType = FDCAN_STANDARD_ID;
    Filter.FilterIndex = 0U;
    Filter.FilterType = FDCAN_FILTER_MASK;
    Filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    Filter.FilterID1 = GIMBAL_LINK_UPLINK_ID;
    Filter.FilterID2 = 0x7FFU;
    if (HAL_FDCAN_ConfigFilter(&hfdcan2, &Filter) != HAL_OK)
    {
        return false;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return false;
    }
    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
        return false;
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
    {
        return false;
    }
    Initialized_ = true;
    return true;
}

void GimbalTransport::Poll(uint32_t NowMs)
{
    if (!Initialized_)
    {
        return;
    }
    if (GBusoffPending)
    {
        GBusoffPending = false;
        (void)HAL_FDCAN_Stop(&hfdcan2);
        if (HAL_FDCAN_Start(&hfdcan2) == HAL_OK)
        {
            (void)HAL_FDCAN_ActivateNotification(&hfdcan2,
                                                 FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U);
        }
    }
    Diagnostics_.RxInvalidFrames = GIsrInvalidCount;

    uint8_t RateBytes[GIMBAL_LINK_PAYLOAD_SIZE] = {};
    uint32_t RateTick = 0U;
    bool RateAvailable = false;
    uint8_t ChassisBytes[GIMBAL_LINK_PAYLOAD_SIZE] = {};
    uint32_t ChassisTick = 0U;
    bool ChassisAvailable = false;

    const uint32_t Primask = __get_PRIMASK();
    __disable_irq();
    if (GRateSlot.Pending)
    {
        for (uint8_t I = 0U; I < GIMBAL_LINK_PAYLOAD_SIZE; ++I)
        {
            RateBytes[I] = GRateSlot.Data[I];
        }
        RateTick = GRateSlot.TickMs;
        GRateSlot.Pending = false;
        RateAvailable = true;
    }
    if (GChassisSlot.Pending)
    {
        for (uint8_t I = 0U; I < GIMBAL_LINK_PAYLOAD_SIZE; ++I)
        {
            ChassisBytes[I] = GChassisSlot.Data[I];
        }
        ChassisTick = GChassisSlot.TickMs;
        GChassisSlot.Pending = false;
        ChassisAvailable = true;
    }
    __DMB();
    __set_PRIMASK(Primask);

    if (RateAvailable)
    {
        GimbalLink_RateInput Input{};
        uint8_t Sequence = 0U;
        const bool AgeOk = (uint32_t)(NowMs - RateTick) <= KCommandMaxAgeMs;
        if (AgeOk && GimbalLink_DecodeRateInput(RateBytes, sizeof(RateBytes), &Input, &Sequence))
        {
            if (RateHasSequence_ &&
                (uint32_t)(RateTick - RateLastValidMs_) <= KCommandMaxAgeMs &&
                !GimbalLink_SequenceNewer(Sequence, RateLastSequence_))
            {
                Diagnostics_.RxDuplicateFrames++;
            }
            else
            {
                RateInput_.YawSpeedRadS = Input.yaw_speed_rad_s;
                RateInput_.PitchSpeedRadS = Input.pitch_speed_rad_s;
                RateInput_.Enabled = Input.enabled;
                RateInput_.AutoaimRequested = Input.autoaim_requested;
                RateInput_.FrictionRequested = Input.friction_requested;
                RateValid_ = true;
                RateReceivedMs_ = RateTick;
                RateLastSequence_ = Sequence;
                RateHasSequence_ = true;
                RateLastValidMs_ = RateTick;
                Diagnostics_.RxRateFrames++;
                Diagnostics_.LastRateSequence = Sequence;
                LastValidRxMs_ = RateTick;
                Online_ = true;
            }
        }
        else
        {
            Diagnostics_.RxInvalidFrames++;
        }
    }

    if (ChassisAvailable)
    {
        GimbalLink_ChassisFeedback Input{};
        uint8_t Sequence = 0U;
        const bool AgeOk = (uint32_t)(NowMs - ChassisTick) <= KCommandMaxAgeMs;
        if (AgeOk && GimbalLink_DecodeChassisFeedback(ChassisBytes, sizeof(ChassisBytes),
                                                       &Input, &Sequence))
        {
            if (ChassisHasSequence_ &&
                (uint32_t)(ChassisTick - ChassisLastValidMs_) <= KCommandMaxAgeMs &&
                !GimbalLink_SequenceNewer(Sequence, ChassisLastSequence_))
            {
                Diagnostics_.RxDuplicateFrames++;
            }
            else
            {
                ChassisFeedback_.VelocityXMS = Input.velocity_x_m_s;
                ChassisFeedback_.VelocityYMS = Input.velocity_y_m_s;
                ChassisFeedback_.AngularVelocityRadS = Input.angular_velocity_rad_s;
                ChassisFeedback_.Enabled = Input.enabled;
                ChassisFeedback_.Online = Input.online;
                ChassisValid_ = true;
                ChassisReceivedMs_ = ChassisTick;
                ChassisLastSequence_ = Sequence;
                ChassisHasSequence_ = true;
                ChassisLastValidMs_ = ChassisTick;
                Diagnostics_.RxChassisFrames++;
                Diagnostics_.LastChassisSequence = Sequence;
                LastValidRxMs_ = ChassisTick;
                Online_ = true;
            }
        }
        else
        {
            Diagnostics_.RxInvalidFrames++;
        }
    }

    if (Online_ && ((uint32_t)(NowMs - LastValidRxMs_) > KCommandMaxAgeMs))
    {
        Online_ = false;
    }
    Diagnostics_.Online = Online_;
    Diagnostics_.LastValidRxMs = LastValidRxMs_;
}

uint32_t GimbalTransport::OfflineDurationMs(uint32_t NowMs) const
{
    if (LastValidRxMs_ == 0U)
    {
        return NowMs;
    }
    return (uint32_t)(NowMs - LastValidRxMs_);
}

bool GimbalTransport::ReadRateInput(GimbalRateInput &Input, uint32_t NowMs) const
{
    if (!RateValid_ || ((uint32_t)(NowMs - RateReceivedMs_) > KCommandMaxAgeMs))
    {
        return false;
    }
    Input = RateInput_;
    return true;
}

bool GimbalTransport::ReadChassisFeedback(ChassisFeedback &Feedback, uint32_t NowMs) const
{
    if (!ChassisValid_ || ((uint32_t)(NowMs - ChassisReceivedMs_) > KCommandMaxAgeMs))
    {
        return false;
    }
    Feedback = ChassisFeedback_;
    return true;
}

GimbalTransport::Diagnostics GimbalTransport::GetDiagnostics() const
{
    return Diagnostics_;
}

bool GimbalTransport::SendFrame(uint16_t Id, const uint8_t Bytes[GIMBAL_LINK_PAYLOAD_SIZE])
{
    if (!Initialized_)
    {
        return false;
    }
    FDCAN_TxHeaderTypeDef Header = {};
    Header.Identifier = Id;
    Header.IdType = FDCAN_STANDARD_ID;
    Header.TxFrameType = FDCAN_DATA_FRAME;
    Header.DataLength = FDCAN_DLC_BYTES_8;
    Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    Header.BitRateSwitch = FDCAN_BRS_ON;
    Header.FDFormat = FDCAN_FD_CAN;
    Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    Header.MessageMarker = 0U;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &Header, (uint8_t *)Bytes) != HAL_OK)
    {
        Diagnostics_.TxDropFrames++;
        return false;
    }
    return true;
}

bool GimbalTransport::SendYawState(float YawRad, float YawSpeedRadS)
{
    if (!AppMath::IsFinite(YawRad) || !AppMath::IsFinite(YawSpeedRadS))
    {
        return false;
    }
    constexpr float KTwoPi = 6.28318530717958647692f;
    const GimbalLink_YawState State{AppMath::Remainder(YawRad, KTwoPi), YawSpeedRadS};
    uint8_t Bytes[GIMBAL_LINK_PAYLOAD_SIZE];
    if (!GimbalLink_EncodeYawState(&State, Bytes))
    {
        return false;
    }
    if (!SendFrame(GIMBAL_LINK_YAW_STATE_ID, Bytes))
    {
        return false;
    }
    Diagnostics_.TxYawFrames++;
    return true;
}

bool GimbalTransport::SendChassisCommand(const ChassisCmd &Command, uint32_t NowMs)
{
    if ((uint32_t)(NowMs - LastChassisTxMs_) < 10U)
    {
        return false;
    }
    LastChassisTxMs_ = NowMs;
    GimbalLink_ChassisCommand Raw{};
    Raw.velocity_x_m_s = Command.VelocityXMS;
    Raw.velocity_y_m_s = Command.VelocityYMS;
    Raw.angular_velocity_rad_s = Command.AngularVelocityRadS;
    Raw.mode = static_cast<uint8_t>(Command.Mode);
    uint8_t Bytes[GIMBAL_LINK_PAYLOAD_SIZE];
    if (!GimbalLink_EncodeChassisCommand(&Raw, DownlinkSequence_, Bytes))
    {
        return false;
    }
    if (!SendFrame(GIMBAL_LINK_DOWNLINK_ID, Bytes))
    {
        return false;
    }
    DownlinkSequence_++;
    Diagnostics_.TxChassisFrames++;
    return true;
}

bool GimbalTransport::SendMouseCommand(uint8_t Command)
{
    uint8_t Bytes[GIMBAL_LINK_PAYLOAD_SIZE];
    if (!GimbalLink_EncodeMouseCommand(Command, DownlinkSequence_, Bytes))
    {
        return false;
    }
    if (!SendFrame(GIMBAL_LINK_DOWNLINK_ID, Bytes))
    {
        return false;
    }
    DownlinkSequence_++;
    Diagnostics_.TxMouseFrames++;
    return true;
}
