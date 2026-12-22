#ifndef APP_TRANSPORT_HPP
#define APP_TRANSPORT_HPP

#include "app_message_types.hpp"
#include "gimbal_link_protocol.h"

#include <cstdint>

/** Dual-board CAN link on FDCAN2 (1 Mbit/s classic std frames). */
class GimbalTransport
{
public:
    struct Diagnostics
    {
        uint32_t RxRateFrames = 0U;
        uint32_t RxChassisFrames = 0U;
        uint32_t RxInvalidFrames = 0U;
        uint32_t RxDuplicateFrames = 0U;
        uint32_t TxYawFrames = 0U;
        uint32_t TxChassisFrames = 0U;
        uint32_t TxMouseFrames = 0U;
        uint32_t TxDropFrames = 0U;
        uint32_t LastValidRxMs = 0U;
        uint8_t LastRateSequence = 0U;
        uint8_t LastChassisSequence = 0U;
        bool Online = false;
    };

    bool Init();
    void Poll(uint32_t NowMs);

    bool IsOnline() const { return Online_; }
    uint32_t OfflineDurationMs(uint32_t NowMs) const;
    bool ReadRateInput(GimbalRateInput &Input, uint32_t NowMs) const;
    bool ReadChassisFeedback(ChassisFeedback &Feedback, uint32_t NowMs) const;
    Diagnostics GetDiagnostics() const;

    bool SendYawState(float YawRad, float YawSpeedRadS);
    bool SendChassisCommand(const ChassisCmd &Command, uint32_t NowMs);
    bool SendMouseCommand(uint8_t Command);

    static void OnCanRxFromISR(uint32_t Id, const uint8_t *Data, uint8_t Length);

private:
    bool SendFrame(uint16_t Id, const uint8_t Bytes[GIMBAL_LINK_PAYLOAD_SIZE]);
    static constexpr uint32_t KCommandMaxAgeMs = 100U;

    bool Initialized_ = false;
    bool Online_ = false;
    uint32_t LastValidRxMs_ = 0U;
    uint8_t DownlinkSequence_ = 0U;
    uint32_t LastChassisTxMs_ = 0U;

    GimbalRateInput RateInput_{};
    bool RateValid_ = false;
    uint32_t RateReceivedMs_ = 0U;
    uint8_t RateLastSequence_ = 0U;
    bool RateHasSequence_ = false;
    uint32_t RateLastValidMs_ = 0U;

    ChassisFeedback ChassisFeedback_{};
    bool ChassisValid_ = false;
    uint32_t ChassisReceivedMs_ = 0U;
    uint8_t ChassisLastSequence_ = 0U;
    bool ChassisHasSequence_ = false;
    uint32_t ChassisLastValidMs_ = 0U;

    Diagnostics Diagnostics_{};
};

extern "C" void GimbalTransport_OnCanRxFromISR(uint32_t Id, const uint8_t *Data, uint8_t Length);

#endif
