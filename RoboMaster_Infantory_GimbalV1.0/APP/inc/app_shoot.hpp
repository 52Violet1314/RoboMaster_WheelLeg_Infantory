#ifndef APP_SHOOT_HPP
#define APP_SHOOT_HPP

#include "app_message_types.hpp"

#include <cstdint>

/** default DM friction wheel target speed on the legacy board (rad/s). */
constexpr float KShootDefaultFrictionSpeedRadS = 20.0f;

/** Friction-wheel / loader application controller.
 *  Matches the 2027 Shoot state machine for the legacy board:
 *  left/right DM friction wheels on FDCAN1, no loader present.
 */
class ShootController
{
public:
    ShootController() = default;

    bool Init();
    void Update(const ShootCmd &Command);
    bool FrictionReady() const { return FrictionReady_; }
    bool LoaderReady() const { return false; }
    ShootFeedback GetFeedback() const { return Feedback_; }
    const ShootCmd &Command() const { return Command_; }

    static constexpr bool KLoaderPresent = false;
    static constexpr float KFrictionReadyStartRatio = 0.80f;
    static constexpr float KFrictionReadyHoldRatio = 0.70f;

private:
    ShootCmd Command_{};
    ShootFeedback Feedback_{};
    bool Initialized_ = false;
    bool FrictionReady_ = false;
    uint8_t FeedbackDivider_ = 0U;
    uint32_t LastZeroTxMs_ = 0U;
};

#endif
