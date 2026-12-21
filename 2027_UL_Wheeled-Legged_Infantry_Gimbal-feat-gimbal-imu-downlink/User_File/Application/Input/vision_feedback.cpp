#include "vision_feedback.h"

#include "Gimbal_Config.h"
#include "message_center.h"
#include "usb_vision.h"

#include <cmath>

namespace
{
uint32_t last_send_ms;
uint32_t last_sequence;
uint64_t last_sample_us;
bool sampled;
Struct_USB_Vision_Feedback feedback;
const Struct_Gimbal_Config config = Gimbal_Default_Config();
}

void VisionFeedback_Update(uint32_t period_ms, float bullet_speed_m_s, uint8_t mode, uint32_t max_age_ms)
{
    const uint32_t now_ms = HAL_GetTick();
    const auto sample = MessageCenter::Gimbal_INS_State_Topic.ReadWithMeta();
    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    feedback.age = 0xFFU;
    if (sample.valid && now_us >= sample.timestamp_us)
    {
        const auto& ins = sample.data;
        const float angles[] = {ins.roll_rad, ins.pitch_rad, ins.yaw_rad};
        const float yaw = config.yaw.angle_sign * angles[static_cast<unsigned>(config.yaw.angle_axis)];
        const float pitch = config.pitch.angle_sign * angles[static_cast<unsigned>(config.pitch.angle_axis)];
        if (std::isfinite(ins.roll_rad) && std::isfinite(yaw) && std::isfinite(pitch))
        {
            if (!sampled || sample.sequence != last_sequence)
            {
                feedback.yaw_velocity_rad_s = 0.0f;
                feedback.pitch_velocity_rad_s = 0.0f;
                if (sampled && sample.timestamp_us > last_sample_us)
                {
                    const float dt_s = static_cast<float>(sample.timestamp_us - last_sample_us) * 1.0e-6f;
                    constexpr float TWO_PI = 6.283185307179586f;
                    feedback.yaw_velocity_rad_s = std::remainder(yaw - feedback.yaw_rad, TWO_PI) / dt_s;
                    feedback.pitch_velocity_rad_s = (pitch - feedback.pitch_rad) / dt_s;
                }
                feedback.roll_rad = ins.roll_rad;
                feedback.yaw_rad = yaw;
                feedback.pitch_rad = pitch;
                feedback.sampled_ms = static_cast<uint32_t>(sample.timestamp_us / 1000U);
                sampled = true;
                last_sequence = sample.sequence;
                last_sample_us = sample.timestamp_us;
            }
            const uint64_t age_ms = (now_us - sample.timestamp_us) / 1000U;
            if (age_ms <= 126U && (max_age_ms == 0U || age_ms <= max_age_ms)) { feedback.age = 0x80U | static_cast<uint8_t>(age_ms); }
        }
    }
    if (now_ms - last_send_ms < period_ms) { return; }
    last_send_ms = now_ms;
    feedback.mode = mode;
    feedback.bullet_speed_m_s = bullet_speed_m_s;
    (void)USBVision_SendFeedback(feedback);
}
