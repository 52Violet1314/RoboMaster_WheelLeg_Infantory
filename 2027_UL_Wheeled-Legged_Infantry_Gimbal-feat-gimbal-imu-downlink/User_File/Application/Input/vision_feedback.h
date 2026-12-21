#ifndef VISION_FEEDBACK_H
#define VISION_FEEDBACK_H

#include <cstdint>

/** 控制任务周期调用，默认10ms发送同份惯性姿态、欧拉角差分速度和源时间。 */
void VisionFeedback_Update(uint32_t period_ms = 10U, float bullet_speed_m_s = 16.0f, uint8_t mode = 0U, uint32_t max_age_ms = 126U);

#endif
