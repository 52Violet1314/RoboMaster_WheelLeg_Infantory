#ifndef USB_VISION_H
#define USB_VISION_H

#include <cstdint>

/** USB 40字节参考，应用坐标Yaw左转正、Pitch抬头正，SI单位。 */
struct Struct_USB_Vision_Reference
{
    float yaw_rad = 0.0f;
    float pitch_rad = 0.0f;
    float distance_m = 0.0f;
    float target_spin_rad_s = 0.0f;
    float yaw_velocity_rad_s = 0.0f;
    float pitch_velocity_rad_s = 0.0f;
    float yaw_acceleration_rad_s2 = 0.0f;
    float pitch_acceleration_rad_s2 = 0.0f;
    uint64_t received_us = 0U;
    uint32_t received_ms = 0U;
    uint32_t sequence = 0U;
    uint8_t target_id = 0U;
    bool fire_advice = false;
    bool valid = false;
};

/** 同一姿态快照的32字节反馈，Pitch在编码边界反号。 */
struct Struct_USB_Vision_Feedback
{
    float roll_rad = 0.0f;
    float pitch_rad = 0.0f;
    float yaw_rad = 0.0f;
    float bullet_speed_m_s = 0.0f;
    float yaw_velocity_rad_s = 0.0f;
    float pitch_velocity_rad_s = 0.0f;
    uint32_t sampled_ms = 0U;
    uint8_t mode = 0U;
    uint8_t age = 0xFFU;
};

/** TransportTask在启动USB设备前注册唯一CDC接收者。 */
void USBVision_Init();
/** USB中断唯一写入者，按固定长度解析拆帧、粘帧。 */
void USBVision_Receive(uint8_t* bytes, uint16_t size);
/** 原子读取完整快照，不刷新接收时间。 */
bool USBVision_ReadLatest(Struct_USB_Vision_Reference& reference);
/** 返回USBD状态，忙时跳过，BSP持有在途缓冲。 */
uint8_t USBVision_SendFeedback(const Struct_USB_Vision_Feedback& feedback);

#endif
