#ifndef H7_BOARD_CONFIG_H
#define H7_BOARD_CONFIG_H

#include "fdcan.h"
#include "usart.h"

/** 当前构建目标的物理硬件资源；不决定应用源码，也不保存板间通信路由。 */
struct BoardHardware
{
    FDCAN_HandleTypeDef *gimbal_yaw_bus;
    FDCAN_HandleTypeDef *gimbal_pitch_bus;
    FDCAN_HandleTypeDef *chassis_wheel_bus;
    FDCAN_HandleTypeDef *chassis_steer_bus;
    FDCAN_HandleTypeDef *shoot_bus;
    bool imu;
    bool flash;
    bool adc;
    bool power;
    bool indicators;
    bool usb_debug;
    UART_HandleTypeDef *referee_uart; ///< H7_APP_CLIENT_UI 启用时由 System_Init 独占绑定。
    UART_HandleTypeDef *gimbal_imu_uart = nullptr; ///< 外置惯性接收；为空时沿用板载姿态。
    UART_HandleTypeDef *gimbal_keyboard_uart = nullptr; ///< 图传0x0304，与裁判解析器共用接收入口。
    UART_HandleTypeDef *vision_uart = nullptr; ///< 保留的扩展串口绑定，当前云台视觉使用USB。
    FDCAN_HandleTypeDef *shoot_loader_bus = nullptr; ///< 达妙拨弹电机总线；为空时沿用既有DJI拨弹配置。
};

const BoardHardware &BoardConfig_Get(void);

#endif
