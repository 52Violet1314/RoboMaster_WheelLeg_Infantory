#ifndef __APP_CHASSIS_YAW_STATE_HPP__
#define __APP_CHASSIS_YAW_STATE_HPP__

#include <stdbool.h>

#include "app_Data_Task.hpp"

/* 0: 原遥控转向及松杆锁角；1: 跟随云台惯性 yaw。 */
#ifndef CHASSIS_YAW_FOLLOW_GIMBAL
#define CHASSIS_YAW_FOLLOW_GIMBAL 1
#endif

void ChassisYawState_Update(Classic_Data_t *data, bool yaw_angle_hold_enable);

#endif
