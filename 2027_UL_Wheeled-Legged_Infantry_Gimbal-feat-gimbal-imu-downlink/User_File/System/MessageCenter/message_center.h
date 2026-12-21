#ifndef MESSAGE_CENTER_H
#define MESSAGE_CENTER_H

#include "event_queue.h"
#include "message_types.h"
#include "topic.h"

namespace MessageCenter
{
extern Topic<INS_State> INS_State_Topic;
extern Topic<GimbalYawState> Gimbal_Yaw_State_Topic;
extern Topic<INS_State> Gimbal_INS_State_Topic; ///< 外置随动惯性单元，独立于板载姿态发布者。
extern Topic<GimbalYawMotorPosition> Gimbal_Yaw_Motor_Position_Topic;
extern Topic<GimbalCmd> Gimbal_Command_Topic;
extern Topic<GimbalRateInput> Remote_Gimbal_Input_Topic;
extern Topic<ChassisCmd> Chassis_Command_Topic;
extern Topic<ShootCmd> Shoot_Command_Topic;
extern Topic<GimbalFeedback> Gimbal_Feedback_Topic;
extern Topic<ChassisFeedback> Chassis_Feedback_Topic;
extern Topic<ShootFeedback> Shoot_Feedback_Topic;
extern EventQueue<ShootEvent, 8U> Shoot_Event_Queue;
extern Topic<Struct_Client_UI_State> Client_UI_State_Topic;
}

#endif
