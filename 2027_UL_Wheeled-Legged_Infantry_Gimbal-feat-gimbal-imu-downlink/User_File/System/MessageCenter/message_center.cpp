#include "message_center.h"

namespace MessageCenter
{
Topic<INS_State> INS_State_Topic;
Topic<GimbalYawState> Gimbal_Yaw_State_Topic;
Topic<INS_State> Gimbal_INS_State_Topic;
Topic<GimbalYawMotorPosition> Gimbal_Yaw_Motor_Position_Topic;
Topic<GimbalCmd> Gimbal_Command_Topic;
Topic<GimbalRateInput> Remote_Gimbal_Input_Topic;
Topic<ChassisCmd> Chassis_Command_Topic;
Topic<ShootCmd> Shoot_Command_Topic;
Topic<GimbalFeedback> Gimbal_Feedback_Topic;
Topic<ChassisFeedback> Chassis_Feedback_Topic;
Topic<ShootFeedback> Shoot_Feedback_Topic;
EventQueue<ShootEvent, 8U> Shoot_Event_Queue;
Topic<Struct_Client_UI_State> Client_UI_State_Topic;
}
