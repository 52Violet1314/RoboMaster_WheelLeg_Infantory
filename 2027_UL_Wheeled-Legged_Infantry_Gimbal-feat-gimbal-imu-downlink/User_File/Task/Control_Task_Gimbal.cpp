/**
 * @file Control_Task_Gimbal.cpp
 * @brief GimbalBoard 的 High1、1 kHz 控制任务。
 * @details 阻塞等待线程标志；先处理板间反馈，再由 RobotCmd 输出本地云台/发射和
 *          远端底盘命令，最后更新 Gimbal/Shoot。周期内不等待 CAN/电机执行，
 *          不负责遥控/视觉解析或动态路由。
 */
#include "Gimbal.h"
#include "RobotCmd.h"
#include "gimbal_input.h"
#include "sys_imu.h"
#include "Shoot.h"
#include "board_transport.h"
#include "message_center.h"
#include "output.h"
#include "remote_publisher.h"
#include "Init.h"
#include "cmsis_os2.h"

#if H7_CLIENT_UI
#include "ClientUI.h"
#endif

extern "C" void Control_Task(void *)
{
    osThreadSetPriority(osThreadGetId(), osPriorityHigh1);
    if (System_Init_GetState() == SYSTEM_INIT_FATAL)
    {
        for (;;)
        {
            osDelay(1000U);
        }
    }

    if (!BoardTransport_Init())
    {
        for (;;)
        {
            osDelay(1000U);
        }
    }
    static LocalPublisher<GimbalCmd> gimbal_output(MessageCenter::Gimbal_Command_Topic);
    static RemotePublisher<ChassisCmd> chassis_output;
    static LocalPublisher<ShootCmd> shoot_output(MessageCenter::Shoot_Command_Topic);
    if (!RobotCmd_Init(gimbal_output.Bind(), chassis_output.Bind(), shoot_output.Bind(), true))
    {
        for (;;)
        {
            osDelay(1000U);
        }
    }
    GimbalInput_Init();
    if (!Gimbal_Init())
    {
        for (;;)
        {
            osDelay(1000U);
        }
    }
    (void)Shoot_Init();

    for (;;)
    {
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);
        BoardTransport_Poll();
        System_Gimbal_IMU_Update();
        GimbalInput_Update();
        RobotCmd_Update();
        Gimbal_Update();
        (void) BoardTransport_SendGimbalYawState();
        Shoot_Update();
        GimbalInput_SendMouseCommand();
#if H7_CLIENT_UI
        ClientUI_Capture();
#endif
    }
}
