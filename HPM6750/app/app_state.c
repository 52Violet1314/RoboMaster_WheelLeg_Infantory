/*
 * app_state.c —— 全局状态实现
 */
#include "app_state.h"

#include <string.H>

App_State_t g_App;

void App_State_Init(void)
{
    memset(&g_App, 0, sizeof(g_App));

    g_App.Mode   = APP_MODE_INIT;
    g_App.Fault  = APP_FAULT_NONE;

    g_App.Target.Leg_Length_M = LEG_LEN_DEFAULT_M;
    g_App.Target.Enable       = false;

    g_App.Leg[LEG_L].L0_M = LEG_LEN_DEFAULT_M;
    g_App.Leg[LEG_R].L0_M = LEG_LEN_DEFAULT_M;
}

const char *App_Mode_Name(App_Mode_t Mode)
{
    switch (Mode) {
    case APP_MODE_INIT:     return "INIT";
    case APP_MODE_DISABLED: return "DISABLED";
    case APP_MODE_CALIB:    return "CALIB";
    case APP_MODE_READY:    return "READY";
    case APP_MODE_BALANCE:  return "BALANCE";
    case APP_MODE_FAULT:    return "FAULT";
    default:                return "?";
    }
}

void App_State_Snapshot_Imu(App_Imu_t *Out)
{
    if (Out == NULL) {
        return;
    }
    /* 各浮点字段都是 32 位对齐，单指令读写不会撕裂；
     * 极短时间内可能取到跨周期的混合值，控制上可忽略（1ms 内姿态变化极小）。 */
    *Out = g_App.Imu;
}
