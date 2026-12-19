#include "Log.h"

/* 弱默认实现：不链接 Log.cpp 时仍可编译，打印退化为空操作。
 * STM32 工程链接 Log.cpp 后，其中的强符号会覆盖这里的定义。 */

__attribute__((weak)) void Log_Init(void) {}
__attribute__((weak)) void uart_print(const char *fmt, ...) { (void)fmt; }
__attribute__((weak)) int uart_try_print(const char *data, uint16_t len)
{
    (void)data;
    (void)len;
    return 0;
}
__attribute__((weak)) void uart_print_blocking(const char *fmt, ...) { (void)fmt; }

__attribute__((weak)) void Log_DiagLatchFault(uint32_t bits) { (void)bits; }
__attribute__((weak)) void Log_DiagLatchTimeout(uint32_t mask) { (void)mask; }
__attribute__((weak)) void Log_DiagLatchDriver(uint32_t mask) { (void)mask; }
__attribute__((weak)) void Log_DiagNoteLqrRevoke(uint32_t reason) { (void)reason; }

__attribute__((weak)) void Log_StepClimbDataPrint(const Classic_Data_t *data, bool lqr_enabled,
                                                  bool lqr_startup_qualified, bool motor_fault,
                                                  bool lqr_switch, bool ch6, bool stale,
                                                  bool landing_soft, uint32_t timeout_mask,
                                                  uint32_t driver_mask)
{
    (void)data; (void)lqr_enabled; (void)lqr_startup_qualified; (void)motor_fault;
    (void)lqr_switch; (void)ch6; (void)stale; (void)landing_soft;
    (void)timeout_mask; (void)driver_mask;
}
__attribute__((weak)) void Log_StepClimbLegLengthTestDataPrint(const Classic_Data_t *data,
                                                               float target_m)
{
    (void)data; (void)target_m;
}
__attribute__((weak)) void Log_StepClimbSwingTestDataPrint(const Classic_Data_t *data,
                                                            float target_rad)
{
    (void)data; (void)target_rad;
}
__attribute__((weak)) void Log_GroundDetectionDataPrint(const Classic_Data_t *data, bool active)
{
    (void)data; (void)active;
}
__attribute__((weak)) void Log_ControlHealthDataPrint(bool imu_snapshot_updated,
                                                      bool remote_snapshot_updated,
                                                      bool motor_snapshot_updated,
                                                      bool motor_feedback_fault,
                                                      bool hip_driver_fault,
                                                      const Motor_ControlSnapshot_t *motor_snapshot)
{
    (void)imu_snapshot_updated; (void)remote_snapshot_updated;
    (void)motor_snapshot_updated; (void)motor_feedback_fault;
    (void)hip_driver_fault; (void)motor_snapshot;
}
__attribute__((weak)) void Log_LegDataPrint(Classic_Data_t *pClassicData) { (void)pClassicData; }
__attribute__((weak)) void Log_MotorDataPrint(Classic_Data_t *pClassicData) { (void)pClassicData; }
__attribute__((weak)) void Log_ImuDataPrint(Classic_Data_t *pClassicData) { (void)pClassicData; }
__attribute__((weak)) void Log_LegLengthPidDataPrint(Classic_Data_t *pClassicData)
{
    (void)pClassicData;
}
__attribute__((weak)) void Log_LqrStateDataPrint(Classic_Data_t *pClassicData)
{
    (void)pClassicData;
}
__attribute__((weak)) void Log_KalmanDataPrint(Classic_Data_t *pClassicData, float cal_dt)
{
    (void)pClassicData; (void)cal_dt;
}
__attribute__((weak)) void Log_StateDataPrint(Classic_Data_t *pClassicData)
{
    (void)pClassicData;
}
__attribute__((weak)) void Log_GimbalLinkRemoteDiag(const Remote_ControlSnapshot_t *remote,
                                                    uint8_t remote_received, uint8_t enabled,
                                                    uint8_t vision, uint8_t send_result,
                                                    const uint8_t data[8])
{
    (void)remote; (void)remote_received; (void)enabled; (void)vision;
    (void)send_result; (void)data;
}
