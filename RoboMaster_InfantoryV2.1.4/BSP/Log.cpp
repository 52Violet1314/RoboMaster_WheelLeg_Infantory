#include "Log.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "usart.h"
#include "bsp_fdcan.h"
#include "Ground_clearance_detection.h"
#include "app_stand_state.hpp"
#include "app_step_climb_demo.hpp"
#include "app_leg_control.hpp"
#include "app_Task.hpp"
#include "wheel_kalman_fliter.h"
#include "arm_math.h"
#include <cstdarg>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <math.h>

/* 控制参考量定义在 CalculateTask.cpp；C++ 内部链接即可。 */
extern float theta_ref;
extern float d_theta_ref;
extern float d_theta_L_ref;
extern float d_theta_R_ref;
extern float theta_L_ref;
extern float theta_R_ref;

/* -------------------------------------------------------------------------- */
/* 串口输出底层                                                                */
/* -------------------------------------------------------------------------- */

static SemaphoreHandle_t uart_dma_done = NULL;

/* DMA 双缓冲（放在 SRAM4/RAM_D1，DTCM DMA 不可达）。 */
static char uart_dma_buf[2][UART_BUFFER_SIZE]
    __attribute__((aligned(32), section(".sram4")));
static uint8_t uart_dma_buf_idx = 0;
static volatile uint8_t s_log_console_ready = 0U;

void Log_Init(void) {
  if (uart_dma_done == NULL) {
    uart_dma_done = xSemaphoreCreateBinary();
  }
  if (uart_dma_done != NULL) {
    xSemaphoreGive(uart_dma_done);
  }
  s_log_console_ready = 1U;
  (void)setvbuf(stdout, NULL, _IONBF, 0);
}

/* 强符号覆盖 Core/Src/syscalls.c 的弱 _write。printf 只在 Log_Init 后输出。 */
extern "C" int _write(int file, char *ptr, int len) {
  (void)file;
  if ((s_log_console_ready == 0U) || (ptr == NULL) || (len <= 0)) return 0;
  return (HAL_UART_Transmit(&huart1, (uint8_t *)ptr, (uint16_t)len,
                            HAL_MAX_DELAY) == HAL_OK) ? len : 0;
}

/* DMA 发送完成回调（在 USART1_IRQHandler → UART_EndTransmit_IT 中调用）。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1 && uart_dma_done != NULL) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(uart_dma_done, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

/* UART 打印函数（DMA 方式 + 双缓冲 + 信号量同步）。
 * H7 DMA TX 流程：DMA TC 中断搬运完 → UART TC 中断发完最后一字节 → 回调。 */
void uart_print(const char *fmt, ...) {
  if (fmt == NULL) return;

  /* 等待上一次 DMA 传输完成（调度器启动前 sem=NULL，跳过）。 */
  if (uart_dma_done != NULL) {
    xSemaphoreTake(uart_dma_done, pdMS_TO_TICKS(20));
  }

  uart_dma_buf_idx ^= 1;
  char *buf = uart_dma_buf[uart_dma_buf_idx];

  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buf, UART_BUFFER_SIZE, fmt, args);
  va_end(args);

  if (len > 0) {
    /* DCache 写回：H7 DMA 读物理 RAM，需确保缓存已刷新。 */
    SCB_CleanDCache_by_Addr((uint32_t *)buf, (len + 31) & ~31);
    HAL_UART_Transmit_DMA(&huart1, (uint8_t *)buf, (uint16_t)len);
  }
}

int uart_try_print(const char *data, uint16_t len) {
  if (data == NULL || len == 0U || len >= UART_BUFFER_SIZE || uart_dma_done == NULL)
    return 0;
  if (xSemaphoreTake(uart_dma_done, 0) != pdTRUE) return 0;
  uart_dma_buf_idx ^= 1;
  char *buf = uart_dma_buf[uart_dma_buf_idx];
  memcpy(buf, data, len);
  SCB_CleanDCache_by_Addr((uint32_t *)buf, (len + 31U) & ~31U);
  if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)buf, len) != HAL_OK) {
    xSemaphoreGive(uart_dma_done);
    return 0;
  }
  return 1;
}

/* 阻塞式打印：轮询 HAL_UART_Transmit，不依赖 DMA / RTOS 原语。
 * 适用场景：调度器启动前、临界区、断言失败后。
 * 注意：不要在 ISR 中调用 —— 轮询会长时间占用 CPU。 */
void uart_print_blocking(const char *fmt, ...) {
  if (fmt == NULL) return;
  char buf[BLOCKING_PRINT_BUF_SIZE];

  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (len <= 0) return;
  if ((size_t)len >= sizeof(buf)) len = (int)(sizeof(buf) - 1);

  HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, HAL_MAX_DELAY);
}

/* -------------------------------------------------------------------------- */
/* 诊断状态                                                                    */
/* -------------------------------------------------------------------------- */

/* 故障位锁存至复位：bit0电机、bit1 IMU、bit2遥控。 */
static uint32_t s_diag_fault_latched = 0U;
static uint32_t s_diag_timeout_latched = 0U;
static uint32_t s_diag_driver_latched = 0U;
static uint32_t s_diag_uart_dropped = 0U;
static uint32_t s_diag_lqr_revoke_reason = 0U;
static uint32_t s_diag_lqr_revoke_count = 0U;

void Log_DiagLatchFault(uint32_t bits) { s_diag_fault_latched |= bits; }
void Log_DiagLatchTimeout(uint32_t mask) { s_diag_timeout_latched |= mask; }
void Log_DiagLatchDriver(uint32_t mask) { s_diag_driver_latched |= mask; }
void Log_DiagNoteLqrRevoke(uint32_t reason) {
  s_diag_lqr_revoke_reason = reason;
  ++s_diag_lqr_revoke_count;
}

/* -------------------------------------------------------------------------- */
/* 调试数据打印                                                                */
/* -------------------------------------------------------------------------- */

void Log_StepClimbDataPrint(const Classic_Data_t *data, bool lqr_enabled,
                            bool lqr_startup_qualified, bool motor_fault,
                            bool lqr_switch, bool ch6, bool stale, bool landing_soft,
                            uint32_t timeout_mask, uint32_t driver_mask) {
  const bool stand = StandState_IsUp();
  const bool gate = !stale && data->Contronller_Data.total_enable && lqr_enabled && stand &&
          fabsf(data->States_Data.theta_L) < STAND_UP_ENTER_ANGLE_ABS_RAD &&
          fabsf(data->States_Data.theta_R) < STAND_UP_ENTER_ANGLE_ABS_RAD;
  float leg_target_l_m = 0.0f;
  float leg_target_r_m = 0.0f;
  if (!stale) {
    LegControl_GetLengthTargets(&leg_target_l_m, &leg_target_r_m);
  }
  const int v[] = {
      (int)xTaskGetTickCount(), (int)gate, (int)stand, (int)lqr_enabled,
      (int)GroundDetection_IsOffGround(GD_SIDE_LEFT),
      (int)GroundDetection_IsOffGround(GD_SIDE_RIGHT), (int)GroundDetection_IsAirborne(),
      (int)lroundf(GroundDetection_GetFn(GD_SIDE_LEFT) * 1000.0f),
      (int)lroundf(GroundDetection_GetFn(GD_SIDE_RIGHT) * 1000.0f),
      (int)lroundf(GroundDetection_GetRawFn(GD_SIDE_LEFT) * 1000.0f),
      (int)lroundf(GroundDetection_GetRawFn(GD_SIDE_RIGHT) * 1000.0f),
      (int)lroundf(GroundDetection_GetWheelAccel(GD_SIDE_LEFT) * 1000.0f),
      (int)lroundf(GroundDetection_GetWheelAccel(GD_SIDE_RIGHT) * 1000.0f),
      (int)lroundf(data->IMU_Data.accel_v * 1000.0f),
      (int)lroundf(data->States_Data.theta_L * 57295.7795f),
      (int)lroundf(data->States_Data.theta_R * 57295.7795f),
      (int)GroundDetection_IsValid(GD_SIDE_LEFT), (int)GroundDetection_IsValid(GD_SIDE_RIGHT),
      (int)landing_soft, (int)stale, (int)s_diag_uart_dropped,
      (int)lqr_startup_qualified, (int)lqr_switch,
      (int)data->Contronller_Data.total_enable, (int)ch6,
      (int)s_diag_lqr_revoke_reason, (int)s_diag_lqr_revoke_count,
      (int)motor_fault, (int)imu_data_timeout_flag, (int)remote_data_timeout_flag,
      (int)s_diag_fault_latched, (int)s_diag_timeout_latched,
      (int)s_diag_driver_latched, (int)StepClimb_GetState(),
      /* I34~I44：纵向速度/加速度、腿长反馈/目标、F0、轮端力矩、pitch。 */
      (int)lroundf((stale ? 0.0f : data->States_Data.d_X) * 1000.0f),
      (int)lroundf(data->IMU_Data.accel_x * 1000.0f),
      (int)lroundf(data->Leg_Data.L0_L * 1000.0f),
      (int)lroundf(data->Leg_Data.L0_R * 1000.0f),
      (int)lroundf(leg_target_l_m * 1000.0f),
      (int)lroundf(leg_target_r_m * 1000.0f),
      (int)lroundf((stale ? 0.0f : data->Contronller_Data.F0_L) * 1000.0f),
      (int)lroundf((stale ? 0.0f : data->Contronller_Data.F0_R) * 1000.0f),
      (int)lroundf((stale ? 0.0f : data->Contronller_Data.Fw_L) * 1000.0f),
      (int)lroundf((stale ? 0.0f : data->Contronller_Data.Fw_R) * 1000.0f),
      (int)lroundf(data->IMU_Data.pitch * 57295.7795f),
      /* I45~I52：实时超时/驱动故障位图、超时总标志、最近一次反馈故障记录。 */
      (int)timeout_mask, (int)driver_mask, (int)dm_motor_feedback_timeout_flag,
      (int)dm_motor_fault_record.count, (int)dm_motor_fault_record.feedback_id,
      (int)dm_motor_fault_record.motor_id, (int)dm_motor_fault_record.status,
      (int)dm_motor_fault_record.reason,
  };
  char line[512];
  size_t used = 0;
  for (size_t i = 0; i < sizeof(v) / sizeof(v[0]); ++i) {
    const int n = snprintf(line + used, sizeof(line) - used, "%s%d", i ? "," : "", v[i]);
    if (n < 0 || (size_t)n >= sizeof(line) - used - 2U) {
      ++s_diag_uart_dropped;
      return;
    }
    used += (size_t)n;
  }
  line[used++] = '\r'; line[used++] = '\n'; line[used] = '\0';
  if (!uart_try_print(line, (uint16_t)used)) ++s_diag_uart_dropped;
}

void Log_StepClimbLegLengthTestDataPrint(const Classic_Data_t *data, float target_m) {
  /* CSV：左腿目标、左腿实际、右腿实际（mm）。 */
  uart_print("%d,%d,%d\r\n",
             (int)lroundf(target_m * 1000.0f),
             (int)lroundf(data->Leg_Data.L0_L * 1000.0f),
             (int)lroundf(data->Leg_Data.L0_R * 1000.0f));
}

void Log_StepClimbSwingTestDataPrint(const Classic_Data_t *data, float target_rad) {
  /* CSV：后摆目标角、左腿实际角（°）。 */
  static const float kMilliDegreesPerRad = 57295.7795f;
  const int target_mdeg = (int)lroundf(target_rad * kMilliDegreesPerRad);
  const int actual_mdeg = (int)lroundf(data->States_Data.theta_L * kMilliDegreesPerRad);
  uart_print("%c%d.%03d,%c%d.%03d\r\n",
             target_mdeg < 0 ? '-' : ' ', abs(target_mdeg) / 1000, abs(target_mdeg) % 1000,
             actual_mdeg < 0 ? '-' : ' ', abs(actual_mdeg) / 1000, abs(actual_mdeg) % 1000);
}

void Log_GroundDetectionDataPrint(const Classic_Data_t *data, bool active) {
  /* CSV: 检测门控, 左右样本有效, 左右离地, 双离地,
   * 车身竖直加速度, 左右轮心加速度, 左右原始 Fn, 左右滤波 Fn, 左右实际腿长(m)。
   * 加速度 m/s²（向下为正），力 N（地面对轮向上为正）。 */
  const float values[] = {
      data->IMU_Data.accel_v,
      GroundDetection_GetWheelAccel(GD_SIDE_LEFT),
      GroundDetection_GetWheelAccel(GD_SIDE_RIGHT),
      GroundDetection_GetRawFn(GD_SIDE_LEFT),
      GroundDetection_GetRawFn(GD_SIDE_RIGHT),
      GroundDetection_GetFn(GD_SIDE_LEFT),
      GroundDetection_GetFn(GD_SIDE_RIGHT),
      data->Leg_Data.L0_L,
      data->Leg_Data.L0_R,
  };
  int milli[9];
  for (uint32_t index = 0; index < 9U; ++index) {
    milli[index] = (int)lroundf(values[index] * 1000.0f);
  }
  uart_print("%u,%u,%u,%u,%u,%u,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
             (unsigned)active,
             (unsigned)GroundDetection_IsValid(GD_SIDE_LEFT),
             (unsigned)GroundDetection_IsValid(GD_SIDE_RIGHT),
             (unsigned)GroundDetection_IsOffGround(GD_SIDE_LEFT),
             (unsigned)GroundDetection_IsOffGround(GD_SIDE_RIGHT),
             (unsigned)GroundDetection_IsAirborne(),
             milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
             milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
             milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
             milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
             milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
             milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
             milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
             milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
             milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000);
}

void Log_ControlHealthDataPrint(bool imu_snapshot_updated,
                                bool remote_snapshot_updated,
                                bool motor_snapshot_updated,
                                bool motor_feedback_fault,
                                bool hip_driver_fault,
                                const Motor_ControlSnapshot_t *motor_snapshot) {
  if (motor_snapshot == NULL) return;
  static TickType_t last_print_tick = 0;
  const TickType_t now = xTaskGetTickCount();
  if ((now - last_print_tick) < pdMS_TO_TICKS(200)) return;
  last_print_tick = now;
  /* 电机顺序：P1,P2,P3,P4,3519L,3519R,3507,4310。
   * st=驱动器反馈高四位原始状态码；sw=软件故障位。
   * last_* 是最近一条非法帧/驱动状态故障记录。 */
  uart_print("FAULT,st=%X/%X/%X/%X/%X/%X/%X/%X,"
             "sw=%u/%u/%u/%u/%u/%u/%u/%u,"
             "to=%u/%u/%u,mf=%u,hf=%u,q=%u/%u/%u,"
             "last=%lu/%03X/%u/%X/%u,"
             "txf=%lu/%lu/%lu,bo=%lu/%lu/%lu,"
             "ep=%lu/%lu/%lu,ew=%lu/%lu/%lu,rst=%lu/%lu/%lu\r\n",
             (unsigned)motor_snapshot->data[0].err,
             (unsigned)motor_snapshot->data[1].err,
             (unsigned)motor_snapshot->data[2].err,
             (unsigned)motor_snapshot->data[3].err,
             (unsigned)motor_snapshot->data[4].err,
             (unsigned)motor_snapshot->data[5].err,
             (unsigned)motor_snapshot->data[6].err,
             (unsigned)motor_snapshot->data[7].err,
             (unsigned)motor_snapshot->driver_fault_state[0],
             (unsigned)motor_snapshot->driver_fault_state[1],
             (unsigned)motor_snapshot->driver_fault_state[2],
             (unsigned)motor_snapshot->driver_fault_state[3],
             (unsigned)motor_snapshot->driver_fault_state[4],
             (unsigned)motor_snapshot->driver_fault_state[5],
             (unsigned)motor_snapshot->driver_fault_state[6],
             (unsigned)motor_snapshot->driver_fault_state[7],
             (unsigned)imu_data_timeout_flag,
             (unsigned)remote_data_timeout_flag,
             (unsigned)dm_motor_feedback_timeout_flag,
             (unsigned)motor_feedback_fault,
             (unsigned)hip_driver_fault,
             (unsigned)imu_snapshot_updated,
             (unsigned)remote_snapshot_updated,
             (unsigned)motor_snapshot_updated,
             (unsigned long)dm_motor_fault_record.count,
             (unsigned)dm_motor_fault_record.feedback_id,
             (unsigned)dm_motor_fault_record.motor_id,
             (unsigned)dm_motor_fault_record.status,
             (unsigned)dm_motor_fault_record.reason,
             (unsigned long)fdcan1_tx_fifo_full_count,
             (unsigned long)fdcan2_tx_fifo_full_count,
             (unsigned long)fdcan3_tx_fifo_full_count,
             (unsigned long)fdcan1_bus_off_count,
             (unsigned long)fdcan2_bus_off_count,
             (unsigned long)fdcan3_bus_off_count,
             (unsigned long)fdcan1_error_passive_count,
             (unsigned long)fdcan2_error_passive_count,
             (unsigned long)fdcan3_error_passive_count,
             (unsigned long)fdcan1_error_warning_count,
             (unsigned long)fdcan2_error_warning_count,
             (unsigned long)fdcan3_error_warning_count,
             (unsigned long)fdcan1_restart_count,
             (unsigned long)fdcan2_restart_count,
             (unsigned long)fdcan3_restart_count);
}

void Log_LegDataPrint(Classic_Data_t *pClassicData) {
  /* FireWater 纯 CSV，依次为：
   * L0_L,L0_R,dL0_L,dL0_R,phi0_L,phi0_R,
   * rawDphi0_L,rawDphi0_R,kfDphi0_L,kfDphi0_R。
   * phi0、rawDphi0、kfDphi0 均为 VMC 车身系量，后摆为正，尚未合成
   * 地面系 theta。rawDphi0 是两髋 CAN 速度平均值；kfDphi0 是独立腿摆
   * 卡尔曼输出，也是当前真正进入 KF 和 LQR 的 delta_phi_0。
   * 单位依次为 m,m,m/s,m/s,rad,rad,rad/s,rad/s,rad/s,rad/s。 */
  const float values[10] = {
      pClassicData->Leg_Data.L0_L,
      pClassicData->Leg_Data.L0_R,
      pClassicData->Leg_Data.d_L0_L,
      pClassicData->Leg_Data.d_L0_R,
      pClassicData->Leg_Data.phi_0_L,
      pClassicData->Leg_Data.phi_0_R,
      pClassicData->Leg_Data.raw_delta_phi_0_L,
      pClassicData->Leg_Data.raw_delta_phi_0_R,
      pClassicData->Leg_Data.delta_phi_0_L,
      pClassicData->Leg_Data.delta_phi_0_R,
  };
  int milli[10];
  for (uint32_t index = 0; index < 10U; ++index)
    milli[index] = (int)lroundf(values[index] * 1000.0f);

  uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d\r\n",
             milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
             milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
             milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
             milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
             milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
             milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
             milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
             milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
             milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000,
             milli[9] < 0 ? '-' : ' ', abs(milli[9]) / 1000, abs(milli[9]) % 1000);
}

void Log_MotorDataPrint(Classic_Data_t *pClassicData) {
  /* FireWater 纯 CSV，依次为：
   * phi1_L,phi4_L,phi1_R,phi4_R,
   * dphi1_L,dphi4_L,dphi1_R,dphi4_R,wheelVel_L,wheelVel_R,
   * rawP1,rawP2,rawP4,rawP3。
   * 前四列为送入 VMC 的映射角 rad；第 5~8 列为髋电机原始速度
   * rad/s；第 9~10 列为处理后的轮速 rad/s；最后四列为达妙直接
   * 回传的原始髋电机角度 rad。所有髋电机均按左后、左前、右后、
   * 右前顺序排列。 */
  const float values[14] = {
      pClassicData->Motor_Data.L1_Motor_POS,
      pClassicData->Motor_Data.L2_Motor_POS,
      pClassicData->Motor_Data.R1_Motor_POS,
      pClassicData->Motor_Data.R2_Motor_POS,
      pClassicData->Motor_Data.L1_Motor_VEL,
      pClassicData->Motor_Data.L2_Motor_VEL,
      pClassicData->Motor_Data.R1_Motor_VEL,
      pClassicData->Motor_Data.R2_Motor_VEL,
      pClassicData->Motor_Data.Left_Wheel_Motor_VEL,
      pClassicData->Motor_Data.Right_Wheel_Motor_VEL,
      pClassicData->Motor_Data.L1_Motor_POS - 3.1415926f,
      pClassicData->Motor_Data.L2_Motor_POS - 6.2831853f,
      -pClassicData->Motor_Data.R1_Motor_POS - 3.1415926f,
      -pClassicData->Motor_Data.R2_Motor_POS,
  };
  int milli[14];
  for (uint32_t index = 0; index < 14U; ++index)
    milli[index] = (int)lroundf(values[index] * 1000.0f);

  uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d\r\n",
             milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
             milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
             milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
             milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
             milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
             milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
             milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
             milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
             milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000,
             milli[9] < 0 ? '-' : ' ', abs(milli[9]) / 1000, abs(milli[9]) % 1000,
             milli[10] < 0 ? '-' : ' ', abs(milli[10]) / 1000, abs(milli[10]) % 1000,
             milli[11] < 0 ? '-' : ' ', abs(milli[11]) / 1000, abs(milli[11]) % 1000,
             milli[12] < 0 ? '-' : ' ', abs(milli[12]) / 1000, abs(milli[12]) % 1000,
             milli[13] < 0 ? '-' : ' ', abs(milli[13]) / 1000, abs(milli[13]) % 1000);
}

void Log_ImuDataPrint(Classic_Data_t *pClassicData) {
  /* FireWater CSV: roll,pitch,yaw,droll,dpitch,dyaw,ax,ay,az,accel_v,gimbal_yaw,gimbal_dyaw。
   * 这是安装轴映射后的控制数据，不是 HI14 原始字段：pitch/ dpitch
   * 为低头正；yaw/dyaw 不取反，实车左转正。
   * ax/ay/az 为 HI91 原始三轴加速度（g）；accel_v 为旋转并减重力后的竖直加速度（m/s²）。
   * 第 11 列 gimbal_yaw 为 0x82 回传的云台相对底盘角度（rad，左转为正）。
   * 未收到或角度超出协议范围时打印 0.000；有效时显示最近一次收到的角度。 */
  const auto &gimbal = pClassicData->Gimbal_Data;
  const int gimbal_yaw_milli = gimbal.yaw_received && fabsf(gimbal.yaw.yaw) <= 3.141593f
      ? (int)lroundf(gimbal.yaw.yaw * 1000.0f) : 0;
  const int value_milli[12] = {
      (int)lroundf(pClassicData->IMU_Data.roll * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.pitch * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.yaw * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.delta_roll * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.delta_pitch * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.delta_yaw * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.accel[0] * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.accel[1] * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.accel[2] * 1000.0f),
      (int)lroundf(pClassicData->IMU_Data.accel_v * 1000.0f),
      gimbal_yaw_milli,
      gimbal.yaw_received ? (int)lroundf(gimbal.yaw.delta_yaw * 1000.0f) : 0,
  };
  uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
             value_milli[0] < 0 ? '-' : ' ', abs(value_milli[0]) / 1000, abs(value_milli[0]) % 1000,
             value_milli[1] < 0 ? '-' : ' ', abs(value_milli[1]) / 1000, abs(value_milli[1]) % 1000,
             value_milli[2] < 0 ? '-' : ' ', abs(value_milli[2]) / 1000, abs(value_milli[2]) % 1000,
             value_milli[3] < 0 ? '-' : ' ', abs(value_milli[3]) / 1000, abs(value_milli[3]) % 1000,
             value_milli[4] < 0 ? '-' : ' ', abs(value_milli[4]) / 1000, abs(value_milli[4]) % 1000,
             value_milli[5] < 0 ? '-' : ' ', abs(value_milli[5]) / 1000, abs(value_milli[5]) % 1000,
             value_milli[6] < 0 ? '-' : ' ', abs(value_milli[6]) / 1000, abs(value_milli[6]) % 1000,
             value_milli[7] < 0 ? '-' : ' ', abs(value_milli[7]) / 1000, abs(value_milli[7]) % 1000,
             value_milli[8] < 0 ? '-' : ' ', abs(value_milli[8]) / 1000, abs(value_milli[8]) % 1000,
             value_milli[9] < 0 ? '-' : ' ', abs(value_milli[9]) / 1000, abs(value_milli[9]) % 1000,
             value_milli[10] < 0 ? '-' : ' ', abs(value_milli[10]) / 1000, abs(value_milli[10]) % 1000,
             value_milli[11] < 0 ? '-' : ' ', abs(value_milli[11]) / 1000, abs(value_milli[11]) % 1000);
}

void Log_LegLengthPidDataPrint(Classic_Data_t *pClassicData) {
  /* FireWater CSV：目标L0、左L0、右L0、左F0、右F0、左纯PID、右纯PID。前3列 m，其余 N。 */
  float pid_left_n, pid_right_n;
  LegControl_GetLengthPidForce(&pid_left_n, &pid_right_n);
  const float values[] = {
      pClassicData->Target_Data.Target_LegLong,
      pClassicData->Leg_Data.L0_L,
      pClassicData->Leg_Data.L0_R,
      pClassicData->Contronller_Data.F0_L,
      pClassicData->Contronller_Data.F0_R,
      pid_left_n,
      pid_right_n,
  };
  int milli[7];
  for (uint32_t index = 0; index < 7U; ++index)
    milli[index] = (int)lroundf(values[index] * 1000.0f);

  uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
             milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
             milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
             milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
             milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
             milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
             milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
             milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000);
}

void Log_LqrStateDataPrint(Classic_Data_t *pClassicData) {
  /* 与 LQR_K_CalculateWithGain 内的 state[10] 完全一致的构造：
   * 只读状态、不改变任何控制量。
   * 末尾两列用于与第 1 列 d_x_err 对比：KF 实际速度观测 z[1] 的
   * 双侧平均值，以及 KF 后验速度状态 x[1] 的双侧平均值；最后一列为
   * 原始车身 pitch（IMU_Data.pitch），便于和第 9 列的带符号误差对照。 */
  const float x_pos_lqr = fminf(fmaxf(pClassicData->States_Data.X_pos, -4.00f), 4.00f);
  const float values[17] = {
      x_pos_lqr,
      pClassicData->States_Data.d_x_err,
      pClassicData->States_Data.yaw_err,
      pClassicData->States_Data.d_yaw_err,
      pClassicData->States_Data.theta_L - theta_L_ref,
      pClassicData->States_Data.d_theta_L - d_theta_L_ref,
      pClassicData->States_Data.theta_R - theta_R_ref,
      pClassicData->States_Data.d_theta_R - d_theta_R_ref,
      -(pClassicData->States_Data.theta - theta_ref),
      -(pClassicData->States_Data.d_theta - d_theta_ref),
      pClassicData->Motor_Data.Left_Wheel_Motor_VEL,
      pClassicData->Motor_Data.Right_Wheel_Motor_VEL,
      pClassicData->Contronller_Data.Fw_L,
      pClassicData->Contronller_Data.Fw_R,
      (Wheel_Kalman_L.z[1] + Wheel_Kalman_R.z[1]) * 0.5f,
      (Wheel_Kalman_L.x[1] + Wheel_Kalman_R.x[1]) * 0.5f,
      pClassicData->IMU_Data.pitch,
  };
  int milli[17];
  for (uint32_t index = 0; index < 17U; ++index)
    milli[index] = (int)lroundf(values[index] * 1000.0f);

  uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
             "%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
             milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
             milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
             milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
             milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
             milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
             milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
             milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
             milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
             milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000,
             milli[9] < 0 ? '-' : ' ', abs(milli[9]) / 1000, abs(milli[9]) % 1000,
             milli[10] < 0 ? '-' : ' ', abs(milli[10]) / 1000, abs(milli[10]) % 1000,
             milli[11] < 0 ? '-' : ' ', abs(milli[11]) / 1000, abs(milli[11]) % 1000,
             milli[12] < 0 ? '-' : ' ', abs(milli[12]) / 1000, abs(milli[12]) % 1000,
             milli[13] < 0 ? '-' : ' ', abs(milli[13]) / 1000, abs(milli[13]) % 1000,
             milli[14] < 0 ? '-' : ' ', abs(milli[14]) / 1000, abs(milli[14]) % 1000,
             milli[15] < 0 ? '-' : ' ', abs(milli[15]) / 1000, abs(milli[15]) % 1000,
             milli[16] < 0 ? '-' : ' ', abs(milli[16]) / 1000, abs(milli[16]) % 1000);
}

void Log_KalmanDataPrint(Classic_Data_t *pClassicData, float cal_dt) {
  /* FireWater 纯 CSV，所有值均为“已经实际送入/取自 KF”的数值，按列为：
   *  0 phiKF_L, 1 dphiKF_L, 2 L_L, 3 dL_L, 4 wheelVelKF_L,
   *  5 phiKF_R, 6 dphiKF_R, 7 L_R, 8 dL_R, 9 wheelVelKF_R,
   * 10 pKF_L,11 vKF_L,12 pKF_R,13 vKF_R,
   * 14 pKF_avg,15 vKF_avg,
   * 16 wheelLinear_L,17 wheelLinear_R,18 wheelLinear_avg,
   * 19 X_pos(K 实际使用的位移误差),20 d_x_err(K 实际使用的速度误差)。
   * phiKF/dphiKF 是 VMC 车身系后摆正，KF 不使用 pitch 数据。
   * wheelLinear 是仅用轮端角速度乘轮半径得到的线速度，不含腿项或 KF。 */
  (void)cal_dt;
  const float p_kf_avg = (Wheel_Kalman_L.x[0] + Wheel_Kalman_R.x[0]) * 0.5f;
  const float v_kf_avg = (Wheel_Kalman_L.x[1] + Wheel_Kalman_R.x[1]) * 0.5f;
  const float wheel_linear_l =
      pClassicData->Motor_Data.Left_Wheel_Motor_VEL * WHEEL_RADIUS;
  const float wheel_linear_r =
      pClassicData->Motor_Data.Right_Wheel_Motor_VEL * WHEEL_RADIUS;
  const float values[21] = {
      pClassicData->Leg_Data.phi_0_L,
      pClassicData->Leg_Data.delta_phi_0_L,
      pClassicData->Leg_Data.L0_L,
      pClassicData->Leg_Data.d_L0_L,
      pClassicData->Motor_Data.Left_Wheel_Motor_VEL,
      pClassicData->Leg_Data.phi_0_R,
      pClassicData->Leg_Data.delta_phi_0_R,
      pClassicData->Leg_Data.L0_R,
      pClassicData->Leg_Data.d_L0_R,
      pClassicData->Motor_Data.Right_Wheel_Motor_VEL,
      Wheel_Kalman_L.x[0],
      Wheel_Kalman_L.x[1],
      Wheel_Kalman_R.x[0],
      Wheel_Kalman_R.x[1],
      p_kf_avg,
      v_kf_avg,
      wheel_linear_l,
      wheel_linear_r,
      (wheel_linear_l + wheel_linear_r) * 0.5f,
      pClassicData->States_Data.X_pos,
      pClassicData->States_Data.d_x_err,
  };

  char line[512];
  size_t used = 0U;
  for (uint32_t index = 0; index < 21U; ++index) {
    const int milli = (int)lroundf(values[index] * 1000.0f);
    const int written = snprintf(line + used, sizeof(line) - used,
                                 "%c%d.%03d%s",
                                 milli < 0 ? '-' : ' ', abs(milli) / 1000,
                                 abs(milli) % 1000,
                                 (index == 20U) ? "\r\n" : ",");
    if (written < 0 || (size_t)written >= (sizeof(line) - used)) {
      return;  /* 行缓冲不足时宁可丢弃本帧，避免输出截断 CSV */
    }
    used += (size_t)written;
  }
  uart_print("%s", line);
}

void Log_StateDataPrint(Classic_Data_t *pClassicData) {
  /* 计算缩放后的绝对值 */
  float x_pos_abs = 0.0f;
  float d_x_abs = 0.0f;
  float yaw_abs = 0.0f;
  float d_yaw_abs = 0.0f;
  float theta_l_abs = 0.0f;
  float d_theta_l_abs = 0.0f;
  float theta_r_abs = 0.0f;
  float d_theta_r_abs = 0.0f;
  float theta_abs = 0.0f;
  float d_theta_abs = 0.0f;
  float dx_err = pClassicData->States_Data.d_X - pClassicData->Target_Data.Target_X_vel;
  /* 使用ARMmath库的绝对值函数 */
  arm_abs_f32(&pClassicData->States_Data.X_pos, &x_pos_abs, 1);
  arm_abs_f32(&dx_err, &d_x_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.yaw_err, &yaw_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.d_yaw_err, &d_yaw_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.theta_L, &theta_l_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.d_theta_L, &d_theta_l_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.theta_R, &theta_r_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.d_theta_R, &d_theta_r_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.theta, &theta_abs, 1);
  arm_abs_f32(&pClassicData->States_Data.d_theta, &d_theta_abs, 1);

  /* 计算每个状态的整数部分 */
  int x_pos_int = (int)(pClassicData->States_Data.X_pos * 1000) / 1000;
  int d_x_int = (int)((pClassicData->States_Data.d_X - pClassicData->Target_Data.Target_X_vel) * 1000) / 1000;
  int yaw_int = (int)(pClassicData->States_Data.yaw_err * 1000) / 1000;
  int d_yaw_int = (int)(pClassicData->States_Data.d_yaw_err * 1000) / 1000;
  int theta_l_int = (int)(pClassicData->States_Data.theta_L * 1000) / 1000;
  int d_theta_l_int = (int)(pClassicData->States_Data.d_theta_L * 1000) / 1000;
  int theta_r_int = (int)(pClassicData->States_Data.theta_R * 1000) / 1000;
  int d_theta_r_int = (int)(pClassicData->States_Data.d_theta_R * 1000) / 1000;
  int theta_int = (int)(pClassicData->States_Data.theta * 1000) / 1000;
  int d_theta_int = (int)(pClassicData->States_Data.d_theta * 1000) / 1000;

  /* 计算每个状态的小数部分 */
  int x_pos_dec = (int)(x_pos_abs * 1000) % 1000;
  int d_x_dec = (int)(d_x_abs * 1000) % 1000;
  int yaw_dec = (int)(yaw_abs * 1000) % 1000;
  int d_yaw_dec = (int)(d_yaw_abs * 1000) % 1000;
  int theta_l_dec = (int)(theta_l_abs * 1000) % 1000;
  int d_theta_l_dec = (int)(d_theta_l_abs * 1000) % 1000;
  int theta_r_dec = (int)(theta_r_abs * 1000) % 1000;
  int d_theta_r_dec = (int)(d_theta_r_abs * 1000) % 1000;
  int theta_dec = (int)(theta_abs * 1000) % 1000;
  int d_theta_dec = (int)(d_theta_abs * 1000) % 1000;

  /* 限幅后的轮端扭矩指令，使用底盘坐标，单位 N·m。 */
  const int fw_l_milli = (int)lroundf(pClassicData->Contronller_Data.Fw_L * 1000.0f);
  const int fw_r_milli = (int)lroundf(pClassicData->Contronller_Data.Fw_R * 1000.0f);

  /* 处理符号：当整数部分为0但原始值为负时，手动输出负号 */
  char x_pos_sign =
      (x_pos_int == 0 && pClassicData->States_Data.X_pos < 0.0f) ? '-' : ' ';
  char d_x_sign =
      (d_x_int == 0 && dx_err < 0.0f) ? '-' : ' ';
  char yaw_sign =
      (yaw_int == 0 && pClassicData->States_Data.yaw_err < 0.0f) ? '-' : ' ';
  char d_yaw_sign =
      (d_yaw_int == 0 && pClassicData->States_Data.d_yaw_err < 0.0f) ? '-' : ' ';
  char theta_l_sign =
      (theta_l_int == 0 && pClassicData->States_Data.theta_L < 0.0f) ? '-' : ' ';
  char d_theta_l_sign =
      (d_theta_l_int == 0 && pClassicData->States_Data.d_theta_L < 0.0f) ? '-' : ' ';
  char theta_r_sign =
      (theta_r_int == 0 && pClassicData->States_Data.theta_R < 0.0f) ? '-' : ' ';
  char d_theta_r_sign =
      (d_theta_r_int == 0 && pClassicData->States_Data.d_theta_R < 0.0f) ? '-' : ' ';
  char theta_sign =
      (theta_int == 0 && pClassicData->States_Data.theta < 0.0f) ? '-' : ' ';
  char d_theta_sign =
      (d_theta_int == 0 && pClassicData->States_Data.d_theta < 0.0f) ? '-' : ' ';

  /* 打印输出，手动处理负号 */
  uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%"
             "c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
             x_pos_sign, x_pos_int, x_pos_dec, d_x_sign, d_x_int, d_x_dec,
             yaw_sign, yaw_int, yaw_dec, d_yaw_sign, d_yaw_int, d_yaw_dec,
             theta_l_sign, theta_l_int, theta_l_dec, d_theta_l_sign,
             d_theta_l_int, d_theta_l_dec, theta_r_sign, theta_r_int,
             theta_r_dec, d_theta_r_sign, d_theta_r_int, d_theta_r_dec,
             theta_sign, theta_int, theta_dec, d_theta_sign, d_theta_int,
             d_theta_dec,
             fw_l_milli < 0 ? '-' : ' ', abs(fw_l_milli) / 1000, abs(fw_l_milli) % 1000,
             fw_r_milli < 0 ? '-' : ' ', abs(fw_r_milli) / 1000, abs(fw_r_milli) % 1000);
}

void Log_GimbalLinkRemoteDiag(const Remote_ControlSnapshot_t *remote,
                              uint8_t remote_received, uint8_t enabled,
                              uint8_t vision, uint8_t send_result,
                              const uint8_t data[8]) {
  if (remote == NULL || data == NULL) return;
  char line[192];
  const int length = snprintf(line, sizeof(line),
      "REMOTE ch9_raw=%d ch9=%d pos=%u seen=%u timeout=%u total=%u vision=%u tx_result=%u data=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
      (int)remote->autoaim_switch_channel + 1024,
      (int)remote->autoaim_switch_channel,
      (unsigned)remote->autoaim_switch_position,
      (unsigned)remote_received,
      (unsigned)remote_data_timeout_flag,
      (unsigned)enabled,
      (unsigned)vision,
      (unsigned)send_result,
      (unsigned)data[0], (unsigned)data[1],
      (unsigned)data[2], (unsigned)data[3],
      (unsigned)data[4], (unsigned)data[5],
      (unsigned)data[6], (unsigned)data[7]);
  if (length > 0 && (size_t)length < sizeof(line)) {
    (void)uart_try_print(line, (uint16_t)length);
  }
}
