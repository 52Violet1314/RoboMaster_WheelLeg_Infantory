#include "bsp_fdcan.h"
#include "app_GimbalLink_Task.h"
#include "gimbal_link_protocol.h"
#include "app_motor.h"
#include "bsp_uart.h"
#include <string.h>
#include "FreeRTOS.h"
#include "portmacro.h"
#include "timers.h"
#include "stm32h7xx_hal_tim.h"
#include "task.h"
#include "main.h"
#include "app_Task.hpp"
#include "CalculateTask.hpp"
#include "tim.h"
/**
************************************************************************
* @brief:      	bsp_can_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN 使能
************************************************************************
**/
volatile DM_Motor_Fault_Record_t dm_motor_fault_record = {0};
volatile uint8_t dm_motor_driver_fault_state[8] = {0};
volatile uint8_t dm_motor_driver_fault_flag = 0U;
volatile uint8_t dm_motor_feedback_timeout_flag = 1U;
volatile uint8_t dm_motor_recovery_active = 0U;

#define DM_MOTOR_FEEDBACK_COUNT       8U
/* 安全门只监管四髋和两轮毂；拨弹、云台均为独立上装。 */
#define DM_CHASSIS_FEEDBACK_COUNT     6U
#define DM_MOTOR_FEEDBACK_TIMEOUT_MS  10U

static volatile TickType_t dm_motor_last_feedback_tick[DM_MOTOR_FEEDBACK_COUNT] = {0};
static StaticTimer_t dm_motor_timeout_timer_buffer;
static TimerHandle_t dm_motor_timeout_timer = NULL;
/* ISR/发送失败只置位请求；重置放到软件定时器任务执行。 */
static volatile uint8_t fdcan_reset_requested[2] = {0U, 0U};
static volatile uint8_t fdcan_reset_active[2] = {0U, 0U};
static void fdcan_service_reset(void);

uint8_t dm_motor_feedback_is_timeout(uint32_t index) {
  if (index >= DM_CHASSIS_FEEDBACK_COUNT) return 1U;
  TickType_t last = dm_motor_last_feedback_tick[index];
  return last == 0U ||
         (xTaskGetTickCount() - last) > pdMS_TO_TICKS(DM_MOTOR_FEEDBACK_TIMEOUT_MS);
}

/* CAN RX 中断完成协议校验和物理量解码后，将八台电机的最新完整副本
 * 作为一个快照交给 Calculate。队列深度固定为 1，只保留最新一帧，绝不
 * 让旧反馈在队列中堆积。 */
static Motor_ControlSnapshot_t motor_control_snapshot = {0};

/* 将六台底盘电机的原始安装坐标整理为 VMC/KF 直接使用的统一坐标。
 * 仅做零位、镜像方向及轮毂减速比换算；不计算腿长、腿角或任何控制量。 */
static void motor_control_snapshot_update_chassis_feedback(
    Motor_ControlSnapshot_t *snapshot) {
  Motor_Data_t *const chassis = &snapshot->chassis_motor_data;

  chassis->L1_Motor_POS = DM_8009P1.data.position_rad + 3.1415926f;
  chassis->L2_Motor_POS = DM_8009P2.data.position_rad + 6.2831853f;
  chassis->R1_Motor_POS = -DM_8009P4.data.position_rad - 3.1415926f;
  chassis->R2_Motor_POS = -DM_8009P3.data.position_rad;
  chassis->L1_Motor_VEL = DM_8009P1.data.velocity_rad_s;
  chassis->L2_Motor_VEL = DM_8009P2.data.velocity_rad_s;
  chassis->R1_Motor_VEL = DM_8009P4.data.velocity_rad_s;
  chassis->R2_Motor_VEL = DM_8009P3.data.velocity_rad_s;

  /* 轮毂速度按当前机械标定换算；左右轮安装方向相反，统一前进为正。
   * 此处输出为轮端角速度 (rad/s)，线速度在 WheelKalman_Update 内乘 0.058 m。 */
  chassis->Left_Wheel_Motor_VEL =
      DM_3519L.data.velocity_rad_s * (19.2f / 15.76f);
  chassis->Right_Wheel_Motor_VEL =
      -DM_3519R.data.velocity_rad_s * (19.2f / 15.76f);
}

static void motor_control_snapshot_publish_from_isr(void) {
  static DM_Motor_t *const motors[DM_MOTOR_FEEDBACK_COUNT] = {
      &DM_8009P1, &DM_8009P2, &DM_8009P3, &DM_8009P4,
      &DM_3519L,  &DM_3519R,  &DM_3507,   &DM_4310,
  };
  BaseType_t higher_priority_task_woken = pdFALSE;

  for (uint32_t i = 0; i < DM_MOTOR_FEEDBACK_COUNT; ++i) {
    motor_control_snapshot.data[i] = motors[i]->data;
    motor_control_snapshot.driver_fault_state[i] =
        dm_motor_driver_fault_state[i];
  }
  motor_control_snapshot.driver_fault_flag = dm_motor_driver_fault_flag;
  motor_control_snapshot_update_chassis_feedback(&motor_control_snapshot);

  if (Motor_ControlQueueHandle != NULL) {
    (void)xQueueOverwriteFromISR(Motor_ControlQueueHandle,
                                 &motor_control_snapshot,
                                 &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
  }
}

static void dm_motor_timeout_timer_callback(TimerHandle_t xTimer) {
  fdcan_service_reset();
  TickType_t now = xTaskGetTickCount();
  uint32_t required_feedback_count = DM_CHASSIS_FEEDBACK_COUNT;
  (void)xTimer;

#if DM_FOUR_HIP_COMMISSIONING_BYPASS
  /* 台架只接 P1~P4：未接轮毂/云台电机不参与底盘反馈放行判定。 */
  required_feedback_count = 4U;
#endif

  if (fdcan_reset_requested[0] || fdcan_reset_requested[1] ||
      fdcan_reset_active[0] || fdcan_reset_active[1]) {
    dm_motor_feedback_timeout_flag = 1U;
    return;
  }
  for (uint32_t i = 0; i < required_feedback_count; ++i) {
    TickType_t last = dm_motor_last_feedback_tick[i];
    if ((last == 0U) ||
        ((now - last) > pdMS_TO_TICKS(DM_MOTOR_FEEDBACK_TIMEOUT_MS))) {
      dm_motor_feedback_timeout_flag = 1U;
      return;
    }
  }
  dm_motor_feedback_timeout_flag = 0U;
}

static void dm_motor_feedback_mark_received(uint32_t index) {
  dm_motor_last_feedback_tick[index] = xTaskGetTickCountFromISR();
}

static void dm_motor_record_fault(uint16_t feedback_id, uint8_t motor_id,
                                   uint8_t status,
                                   DM_Motor_Fault_Reason_t reason) {
  dm_motor_fault_record.feedback_id = feedback_id;
  dm_motor_fault_record.motor_id = motor_id;
  dm_motor_fault_record.status = status;
  dm_motor_fault_record.reason = (uint8_t)reason;
  dm_motor_fault_record.count++;
}

static void dm_motor_update_driver_fault(uint8_t motor_id, uint8_t fault) {
  uint8_t any_fault = 0U;

  if ((motor_id == 0U) || (motor_id > DM_MOTOR_FEEDBACK_COUNT)) {
    return;
  }
  dm_motor_driver_fault_state[motor_id - 1U] = fault;
  for (uint32_t i = 0; i < DM_MOTOR_FEEDBACK_COUNT; ++i) {
    if (dm_motor_driver_fault_state[i] != 0U) {
      any_fault = 1U;
      break;
    }
  }
  dm_motor_driver_fault_flag = any_fault;
}

/* 达妙反馈帧：标准数据帧、固定 8 字节，首字节低四位为电机 ID。 */
static uint8_t dm_motor_feedback_valid(const FDCAN_RxHeaderTypeDef *header,
                                       const uint8_t *data,
                                       uint16_t expected_feedback_id,
                                       uint8_t expected_motor_id,
                                       uint16_t expected_control_id) {
  uint8_t status_raw;
  uint8_t control_id_high;
  uint8_t definite_fault_bits;
  uint8_t prior_fault;

  if ((header->IdType != FDCAN_STANDARD_ID) ||
      (header->RxFrameType != FDCAN_DATA_FRAME) ||
      (header->DataLength != FDCAN_DLC_BYTES_8) ||
      (header->Identifier != expected_feedback_id) ||
      ((data[0] & 0x0F) != expected_motor_id)) {
    dm_motor_record_fault(header->Identifier, expected_motor_id,
                          (header->DataLength == FDCAN_DLC_BYTES_8)
                              ? (uint8_t)(data[0] >> 4)
                              : 0xFF,
                          DM_MOTOR_FAULT_INVALID_FRAME);
    return 0;
  }

  /* 手册定义 D0 = ID | (ERR << 4)。本车 ESC_ID 使用 0x51~0x58，
   * ID 的高四位 0x5 会与 ERR 按位或，导致 raw=5 可能是正常使能，
   * raw=D 也无法唯一还原为 8/9/C/D。已被 OR 覆盖的位不可逆；这里只
   * 剔除已知 ID 高位，检测能够确定存在的故障位，绝不把 raw=5 误报为
   * “传感器错误”。合法反馈仍刷新接收时间，故障状态单独交给安全门。 */
  status_raw = (uint8_t)(data[0] >> 4);
  control_id_high = (uint8_t)((expected_control_id >> 4) & 0x0FU);
  definite_fault_bits = (uint8_t)(status_raw & (uint8_t)(~control_id_high));
  prior_fault = dm_motor_driver_fault_state[expected_motor_id - 1U];
  if ((definite_fault_bits != 0U) && (prior_fault == 0U)) {
    dm_motor_record_fault(header->Identifier, expected_motor_id, status_raw,
                          DM_MOTOR_FAULT_DRIVER_STATUS);
  }
  dm_motor_update_driver_fault(expected_motor_id,
                               (definite_fault_bits != 0U) ? 1U : 0U);

  return 1;
}

void bsp_can_init(void) {

  /* 板间链路使用经典 CAN，80 MHz / (1 + 59 + 20) = 1 Mbit/s。 */
  bsp_fdcan_set_baud(&hfdcan3, CAN_CLASS, CAN_BR_1M);
  can_filter_init();
  HAL_FDCAN_Start(&hfdcan1); // 开启FDCAN
  HAL_FDCAN_Start(&hfdcan2);
  HAL_FDCAN_Start(&hfdcan3);
  /* FDCAN1: 逐帧 RX + 错误通知 */
  HAL_FDCAN_ActivateNotification(&hfdcan1,
      FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL, 0);
  HAL_FDCAN_ActivateNotification(&hfdcan1,
      FDCAN_IT_BUS_OFF | FDCAN_IT_ARB_PROTOCOL_ERROR |
          FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_ERROR_PASSIVE |
          FDCAN_IT_ERROR_WARNING,
      0);
  /* FDCAN2: 逐帧 RX + 错误通知 */
  HAL_FDCAN_ActivateNotification(&hfdcan2,
      FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL, 0);
  HAL_FDCAN_ActivateNotification(&hfdcan2,
      FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL, 0);
  HAL_FDCAN_ActivateNotification(&hfdcan2,
      FDCAN_IT_BUS_OFF | FDCAN_IT_ARB_PROTOCOL_ERROR |
          FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_ERROR_PASSIVE |
          FDCAN_IT_ERROR_WARNING,
      0);
  /* FDCAN3: 逐帧 RX + 错误通知 */
  HAL_FDCAN_ActivateNotification(&hfdcan3,
      FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL, 0);
  HAL_FDCAN_ActivateNotification(&hfdcan3,
      FDCAN_IT_RX_FIFO1_WATERMARK | FDCAN_IT_RX_FIFO1_FULL, 0);
  HAL_FDCAN_ActivateNotification(&hfdcan3,
      FDCAN_IT_BUS_OFF | FDCAN_IT_ARB_PROTOCOL_ERROR |
          FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_ERROR_PASSIVE |
          FDCAN_IT_ERROR_WARNING,
      0);

  dm_motor_timeout_timer = xTimerCreateStatic(
      "DMFbWd", pdMS_TO_TICKS(1), pdTRUE, NULL,
      dm_motor_timeout_timer_callback, &dm_motor_timeout_timer_buffer);
  if (dm_motor_timeout_timer != NULL) {
    xTimerStart(dm_motor_timeout_timer, 0);
  }
}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN滤波器初始化
************************************************************************
**/
void can_filter_init(void) {
  FDCAN_FilterTypeDef fdcan_filter;

  fdcan_filter.IdType = FDCAN_STANDARD_ID; // 标准ID
  fdcan_filter.FilterIndex = 0;            // 滤波器索引
  fdcan_filter.FilterType = FDCAN_FILTER_RANGE;
  fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; // 过滤器0关联到FIFO0
  fdcan_filter.FilterID1 = 0x091;
  fdcan_filter.FilterID2 = 0x094;          // 只接收四个髋关节电机反馈
  FDCAN_FilterTypeDef fdcan_filter2;

  fdcan_filter2.IdType = FDCAN_STANDARD_ID; // 标准ID
  fdcan_filter2.FilterIndex = 0;            // 滤波器索引
  fdcan_filter2.FilterType = FDCAN_FILTER_RANGE;
  fdcan_filter2.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; // 两个轮毂反馈进入FIFO0
  fdcan_filter2.FilterID1 = 0x095;
  fdcan_filter2.FilterID2 = 0x096;

  FDCAN_FilterTypeDef fdcan_filter2_fifo1;
  fdcan_filter2_fifo1.IdType = FDCAN_STANDARD_ID;
  fdcan_filter2_fifo1.FilterIndex = 1;
  fdcan_filter2_fifo1.FilterType = FDCAN_FILTER_DUAL;
  fdcan_filter2_fifo1.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  fdcan_filter2_fifo1.FilterID1 = 0x097; // 拨弹 DM_3507 反馈
  fdcan_filter2_fifo1.FilterID2 = 0x098; // yaw DM_4310 反馈

  FDCAN_FilterTypeDef fdcan_filter3 = {
      .IdType = FDCAN_STANDARD_ID,
      .FilterIndex = 0,
      .FilterType = FDCAN_FILTER_DUAL,
      .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
      .FilterID1 = GIMBAL_LINK_COMMAND_ID,
      .FilterID2 = GIMBAL_LINK_YAW_ID,
  };

  HAL_FDCAN_ConfigFilter(&hfdcan1, &fdcan_filter); // 接收ID2
  // 只允许匹配的消息进入FIFO0，拒绝不匹配的标准ID和扩展ID,不接受远程帧
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                               FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  // 配置FIFO0为阻塞模式，FIFO已满时拒绝新消息，避免旧消息被覆盖
  HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING);
  HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 5);
  HAL_FDCAN_ConfigFilter(&hfdcan2, &fdcan_filter2); // 接收ID2
  HAL_FDCAN_ConfigFilter(&hfdcan2, &fdcan_filter2_fifo1);
  // 拒绝接收匹配不成功的标准ID和扩展ID,不接受远程帧
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                               FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_ConfigFifoWatermark(&hfdcan2, FDCAN_CFG_RX_FIFO0, 1);
  HAL_FDCAN_ConfigFifoWatermark(&hfdcan2, FDCAN_CFG_RX_FIFO1, 1);

  HAL_FDCAN_ConfigFilter(&hfdcan3, &fdcan_filter3); // FDCAN3滤波器配置
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT,
                               FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_ConfigFifoWatermark(&hfdcan3, FDCAN_CFG_RX_FIFO0, 1);
}

void bsp_fdcan_set_baud(hcan_t *hfdcan, uint8_t mode, uint8_t baud) {
  uint32_t nom_brp = 0, nom_seg1 = 0, nom_seg2 = 0, nom_sjw = 0;
  uint32_t dat_brp = 0, dat_seg1 = 0, dat_seg2 = 0, dat_sjw = 0;

  /*	nominal_baud = 80M/brp/(1+seg1+seg2)
          sample point = (1+seg1)/(1+seg1+sjw)  */
  if (mode == CAN_CLASS) {
    switch (baud) {
    case CAN_BR_125K:
      nom_brp = 4;
      nom_seg1 = 139;
      nom_seg2 = 20;
      nom_sjw = 20;
      break; // sample point 87.5%
    case CAN_BR_200K:
      nom_brp = 2;
      nom_seg1 = 174;
      nom_seg2 = 25;
      nom_sjw = 25;
      break; // sample point 87.5%
    case CAN_BR_250K:
      nom_brp = 2;
      nom_seg1 = 139;
      nom_seg2 = 20;
      nom_sjw = 20;
      break; // sample point 87.5%
    case CAN_BR_500K:
      nom_brp = 1;
      nom_seg1 = 139;
      nom_seg2 = 20;
      nom_sjw = 20;
      break; // sample point 87.5%
    case CAN_BR_1M:
      nom_brp = 1;
      nom_seg1 = 59;
      nom_seg2 = 20;
      nom_sjw = 20;
      break; // sample point 75%
    }
    dat_brp = 1;
    dat_seg1 = 29;
    dat_seg2 = 10;
    dat_sjw = 10; // 仲裁域默认1M
    hfdcan->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  }
  /*	data_baud	 = 80M/brp/(1+seg1+seg2)
          sample point = (1+seg1)/(1+seg1+sjw)  */
  if (mode == CAN_FD_BRS) {
    switch (baud) {
    case CAN_BR_2M:
      dat_brp = 1;
      dat_seg1 = 29;
      dat_seg2 = 10;
      dat_sjw = 10;
      break; // sample point 75%
    case CAN_BR_2M5:
      dat_brp = 1;
      dat_seg1 = 25;
      dat_seg2 = 6;
      dat_sjw = 6;
      break; // sample point 81.25%
    case CAN_BR_3M2:
      dat_brp = 1;
      dat_seg1 = 19;
      dat_seg2 = 5;
      dat_sjw = 5;
      break; // sample point 80%
    case CAN_BR_4M:
      dat_brp = 1;
      dat_seg1 = 14;
      dat_seg2 = 5;
      dat_sjw = 5;
      break; // sample point 75%
    case CAN_BR_5M:
      dat_brp = 1;
      dat_seg1 = 12;
      dat_seg2 = 3;
      dat_sjw = 3;
      break; // sample point 81.25%
    }
    nom_brp = 1;
    nom_seg1 = 59;
    nom_seg2 = 20;
    nom_sjw = 20; // 数据域默认1M
    hfdcan->Init.FrameFormat = FDCAN_FRAME_FD_BRS;
  }

  HAL_FDCAN_DeInit(hfdcan);

  hfdcan->Init.NominalPrescaler = nom_brp;
  hfdcan->Init.NominalTimeSeg1 = nom_seg1;
  hfdcan->Init.NominalTimeSeg2 = nom_seg2;
  hfdcan->Init.NominalSyncJumpWidth = nom_sjw;

  hfdcan->Init.DataPrescaler = dat_brp;
  hfdcan->Init.DataTimeSeg1 = dat_seg1;
  hfdcan->Init.DataTimeSeg2 = dat_seg2;
  hfdcan->Init.DataSyncJumpWidth = dat_sjw;

  HAL_FDCAN_Init(hfdcan);
}

/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id,
*uint8_t *data, uint32_t len)
* @param:       hfdcan：FDCAN句柄
* @param:       id：CAN设备ID
* @param:       data：发送的数据
* @param:       len：发送的数据长度
* @retval:     	void
* @details:    	发送数据
************************************************************************
**/
static uint32_t len_to_dlc(uint32_t len) {
  static const uint8_t dlc_map[9] = {0, 1, 2, 3, 4, 5, 6, 7, 8};
  if (len <= 8) return dlc_map[len];
  if (len == 12) return FDCAN_DLC_BYTES_12;
  if (len == 16) return FDCAN_DLC_BYTES_16;
  if (len == 20) return FDCAN_DLC_BYTES_20;
  if (len == 24) return FDCAN_DLC_BYTES_24;
  if (len == 32) return FDCAN_DLC_BYTES_32;
  if (len == 48) return FDCAN_DLC_BYTES_48;
  if (len == 64) return FDCAN_DLC_BYTES_64;
  return len;
}

static FDCAN_TxHeaderTypeDef pTxHeaderBase = {
    .Identifier = 0,
    .IdType = FDCAN_STANDARD_ID,
    .TxFrameType = FDCAN_DATA_FRAME,
    .DataLength = 0,
    .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .BitRateSwitch = FDCAN_BRS_ON,
    .FDFormat = FDCAN_FD_CAN,
    .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    .MessageMarker = 0,
};

uint32_t fdcan_tx_fail_count = 0;
volatile uint32_t fdcan1_tx_fifo_full_count = 0;
volatile uint32_t fdcan2_tx_fifo_full_count = 0;
volatile uint32_t fdcan3_tx_fifo_full_count = 0;
volatile uint32_t fdcan1_bus_off_count = 0;
volatile uint32_t fdcan2_bus_off_count = 0;
volatile uint32_t fdcan3_bus_off_count = 0;
volatile uint32_t fdcan1_error_warning_count = 0;
volatile uint32_t fdcan2_error_warning_count = 0;
volatile uint32_t fdcan3_error_warning_count = 0;
volatile uint32_t fdcan1_error_passive_count = 0;
volatile uint32_t fdcan2_error_passive_count = 0;
volatile uint32_t fdcan3_error_passive_count = 0;
volatile uint32_t fdcan1_restart_count = 0;
volatile uint32_t fdcan2_restart_count = 0;
volatile uint32_t fdcan3_restart_count = 0;
volatile uint32_t fdcan1_rx_fifo0_full_count = 0;
volatile uint32_t fdcan2_rx_fifo0_full_count = 0;
volatile uint32_t fdcan2_rx_fifo1_full_count = 0;
volatile uint32_t fdcan3_rx_fifo0_full_count = 0;
volatile uint32_t fdcan3_rx_fifo1_full_count = 0;

uint8_t fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data,
                         uint32_t len) {
  int index = hfdcan == &hfdcan1 ? 0 : (hfdcan == &hfdcan2 ? 1 : -1);
  FDCAN_TxHeaderTypeDef pTxHeader = pTxHeaderBase;
  if (hfdcan == &hfdcan3) {
    pTxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    pTxHeader.BitRateSwitch = FDCAN_BRS_OFF;
  }
  pTxHeader.Identifier = id;
  pTxHeader.DataLength = len_to_dlc(len);
  taskENTER_CRITICAL();
  if (index >= 0 && (fdcan_reset_requested[index] || fdcan_reset_active[index])) {
    taskEXIT_CRITICAL();
    return 1;
  }
  HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data);
  if (status != HAL_OK && index >= 0) fdcan_reset_requested[index] = 1U;
  taskEXIT_CRITICAL();
  if (status != HAL_OK) {
    fdcan_tx_fail_count++;
    if (hfdcan == &hfdcan1) {
      fdcan1_tx_fifo_full_count++;
    } else if (hfdcan == &hfdcan2) {
      fdcan2_tx_fifo_full_count++;
    } else if (hfdcan == &hfdcan3) {
      fdcan3_tx_fifo_full_count++;
    }
    return 1;
  }
  return 0;
}

/* HAL_FDCAN_Init 清空该控制器的 Message RAM，因此重建其过滤器。 */
static HAL_StatusTypeDef fdcan_restore_filters(FDCAN_HandleTypeDef *hfdcan) {
  FDCAN_FilterTypeDef f = {0};
  f.IdType = FDCAN_STANDARD_ID;
  f.FilterIndex = 0U;
  f.FilterType = FDCAN_FILTER_RANGE;
  f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  f.FilterID1 = hfdcan == &hfdcan1 ? 0x091U : 0x095U;
  f.FilterID2 = hfdcan == &hfdcan1 ? 0x094U : 0x096U;
  if (HAL_FDCAN_ConfigFilter(hfdcan, &f) != HAL_OK) return HAL_ERROR;
  if (hfdcan == &hfdcan2) {
    f.FilterIndex = 1U;
    f.FilterType = FDCAN_FILTER_DUAL;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    f.FilterID1 = 0x097U;
    f.FilterID2 = 0x098U;
    if (HAL_FDCAN_ConfigFilter(hfdcan, &f) != HAL_OK) return HAL_ERROR;
  }
  if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
    return HAL_ERROR;
  if (HAL_FDCAN_ConfigRxFifoOverwrite(hfdcan, FDCAN_RX_FIFO0,
                                      FDCAN_RX_FIFO_BLOCKING) != HAL_OK) return HAL_ERROR;
  if (HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO0,
                                    hfdcan == &hfdcan1 ? 5U : 1U) != HAL_OK) return HAL_ERROR;
  if (hfdcan == &hfdcan2 &&
      HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO1, 1U) != HAL_OK)
    return HAL_ERROR;
  return HAL_OK;
}

static void fdcan_service_reset(void) {
  static TickType_t last_attempt[2] = {0U, 0U};
  static uint8_t attempted[2] = {0U, 0U};
  FDCAN_HandleTypeDef *const buses[2] = {&hfdcan1, &hfdcan2};
  for (uint32_t i = 0; i < 2U; ++i) {
    TickType_t now = xTaskGetTickCount();
    if (!fdcan_reset_requested[i] ||
        (attempted[i] && now - last_attempt[i] < pdMS_TO_TICKS(100))) continue;
    last_attempt[i] = now;
    attempted[i] = 1U;
    fdcan_reset_active[i] = 1U;
    FDCAN_HandleTypeDef *h = buses[i];
    IRQn_Type irq0 = i == 0U ? FDCAN1_IT0_IRQn : FDCAN2_IT0_IRQn;
    IRQn_Type irq1 = i == 0U ? FDCAN1_IT1_IRQn : FDCAN2_IT1_IRQn;
    HAL_NVIC_DisableIRQ(irq0);
    HAL_NVIC_DisableIRQ(irq1);
    HAL_StatusTypeDef ok = HAL_FDCAN_Stop(h);
    if (ok == HAL_OK) ok = HAL_FDCAN_Init(h);
    if (ok == HAL_OK) ok = fdcan_restore_filters(h);
    if (ok == HAL_OK) ok = HAL_FDCAN_Start(h);
    if (ok == HAL_OK) {
      uint32_t irqs = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |
                      FDCAN_IT_BUS_OFF | FDCAN_IT_ARB_PROTOCOL_ERROR |
                      FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_ERROR_PASSIVE |
                      FDCAN_IT_ERROR_WARNING;
      if (i == 1U) irqs |= FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL;
      ok = HAL_FDCAN_ActivateNotification(h, irqs, 0);
    }
    if (ok == HAL_OK) {
      uint32_t first = i == 0U ? 0U : 4U;
      uint32_t end = i == 0U ? 4U : 6U;
      for (uint32_t j = first; j < end; ++j) dm_motor_last_feedback_tick[j] = 0U;
      if (i == 0U) fdcan1_restart_count++; else fdcan2_restart_count++;
      fdcan_reset_requested[i] = 0U;
      fdcan_reset_active[i] = 0U;
    }
    HAL_NVIC_EnableIRQ(irq0);
    HAL_NVIC_EnableIRQ(irq1);
  }
}

void fdcan1_rx_callback(void) {
  uint16_t rec_id;
  uint8_t buf[64];

  // 解析接收数据
  FDCAN_RxHeaderTypeDef pRxHeader;
  // 在一次中断中处理FIFO中的所有可用消息，提高处理效率
  while (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &pRxHeader, buf) ==
         HAL_OK) {
    rec_id = pRxHeader.Identifier;

    // 软件过滤特定ID
    switch (rec_id) {
      case 0x091: //  8009电机1ID
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x091, 0x01, 0x051)) {
          DM_Motor_FeedbackDecode(&DM_8009P1, buf);
          dm_motor_feedback_mark_received(0);
        }
        break;
      case 0x092: //  8009电机2ID
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x092, 0x02, 0x052)) {
          DM_Motor_FeedbackDecode(&DM_8009P2, buf);
          dm_motor_feedback_mark_received(1);
        }
        break;
      case 0x093: //  8009电机3ID
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x093, 0x03, 0x053)) {
          DM_Motor_FeedbackDecode(&DM_8009P3, buf);
          dm_motor_feedback_mark_received(2);
        }
        break;
      case 0x094: //  8009电机4ID
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x094, 0x04, 0x054)) {
          DM_Motor_FeedbackDecode(&DM_8009P4, buf);
          dm_motor_feedback_mark_received(3);
        }
        break;
      default:
        // 忽略其他ID
        break;
    }
  }
  motor_control_snapshot_publish_from_isr();
}

void fdcan2_rx_callback(void) {
  uint8_t buf[64];
  FDCAN_RxHeaderTypeDef pRxHeader;

  while (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &pRxHeader, buf) ==
         HAL_OK) {
    switch (pRxHeader.Identifier) {
      case 0x095:
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x095, 0x05, 0x055)) {
          DM_Motor_FeedbackDecode(&DM_3519L, buf);
          dm_motor_feedback_mark_received(4);
        }
        break;
      case 0x096:
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x096, 0x06, 0x056)) {
          DM_Motor_FeedbackDecode(&DM_3519R, buf);
          dm_motor_feedback_mark_received(5);
        }
        break;
      default:
        break;
    }
  }
  motor_control_snapshot_publish_from_isr();
}

void fdcan2_rx_fifo1_callback(void) {
  uint8_t buf[64];
  FDCAN_RxHeaderTypeDef pRxHeader;

  while (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO1, &pRxHeader, buf) ==
         HAL_OK) {
    switch (pRxHeader.Identifier) {
      case 0x097: // 拨弹 DM_3507
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x097, 0x07, 0x057)) {
          DM_Motor_FeedbackDecode(&DM_3507, buf);
          dm_motor_feedback_mark_received(6);
        }
        break;
      case 0x098: // yaw DM_4310
        if (dm_motor_feedback_valid(&pRxHeader, buf, 0x098, 0x08, 0x058)) {
          DM_Motor_FeedbackDecode(&DM_4310, buf);
          dm_motor_feedback_mark_received(7);
        }
        break;
      default:
        break;
    }
  }
  motor_control_snapshot_publish_from_isr();
}

void fdcan3_rx_callback(void) {
  uint8_t buf[64];
  FDCAN_RxHeaderTypeDef pRxHeader;

  while (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &pRxHeader, buf) ==
         HAL_OK) {
    if (pRxHeader.IdType == FDCAN_STANDARD_ID &&
        pRxHeader.RxFrameType == FDCAN_DATA_FRAME &&
        pRxHeader.FDFormat == FDCAN_CLASSIC_CAN &&
        pRxHeader.DataLength == FDCAN_DLC_BYTES_8) {
      GimbalLink_RxFromISR(pRxHeader.Identifier, buf);
    }
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs) {
  if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_FULL) {
    if (hfdcan == &hfdcan1) {
      fdcan1_rx_fifo0_full_count++;
    } else if (hfdcan == &hfdcan2) {
      fdcan2_rx_fifo0_full_count++;
    } else if (hfdcan == &hfdcan3) {
      fdcan3_rx_fifo0_full_count++;
    }
  }
  if (hfdcan == &hfdcan1) {
    fdcan1_rx_callback();
  }
  if (hfdcan == &hfdcan2) {
    fdcan2_rx_callback();
  }
  if (hfdcan == &hfdcan3) {
    fdcan3_rx_callback();
  }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo1ITs) {
  if (RxFifo1ITs & FDCAN_IT_RX_FIFO1_FULL) {
    if (hfdcan == &hfdcan2) {
      fdcan2_rx_fifo1_full_count++;
    } else if (hfdcan == &hfdcan3) {
      fdcan3_rx_fifo1_full_count++;
    }
  }
  if (hfdcan == &hfdcan2) {
    fdcan2_rx_fifo1_callback();
  }
}

static void fdcan_restart_from_error_isr(FDCAN_HandleTypeDef *hfdcan) {
  if (hfdcan == &hfdcan1 || hfdcan == &hfdcan2) {
    /* Bus-off 时硬件已进入 INIT；取消旧发送请求，再请求退出 INIT。 */
    hfdcan->Instance->TXBCR = hfdcan->Instance->TXBRP;
    CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
  } else {
    SET_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
  }

  if (hfdcan == &hfdcan1) {
    fdcan1_restart_count++;
  } else if (hfdcan == &hfdcan2) {
    fdcan2_restart_count++;
  } else if (hfdcan == &hfdcan3) {
    fdcan3_restart_count++;
  }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
                                   uint32_t ErrorStatusITs) {
  uint8_t restart_required = 0;
  int index = hfdcan == &hfdcan1 ? 0 : (hfdcan == &hfdcan2 ? 1 : -1);

  if (ErrorStatusITs & FDCAN_IR_BO) {
    if (hfdcan == &hfdcan1) {
      fdcan1_bus_off_count++;
    } else if (hfdcan == &hfdcan2) {
      fdcan2_bus_off_count++;
    } else if (hfdcan == &hfdcan3) {
      fdcan3_bus_off_count++;
    }
    if (index >= 0) fdcan_reset_requested[index] = 1U;
    else restart_required = 1;
  }
  if (ErrorStatusITs & FDCAN_IR_EP) {
    if (hfdcan == &hfdcan1) {
      fdcan1_error_passive_count++;
    } else if (hfdcan == &hfdcan2) {
      fdcan2_error_passive_count++;
    } else if (hfdcan == &hfdcan3) {
      fdcan3_error_passive_count++;
    }
    if (index >= 0) fdcan_reset_requested[index] = 1U;
    else restart_required = 1;
  }
  if (ErrorStatusITs & FDCAN_IR_EW) {
    if (hfdcan == &hfdcan1) {
      fdcan1_error_warning_count++;
    } else if (hfdcan == &hfdcan2) {
      fdcan2_error_warning_count++;
    } else if (hfdcan == &hfdcan3) {
      fdcan3_error_warning_count++;
    }
    if (index >= 0) fdcan_reset_requested[index] = 1U;
    else restart_required = 1;
  }

  if (restart_required) {
    fdcan_restart_from_error_isr(hfdcan);
  }
}
