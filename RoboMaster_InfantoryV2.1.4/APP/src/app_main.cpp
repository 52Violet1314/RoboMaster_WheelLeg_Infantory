#include "app_main.hpp"
#include "app_motor.h"
#include "Log.h"
#include "bsp_UART.h"
#include "Referee_Regular.h"
#include "bsp_fdcan.h"
#include "fdcan.h"
#include "stm32h7xx_hal.h"
#include <cstdio>
#include "stm32h7xx_hal_tim.h"
#include "app_motor.h"

/* 强符号覆盖 bsp_Interrupt.c 中的弱回调：在中断回调里送入常规链路解析器。 */
extern "C" void Bsp_UART10_RxCallback(const uint8_t *data, uint16_t length) {
  Referee_Regular_FeedBytes(data, length);
}

void app_main(void) {
  /* 初始化串口日志（DMA 打印同步与 stdio 输出）。 */
  Log_Init();
  /* 裁判系统常规链路：BSP_UART 负责 USART10 接收，APP 强定义回调送入协议解析。 */
  Referee_Regular_Init();
  Bsp_UART10_Init();
  // Task_Init 必须在 bsp_can_init 之前调用：确保任务和通信对象已创建。
  // 在 FDCAN 中断使能前已创建，避免 ISR 中访问 NULL 句柄触发 configASSERT 死循环
  Task_Init();
  bsp_can_init();
  vTaskStartScheduler();
}
