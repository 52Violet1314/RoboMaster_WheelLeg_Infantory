#include "Init.h"
#include "board_config.h"

#include "SEGGER_SYSVIEW.h"
#include "bsp_adc.h"
#include "bsp_bmi088.h"
#include "bsp_buzzer.h"
#include "bsp_can.h"
#include "bsp_key.h"
#include "bsp_ospi.h"
#include "bsp_power.h"
#include "bsp_spi.h"
#include "bsp_uart.h"
#include "bsp_w25q64jv.h"
#include "bsp_ws2812.h"
#include "callback.h"
#include "dvc_erictool.h"
#include "sys_debug.h"
#include "sys_imu.h"
#include "sys_timestamp.h"
#include "usart.h"
#if H7_CLIENT_UI || H7_GIMBAL_RATE_INPUT
#include "referee_26.h"
#endif

// 兼容既有任务的“初始化流程已结束”标志；不等同于 SYSTEM_INIT_READY。
volatile bool init_finished = false;
static volatile Enum_System_Init_State system_init_state = SYSTEM_INIT_READY;
static volatile uint32_t system_init_failure_mask = SYSTEM_INIT_FAILURE_NONE;

static void System_Init_RecordFailure(uint32_t failure,
                                      Enum_System_Init_State severity)
{
    // 保留全部失败来源，同时只允许总体严重级别单向升级。
    system_init_failure_mask |= failure;
    if (severity > system_init_state)
    {
        system_init_state = severity;
    }
}

extern "C" Enum_System_Init_State System_Init_GetState(void)
{
    return system_init_state;
}

extern "C" uint32_t System_Init_GetFailureMask(void)
{
    return system_init_failure_mask;
}


extern "C" void System_Init(void)
{
    const BoardHardware &hardware = BoardConfig_Get();
    // 重置本次诊断结果；这不是运行期热重启接口，必须在任务启动前调用。
    init_finished = false;
    system_init_state = SYSTEM_INIT_READY;
    system_init_failure_mask = SYSTEM_INIT_FAILURE_NONE;
    SEGGER_SYSVIEW_Conf();
    // SEGGER_SYSVIEW_Stop();
    SYS_Timestamp.Init(&htim5);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  

    UART_HandleTypeDef* const uarts[] = {
        &huart1, &huart2, &huart3, &huart4, &huart5,
        &huart6, &huart7, &huart8, &huart9, &huart10};
    for (auto* uart : uarts)
    {
#if H7_GIMBAL_RATE_INPUT
        if (uart == hardware.gimbal_imu_uart || uart == hardware.gimbal_keyboard_uart)
        {
            // 专用设备在下方唯一绑定，避免先启动空回调再重启同一接收DMA。
            continue;
        }
#endif
#if H7_CLIENT_UI
        if (uart == hardware.referee_uart)
        {
            // RefereeInit 自行注册接收；不先用 nullptr 回调重复启动同一 DMA。
            // 配置/注册失败仅停用 UI，StatusTask 的 ClientUI_Init 会返回 false。
            if (uart->hdmarx != nullptr && uart->hdmatx != nullptr)
                (void)RefereeInit(uart);
            continue;
        }
#endif
        UART_Init(uart, nullptr);
    }
#if H7_GIMBAL_RATE_INPUT
    (void)System_Gimbal_IMU_Init();
    (void)RefereeInit(hardware.gimbal_keyboard_uart);
#endif

    if (hardware.imu)
    {
        SPI_Init(&hspi2, SPI2_Callback);
    }
    if (hardware.indicators)
    {
        SPI_Init(&hspi6, nullptr);
    }
    if (hardware.flash)
    {
        OSPI_Init(&hospi2, OSPI2_Polling_Callback, OSPI2_Rx_Callback, OSPI2_Tx_Callback);
    }

    if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK)
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_TIM4, SYSTEM_INIT_FATAL);
    }
    if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK)
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_TIM5, SYSTEM_INIT_FATAL);
    }
    if (system_init_state == SYSTEM_INIT_FATAL)
    {
        // TIM4/TIM5 是控制调度与统一时间戳的基础，失败时不继续启动设备链路。
        init_finished = true;
        return;
    }
    bool bmi088_initialized = false;
    if (hardware.imu)
    {
        bmi088_initialized = System_IMU_Configure() && BSP_BMI088.Init();
        if (!bmi088_initialized)
        {
            System_Init_RecordFailure(SYSTEM_INIT_FAILURE_BMI088,
                                      SYSTEM_INIT_DEGRADED);
        }
    }
    if (hardware.indicators)
    {
        BSP_WS2812.Init();
        BSP_Buzzer.Init();
        BSP_Key.Init();
    }
    if (hardware.flash && !BSP_W25Q64JV.Init())
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_W25Q64,
                                  SYSTEM_INIT_DEGRADED);
    }
    if (hardware.adc && !ADC_Init(&hadc1, 1))
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_ADC1,
                                  SYSTEM_INIT_DEGRADED);
    }
    if (hardware.power)
    {
        BSP_Power.Init(true, true, true);
    }
    if (hardware.usb_debug)
    {
        EricTool_USB.Init();
    }
    if (bmi088_initialized)
    {
        // 只有完整通过芯片 ID 与配置回读后才允许启动 FIFO/姿态数据链路。
        BSP_BMI088.BMI088_Gyro.Start_FIFO_Acquisition();
    }
    
    init_finished = true;
}
