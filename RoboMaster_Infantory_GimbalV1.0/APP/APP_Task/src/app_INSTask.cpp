#include "main.h"
#include "app_INSTask.hpp"
#include "app_Task.hpp"
#include "Hipnuv_hi14.h"
#include "tim.h"
#include "usart.h"
#include "bsp_Interrupt.h"
#include "arm_math.h"

namespace
{
constexpr float KDegToRad = 0.01745329251994329577f;

class InsTaskController
{
public:
    void Run();

private:
    bool PollRxBlock(Hi14_RxBlock_t &RxBlock);
    bool DecodeHi14Block(const Hi14_RxBlock_t &RxBlock);
    void PublishSnapshot();

    INS_ControlSnapshot_t Snapshot_{};
};
} // namespace

void HI14_ApplyURFR24Configuration(void)
{
    static const uint8_t KUrfr24Command[] = "CONFIG IMU URFR 24\r\n";
    static const uint8_t KSaveCommand[] = "SAVECONFIG\r\n";
    (void)HAL_UART_Transmit(&huart7, (uint8_t *)KUrfr24Command,
                            sizeof(KUrfr24Command) - 1U, 100U);
    (void)HAL_UART_Transmit(&huart7, (uint8_t *)KSaveCommand,
                            sizeof(KSaveCommand) - 1U, 100U);
}

bool InsTaskController::PollRxBlock(Hi14_RxBlock_t &RxBlock)
{
    if (HI14_RxQueueHandle == NULL)
    {
        return false;
    }
    return xQueueReceive(HI14_RxQueueHandle, &RxBlock, portMAX_DELAY) == pdPASS;
}

bool InsTaskController::DecodeHi14Block(const Hi14_RxBlock_t &RxBlock)
{
    bool NewData = false;
    for (uint16_t Index = 0U; Index < RxBlock.length; ++Index)
    {
        const int Result = hipnuc_input(&Hipnuc_HI14, RxBlock.data[Index]);
        if (Result != 1)
        {
            continue;
        }

        /* HI14 raw pitch is nose-up positive; V2.1.4 INS convention uses
         * pitch = -raw pitch so the 2027 GimbalConfig signs stay unchanged. */
        Snapshot_.State.RollRad = KDegToRad * Hipnuc_HI14.hi14data.roll;
        Snapshot_.State.PitchRad = -KDegToRad * Hipnuc_HI14.hi14data.pitch;
        Snapshot_.State.YawRad = KDegToRad * Hipnuc_HI14.hi14data.yaw;
        Snapshot_.State.GyroXRadS = KDegToRad * Hipnuc_HI14.hi14data.gyr[0];
        Snapshot_.State.GyroYRadS = KDegToRad * Hipnuc_HI14.hi14data.gyr[1];
        Snapshot_.State.GyroZRadS = KDegToRad * Hipnuc_HI14.hi14data.gyr[2];
        Snapshot_.TimestampUs = TIM7_GetTimestampUs();
        Snapshot_.Sequence++;
        Snapshot_.Valid = true;
        NewData = true;
    }
    return NewData;
}

void InsTaskController::PublishSnapshot()
{
    if ((IMU_ControlQueueHandle != NULL) && Snapshot_.Valid)
    {
        (void)xQueueOverwrite(IMU_ControlQueueHandle, &Snapshot_);
    }
}

void InsTaskController::Run()
{
#if HI14_APPLY_URFR24_ON_BOOT
    HI14_ApplyURFR24Configuration();
#endif
    Hi14_Uart7_Start_Receive();
    for (;;)
    {
        Hi14_RxBlock_t RxBlock;
        if (!PollRxBlock(RxBlock))
        {
            continue;
        }
        if (DecodeHi14Block(RxBlock))
        {
            PublishSnapshot();
        }
    }
}

void App_InstTask(void *Argument)
{
    (void)Argument;
    static InsTaskController Controller;
    Controller.Run();
}
