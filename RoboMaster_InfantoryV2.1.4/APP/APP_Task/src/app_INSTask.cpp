#include "app_Data_Task.hpp"
#include "app_Task.hpp"
#include "CalculateTask.hpp"
#include "bsp_UART.h"
#include "portmacro.h"
#include "semphr.h"
#include "arm_math.h"
#include "tim.h"
#include "usart.h"
#include "main.h"
#include "app_motor.h"
#include "Hipnuv_hi14.h"
#define GRAVITY 9.80665f  // 标准重力加速度 (m/s²)

void HI14_ApplyURFR24Configuration(void) {
    /* HI14 用户坐标：X 向右、Y 向前、Z 向上。配置命令在重启后加载。 */
    static const uint8_t kUrfr24Command[] = "CONFIG IMU URFR 24\r\n";
    static const uint8_t kSaveCommand[] = "SAVECONFIG\r\n";

    (void)HAL_UART_Transmit(&huart7, (uint8_t *)kUrfr24Command,
                            sizeof(kUrfr24Command) - 1U, 100U);
    (void)HAL_UART_Transmit(&huart7, (uint8_t *)kSaveCommand,
                            sizeof(kSaveCommand) - 1U, 100U);
}

namespace {

class InsTaskController {
public:
    void Run();

private:
    bool PollRxBlock(Hi14_RxBlock_t &rx_block);
    bool DecodeHi14Block(const Hi14_RxBlock_t &rx_block);
    void UpdateAngularDerivedFields();
    void ComputeWorldAcceleration();
    void PublishSnapshot();

    TickType_t x_last_wake_time = 0;
    IMU_ControlSnapshot_t imu_snapshot = {};
};

bool InsTaskController::PollRxBlock(Hi14_RxBlock_t &rx_block) {
    if (HI14_RxQueueHandle == NULL) return false;
    return xQueueReceive(HI14_RxQueueHandle, &rx_block, 0U) == pdPASS;
}

bool InsTaskController::DecodeHi14Block(const Hi14_RxBlock_t &rx_block) {
    bool new_data = false;
    if (rx_block.length == 0) return false;

    for (uint16_t i = 0; i < rx_block.length; i++) {
        const int ret = hipnuc_input(&Hipnuc_HI14, rx_block.data[i]);
        if (ret != 1) continue;

        /* HI14 原始姿态单位为度，先转为 rad。roll/yaw 不改号；
         * HI14 原始 pitch 是“抬头为正”，控制固件统一用“低头为正”，
         * 因而仅 pitch 在此处取反。这里是传感器安装/坐标约定转换，
         * 不是 LQR 的“当前减目标”误差取反。 */
        imu_snapshot.data.roll = angle_to_rad(Hipnuc_HI14.hi14data.roll);
        /* HI14 原始陀螺仪单位为 deg/s，统一存为 rad/s。 */
        const float deg_to_rad = 0.01745329251994329577f;
        imu_snapshot.data.gyro[0] = Hipnuc_HI14.hi14data.gyr[0] * deg_to_rad;
        imu_snapshot.data.gyro[1] = Hipnuc_HI14.hi14data.gyr[1] * deg_to_rad;
        imu_snapshot.data.gyro[2] = Hipnuc_HI14.hi14data.gyr[2] * deg_to_rad;
        /* HI91 加速度原始单位为 g，保留原值供查看。 */
        imu_snapshot.data.accel[0] = Hipnuc_HI14.hi14data.acc[0];
        imu_snapshot.data.accel[1] = Hipnuc_HI14.hi14data.acc[1];
        imu_snapshot.data.accel[2] = Hipnuc_HI14.hi14data.acc[2];
        imu_snapshot.data.pitch = -1.0f * angle_to_rad(Hipnuc_HI14.hi14data.pitch);
        imu_snapshot.data.yaw = angle_to_rad(Hipnuc_HI14.hi14data.yaw);
        new_data = true;
    }
    return new_data;
}

void InsTaskController::UpdateAngularDerivedFields() {
    /*
     * main.h 定义 USE_HIPNUC_GYRO_RATE=1：实际控制使用原始 HI14 陀螺仪轴值，
     * 不做欧拉角差分或低通。只保留原始安装轴映射：delta_pitch 与上面的 pitch
     * 保持同一“低头为正”约定；delta_yaw 保持 HI14 原始 yaw 方向（实车左转为正）。
     */
    imu_snapshot.data.delta_roll = imu_snapshot.data.gyro[1];
    imu_snapshot.data.delta_pitch = -imu_snapshot.data.gyro[0];
    imu_snapshot.data.delta_yaw = imu_snapshot.data.gyro[2];
    imu_snapshot.data.last_roll = imu_snapshot.data.roll;
    imu_snapshot.data.last_pitch = imu_snapshot.data.pitch;
    imu_snapshot.data.last_yaw = imu_snapshot.data.yaw;
}

void InsTaskController::ComputeWorldAcceleration() {
    /*
     * 向量旋转：机体加速度 → 世界系竖直/水平加速度。
     * 利用 pitch / roll 姿态角，通过旋转矩阵将机体系加速度投影到世界系
     * （重力方向为竖直），分离竖直与水平分量。
     *   R = Ry(pitch) · Rx(roll)，world = R · body
     * world_z 方向与重力同向（世界系 Z 向下，NED 约定），去除重力后得到：
     *   accel_v = 竖直运动加速度（正值 = 向下/重力方向）
     *   accel_h = 水平运动加速度幅值
     */
    const float sp = arm_sin_f32(imu_snapshot.data.pitch);
    const float cp = arm_cos_f32(imu_snapshot.data.pitch);
    const float sr = arm_sin_f32(imu_snapshot.data.roll);
    const float cr = arm_cos_f32(imu_snapshot.data.roll);

    /* HI91 以 g 输出，旋转和去重力前统一转换为 m/s²。 */
    const float ax = imu_snapshot.data.accel[0] * GRAVITY;
    const float ay = imu_snapshot.data.accel[1] * GRAVITY;
    const float az = imu_snapshot.data.accel[2] * GRAVITY;

    /* world = Ry(pitch) * Rx(roll) * body */
    const float wx = cp * ax + sp * sr * ay + sp * cr * az;
    const float wy = cr * ay - sr * az;
    const float wz = -sp * ax + cp * sr * ay + cp * cr * az;
    const float squared_horizontal = wx * wx + wy * wy;

    imu_snapshot.data.accel_v = GRAVITY - wz;         /* 竖直运动加速度，正值向下 */
    imu_snapshot.data.accel_x = wx;
    arm_sqrt_f32(squared_horizontal, &imu_snapshot.data.accel_h); /* 水平加速度幅值 */
}

void InsTaskController::PublishSnapshot() {
    if (IMU_ControlQueueHandle == NULL) return;
    if (xQueueOverwrite(IMU_ControlQueueHandle, &imu_snapshot) == pdPASS) {
        DataTimeout_MarkImuValid();
    }
}

void InsTaskController::Run() {
    x_last_wake_time = xTaskGetTickCount();
    while (1) {
        Hi14_RxBlock_t rx_block;
        if (!PollRxBlock(rx_block)) {
            vTaskDelayUntil(&x_last_wake_time, pdMS_TO_TICKS(1));
            continue;
        }
        if (!DecodeHi14Block(rx_block)) {
            continue;  // 未解析到有效帧，等下一包
        }
        UpdateAngularDerivedFields();
        ComputeWorldAcceleration();
        PublishSnapshot();
        vTaskDelayUntil(&x_last_wake_time, pdMS_TO_TICKS(1));
    }
}

} // namespace

void app_INSTask(void *pvParameters) {
    (void)pvParameters;
    InsTaskController controller;
    controller.Run();
}
