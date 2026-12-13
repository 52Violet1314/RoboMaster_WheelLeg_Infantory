/*
 * dm_motor.H —— 达妙（DM）电机协议层
 *
 * 只负责“协议 ↔ 物理量”的转换，不关心总线怎么发的（总线在 motor_bus.c）。
 * 协议细节与 STM32 工程 HardWare/app_motor.c 完全一致：
 *   MIT     : 8 字节 = pos(16bit) vel(12bit) Kp(12bit) Kd(12bit) Torque(12bit)
 *   速度模式 : 4 字节 = float32 原始位模式，ID | 0x200
 *   位置速度 : 8 字节 = float32 pos + float32 vel，ID | 0x100
 *   使能     : FF FF FF FF FF FF FF FC ；失能：... FD
 *   反馈     : 8 字节 = Err(高4bit) pos(16) vel(12) Torque(12) Tmos Tcoil
 *
 * 换主控（HPM6750）不影响这一层：CAN FD 载荷、字节序、位域全部不变。
 */
#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdint.H>
#include <stdbool.H>

#include "bsp_can.h"
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 控制模式（DM 固件定义的 CAN ID 偏移） */
#define DM_MODE_MIT             0x51U
#define DM_MODE_POS_SPEED       0x52U
#define DM_MODE_SPEED           0x53U

typedef enum {
    DM_MODEL_8009 = 0,      /**< 轮腿髋关节 20:1 */
    DM_MODEL_3519,          /**< 轮毂电机 */
    DM_MODEL_3507,          /**< 拨弹 */
    DM_MODEL_4310,          /**< 云台 yaw */
    DM_MODEL_COUNT
} Dm_Model_t;

/** 反馈物理量 */
typedef struct {
    uint8_t Err;            /**< 驱动器状态码，0 = 正常 */
    float Pos_Rad;
    float Vel_Rad_S;
    float Torque_Nm;
    float Temp_Mos_C;
    float Temp_Coil_C;
} Dm_Feedback_t;

typedef struct dm_motor {
    const char  *Name;
    Dm_Model_t   Model;
    uint16_t     Id;                 /**< 电机 CAN ID（也是反馈帧 ID） */
    uint8_t      Mode;
    bool         Enabled;            /**< 软件侧记录的使能状态 */
    Dm_Feedback_t Fb;

    volatile uint32_t Rx_Count;      /**< 收到反馈帧数 */
    volatile uint32_t Err_Count;     /**< 帧格式/状态码异常数 */
    volatile uint32_t Last_Rx_Ms;    /**< 最后一次有效反馈时间 */

    Bsp_Can_t   *Bus;                /**< 挂在哪条总线上（不拥有） */

    struct {                         /**< 最近一次下发的指令，便于调试 */
        float Pos_Rad;
        float Vel_Rad_S;
        float Torque_Nm;
        float Kp;
        float Kd;
    } cmd;
} Dm_Motor_t;

void Dm_Motor_Bind(Dm_Motor_t *motor, const char *Name, Dm_Model_t Model,
                   uint16_t Id, uint8_t Mode, Bsp_Can_t *Bus);

/** 使能（FF..FC）。返回 true 表示帧已入队 */
bool Dm_Motor_Enable(Dm_Motor_t *motor);
/** 失能（FF..FD），输出立即归零 */
bool Dm_Motor_Disable(Dm_Motor_t *motor);
/** 清错误（FF..FB），驱动器锁存过欠压/过温后用 */
bool Dm_Motor_Clear_Error(Dm_Motor_t *motor);

/** MIT 模式：位置/速度/力矩 + Kp/Kd 阻抗 */
bool Dm_Motor_Set_Mit(Dm_Motor_t *motor, float Kp, float Kd,
                      float Pos_Rad, float Vel_Rad_S, float Torque_Nm);
/** 速度模式（ID | 0x200） */
bool Dm_Motor_Set_Speed(Dm_Motor_t *motor, float Vel_Rad_S);
/** 位置速度模式（ID | 0x100） */
bool Dm_Motor_Set_Pos_Speed(Dm_Motor_t *motor, float Pos_Rad, float Vel_Rad_S);

/** 收到一帧反馈：校验 ID/状态码并刷新 Fb。返回 true 表示本帧有效 */
bool Dm_Motor_On_Frame(Dm_Motor_t *motor, const Bsp_Can_Msg_t *Msg);

/** 反馈是否新鲜 */
bool Dm_Motor_Online(const Dm_Motor_t *motor, uint32_t now_ms);

/* 便捷读取（Fb 中的物理量） */
static inline float dm_motor_pos(const Dm_Motor_t *M)    { return M->Fb.Pos_Rad; }
static inline float dm_motor_vel(const Dm_Motor_t *M)    { return M->Fb.Vel_Rad_S; }
static inline float dm_motor_torque(const Dm_Motor_t *M) { return M->Fb.Torque_Nm; }

const char *Dm_Model_Name(Dm_Model_t Model);

#ifdef __cplusplus
}
#endif

#endif /* DM_MOTOR_H */
