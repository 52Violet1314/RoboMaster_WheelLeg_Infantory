/*
 * app_state.H —— 全车共享状态
 *
 * 约定（重要）：
 *   1. 每个字段只有一个写入者（谁采的数谁写），控制任务只读；
 *   2. 32 位浮点/整型在 RV32 上单指令完成，读写不会撕裂，因此不为每个字段加锁；
 *      需要“多字段同一时刻”的地方（例如整个姿态快照）用 App_State_Snapshot_Imu()；
 *   3. 时间戳统一用 App_Tick_Ms()（mchtmr 硬件计数，ISR 里也能安全调用）。
 *
 * 与 STM32 工程的对应关系见 docs/01_STM32到HPM6750移植对照.md：
 *   Classic_Data_t.Motor_Data   -> g_App.motor[] / Dm_Motor_t.Fb
 *   Classic_Data_t.Leg_Data     -> g_App.Leg[LEG_L/LEG_R]
 *   Classic_Data_t.Contronller_Data -> g_App.Out[LEG_L/LEG_R]
 *   Classic_Data_t.IMU_Data     -> g_App.Imu
 *   Classic_Data_t.Target_Data  -> g_App.Target
 */
#ifndef APP_STATE_H
#define APP_STATE_H

#include <stdint.H>
#include <stdbool.H>

#include "board.h"
#include "hpm_mchtmr_drv.h"
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== *
 * 时间基准
 * ========================================================================== */
#define APP_MCHTMR_HZ   (24000000UL)

/** 毫秒计数（mchtmr，24MHz 固定时钟，ISR/任务都能调） */
static inline uint32_t App_Tick_Ms(void)
{
    return (uint32_t)(mchtmr_get_count(HPM_MCHTMR) / (APP_MCHTMR_HZ / 1000UL));
}

static inline uint32_t App_Elapsed_Ms(uint32_t Now, uint32_t since)
{
    return Now - since;   /* 无符号相减，自然处理 49 天回绕 */
}

/* ========================================================================== *
 * 运行模式
 * ========================================================================== */
typedef enum {
    APP_MODE_INIT = 0,      /**< 上电初始化 */
    APP_MODE_DISABLED,      /**< 输出关闭（电机未使能 / 遥控未接管） */
    APP_MODE_CALIB,         /**< 标定（腿长零点、IMU 零偏） */
    APP_MODE_READY,         /**< 腿长闭环，轮端不出力 */
    APP_MODE_BALANCE,       /**< 轮腿平衡 */
    APP_MODE_FAULT,         /**< 故障锁存，需显式复位 */
} App_Mode_t;

const char *App_Mode_Name(App_Mode_t Mode);

/* ========================================================================== *
 * 故障位（可叠加）
 * ========================================================================== */
#define APP_FAULT_NONE            (0UL)
#define APP_FAULT_IMU_TIMEOUT     (1UL << 0)
#define APP_FAULT_REMOTE_TIMEOUT  (1UL << 1)
#define APP_FAULT_MOTOR_TIMEOUT   (1UL << 2)
#define APP_FAULT_MOTOR_DRIVER    (1UL << 3)
#define APP_FAULT_CAN_BUSOFF      (1UL << 4)
#define APP_FAULT_ATTITUDE        (1UL << 5)
#define APP_FAULT_LINK            (1UL << 6)

/* ========================================================================== *
 * 子系统状态
 * ========================================================================== */
typedef enum { LEG_L = 0, LEG_R = 1, LEG_COUNT = 2 } Leg_Side_t;

/** 姿态（hi14 或后续 BMI088 融合）
 *
 * 符号口径沿用 [STM32] app_INSTask.cpp：
 *   pitch = -hi14.pitch（STM32 侧就是这么取反的，控制算法按这个符号整定过）
 *   d_roll  = +gyro_y     d_pitch = -Gyro_X     d_yaw = +gyro_z
 * 加速度为 hi14 原始值（M/s²，HI91 协议本身就是 M/s²，不要再乘 9.8）
 */
typedef struct {
    float Roll_Rad;
    float Pitch_Rad;
    float Yaw_Rad;
    float D_Roll_Rad_S;      /**< 滚转角速度（= gyro_y） */
    float D_Pitch_Rad_S;     /**< 俯仰角速度（= -Gyro_X） */
    float D_Yaw_Rad_S;       /**< 偏航角速度（= gyro_z） */
    float Gyro_X, gyro_y, gyro_z;
    float Acc_X, acc_y, acc_z;
    uint32_t Tick_Ms;        /**< 最后一次有效数据时间 */
    bool     Online;
} App_Imu_t;

/** 单腿解算结果（四连杆正运动学） */
typedef struct {
    float L0_M;              /**< 虚拟腿长 */
    float DL0_M_S;           /**< 腿长速度（低通） */
    float DdL0_M_S2;         /**< 腿长加速度（低通） */
    float Phi0_Rad;          /**< 虚拟腿角 */
    float Dphi0_Rad_S;
    float Phi1_Rad;          /**< 大腿关节角（电机反馈） */
    float Phi4_Rad;          /**< 髋臂角（电机反馈） */
    float Phi2_Rad;          /**< 小腿关节角（解算） */
    float Phi3_Rad;          /**< 连杆角（解算） */
} App_Leg_t;

/** 单腿控制输出 */
typedef struct {
    float F0_N;              /**< 虚拟腿向力 */
    float Tp_Nm;             /**< 虚拟髋力矩 */
    float T1_Nm;             /**< 大腿关节力矩（VMC 映射后） */
    float T2_Nm;             /**< 髋臂关节力矩 */
    float Fw_N;              /**< 轮端虚拟力（平衡环输出） */
} App_Ctrl_Out_t;

/** 遥控 */
typedef struct {
    float Ch[APP_REMOTE_CH_COUNT];   /**< 已归一化：摇杆 -1..1，旋钮 0..1 */
    float Leg_Knob;                  /**< 腿长旋钮 0..1（CH6） */
    bool  Sw_Up;                     /**< 三档开关上 */
    bool  Sw_Down;                   /**< 三档开关下 */
    bool  S1;                        /**< 二档开关 */
    uint32_t Tick_Ms;
    bool Online;
} App_Remote_t;

/** 目标指令（遥控/上位机写入，控制任务只读） */
typedef struct {
    float Leg_Length_M;
    float V_Set_M_S;         /**< 前进速度设定 */
    float W_Set_Rad_S;       /**< 转向角速度设定 */
    float Pitch_Ref_Rad;
    bool  Enable;            /**< 总使能 */
} App_Target_t;

/** 板间通信统计 */
typedef struct {
    uint32_t Rx_Frames;
    uint32_t Tx_Frames;
    uint32_t Crc_Errors;
    uint32_t Rx_Bytes;
    uint32_t Tick_Ms;
    bool Online;
} App_Link_t;

/** 电机总线统计（在 Bsp_Can 统计之上再加业务层） */
typedef struct {
    uint32_t Tx_Frames;
    uint32_t Tx_Fail;
    uint32_t Rx_Frames;
    uint32_t Fbk_Timeout;
    uint32_t Busoff;         /**< Bus-off 次数（限速恢复） */
    uint32_t Online_Mask;    /**< bit0..3 = 髋 L1/L2/R1/R2，bit4/5 = 轮 */
} App_Bus_t;

/* ========================================================================== *
 * 全局状态
 * ========================================================================== */
typedef struct {
    volatile App_Mode_t Mode;
    volatile uint32_t   Fault;

    App_Imu_t    Imu;
    App_Remote_t Remote;
    App_Target_t Target;
    App_Leg_t    Leg[LEG_COUNT];
    App_Ctrl_Out_t Out[LEG_COUNT];
    App_Link_t   Link;
    App_Bus_t    Bus;

    volatile uint32_t Ctrl_Cycles;      /**< 控制循环计数 */
    volatile uint32_t Ctrl_Overrun;     /**< 周期超时计数（>1ms） */
    volatile uint32_t Ctrl_Max_Us;      /**< 控制链最长耗时 */
} App_State_t;

extern App_State_t g_App;

void App_State_Init(void);

/** 取一帧一致的姿态快照（控制任务用） */
void App_State_Snapshot_Imu(App_Imu_t *Out);

/** 置位/清除故障 */
static inline void app_fault_set(uint32_t bits)      { g_App.Fault |= bits; }
static inline void app_fault_clear(uint32_t bits)    { g_App.Fault &= ~bits; }
static inline bool app_fault_any(void)               { return g_App.Fault != 0UL; }

#ifdef __cplusplus
}
#endif

#endif /* APP_STATE_H */
