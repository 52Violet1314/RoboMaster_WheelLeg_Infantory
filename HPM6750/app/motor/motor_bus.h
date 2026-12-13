/*
 * motor_bus.H —— 达妙电机总线（工程唯一一条 CAN，CAN2）
 *
 * 职责：
 *   1. 配置并启动 CAN（1 Mbps 仲裁 / 5 Mbps 数据 / FD+BRS）
 *   2. 维护 6 台底盘电机的对象表（4 髋 + 2 轮）
 *   3. 在控制任务里把接收队列里的反馈帧分发给对应电机对象（不在 ISR 里做浮点解码）
 *   4. 统计在线掩码 / 掉线 / 发送失败
 *
 * 用法（控制任务 1ms）：
 *   Motor_Bus_Poll();                     // 先收反馈，保证本周期用的是新数据
 *   ...
 *   Dm_Motor_Set_Mit(Motor_Bus_Get(MOT_ROLE_HIP_L1), Kp, Kd, pos, vel, trq);
 */
#ifndef MOTOR_BUS_H
#define MOTOR_BUS_H

#include <stdint.H>
#include <stdbool.H>

#include "bsp_can.h"
#include "dm_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOT_ROLE_HIP_L1 = 0,    /**< 左大腿 DM8009 */
    MOT_ROLE_HIP_L2,        /**< 左小腿 DM8009 */
    MOT_ROLE_HIP_R1,        /**< 右大腿 DM8009 */
    MOT_ROLE_HIP_R2,        /**< 右小腿 DM8009 */
    MOT_ROLE_WHEEL_L,       /**< 左轮毂 DM3519 */
    MOT_ROLE_WHEEL_R,       /**< 右轮毂 DM3519 */
    MOT_ROLE_COUNT
} Motor_Role_t;

/** 初始化 CAN + 绑定电机（必须在 board_init() 之后、RTOS 启动之前调） */
Bsp_Status_t Motor_Bus_Init(void);

/** 取电机对象（永不返回 NULL；role 越界时返回 NULL） */
Dm_Motor_t *Motor_Bus_Get(Motor_Role_t role);
const char *Motor_Role_Name(Motor_Role_t role);

/** 服务接收队列：把反馈帧分发给电机对象，并刷新在线/故障状态 */
void Motor_Bus_Poll(void);

/** 总线在线掩码：bit(role) = 该电机 10ms 内有反馈 */
uint32_t Motor_Bus_Online_Mask(void);

/** 全部使能/失能（失能同时把指令清零） */
void Motor_Bus_Enable_All(bool Enable);
/** 全部下发零力矩 MIT 帧（急停用，不下发失能，避免电机自由下落）
 *  注意：必须由控制任务调用；台架测试力矩在这里被消费。 */
void Motor_Bus_Zero_Output(void);

/** 台架测试：给单台电机一个限时力矩（由控制任务每周期消费，无需旁路发帧） */
void Motor_Bus_Set_Test_Torque(Motor_Role_t role, float Torque_Nm, uint32_t duration_ms);

/** 运行时改波特率（台架调试用；失败会自动尝试恢复原配置） */
Bsp_Status_t Motor_Bus_Set_Bitrate(uint32_t baud_arb, uint32_t baud_data);
uint32_t Motor_Bus_Bitrate_Arb(void);
uint32_t Motor_Bus_Bitrate_Data(void);

/** 直接向总线发一帧原始数据（台架工具/回环自检用） */
Bsp_Status_t Motor_Bus_Send_Raw(uint32_t Id, const uint8_t *Data, uint8_t Len,
                                bool Fd, bool brs);

const Bsp_Can_t *Motor_Bus_Can(void);

/* ------------------------------------------------------------------------- *
 * CAN 内部回环自检（不需要外接电机/收发器）
 *
 * 流程：控制任务里把 CAN 切到 internal loopback -> 发 6 帧合成达妙反馈
 *      -> 收帧并走 Dm_Motor_On_Frame 解码 -> 恢复原模式/波特率。
 *
 * 为什么在控制任务里执行：1 kHz 控制环每毫秒都在发 CAN，重配外设若与它并发
 * 就是未定义行为。shell 只负责“下请求 + 等结果”。
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t Sent;          /* 软件入队成功帧数 */
    uint32_t Received;      /* 从 RX 队列取到的帧数 */
    uint32_t Decoded;       /* 通过 Dm 协议校验并解码的帧数 */
    uint32_t Errors;        /* 发送失败 */
    uint32_t Tx_Ok;         /* CAN 控制器确认发送完成的帧数 */
    uint32_t Rx_Ok;         /* CAN 控制器接收到的帧数 */
    uint32_t Rx_Drop;       /* 软件队列满丢弃 */
    uint32_t Busoff;        /* 是否进入 bus-off */
    bool     Ok;
} Motor_Bus_Loopback_t;

void Motor_Bus_Loopback_Request(void);
bool Motor_Bus_Loopback_Done(void);
const Motor_Bus_Loopback_t *Motor_Bus_Loopback_Result(void);

/** 由控制任务每 1ms 调用：有请求时在本任务上下文执行回环自检 */
void Motor_Bus_Loopback_Poll_From_Ctrl(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_BUS_H */
