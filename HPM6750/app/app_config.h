/*
 * app_config.H —— 轮腿步兵 HPM6750 主控固件的全部可调参数
 *
 * 原则：所有“会调的数”只允许出现在这个文件里，算法文件里不写死常数。
 * 数值来源标注：
 *   [STM32] = 沿用 RoboMaster_InfantoryV2.1.4 里已经实车验证过的参数
 *   [TODO]  = 需要在 HPM6750 新主控上重新辨识/整定，上板前不要当真
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ========================================================================== *
 * 1. 任务：周期 / 优先级 / 栈（栈单位：字，RISC-V 32bit）
 *    优先级数值越大越高，对齐 STM32 工程 app_Task.cpp
 * ========================================================================== */
#define APP_PERIOD_CTRL_MS          1U     /* 控制主循环 */
#define APP_PERIOD_INS_MS           1U     /* 惯导解析 */
#define APP_PERIOD_REMOTE_MS        1U     /* 遥控解析 */
#define APP_PERIOD_LINK_MS         10U     /* 板间 RS485 */
#define APP_PERIOD_SHELL_MS         5U     /* 命令行轮询 */
#define APP_PERIOD_DEFAULT_MS     500U     /* 心跳 / 栈水位 */

#define APP_PRIO_CTRL               9
#define APP_PRIO_REMOTE             8
#define APP_PRIO_INS                7
#define APP_PRIO_LINK               4
#define APP_PRIO_SHELL              3
#define APP_PRIO_DEFAULT            2

#define APP_STACK_CTRL           1536U
#define APP_STACK_REMOTE         1024U
#define APP_STACK_INS            1024U
#define APP_STACK_LINK            768U
#define APP_STACK_SHELL          1024U
#define APP_STACK_DEFAULT         512U

/* ========================================================================== *
 * 2. CAN：达妙电机总线（野火底板 J14，CAN2 + TJA1042T）
 *    与 STM32 侧 FDCAN 完全对齐 [STM32]：
 *      FDCAN 内核时钟 80MHz，NominalPrescaler=1 / TSeg1=59 / TSeg2=20 -> 80 tq -> 1 Mbps
 *      DataPrescaler=1    / TSeg1=12 / TSeg2=3  -> 16 tq -> 5 Mbps
 *      帧格式 FD + BRS（达妙电机按 FD 配置），AutoRetransmission 关闭
 *    电机是按 1M/5M 标定的，改这里必须同步改电机里的波特率，否则不通。
 * ========================================================================== */
#define APP_CAN_BAUD_ARB      1000000U
#define APP_CAN_BAUD_DATA     5000000U
#define APP_CAN_SAMPLE_POINT_PERMILLE  750U   /* 采样点千分比：750 = 75% */
#define APP_CAN_RXQ_BYTES        2048U     /* 接收环形缓冲字节数：必须是 2 的幂（bsp_ringbuf 要求） */
#define APP_CAN_TXQ_BYTES        2048U     /* 发送环形缓冲字节数：同样必须是 2 的幂 */
#define APP_CAN_TX_TIMEOUT_MS       2U
/* 帧类型：1 = CAN FD + BRS（当前电机按此配置）；0 = 经典 CAN 帧（电机为经典 CAN 时） */
#define APP_CAN_USE_FD              1
#define APP_CAN_FBK_TIMEOUT_MS     10U     /* 超过即判掉线 [STM32] */
#define APP_CAN_BUSOFF_RECOVER_MS 200U     /* Bus-off 恢复尝试间隔，防止恢复风暴 */

/* 电机 CAN ID —— 沿用已经烧进电机里的 ID，换主控不重新标定电机 [STM32] */
#define MOT_ID_HIP_L1            0x091U    /* 左大腿 */
#define MOT_ID_HIP_L2            0x092U    /* 左小腿 */
#define MOT_ID_HIP_R1            0x093U    /* 右大腿 */
#define MOT_ID_HIP_R2            0x094U    /* 右小腿 */
#define MOT_ID_WHEEL_L           0x095U    /* 左轮毂 DM3519 */
#define MOT_ID_WHEEL_R           0x096U    /* 右轮毂 DM3519 */

/* 云台/拨弹（本工程暂不驱动，保留 ID 便于总线监听） */
#define MOT_ID_TRIGGER           0x097U    /* DM3507 拨弹 */
#define MOT_ID_GIMBAL_YAW        0x098U    /* DM4310 云台 yaw */

/* ========================================================================== *
 * 3. 板间通信：RS485（UART1 + MAX3485，DE=PB20）
 *    STM32 侧 2 Mbps 8N1 [STM32]
 * ========================================================================== */
#define APP_LINK_BAUD          2000000U
#define APP_LINK_RXQ_BYTES         512U
#define APP_LINK_TXQ_BYTES         256U
#define APP_LINK_DMA_RX_HALF       128U
#define APP_LINK_IDLE_BITS          10U    /* 10bit 无新数据判定帧尾 */
#define APP_LINK_TIMEOUT_MS         50U    /* 50ms 收不到判对端掉线 */

/* ========================================================================== *
 * 4. 遥控：SBUS（UART7 / RS232-B 座，100000 8E2，反相）
 *    注意：SBUS 是反相串口，野火底板 J13 的 RS232 收发器不反相，
 *          需要外接一级反相（或用接收机的 TTL 侧 DBUS）。
 *          未接遥控器时 Remote.Online 恒为 false，控制自动保持在禁用态。
 * ========================================================================== */
#define APP_REMOTE_BAUD         100000U
#define APP_REMOTE_RXQ_BYTES       256U
#define APP_REMOTE_TIMEOUT_MS       20U
#define APP_REMOTE_CH_COUNT           8     /* SBUS 16 通道，取前 8 */

/* 通道归一化：[1000..2000] -> [-1..1]，中位 1500 [STM32] */
#define APP_RC_MIN_US             1000.0f
#define APP_RC_MID_US             1500.0f
#define APP_RC_MAX_US             2000.0f

/* ========================================================================== *
 * 5. 惯导：HiPNUC hi14（UART10 / RS232-A 座，921600 8N1 —— 按传感器实际配置，改这里要同步改上位机）
 *    解析 0x5A 帧，输出 roll/pitch/yaw + 角速度
 * ========================================================================== */
#define APP_INS_BAUD            921600U
#define APP_INS_RXQ_BYTES          512U
#define APP_INS_TIMEOUT_MS          20U

/* ========================================================================== *
 * 6. 腿机构几何（四连杆：大腿 L1、小腿 L2、连杆 L3、髋臂 L4）[STM32]
 *    单位 M；VMC 正运动学与雅可比都基于这组数值
 * ========================================================================== */
#define LEG_L1_M               0.210f
#define LEG_L2_M               0.250f
#define LEG_L3_M               0.250f
#define LEG_L4_M               0.210f

/* 腿长工作区间 [STM32] */
#define LEG_LEN_MIN_M          0.140f
#define LEG_LEN_MAX_M          0.380f
#define LEG_LEN_STAND_MIN_M    0.150f
#define LEG_LEN_STAND_MAX_M    0.350f
#define LEG_LEN_DEFAULT_M      0.250f

/* 腿长 PID [STM32] */
#define LEG_LEN_PID_KP          700.0f
#define LEG_LEN_PID_KI          600.0f
#define LEG_LEN_PID_KD            0.0f
#define LEG_LEN_PID_I_LIMIT_N    80.0f
#define LEG_LEN_PID_OUT_LIMIT_N  80.0f
#define LEG_LEN_PID_DEADBAND_M   0.0001f

/* 摆腿（髋角）PID [STM32] */
#define LEG_SWING_PID_KP          4.0f
#define LEG_SWING_PID_KI          0.0f
#define LEG_SWING_PID_KD          0.0f
#define LEG_SWING_PID_OUT_LIMIT_NM 1.5f

/* VMC 限幅 [STM32] */
#define VMC_TORQUE_TP_LIMIT_NM    2.0f
#define VMC_JOINT_TORQUE_LIMIT_NM 20.5f
#define LEG_FEEDBACK_FILTER_A     0.2f     /* 腿长/腿角微分一阶低通 */

/* 轮端输出标定 [STM32 ControlTask.cpp]
 *   Fw 是“轮端虚拟力(N)”，换算到电机力矩：N·M = Fw /15.8 *19.2
 *   左轮取正、右轮取负（两侧电机镜像安装）。 */
#define WHEEL_RADIUS_M            0.060f    /* [TODO] 实车轮径，仅用于文档/后续换算 */
#define WHEEL_FW_TO_TORQUE        (19.2f / 15.8f)   /* 轮端力(N) -> 电机力矩(N·M) */
#define WHEEL_VEL_TO_MPS          (19.2f / 15.8f)   /* 轮毂角速度 -> 车速，STM32 同一标定 [STM32] */
#define WHEEL_TORQUE_LIMIT_NM     DM_3519_OUT_T_MAX_NM

/* 起身时叠加的固定腿向力 [STM32] */
#define LEG_STAND_F0_OFFSET_N     10.0f

/* ========================================================================== *
 * 7. 平衡控制（v1 用 PD，LQR 尚未移植 —— 见 docs/01 移植对照）
 *    [TODO] 全部需要在实车上整定；当前值是保守初值，禁止直接上车跑。
 * ========================================================================== */
#define BAL_PITCH_KP              0.0f     /* [TODO] 俯仰角 -> 轮端虚拟力 */
#define BAL_PITCH_KD              0.0f     /* [TODO] 俯仰角速度 */
#define BAL_WHEEL_VEL_KP          0.0f     /* [TODO] 轮速 -> 前馈 */
#define BAL_YAW_KP                0.0f     /* [TODO] 偏航角速度 -> 差动 */
#define BAL_WHEEL_FORCE_LIMIT_N   6.0f     /* 轮端虚拟力限幅 [STM32] */

/* 安全门限 */
#define SAFE_PITCH_MAX_RAD        0.70f    /* 约 40°：超过直接关机出力 [TODO] */
#define SAFE_ROLL_MAX_RAD         0.70f
#define SAFE_WHEEL_SPEED_MAX    12.0f      /* rad/s，超过判定打滑/飞轮 [TODO] */

/* ========================================================================== *
 * 8. 电机型号参数（DM 协议映射范围）[STM32]
 *
 * 注意 8009 的位置量程不对称：反馈解码按 ±3.14（STM32 侧就是 3.14），
 * MIT 指令编码按达妙固件的 ±12.5 位域。本工程所有周期帧都是 Kp=Kd=0 的纯力矩
 * 模式，位置编码不参与控制，所以这个不对称目前无害；一旦要用阻抗/位置控制，
 * 必须先用达妙上位机读出该电机的 P_MAX，再把两边统一（见 docs/03 §4）。
 * ========================================================================== */
#define DM_8009_P_MAX_RAD          3.14f
#define DM_8009_V_MAX_RAD_S       16.755f
#define DM_8009_T_MAX_NM           40.0f
#define DM_8009_OUT_V_MAX_RAD_S   10.471976f
#define DM_8009_OUT_T_MAX_NM       20.0f

#define DM_3519_P_MAX_RAD         12.5f
#define DM_3519_V_MAX_RAD_S       45.553f
#define DM_3519_T_MAX_NM           7.8f
#define DM_3519_OUT_V_MAX_RAD_S   41.364305f
#define DM_3519_OUT_T_MAX_NM       3.5f

#define DM_3507_P_MAX_RAD         12.5f
#define DM_3507_V_MAX_RAD_S       20.944f
#define DM_3507_T_MAX_NM           7.0f
#define DM_3507_OUT_V_MAX_RAD_S   12.566371f
#define DM_3507_OUT_T_MAX_NM       3.0f

#define DM_4310_P_MAX_RAD         12.5f
#define DM_4310_V_MAX_RAD_S       20.943951f
#define DM_4310_T_MAX_NM           7.0f
#define DM_4310_OUT_V_MAX_RAD_S   12.566371f
#define DM_4310_OUT_T_MAX_NM       3.0f

/* MIT 模式 Kp/Kd 映射范围（DM 固件固定值） */
#define DM_MIT_KP_MAX            500.0f
#define DM_MIT_KD_MAX              5.0f
#define DM_MIT_POS_MAX_RAD        12.5f

#endif /* APP_CONFIG_H */
