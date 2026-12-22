#ifndef REFEREE_2027_REGULAR_H
#define REFEREE_2027_REGULAR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * RoboMaster 2027 通信协议 V1.0.0（20261029）
 * 常规链路：裁判系统服务器 <-> 主控模块 <-> 电源管理模块 User 串口
 *
 * 串口参数：115200 8N1，无硬件流控，无校验位
 *
 * 帧格式：
 *   frame_header(5B) + cmd_id(2B) + data(nB) + CRC16(2B)
 *   frame_header: SOF(0xA5) + data_length(2B LE) + seq(1B) + CRC8(1B)
 *
 * CRC8：初值 0xFF，多项式 x^8 + x^5 + x^4 + 1
 * CRC16：初值 0xFFFF，多项式 x^16 + x^12 + x^5 + 1
 *
 * 当前已实现解析的命令码：
 *   0x0003 机器人血量
 *   0x0201 机器人性能体系数据
 *   0x0202 实时底盘缓冲能量和射击热量数据
 *   0x0204 机器人增益数据
 *   0x0206 伤害状态数据
 *   0x0207 实时射击数据
 *   0x0208 允许发弹量与剩余金币数
 *   0x0209 机器人 RFID 模块状态
 *
 * 其余命令码保留枚举定义，解析器收到后按帧长跳过，不占用数据缓冲区。
 */

#define REFEREE_REGULAR_BAUDRATE             115200U
#define REFEREE_REGULAR_SOF                  0xA5U
#define REFEREE_REGULAR_FRAME_HEADER_SIZE    5U
#define REFEREE_REGULAR_FRAME_CMD_ID_SIZE    2U
#define REFEREE_REGULAR_FRAME_CRC16_SIZE     2U
#define REFEREE_REGULAR_FRAME_OVERHEAD_SIZE  9U /* 5B header + 2B cmd + 2B crc16 */

/* 常规链路命令码及数据段长度（来自协议表 1-5）。 */
typedef enum {
    REFEREE_REGULAR_CMD_GAME_STATUS              = 0x0001U, /* 11B, 服务器 -> 全体机器人 */
    REFEREE_REGULAR_CMD_GAME_RESULT              = 0x0002U, /* 1B,  服务器 -> 全体机器人 */
    REFEREE_REGULAR_CMD_ROBOT_HP                 = 0x0003U, /* 24B, 服务器 -> 全体机器人 */
    REFEREE_REGULAR_CMD_FIELD_EVENT              = 0x0101U, /* 8B,  服务器 -> 己方全体机器人 */
    REFEREE_REGULAR_CMD_REFEREE_WARNING          = 0x0104U, /* 3B,  服务器 -> 被判罚方全体机器人 */
    REFEREE_REGULAR_CMD_DART_INFO                = 0x0105U, /* 3B,  服务器 -> 己方全体机器人 */

    REFEREE_REGULAR_CMD_ROBOT_STATUS             = 0x0201U, /* 17B, 主控模块 -> 对应机器人 */
    REFEREE_REGULAR_CMD_POWER_HEAT               = 0x0202U, /* 14B, 主控模块 -> 对应机器人 */
    REFEREE_REGULAR_CMD_ROBOT_POS                = 0x0203U, /* 12B, 主控模块 -> 对应机器人 */
    REFEREE_REGULAR_CMD_BUFF                     = 0x0204U, /* 7B,  服务器 -> 对应机器人 */
    REFEREE_REGULAR_CMD_HURT                     = 0x0206U, /* 7B,  主控模块 -> 对应机器人 */
    REFEREE_REGULAR_CMD_SHOOT                    = 0x0207U, /* 7B,  主控模块 -> 对应机器人 */
    REFEREE_REGULAR_CMD_PROJECTILE_ALLOWANCE     = 0x0208U, /* 8B,  服务器 -> 己方重装/步兵/哨兵 */
    REFEREE_REGULAR_CMD_RFID_STATUS              = 0x0209U, /* 6B,  服务器 -> 己方装有 RFID 的机器人 */
    REFEREE_REGULAR_CMD_DART_CLIENT_CMD          = 0x020AU, /* 6B,  服务器 -> 己方飞镖机器人 */
    REFEREE_REGULAR_CMD_GROUND_ROBOT_POS         = 0x020BU, /* 40B, 服务器 -> 己方哨兵机器人 */
    REFEREE_REGULAR_CMD_RADAR_MARK               = 0x020CU, /* 2B,  服务器 -> 己方雷达机器人 */
    REFEREE_REGULAR_CMD_SENTRY_DECISION_SYNC     = 0x020DU, /* 14B, 服务器 -> 己方哨兵机器人 */
    REFEREE_REGULAR_CMD_RADAR_DECISION_SYNC      = 0x020EU, /* 8B,  服务器 -> 己方雷达机器人 */

    REFEREE_REGULAR_CMD_ROBOT_INTERACTION        = 0x0301U, /* 118B, 机器人 -> 选手端/机器人交互 */
    REFEREE_REGULAR_CMD_MAP_CLICK                = 0x0303U, /* 12B, 选手端 -> 服务器 -> 机器人 */
    REFEREE_REGULAR_CMD_MAP_ROBOT_DATA           = 0x0305U, /* 48B, 雷达 -> 服务器 -> 选手端 */
    REFEREE_REGULAR_CMD_MAP_PATH_DATA            = 0x0307U, /* 105B, 哨兵/半自动机器人 -> 选手端 */
    REFEREE_REGULAR_CMD_MAP_CUSTOM_INFO          = 0x0308U  /* 34B, 机器人 -> 己方选手端 */
} Referee_Regular_CmdId_t;

#define REFEREE_REGULAR_LEN_GAME_STATUS              11U
#define REFEREE_REGULAR_LEN_GAME_RESULT              1U
#define REFEREE_REGULAR_LEN_ROBOT_HP                 24U
#define REFEREE_REGULAR_LEN_FIELD_EVENT              8U
#define REFEREE_REGULAR_LEN_REFEREE_WARNING          3U
#define REFEREE_REGULAR_LEN_DART_INFO                3U
#define REFEREE_REGULAR_LEN_ROBOT_STATUS             17U
#define REFEREE_REGULAR_LEN_POWER_HEAT               14U
#define REFEREE_REGULAR_LEN_ROBOT_POS                12U
#define REFEREE_REGULAR_LEN_BUFF                     7U
#define REFEREE_REGULAR_LEN_HURT                     7U
#define REFEREE_REGULAR_LEN_SHOOT                    7U
#define REFEREE_REGULAR_LEN_PROJECTILE_ALLOWANCE     8U
#define REFEREE_REGULAR_LEN_RFID_STATUS              6U
#define REFEREE_REGULAR_LEN_DART_CLIENT_CMD          6U
#define REFEREE_REGULAR_LEN_GROUND_ROBOT_POS         40U
#define REFEREE_REGULAR_LEN_RADAR_MARK               2U
#define REFEREE_REGULAR_LEN_SENTRY_DECISION_SYNC     14U
#define REFEREE_REGULAR_LEN_RADAR_DECISION_SYNC      8U
#define REFEREE_REGULAR_LEN_ROBOT_INTERACTION        118U
#define REFEREE_REGULAR_LEN_MAP_CLICK                12U
#define REFEREE_REGULAR_LEN_MAP_ROBOT_DATA           48U
#define REFEREE_REGULAR_LEN_MAP_PATH_DATA            105U
#define REFEREE_REGULAR_LEN_MAP_CUSTOM_INFO          34U

/* 数据更新标志：Referee_Regular_TakeUpdateFlags() 返回对应位。 */
#define REFEREE_REGULAR_UPDATE_ROBOT_HP              (1U << 0)
#define REFEREE_REGULAR_UPDATE_ROBOT_STATUS          (1U << 1)
#define REFEREE_REGULAR_UPDATE_POWER_HEAT            (1U << 2)
#define REFEREE_REGULAR_UPDATE_BUFF                  (1U << 3)
#define REFEREE_REGULAR_UPDATE_HURT                  (1U << 4)
#define REFEREE_REGULAR_UPDATE_SHOOT                 (1U << 5)
#define REFEREE_REGULAR_UPDATE_PROJECTILE_ALLOWANCE  (1U << 6)
#define REFEREE_REGULAR_UPDATE_RFID_STATUS           (1U << 7)

/* 0x0003 机器人血量数据，24B。 */
typedef struct {
    uint16_t ally_1_robot_hp;      /* 己方 1 号重装机器人血量 */
    uint16_t ally_3_robot_hp;      /* 己方 3 号步兵机器人血量 */
    uint16_t ally_4_robot_hp;      /* 己方 4 号步兵机器人血量 */
    int16_t  damage_difference;    /* 己方全队总伤害与对方全队总伤害之差 */
    uint16_t ally_7_robot_hp;      /* 己方 7 号哨兵机器人血量 */
    uint16_t outpost_r_hp;         /* R 前哨血量 */
    uint16_t ally_base_hp;         /* 己方基地血量 */
    uint16_t outpost_b_hp;         /* B 前哨血量 */
    uint16_t enemy_base_hp;        /* 对方基地血量 */
    uint16_t ally_control_degree;  /* 己方累计控制度 */
    uint16_t enemy_control_degree; /* 对方累计控制度 */
} Referee_Regular_RobotHP_t;

/* 0x0201 机器人性能体系数据，17B。 */
typedef struct {
    uint8_t  robot_id;                            /* 本机器人 ID */
    uint8_t  robot_level;                         /* 机器人等级 */
    uint16_t current_hp;                          /* 当前血量 */
    uint16_t maximum_hp;                          /* 血量上限 */
    uint16_t shooter_barrel_cooling_value;        /* 射击热量每秒冷却值 */
    uint16_t shooter_barrel_heat_limit;           /* 射击热量上限 */
    uint16_t chassis_power_limit;                 /* 底盘功率上限，单位 W */
    float    bullet_speed_limit;                  /* 射击初速度上限，单位 m/s */
    uint8_t  power_management_gimbal_output;      /* 0:无输出，1:24V 输出 */
    uint8_t  power_management_chassis_output;     /* 0:无输出，1:24V 输出 */
    uint8_t  power_management_shooter_output;     /* 0:无输出，1:24V 输出 */
} Referee_Regular_RobotStatus_t;

/* 0x0202 实时底盘缓冲能量和射击热量数据，14B。 */
typedef struct {
    uint16_t buffer_energy;               /* 缓冲能量，单位 J */
    uint16_t shooter_17mm_barrel_heat;    /* 17mm 发射机构射击热量 */
    uint16_t shooter_42mm_barrel_heat;    /* 42mm 发射机构射击热量 */
} Referee_Regular_PowerHeat_t;

/* 0x0204 机器人增益数据，7B。 */
typedef struct {
    uint8_t  recovery_buff;      /* 回血增益，百分比 */
    uint16_t cooling_buff;       /* 射击热量冷却增益，直接值 */
    uint8_t  defence_buff;       /* 防御增益，百分比 */
    uint8_t  vulnerability_buff; /* 负防御增益，百分比 */
    uint16_t attack_buff;        /* 攻击增益，百分比 */
} Referee_Regular_Buff_t;

/* 0x0206 伤害状态数据，7B。 */
typedef struct {
    uint8_t  armor_id;            /* 装甲模块/测速模块 ID */
    uint8_t  hp_deduction_reason; /* 0:弹丸攻击，1:装甲离线，2:超电离线，5:撞击 */
    uint16_t hit_sequence;        /* 命中事件序号 */
    int16_t  hit_position_x;      /* 命中位置 x，单位 mm */
    int16_t  hit_position_y;      /* 命中位置 y，单位 mm */
} Referee_Regular_Hurt_t;

/* 0x0207 实时射击数据，7B。 */
typedef struct {
    uint8_t bullet_type;          /* 1:17mm，2:42mm */
    uint8_t shooter_number;       /* 1:17mm 发射机构，3:42mm 发射机构 */
    uint8_t launching_frequency;  /* 弹丸射速，单位 Hz */
    float   initial_speed;        /* 弹丸初速度，单位 m/s */
} Referee_Regular_Shoot_t;

/* 0x0208 允许发弹量与剩余金币数，8B。 */
typedef struct {
    uint16_t projectile_allowance_17mm;     /* 自身 17mm 允许发弹量 */
    uint16_t projectile_allowance_42mm;     /* 自身 42mm 允许发弹量 */
    uint16_t remaining_gold_coin;           /* 剩余金币数量 */
    uint16_t projectile_allowance_fortress; /* 堡垒储备允许发弹量 */
} Referee_Regular_ProjectileAllowance_t;

/* 0x0209 机器人 RFID 模块状态，6B。 */
typedef struct {
    uint32_t rfid_status;    /* bit0~bit31：各增益点 RFID 检测状态 */
    uint16_t rfid_status_2;  /* bit0~bit8：隧道地形跨越增益点状态 */
} Referee_Regular_RfidStatus_t;

/* 汇总数据：保存各类命令最近一次有效帧，并通过 update_flags 通知更新。 */
typedef struct {
    Referee_Regular_RobotHP_t             robot_hp;
    Referee_Regular_RobotStatus_t         robot_status;
    Referee_Regular_PowerHeat_t           power_heat;
    Referee_Regular_Buff_t                buff;
    Referee_Regular_Hurt_t                hurt;
    Referee_Regular_Shoot_t               shoot;
    Referee_Regular_ProjectileAllowance_t projectile_allowance;
    Referee_Regular_RfidStatus_t          rfid_status;
    uint32_t update_flags;
    uint32_t frame_count;             /* 已校验通过并处理的受支持帧数 */
    uint32_t crc_error_count;         /* 帧头 CRC8 或整帧 CRC16 错误次数 */
    uint32_t length_error_count;      /* 受支持命令码长度不匹配次数 */
    uint32_t unsupported_frame_count; /* 非当前解析命令码帧数 */
} Referee_Regular_Data_t;

/* 初始化并清空解析器与数据。 */
void Referee_Regular_Init(void);
/* 重置解析器与数据（等同于重新初始化）。 */
void Referee_Regular_Reset(void);

/* 逐字节 / 批量输入串口字节流，内部完成帧同步、CRC 校验与按需解析。 */
void Referee_Regular_FeedByte(uint8_t byte);
void Referee_Regular_FeedBytes(const uint8_t *data, uint16_t length);

/* 获取最近一次解析结果，返回内部只读指针。 */
const Referee_Regular_Data_t *Referee_Regular_GetData(void);

/* 取出并清除当前更新标志位，避免调用方重复处理同一帧。 */
uint32_t Referee_Regular_TakeUpdateFlags(void);

/* 供发送组帧或测试使用：CRC8 初值 0xFF，CRC16 初值 0xFFFF。 */
uint8_t Referee_Regular_GetCrc8(const uint8_t *data, uint16_t length);
uint16_t Referee_Regular_GetCrc16(const uint8_t *data, uint16_t length);

#ifdef __cplusplus
}
#endif

#endif /* REFEREE_2027_REGULAR_H */
