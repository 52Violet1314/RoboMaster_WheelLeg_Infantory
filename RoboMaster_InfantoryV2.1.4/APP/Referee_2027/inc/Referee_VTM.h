#ifndef REFEREE_2027_VTM_H
#define REFEREE_2027_VTM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * RoboMaster 2027 通信协议 V1.0.0（20261029）
 * 图传链路：图传发送端（VTM TX）<-> 机器人
 *
 * 串口参数：921600 8N1，无硬件流控，无校验位
 *
 * 帧格式：
 *   frame_header(5B) + cmd_id(2B) + data(nB) + CRC16(2B)
 *   frame_header: SOF(0xA5) + data_length(2B LE) + seq(1B) + CRC8(1B)
 *
 * 说明：
 *   - 2027 协议中图传链路串口命令码仅定义：
 *       0x0310：机器人 -> 自定义终端，300B 自定义数据
 *       0x0311：自定义终端 -> 机器人，60B 自定义指令
 *   - 2027 协议的键鼠/自定义终端上层使用 Protobuf v3 + MQTT（见文档第 2 章），
 *     串口侧不包含旧版 0x0302/0x0304 命令码。
 *   - 此处先保留协议框架和命令码表，具体字段结构后续按需要选择性提取，
 *     避免一次性定义全部协议结构体导致栈空间和解析时间增加。
 */

#define REFEREE_VTM_BAUDRATE             921600U
#define REFEREE_VTM_SOF                  0xA5U
#define REFEREE_VTM_FRAME_HEADER_SIZE    5U
#define REFEREE_VTM_FRAME_CMD_ID_SIZE    2U
#define REFEREE_VTM_FRAME_CRC16_SIZE     2U
#define REFEREE_VTM_FRAME_OVERHEAD_SIZE  9U /* 5B header + 2B cmd + 2B crc16 */

#define REFEREE_VTM_MAX_ROBOT_CUSTOM_LEN 300U
#define REFEREE_VTM_MAX_CLIENT_CMD_LEN   60U

/* 图传链路命令码及数据段长度（来自协议表 1-5）。 */
typedef enum {
    REFEREE_VTM_CMD_ROBOT_CUSTOM_DATA  = 0x0310U, /* 300B, 机器人 -> 图传链路 -> 自定义终端 */
    REFEREE_VTM_CMD_CUSTOM_TERMINAL    = 0x0311U  /* 60B,  自定义终端 -> 图传链路 -> 机器人 */
} Referee_VTM_CmdId_t;

#define REFEREE_VTM_LEN_ROBOT_CUSTOM_DATA 300U
#define REFEREE_VTM_LEN_CUSTOM_TERMINAL   60U

/* TODO: 待确认需要提取的关键字段后，在此定义按需解析的数据结构及接口。 */

#ifdef __cplusplus
}
#endif

#endif /* REFEREE_2027_VTM_H */
