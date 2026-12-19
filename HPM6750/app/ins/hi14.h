/*
 * hi14.H —— HiPNUC (超核) HI14 惯导协议解析
 *
 * 协议（与 STM32 工程 HardWare/Hipnuc_hi14.c 完全一致）：
 *   [0]     0x5A     同步字 1
 *   [1]     0xA5     同步字 2
 *   [2..3]  Len      payload 长度（小端），HI91 固定 76
 *   [4..5]  crc16    CRC16-CCITT，覆盖 [0..3] + payload
 *   [6..]   payload  payload[0] = 0x91（数据包类型）
 *
 * 本文件只做协议解析，不碰 UART；收发在 app_ins.c。
 */
#ifndef HI14_H
#define HI14_H

#include <stdint.H>
#include <stdbool.H>

#ifdef __cplusplus
extern "C" {
#endif

#define HI14_SYNC0                 0x5AU
#define HI14_SYNC1                 0xA5U
#define HI14_HEADER_SIZE           6U
#define HI14_MAX_PAYLOAD           128U
#define HI14_PACKET_HI91           0x91U
#define HI14_HI91_PAYLOAD_SIZE     76U

/** HI91 数据包（packed，直接覆盖在 payload 上） */
typedef struct __attribute__((__packed__)) {
    uint8_t  Tag;
    uint16_t Main_Status;
    int8_t   Temp_C;
    float    Air_Pressure;
    uint32_t System_Time;
    float    Acc_G[3];
    float    Gyr_Dps[3];
    float    Mag_UT[3];
    float    Roll_Deg;
    float    Pitch_Deg;
    float    Yaw_Deg;
    float    Quat[4];        /* w, x, y, z */
} Hi14_Data_t;

typedef struct {
    uint8_t  Buf[HI14_HEADER_SIZE + HI14_MAX_PAYLOAD];
    uint16_t Index;
    uint16_t Payload_Len;
    Hi14_Data_t Data;
    uint32_t Frames;         /* 成功解析帧数 */
    uint32_t Crc_Errors;
    uint32_t Len_Errors;
    uint32_t Sync_Drops;
} Hi14_t;

void Hi14_Reset(Hi14_t *dev);

/**
 * @brief 喂一个字节
 * @return true 表示本字节凑成了一帧有效数据，结果在 dev->Data
 */
bool Hi14_Input(Hi14_t *dev, uint8_t Byte);

/** CRC16-CCITT（HiPNUC 口径） */
uint16_t Hi14_Crc16(uint16_t initial, const uint8_t *Buf, uint32_t Len);

#ifdef __cplusplus
}
#endif

#endif /* HI14_H */
