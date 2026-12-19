/*
 * hi14.c —— HiPNUC HI14/HI91 状态机解析
 *
 * 逐字节状态机，不做任何动态分配，也不在解析里打印（打印留给上层）。
 * 与 STM32 工程唯一的差别：校验失败只计数不输出日志，避免 460800 波特率下
 * 把串口打爆。
 */
#include "hi14.h"

#include <string.H>

void Hi14_Reset(Hi14_t *dev)
{
    if (dev == NULL) {
        return;
    }
    memset(dev, 0, sizeof(*dev));
}

uint16_t Hi14_Crc16(uint16_t initial, const uint8_t *Buf, uint32_t Len)
{
    uint32_t Crc = initial;

    for (uint32_t I = 0U; I < Len; I++) {
        Crc ^= ((uint32_t)Buf[I]) << 8;
        for (uint32_t B = 0U; B < 8U; B++) {
            Crc = (Crc & 0x8000U) ? ((Crc << 1) ^ 0x1021U) : (Crc << 1);
            Crc &= 0xFFFFU;
        }
    }
    return (uint16_t)Crc;
}

static bool Hi14_Decode(Hi14_t *dev)
{
    const uint16_t Calc = Hi14_Crc16(0U, dev->Buf, HI14_HEADER_SIZE - 2U);
    const uint16_t Crc = (uint16_t)(Hi14_Crc16(Calc, dev->Buf + HI14_HEADER_SIZE,
                                               dev->Payload_Len));
    const uint16_t Got = (uint16_t)dev->Buf[4] | ((uint16_t)dev->Buf[5] << 8U);

    if (Crc != Got) {
        dev->Crc_Errors++;
        return false;
    }
    if (dev->Payload_Len != HI14_HI91_PAYLOAD_SIZE ||
        dev->Buf[HI14_HEADER_SIZE] != HI14_PACKET_HI91) {
        dev->Len_Errors++;
        return false;
    }

    memcpy(&dev->Data, &dev->Buf[HI14_HEADER_SIZE], sizeof(dev->Data));
    dev->Frames++;
    return true;
}

bool Hi14_Input(Hi14_t *dev, uint8_t Byte)
{
    if (dev == NULL) {
        return false;
    }

    /* 找同步头 */
    if (dev->Index == 0U) {
        if (Byte == HI14_SYNC0) {
            dev->Buf[0] = Byte;
            dev->Index = 1U;
        }
        return false;
    }
    if (dev->Index == 1U) {
        if (Byte == HI14_SYNC1) {
            dev->Buf[1] = Byte;
            dev->Index = 2U;
        } else if (Byte == HI14_SYNC0) {
            /* 0x5A 0x5A，留在同步态 */
        } else {
            dev->Index = 0U;
            dev->Sync_Drops++;
        }
        return false;
    }

    dev->Buf[dev->Index++] = Byte;

    if (dev->Index == HI14_HEADER_SIZE) {
        dev->Payload_Len = (uint16_t)dev->Buf[2] | ((uint16_t)dev->Buf[3] << 8U);
        if (dev->Payload_Len > HI14_MAX_PAYLOAD) {
            dev->Len_Errors++;
            dev->Index = 0U;
            return false;
        }
    }

    if (dev->Index < (uint16_t)(HI14_HEADER_SIZE + dev->Payload_Len)) {
        return false;
    }

    dev->Index = 0U;
    return Hi14_Decode(dev);
}
