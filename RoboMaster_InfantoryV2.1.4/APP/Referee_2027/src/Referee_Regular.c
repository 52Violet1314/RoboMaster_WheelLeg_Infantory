#include "Referee_Regular.h"

#include <string.h>

/* 当前实现支持的最大数据段长度：0x0003 为 24 字节。 */
#define REFEREE_REGULAR_MAX_SUPPORTED_DATA_LEN 24U
#define REFEREE_REGULAR_PREFIX_LEN             7U /* 5B frame_header + 2B cmd_id */
#define REFEREE_REGULAR_MAX_ACCEPTED_DATA_LEN  300U

typedef enum {
    REFEREE_PARSER_WAIT_SOF = 0,
    REFEREE_PARSER_HEADER,
    REFEREE_PARSER_CMD,
    REFEREE_PARSER_DATA,
    REFEREE_PARSER_CRC,
    REFEREE_PARSER_SKIP
} Referee_Regular_ParserState_t;

typedef struct {
    Referee_Regular_Data_t data;
    Referee_Regular_ParserState_t state;
    uint8_t  prefix[REFEREE_REGULAR_PREFIX_LEN];
    uint8_t  payload[REFEREE_REGULAR_MAX_SUPPORTED_DATA_LEN];
    uint8_t  prefix_pos;
    uint8_t  payload_pos;
    uint8_t  crc8;
    uint8_t  crc_pos;
    uint8_t  header_crc8;
    uint16_t payload_len;
    uint16_t skip_remaining;
    uint16_t frame_crc16;
    uint16_t received_crc16;
    uint16_t cmd_id;
} Referee_Regular_Parser_t;

static Referee_Regular_Parser_t s_referee_parser;

static const uint8_t s_referee_crc8_table[256] = {
    0x00U, 0x5EU, 0xBCU, 0xE2U, 0x61U, 0x3FU, 0xDDU, 0x83U, 0xC2U, 0x9CU, 0x7EU, 0x20U, 0xA3U, 0xFDU, 0x1FU, 0x41U,
    0x9DU, 0xC3U, 0x21U, 0x7FU, 0xFCU, 0xA2U, 0x40U, 0x1EU, 0x5FU, 0x01U, 0xE3U, 0xBDU, 0x3EU, 0x60U, 0x82U, 0xDCU,
    0x23U, 0x7DU, 0x9FU, 0xC1U, 0x42U, 0x1CU, 0xFEU, 0xA0U, 0xE1U, 0xBFU, 0x5DU, 0x03U, 0x80U, 0xDEU, 0x3CU, 0x62U,
    0xBEU, 0xE0U, 0x02U, 0x5CU, 0xDFU, 0x81U, 0x63U, 0x3DU, 0x7CU, 0x22U, 0xC0U, 0x9EU, 0x1DU, 0x43U, 0xA1U, 0xFFU,
    0x46U, 0x18U, 0xFAU, 0xA4U, 0x27U, 0x79U, 0x9BU, 0xC5U, 0x84U, 0xDAU, 0x38U, 0x66U, 0xE5U, 0xBBU, 0x59U, 0x07U,
    0xDBU, 0x85U, 0x67U, 0x39U, 0xBAU, 0xE4U, 0x06U, 0x58U, 0x19U, 0x47U, 0xA5U, 0xFBU, 0x78U, 0x26U, 0xC4U, 0x9AU,
    0x65U, 0x3BU, 0xD9U, 0x87U, 0x04U, 0x5AU, 0xB8U, 0xE6U, 0xA7U, 0xF9U, 0x1BU, 0x45U, 0xC6U, 0x98U, 0x7AU, 0x24U,
    0xF8U, 0xA6U, 0x44U, 0x1AU, 0x99U, 0xC7U, 0x25U, 0x7BU, 0x3AU, 0x64U, 0x86U, 0xD8U, 0x5BU, 0x05U, 0xE7U, 0xB9U,
    0x8CU, 0xD2U, 0x30U, 0x6EU, 0xEDU, 0xB3U, 0x51U, 0x0FU, 0x4EU, 0x10U, 0xF2U, 0xACU, 0x2FU, 0x71U, 0x93U, 0xCDU,
    0x11U, 0x4FU, 0xADU, 0xF3U, 0x70U, 0x2EU, 0xCCU, 0x92U, 0xD3U, 0x8DU, 0x6FU, 0x31U, 0xB2U, 0xECU, 0x0EU, 0x50U,
    0xAFU, 0xF1U, 0x13U, 0x4DU, 0xCEU, 0x90U, 0x72U, 0x2CU, 0x6DU, 0x33U, 0xD1U, 0x8FU, 0x0CU, 0x52U, 0xB0U, 0xEEU,
    0x32U, 0x6CU, 0x8EU, 0xD0U, 0x53U, 0x0DU, 0xEFU, 0xB1U, 0xF0U, 0xAEU, 0x4CU, 0x12U, 0x91U, 0xCFU, 0x2DU, 0x73U,
    0xCAU, 0x94U, 0x76U, 0x28U, 0xABU, 0xF5U, 0x17U, 0x49U, 0x08U, 0x56U, 0xB4U, 0xEAU, 0x69U, 0x37U, 0xD5U, 0x8BU,
    0x57U, 0x09U, 0xEBU, 0xB5U, 0x36U, 0x68U, 0x8AU, 0xD4U, 0x95U, 0xCBU, 0x29U, 0x77U, 0xF4U, 0xAAU, 0x48U, 0x16U,
    0xE9U, 0xB7U, 0x55U, 0x0BU, 0x88U, 0xD6U, 0x34U, 0x6AU, 0x2BU, 0x75U, 0x97U, 0xC9U, 0x4AU, 0x14U, 0xF6U, 0xA8U,
    0x74U, 0x2AU, 0xC8U, 0x96U, 0x15U, 0x4BU, 0xA9U, 0xF7U, 0xB6U, 0xE8U, 0x0AU, 0x54U, 0xD7U, 0x89U, 0x6BU, 0x35U
};

static const uint16_t s_referee_crc16_table[256] = {
    0x0000U, 0x1189U, 0x2312U, 0x329BU, 0x4624U, 0x57ADU, 0x6536U, 0x74BFU,
    0x8C48U, 0x9DC1U, 0xAF5AU, 0xBED3U, 0xCA6CU, 0xDBE5U, 0xE97EU, 0xF8F7U,
    0x1081U, 0x0108U, 0x3393U, 0x221AU, 0x56A5U, 0x472CU, 0x75B7U, 0x643EU,
    0x9CC9U, 0x8D40U, 0xBFDBU, 0xAE52U, 0xDAEDU, 0xCB64U, 0xF9FFU, 0xE876U,
    0x2102U, 0x308BU, 0x0210U, 0x1399U, 0x6726U, 0x76AFU, 0x4434U, 0x55BDU,
    0xAD4AU, 0xBCC3U, 0x8E58U, 0x9FD1U, 0xEB6EU, 0xFAE7U, 0xC87CU, 0xD9F5U,
    0x3183U, 0x200AU, 0x1291U, 0x0318U, 0x77A7U, 0x662EU, 0x54B5U, 0x453CU,
    0xBDCBU, 0xAC42U, 0x9ED9U, 0x8F50U, 0xFBEFU, 0xEA66U, 0xD8FDU, 0xC974U,
    0x4204U, 0x538DU, 0x6116U, 0x709FU, 0x0420U, 0x15A9U, 0x2732U, 0x36BBU,
    0xCE4CU, 0xDFC5U, 0xED5EU, 0xFCD7U, 0x8868U, 0x99E1U, 0xAB7AU, 0xBAF3U,
    0x5285U, 0x430CU, 0x7197U, 0x601EU, 0x14A1U, 0x0528U, 0x37B3U, 0x263AU,
    0xDECDU, 0xCF44U, 0xFDDFU, 0xEC56U, 0x98E9U, 0x8960U, 0xBBFBU, 0xAA72U,
    0x6306U, 0x728FU, 0x4014U, 0x519DU, 0x2522U, 0x34ABU, 0x0630U, 0x17B9U,
    0xEF4EU, 0xFEC7U, 0xCC5CU, 0xDDD5U, 0xA96AU, 0xB8E3U, 0x8A78U, 0x9BF1U,
    0x7387U, 0x620EU, 0x5095U, 0x411CU, 0x35A3U, 0x242AU, 0x16B1U, 0x0738U,
    0xFFCFU, 0xEE46U, 0xDCDDU, 0xCD54U, 0xB9EBU, 0xA862U, 0x9AF9U, 0x8B70U,
    0x8408U, 0x9581U, 0xA71AU, 0xB693U, 0xC22CU, 0xD3A5U, 0xE13EU, 0xF0B7U,
    0x0840U, 0x19C9U, 0x2B52U, 0x3ADBU, 0x4E64U, 0x5FEDU, 0x6D76U, 0x7CFFU,
    0x9489U, 0x8500U, 0xB79BU, 0xA612U, 0xD2ADU, 0xC324U, 0xF1BFU, 0xE036U,
    0x18C1U, 0x0948U, 0x3BD3U, 0x2A5AU, 0x5EE5U, 0x4F6CU, 0x7DF7U, 0x6C7EU,
    0xA50AU, 0xB483U, 0x8618U, 0x9791U, 0xE32EU, 0xF2A7U, 0xC03CU, 0xD1B5U,
    0x2942U, 0x38CBU, 0x0A50U, 0x1BD9U, 0x6F66U, 0x7EEFU, 0x4C74U, 0x5DFDU,
    0xB58BU, 0xA402U, 0x9699U, 0x8710U, 0xF3AFU, 0xE226U, 0xD0BDU, 0xC134U,
    0x39C3U, 0x284AU, 0x1AD1U, 0x0B58U, 0x7FE7U, 0x6E6EU, 0x5CF5U, 0x4D7CU,
    0xC60CU, 0xD785U, 0xE51EU, 0xF497U, 0x8028U, 0x91A1U, 0xA33AU, 0xB2B3U,
    0x4A44U, 0x5BCDU, 0x6956U, 0x78DFU, 0x0C60U, 0x1DE9U, 0x2F72U, 0x3EFBU,
    0xD68DU, 0xC704U, 0xF59FU, 0xE416U, 0x90A9U, 0x8120U, 0xB3BBU, 0xA232U,
    0x5AC5U, 0x4B4CU, 0x79D7U, 0x685EU, 0x1CE1U, 0x0D68U, 0x3FF3U, 0x2E7AU,
    0xE70EU, 0xF687U, 0xC41CU, 0xD595U, 0xA12AU, 0xB0A3U, 0x8238U, 0x93B1U,
    0x6B46U, 0x7ACFU, 0x4854U, 0x59DDU, 0x2D62U, 0x3CEBU, 0x0E70U, 0x1FF9U,
    0xF78FU, 0xE606U, 0xD49DU, 0xC514U, 0xB1ABU, 0xA022U, 0x92B9U, 0x8330U,
    0x7BC7U, 0x6A4EU, 0x58D5U, 0x495CU, 0x3DE3U, 0x2C6AU, 0x1EF1U, 0x0F78U
};

static inline uint8_t crc8_update(uint8_t crc, uint8_t byte)
{
    return s_referee_crc8_table[crc ^ byte];
}

static inline uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
    return (uint16_t)((uint16_t)(crc >> 8U) ^
                      s_referee_crc16_table[(uint8_t)(crc ^ byte)]);
}

static inline uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static inline int16_t read_i16(const uint8_t *p)
{
    return (int16_t)read_u16(p);
}

static inline uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8U)
         | ((uint32_t)p[2] << 16U)
         | ((uint32_t)p[3] << 24U);
}

static inline float read_float(const uint8_t *p)
{
    const uint32_t raw = read_u32(p);
    float value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static void parser_clear_frame(Referee_Regular_Parser_t *parser)
{
    parser->state = REFEREE_PARSER_WAIT_SOF;
    parser->prefix_pos = 0U;
    parser->payload_pos = 0U;
    parser->payload_len = 0U;
    parser->skip_remaining = 0U;
    parser->crc8 = 0xFFU;
    parser->frame_crc16 = 0xFFFFU;
    parser->received_crc16 = 0U;
    parser->header_crc8 = 0U;
    parser->crc_pos = 0U;
    parser->cmd_id = 0U;
}

static uint16_t command_expected_length(uint16_t cmd_id)
{
    switch (cmd_id) {
    case REFEREE_REGULAR_CMD_ROBOT_HP:             return REFEREE_REGULAR_LEN_ROBOT_HP;
    case REFEREE_REGULAR_CMD_ROBOT_STATUS:         return REFEREE_REGULAR_LEN_ROBOT_STATUS;
    case REFEREE_REGULAR_CMD_POWER_HEAT:           return REFEREE_REGULAR_LEN_POWER_HEAT;
    case REFEREE_REGULAR_CMD_BUFF:                 return REFEREE_REGULAR_LEN_BUFF;
    case REFEREE_REGULAR_CMD_HURT:                 return REFEREE_REGULAR_LEN_HURT;
    case REFEREE_REGULAR_CMD_SHOOT:                return REFEREE_REGULAR_LEN_SHOOT;
    case REFEREE_REGULAR_CMD_PROJECTILE_ALLOWANCE: return REFEREE_REGULAR_LEN_PROJECTILE_ALLOWANCE;
    case REFEREE_REGULAR_CMD_RFID_STATUS:          return REFEREE_REGULAR_LEN_RFID_STATUS;
    default:                                       return 0U;
    }
}

static void dispatch_frame(Referee_Regular_Parser_t *parser,
                           uint16_t cmd_id,
                           const uint8_t *data,
                           uint16_t length)
{
    Referee_Regular_Data_t *out = &parser->data;

    switch (cmd_id) {
    case REFEREE_REGULAR_CMD_ROBOT_HP: {
        if (length != REFEREE_REGULAR_LEN_ROBOT_HP) break;
        out->robot_hp.ally_1_robot_hp = read_u16(&data[0]);
        out->robot_hp.ally_3_robot_hp = read_u16(&data[4]);
        out->robot_hp.ally_4_robot_hp = read_u16(&data[6]);
        out->robot_hp.damage_difference = read_i16(&data[8]);
        out->robot_hp.ally_7_robot_hp = read_u16(&data[10]);
        out->robot_hp.outpost_r_hp = read_u16(&data[12]);
        out->robot_hp.ally_base_hp = read_u16(&data[14]);
        out->robot_hp.outpost_b_hp = read_u16(&data[16]);
        out->robot_hp.enemy_base_hp = read_u16(&data[18]);
        out->robot_hp.ally_control_degree = read_u16(&data[20]);
        out->robot_hp.enemy_control_degree = read_u16(&data[22]);
        out->update_flags |= REFEREE_REGULAR_UPDATE_ROBOT_HP;
        break;
    }
    case REFEREE_REGULAR_CMD_ROBOT_STATUS: {
        if (length != REFEREE_REGULAR_LEN_ROBOT_STATUS) break;
        const uint8_t power_output = data[16];
        out->robot_status.robot_id = data[0];
        out->robot_status.robot_level = data[1];
        out->robot_status.current_hp = read_u16(&data[2]);
        out->robot_status.maximum_hp = read_u16(&data[4]);
        out->robot_status.shooter_barrel_cooling_value = read_u16(&data[6]);
        out->robot_status.shooter_barrel_heat_limit = read_u16(&data[8]);
        out->robot_status.chassis_power_limit = read_u16(&data[10]);
        out->robot_status.bullet_speed_limit = read_float(&data[12]);
        out->robot_status.power_management_gimbal_output = (uint8_t)(power_output & 0x01U);
        out->robot_status.power_management_chassis_output = (uint8_t)((power_output >> 1U) & 0x01U);
        out->robot_status.power_management_shooter_output = (uint8_t)((power_output >> 2U) & 0x01U);
        out->update_flags |= REFEREE_REGULAR_UPDATE_ROBOT_STATUS;
        break;
    }
    case REFEREE_REGULAR_CMD_POWER_HEAT: {
        if (length != REFEREE_REGULAR_LEN_POWER_HEAT) break;
        out->power_heat.buffer_energy = read_u16(&data[8]);
        out->power_heat.shooter_17mm_barrel_heat = read_u16(&data[10]);
        out->power_heat.shooter_42mm_barrel_heat = read_u16(&data[12]);
        out->update_flags |= REFEREE_REGULAR_UPDATE_POWER_HEAT;
        break;
    }
    case REFEREE_REGULAR_CMD_BUFF: {
        if (length != REFEREE_REGULAR_LEN_BUFF) break;
        out->buff.recovery_buff = data[0];
        out->buff.cooling_buff = read_u16(&data[1]);
        out->buff.defence_buff = data[3];
        out->buff.vulnerability_buff = data[4];
        out->buff.attack_buff = read_u16(&data[5]);
        out->update_flags |= REFEREE_REGULAR_UPDATE_BUFF;
        break;
    }
    case REFEREE_REGULAR_CMD_HURT: {
        if (length != REFEREE_REGULAR_LEN_HURT) break;
        out->hurt.armor_id = (uint8_t)(data[0] & 0x0FU);
        out->hurt.hp_deduction_reason = (uint8_t)((data[0] >> 4U) & 0x0FU);
        out->hurt.hit_sequence = read_u16(&data[1]);
        out->hurt.hit_position_x = read_i16(&data[3]);
        out->hurt.hit_position_y = read_i16(&data[5]);
        out->update_flags |= REFEREE_REGULAR_UPDATE_HURT;
        break;
    }
    case REFEREE_REGULAR_CMD_SHOOT: {
        if (length != REFEREE_REGULAR_LEN_SHOOT) break;
        out->shoot.bullet_type = data[0];
        out->shoot.shooter_number = data[1];
        out->shoot.launching_frequency = data[2];
        out->shoot.initial_speed = read_float(&data[3]);
        out->update_flags |= REFEREE_REGULAR_UPDATE_SHOOT;
        break;
    }
    case REFEREE_REGULAR_CMD_PROJECTILE_ALLOWANCE: {
        if (length != REFEREE_REGULAR_LEN_PROJECTILE_ALLOWANCE) break;
        out->projectile_allowance.projectile_allowance_17mm = read_u16(&data[0]);
        out->projectile_allowance.projectile_allowance_42mm = read_u16(&data[2]);
        out->projectile_allowance.remaining_gold_coin = read_u16(&data[4]);
        out->projectile_allowance.projectile_allowance_fortress = read_u16(&data[6]);
        out->update_flags |= REFEREE_REGULAR_UPDATE_PROJECTILE_ALLOWANCE;
        break;
    }
    case REFEREE_REGULAR_CMD_RFID_STATUS: {
        if (length != REFEREE_REGULAR_LEN_RFID_STATUS) break;
        out->rfid_status.rfid_status = read_u32(&data[0]);
        out->rfid_status.rfid_status_2 = read_u16(&data[4]);
        out->update_flags |= REFEREE_REGULAR_UPDATE_RFID_STATUS;
        break;
    }
    default:
        break;
    }
    parser->data.frame_count++;
}

static void parser_feed_byte(Referee_Regular_Parser_t *parser, uint8_t byte)
{
    switch (parser->state) {
    case REFEREE_PARSER_WAIT_SOF:
        if (byte != REFEREE_REGULAR_SOF) return;
        parser->prefix[0] = byte;
        parser->prefix_pos = 1U;
        parser->crc8 = crc8_update(0xFFU, byte);
        parser->frame_crc16 = crc16_update(0xFFFFU, byte);
        parser->state = REFEREE_PARSER_HEADER;
        break;

    case REFEREE_PARSER_HEADER: {
        const uint8_t index = parser->prefix_pos;
        parser->prefix[index] = byte;
        if (index <= 3U) {
            parser->crc8 = crc8_update(parser->crc8, byte);
        }
        parser->frame_crc16 = crc16_update(parser->frame_crc16, byte);

        if (index == 4U) {
            if (byte != parser->crc8) {
                parser->data.crc_error_count++;
                parser_clear_frame(parser);
                return;
            }
            const uint16_t data_length = read_u16(&parser->prefix[1]);
            if (data_length > REFEREE_REGULAR_MAX_ACCEPTED_DATA_LEN) {
                parser->data.length_error_count++;
                parser_clear_frame(parser);
                return;
            }
            parser->payload_len = data_length;
            parser->prefix_pos = 5U;
            parser->state = REFEREE_PARSER_CMD;
        } else {
            parser->prefix_pos++;
        }
        break;
    }

    case REFEREE_PARSER_CMD: {
        const uint8_t index = parser->prefix_pos;
        parser->prefix[index] = byte;
        parser->frame_crc16 = crc16_update(parser->frame_crc16, byte);

        if (index == 6U) {
            parser->cmd_id = read_u16(&parser->prefix[5]);
            const uint16_t expected = command_expected_length(parser->cmd_id);
            if (expected != 0U && parser->payload_len == expected) {
                parser->payload_pos = 0U;
                parser->state = REFEREE_PARSER_DATA;
            } else {
                if (expected != 0U && parser->payload_len != expected) {
                    parser->data.length_error_count++;
                } else {
                    parser->data.unsupported_frame_count++;
                }
                parser->skip_remaining =
                    (uint16_t)(parser->payload_len + REFEREE_REGULAR_FRAME_CRC16_SIZE);
                parser->state = REFEREE_PARSER_SKIP;
            }
        } else {
            parser->prefix_pos++;
        }
        break;
    }

    case REFEREE_PARSER_DATA:
        parser->payload[parser->payload_pos++] = byte;
        parser->frame_crc16 = crc16_update(parser->frame_crc16, byte);
        if (parser->payload_pos >= parser->payload_len) {
            parser->state = REFEREE_PARSER_CRC;
            parser->crc_pos = 0U;
            parser->received_crc16 = 0U;
        }
        break;

    case REFEREE_PARSER_CRC:
        if (parser->crc_pos == 0U) {
            parser->received_crc16 = byte;
            parser->crc_pos = 1U;
        } else {
            parser->received_crc16 |= (uint16_t)((uint16_t)byte << 8U);
            if (parser->received_crc16 == parser->frame_crc16) {
                dispatch_frame(parser, parser->cmd_id, parser->payload,
                               parser->payload_len);
            } else {
                parser->data.crc_error_count++;
            }
            parser_clear_frame(parser);
        }
        break;

    case REFEREE_PARSER_SKIP:
        if (parser->skip_remaining > 0U) {
            parser->skip_remaining--;
        }
        if (parser->skip_remaining == 0U) {
            parser_clear_frame(parser);
        }
        break;

    default:
        parser_clear_frame(parser);
        break;
    }
}

uint8_t Referee_Regular_GetCrc8(const uint8_t *data, uint16_t length)
{
    uint8_t crc = 0xFFU;
    if (data == NULL) return crc;
    while (length-- > 0U) {
        crc = crc8_update(crc, *data++);
    }
    return crc;
}

uint16_t Referee_Regular_GetCrc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    if (data == NULL) return crc;
    while (length-- > 0U) {
        crc = crc16_update(crc, *data++);
    }
    return crc;
}

void Referee_Regular_Init(void)
{
    memset(&s_referee_parser, 0, sizeof(s_referee_parser));
    parser_clear_frame(&s_referee_parser);
}

void Referee_Regular_Reset(void)
{
    Referee_Regular_Init();
}

void Referee_Regular_FeedByte(uint8_t byte)
{
    parser_feed_byte(&s_referee_parser, byte);
}

void Referee_Regular_FeedBytes(const uint8_t *data, uint16_t length)
{
    if (data == NULL) return;
    for (uint16_t i = 0U; i < length; ++i) {
        parser_feed_byte(&s_referee_parser, data[i]);
    }
}

const Referee_Regular_Data_t *Referee_Regular_GetData(void)
{
    return &s_referee_parser.data;
}

uint32_t Referee_Regular_TakeUpdateFlags(void)
{
    const uint32_t flags = s_referee_parser.data.update_flags;
    s_referee_parser.data.update_flags = 0U;
    return flags;
}
