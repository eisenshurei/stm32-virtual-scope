#include "scope_protocol.h"

enum {
    RX_WAIT_SOF0 = 0,
    RX_WAIT_SOF1,
    RX_WAIT_CMD,
    RX_WAIT_LEN,
    RX_WAIT_ARG,
    RX_WAIT_CRC0,
    RX_WAIT_CRC1
};

uint16_t scope_crc16_update(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)byte << 8;
    for (int i = 0; i < 8; i++) {
        if (crc & 0x8000u) {
            crc = (uint16_t)((crc << 1) ^ 0x1021u);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t scope_crc16_buffer(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc = scope_crc16_update(crc, data[i]);
    }
    return crc;
}

void scope_cmd_parser_init(scope_cmd_parser_t *p)
{
    p->state = RX_WAIT_SOF0;
    p->cmd = 0;
    p->len = 0;
    p->idx = 0;
    p->crc_rx = 0;
}

int scope_cmd_parser_feed(scope_cmd_parser_t *p, uint8_t byte, scope_cmd_t *out)
{
    switch (p->state) {
    case RX_WAIT_SOF0:
        if (byte == SCOPE_SOF_RX_0) {
            p->state = RX_WAIT_SOF1;
        }
        break;

    case RX_WAIT_SOF1:
        if (byte == SCOPE_SOF_RX_1) {
            p->state = RX_WAIT_CMD;
        } else if (byte != SCOPE_SOF_RX_0) {
            p->state = RX_WAIT_SOF0;
        }
        break;

    case RX_WAIT_CMD:
        p->cmd = byte;
        p->state = RX_WAIT_LEN;
        break;

    case RX_WAIT_LEN:
        if (byte > SCOPE_CMD_MAX_ARG) {
            p->state = RX_WAIT_SOF0;
        } else {
            p->len = byte;
            p->idx = 0;
            p->state = (p->len == 0) ? RX_WAIT_CRC0 : RX_WAIT_ARG;
        }
        break;

    case RX_WAIT_ARG:
        p->arg[p->idx++] = byte;
        if (p->idx >= p->len) {
            p->state = RX_WAIT_CRC0;
        }
        break;

    case RX_WAIT_CRC0:
        p->crc_rx = byte;
        p->state = RX_WAIT_CRC1;
        break;

    case RX_WAIT_CRC1: {
        p->crc_rx |= (uint16_t)byte << 8;
        p->state = RX_WAIT_SOF0;

        uint16_t crc = 0xFFFFu;
        crc = scope_crc16_update(crc, p->cmd);
        crc = scope_crc16_update(crc, p->len);
        for (uint8_t i = 0; i < p->len; i++) {
            crc = scope_crc16_update(crc, p->arg[i]);
        }
        if (crc == p->crc_rx) {
            out->cmd = p->cmd;
            out->len = p->len;
            for (uint8_t i = 0; i < p->len; i++) {
                out->arg[i] = p->arg[i];
            }
            return 1;
        }
        break;
    }

    default:
        p->state = RX_WAIT_SOF0;
        break;
    }
    return 0;
}
