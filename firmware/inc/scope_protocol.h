#ifndef __SCOPE_PROTOCOL_H
#define __SCOPE_PROTOCOL_H

#include <stdint.h>

#define SCOPE_SOF_TX_0          0xAAu
#define SCOPE_SOF_TX_1          0x55u
#define SCOPE_SOF_RX_0          0x55u
#define SCOPE_SOF_RX_1          0xAAu

#define SCOPE_FRAME_ANALOG      0x01u
#define SCOPE_FRAME_LOGIC       0x02u
#define SCOPE_FRAME_INFO        0x80u

#define SCOPE_CMD_SET_RATE      0x01u
#define SCOPE_CMD_SINGLE        0x02u
#define SCOPE_CMD_START_CONT    0x03u
#define SCOPE_CMD_STOP          0x04u
#define SCOPE_CMD_SET_MODE      0x05u
#define SCOPE_CMD_GET_INFO      0x06u
#define SCOPE_CMD_SET_TRIGGER   0x07u

#define SCOPE_MODE_OSC          0x00u
#define SCOPE_MODE_LOGIC        0x01u
#define SCOPE_MODE_LOGIC_DEMO   0x02u

#define SCOPE_TRIG_OFF          0x00u
#define SCOPE_TRIG_AUTO         0x01u
#define SCOPE_TRIG_NORMAL       0x02u

#define SCOPE_EDGE_RISING       0x00u
#define SCOPE_EDGE_FALLING      0x01u

#define SCOPE_CAP_HW_TRIG       (1u << 0)
#define SCOPE_CAP_PRE_TRIG      (1u << 1)
#define SCOPE_CAP_VREFINT       (1u << 2)
#define SCOPE_CAP_TX_DMA        (1u << 3)
#define SCOPE_CAP_OLED          (1u << 4)

#define SCOPE_CMD_MAX_ARG       16u

typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t arg[SCOPE_CMD_MAX_ARG];
} scope_cmd_t;

typedef struct {
    uint8_t state;
    uint8_t cmd;
    uint8_t len;
    uint8_t idx;
    uint8_t arg[SCOPE_CMD_MAX_ARG];
    uint16_t crc_rx;
} scope_cmd_parser_t;

uint16_t scope_crc16_update(uint16_t crc, uint8_t byte);
uint16_t scope_crc16_buffer(const uint8_t *data, uint32_t len);

void scope_cmd_parser_init(scope_cmd_parser_t *p);
/* Feed one received byte. Returns 1 and fills *out when a valid command frame completes. */
int scope_cmd_parser_feed(scope_cmd_parser_t *p, uint8_t byte, scope_cmd_t *out);

#endif /* __SCOPE_PROTOCOL_H */
