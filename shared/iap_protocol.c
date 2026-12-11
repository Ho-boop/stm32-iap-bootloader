#include "iap_protocol.h"
#include "crc32.h"
#include <string.h>

void iap_put_u16_le(uint8_t *buf, uint16_t v) {
    buf[0] = (uint8_t)(v & 0xFFu);
    buf[1] = (uint8_t)((v >> 8) & 0xFFu);
}

void iap_put_u32_le(uint8_t *buf, uint32_t v) {
    buf[0] = (uint8_t)(v & 0xFFu);
    buf[1] = (uint8_t)((v >> 8) & 0xFFu);
    buf[2] = (uint8_t)((v >> 16) & 0xFFu);
    buf[3] = (uint8_t)((v >> 24) & 0xFFu);
}

uint16_t iap_get_u16_le(const uint8_t *buf) {
    return (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
}

uint32_t iap_get_u32_le(const uint8_t *buf) {
    return (uint32_t)buf[0]
         | ((uint32_t)buf[1] << 8)
         | ((uint32_t)buf[2] << 16)
         | ((uint32_t)buf[3] << 24);
}

void iap_parser_init(iap_parser_t *p) {
    memset(p, 0, sizeof(*p));
    p->state = PARSE_WAIT_SOF0;
}

static uint32_t calc_frame_crc(const iap_frame_t *f) {
    uint8_t hdr[5];
    hdr[0] = f->cmd;
    iap_put_u16_le(&hdr[1], f->seq);
    iap_put_u16_le(&hdr[3], f->len);

    uint32_t crc = crc32_init();
    crc = crc32_update(crc, hdr, sizeof(hdr));
    if (f->len > 0u) {
        crc = crc32_update(crc, f->payload, f->len);
    }
    return crc32_final(crc);
}

size_t iap_encode_frame(uint8_t cmd, uint16_t seq, const uint8_t *payload, uint16_t len, uint8_t *out_buf) {
    if (len > IAP_MAX_PAYLOAD) {
        return 0u;
    }
    out_buf[0] = IAP_SOF0;
    out_buf[1] = IAP_SOF1;
    out_buf[2] = cmd;
    iap_put_u16_le(&out_buf[3], seq);
    iap_put_u16_le(&out_buf[5], len);
    if (len > 0u && payload != NULL) {
        memcpy(&out_buf[7], payload, len);
    }

    uint32_t crc = crc32_calc(&out_buf[2], (size_t)(5u + len));
    iap_put_u32_le(&out_buf[7u + len], crc);
    return (size_t)(IAP_HEADER_SIZE + len + IAP_CRC_SIZE);
}

int iap_parser_feed(iap_parser_t *p, uint8_t byte, iap_frame_t *out_frame) {
    switch (p->state) {
        case PARSE_WAIT_SOF0:
            if (byte == IAP_SOF0) {
                p->state = PARSE_WAIT_SOF1;
            }
            return 0;

        case PARSE_WAIT_SOF1:
            if (byte == IAP_SOF1) {
                p->state = PARSE_CMD;
            } else if (byte != IAP_SOF0) {
                /* 连续 0xAA 时保持在 WAIT_SOF1，避免漏掉后面的 0xAA 0x55 */
                p->state = PARSE_WAIT_SOF0;
            }
            return 0;

        case PARSE_CMD:
            p->frame.cmd = byte;
            p->state = PARSE_SEQ_L;
            return 0;

        case PARSE_SEQ_L:
            p->frame.seq = byte;
            p->state = PARSE_SEQ_H;
            return 0;

        case PARSE_SEQ_H:
            p->frame.seq |= (uint16_t)((uint16_t)byte << 8);
            p->state = PARSE_LEN_L;
            return 0;

        case PARSE_LEN_L:
            p->frame.len = byte;
            p->state = PARSE_LEN_H;
            return 0;

        case PARSE_LEN_H:
            p->frame.len |= (uint16_t)((uint16_t)byte << 8);
            if (p->frame.len > IAP_MAX_PAYLOAD) {
                p->len_err_count++;
                p->state = PARSE_WAIT_SOF0;
                return -1;
            }
            p->pos = 0u;
            p->state = (p->frame.len == 0u) ? PARSE_CRC : PARSE_PAYLOAD;
            return 0;

        case PARSE_PAYLOAD:
            p->frame.payload[p->pos++] = byte;
            if (p->pos >= p->frame.len) {
                p->pos = 0u;
                p->state = PARSE_CRC;
            }
            return 0;

        case PARSE_CRC:
            p->crc_buf[p->pos++] = byte;
            if (p->pos >= 4u) {
                uint32_t expected = calc_frame_crc(&p->frame);
                uint32_t actual   = iap_get_u32_le(p->crc_buf);
                p->state = PARSE_WAIT_SOF0;
                if (expected == actual) {
                    if (out_frame != NULL) {
                        *out_frame = p->frame;
                    }
                    return 1;
                }
                p->crc_err_count++;
                return -1;
            }
            return 0;

        default:
            p->state = PARSE_WAIT_SOF0;
            return 0;
    }
}
