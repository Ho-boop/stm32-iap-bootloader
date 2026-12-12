#ifndef SHARED_IAP_PROTOCOL_H
#define SHARED_IAP_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * 串口帧格式 (小端):
 *   SOF(2B: 0xAA 0x55) | CMD(1B) | SEQ(2B) | LEN(2B) | PAYLOAD(0..260B) | CRC32(4B)
 * CRC32 覆盖 CMD 到 PAYLOAD 末尾。
 */
#define IAP_SOF0                0xAAu
#define IAP_SOF1                0x55u
#define IAP_CHUNK_SIZE          256u            /* 对齐外部 Flash 页大小 */
#define IAP_MAX_PAYLOAD         (4u + IAP_CHUNK_SIZE)
#define IAP_HEADER_SIZE         7u
#define IAP_CRC_SIZE            4u
#define IAP_MAX_FRAME_SIZE      (IAP_HEADER_SIZE + IAP_MAX_PAYLOAD + IAP_CRC_SIZE)

typedef enum {
    IAP_CMD_HELLO   = 0x01u,
    IAP_CMD_START   = 0x02u,
    IAP_CMD_DATA    = 0x03u,
    IAP_CMD_FINISH  = 0x04u,
    IAP_CMD_ABORT   = 0x05u,
    IAP_RSP_ACK     = 0x80u,
    IAP_RSP_NACK    = 0x81u
} iap_cmd_t;

typedef enum {
    IAP_ERR_OK              = 0x00u,
    IAP_ERR_BAD_CRC         = 0x01u,
    IAP_ERR_BAD_LEN         = 0x02u,
    IAP_ERR_BAD_STATE       = 0x03u,
    IAP_ERR_SIZE_OVERFLOW   = 0x04u,
    IAP_ERR_BAD_OFFSET      = 0x05u,
    IAP_ERR_FLASH_FAIL      = 0x06u,
    IAP_ERR_IMAGE_CRC_FAIL  = 0x07u,
    IAP_ERR_UNSUPPORTED_CMD = 0x08u,
    IAP_ERR_VERIFY_FAIL     = 0x09u,  /* 写入外部 Flash 后读回不一致，已回退到上个检查点 */
    IAP_ERR_IMAGE_INVALID   = 0x0Au,  /* 镜像尾部描述块不合法（截断 / 错板 / 链接地址 / 版本） */
    IAP_ERR_LOW_VOLTAGE     = 0x0Bu   /* 供电低于 PVD 阈值，推迟擦写内部 Flash */
} iap_err_t;

typedef struct {
    uint8_t  cmd;
    uint16_t seq;
    uint16_t len;
    uint8_t  payload[IAP_MAX_PAYLOAD];
} iap_frame_t;

typedef enum {
    PARSE_WAIT_SOF0 = 0,
    PARSE_WAIT_SOF1,
    PARSE_CMD,
    PARSE_SEQ_L,
    PARSE_SEQ_H,
    PARSE_LEN_L,
    PARSE_LEN_H,
    PARSE_PAYLOAD,
    PARSE_CRC
} iap_parse_state_t;

typedef struct {
    iap_parse_state_t state;
    iap_frame_t       frame;
    uint16_t          pos;
    uint8_t           crc_buf[4];
    uint32_t          crc_err_count;
    uint32_t          len_err_count;
} iap_parser_t;

void   iap_parser_init(iap_parser_t *p);
/* 逐字节解析: 1=收到完整有效帧, 0=接收中, -1=长度或CRC错误 */
int    iap_parser_feed(iap_parser_t *p, uint8_t byte, iap_frame_t *out_frame);
size_t iap_encode_frame(uint8_t cmd, uint16_t seq, const uint8_t *payload, uint16_t len, uint8_t *out_buf);

void     iap_put_u16_le(uint8_t *buf, uint16_t v);
void     iap_put_u32_le(uint8_t *buf, uint32_t v);
uint16_t iap_get_u16_le(const uint8_t *buf);
uint32_t iap_get_u32_le(const uint8_t *buf);

#endif /* SHARED_IAP_PROTOCOL_H */
