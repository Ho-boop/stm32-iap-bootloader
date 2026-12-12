#include "fw_image.h"
#include "crc32.h"
#include "flash_layout.h"
#include "iap_protocol.h"

void fw_trailer_parse(const uint8_t raw[FW_TRAILER_SIZE], fw_trailer_t *out) {
    out->magic       = iap_get_u32_le(&raw[0]);
    out->hw_id       = iap_get_u32_le(&raw[4]);
    out->version     = iap_get_u32_le(&raw[8]);
    out->body_size   = iap_get_u32_le(&raw[12]);
    out->body_crc32  = iap_get_u32_le(&raw[16]);
    out->link_addr   = iap_get_u32_le(&raw[20]);
    out->reserved    = iap_get_u32_le(&raw[24]);
    out->trailer_crc = iap_get_u32_le(&raw[28]);
}

fw_img_result_t fw_trailer_check(const fw_trailer_t *t, uint32_t total_size, uint32_t expected_version) {
    if (total_size < FW_TRAILER_SIZE + 8u) {
        return FW_IMG_TOO_SMALL;
    }
    if (t->magic != FW_TRAILER_MAGIC) {
        return FW_IMG_BAD_MAGIC;
    }
    uint8_t raw[28];
    iap_put_u32_le(&raw[0],  t->magic);
    iap_put_u32_le(&raw[4],  t->hw_id);
    iap_put_u32_le(&raw[8],  t->version);
    iap_put_u32_le(&raw[12], t->body_size);
    iap_put_u32_le(&raw[16], t->body_crc32);
    iap_put_u32_le(&raw[20], t->link_addr);
    iap_put_u32_le(&raw[24], t->reserved);
    if (crc32_calc(raw, sizeof(raw)) != t->trailer_crc) {
        return FW_IMG_BAD_TRAILER_CRC;
    }
    if (t->hw_id != BOARD_HW_ID) {
        return FW_IMG_WRONG_HW;
    }
    if (t->link_addr != APP_FLASH_ADDR) {
        return FW_IMG_WRONG_LINK_ADDR;
    }
    if (t->body_size != total_size - FW_TRAILER_SIZE) {
        return FW_IMG_SIZE_MISMATCH;
    }
    if (t->version != expected_version) {
        return FW_IMG_VERSION_MISMATCH;
    }
    return FW_IMG_OK;
}

bool fw_vector_words_valid(uint32_t msp, uint32_t reset, uint32_t app_addr) {
    if (msp < STM32_SRAM_BASE || msp > STM32_SRAM_END || (msp & 0x3u) != 0u) {
        return false;
    }
    if ((reset & 0x1u) == 0u) {
        return false;
    }
    uint32_t reset_addr = reset & ~1u;
    if (reset_addr < app_addr || reset_addr >= (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE)) {
        return false;
    }
    return true;
}

const char *fw_img_result_name(fw_img_result_t r) {
    switch (r) {
        case FW_IMG_OK:                return "OK";
        case FW_IMG_TOO_SMALL:         return "TOO_SMALL";
        case FW_IMG_BAD_MAGIC:         return "BAD_MAGIC";
        case FW_IMG_BAD_TRAILER_CRC:   return "BAD_TRAILER_CRC";
        case FW_IMG_WRONG_HW:          return "WRONG_HW";
        case FW_IMG_WRONG_LINK_ADDR:   return "WRONG_LINK_ADDR";
        case FW_IMG_SIZE_MISMATCH:     return "SIZE_MISMATCH";
        case FW_IMG_VERSION_MISMATCH:  return "VERSION_MISMATCH";
        case FW_IMG_BODY_CRC_MISMATCH: return "BODY_CRC_MISMATCH";
        case FW_IMG_BAD_VECTOR_TABLE:  return "BAD_VECTOR_TABLE";
        default:                       return "UNKNOWN";
    }
}
