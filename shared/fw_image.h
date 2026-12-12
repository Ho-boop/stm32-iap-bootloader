#ifndef SHARED_FW_IMAGE_H
#define SHARED_FW_IMAGE_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 固件镜像尾部描述块（构建时由 host_tool/make_image.py 追加，32 字节，小端）。
 *
 * 为什么需要它：START 帧里的 size/CRC 是上位机在“发送时”现算的，只能证明
 * “收到的 == 上位机发出的”。如果上位机选错文件、文件被截断、或者是别的板子
 * 的固件，这个 CRC 照样能对上。尾部描述块在“构建时”生成并随镜像一起传输、
 * 一起校验，Bootloader 据此确认：
 *   1) 镜像完整：body_size 与实际长度一致，body_crc32 与内容一致；
 *   2) 镜像身份正确：hw_id 匹配本板，link_addr 匹配 App 区起始地址；
 *   3) 描述块本身没被改写：trailer_crc 覆盖前 28 字节。
 * 尾部描述块被截断时 magic/CRC 都对不上，因此“截断的文件”一定被拒收。
 */
#define FW_TRAILER_MAGIC    0x54474D49u   /* "IMGT" */
#define FW_TRAILER_SIZE     32u
#define BOARD_HW_ID         0xF103C801u   /* STM32F103C8 + W25Q64 主板，硬件版本 01 */

typedef struct {
    uint32_t magic;
    uint32_t hw_id;
    uint32_t version;
    uint32_t body_size;      /* 不含尾部描述块的镜像长度 */
    uint32_t body_crc32;     /* body 的 CRC32 (与 zlib.crc32 一致) */
    uint32_t link_addr;      /* 链接地址，必须等于 APP_FLASH_ADDR */
    uint32_t reserved;
    uint32_t trailer_crc;    /* 前 28 字节的 CRC32 */
} fw_trailer_t;

typedef enum {
    FW_IMG_OK = 0,
    FW_IMG_TOO_SMALL,
    FW_IMG_BAD_MAGIC,
    FW_IMG_BAD_TRAILER_CRC,
    FW_IMG_WRONG_HW,
    FW_IMG_WRONG_LINK_ADDR,
    FW_IMG_SIZE_MISMATCH,
    FW_IMG_VERSION_MISMATCH,
    FW_IMG_BODY_CRC_MISMATCH,
    FW_IMG_BAD_VECTOR_TABLE
} fw_img_result_t;

/* 从 32 字节原始数据解析描述块（逐字节小端解析，不依赖结构体对齐） */
void fw_trailer_parse(const uint8_t raw[FW_TRAILER_SIZE], fw_trailer_t *out);
/* 只检查描述块自身字段（magic / CRC / hw_id / link_addr / 长度 / 版本） */
fw_img_result_t fw_trailer_check(const fw_trailer_t *t, uint32_t total_size, uint32_t expected_version);
/* 检查向量表前两项：MSP 在 SRAM 内且 4 字节对齐，Reset_Handler 为 App 区内的 Thumb 奇地址 */
bool fw_vector_words_valid(uint32_t msp, uint32_t reset, uint32_t app_addr);
const char *fw_img_result_name(fw_img_result_t r);

#endif /* SHARED_FW_IMAGE_H */
