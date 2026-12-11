#include "boot_fsm.h"
#include "boot_meta.h"
#include "crc32.h"
#include "flash_layout.h"
#include "iap_protocol.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

/* 将虚拟内部/外部 Flash 持久化到文件，用于和 Python 上位机做跨进程断点续传测试 */
#define SIM_EXT_SIZE (256u * 1024u)

typedef struct {
    uint8_t int_mem[INT_FLASH_TOTAL_SIZE];
    uint8_t ext_mem[SIM_EXT_SIZE];
    const char *state_file;
} persisted_board_t;

static void save_board(const persisted_board_t *b) {
    FILE *fp = fopen(b->state_file, "wb");
    if (!fp) return;
    fwrite(b->int_mem, 1, sizeof(b->int_mem), fp);
    fwrite(b->ext_mem, 1, sizeof(b->ext_mem), fp);
    fclose(fp);
}

static bool load_board(persisted_board_t *b) {
    FILE *fp = fopen(b->state_file, "rb");
    if (!fp) return false;
    size_t r1 = fread(b->int_mem, 1, sizeof(b->int_mem), fp);
    size_t r2 = fread(b->ext_mem, 1, sizeof(b->ext_mem), fp);
    fclose(fp);
    return (r1 == sizeof(b->int_mem) && r2 == sizeof(b->ext_mem));
}

static int p_int_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len) {
    persisted_board_t *b = (persisted_board_t *)ctx;
    memcpy(buf, &b->int_mem[addr - INT_FLASH_BASE], len);
    return 0;
}
static int p_int_erase(void *ctx, uint32_t addr) {
    persisted_board_t *b = (persisted_board_t *)ctx;
    uint32_t off = (addr - INT_FLASH_BASE) & ~(INT_FLASH_PAGE_SIZE - 1u);
    memset(&b->int_mem[off], 0xFF, INT_FLASH_PAGE_SIZE);
    save_board(b);
    return 0;
}
static int p_int_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len) {
    persisted_board_t *b = (persisted_board_t *)ctx;
    uint32_t off = addr - INT_FLASH_BASE;
    for (size_t i = 0; i < len; ++i) b->int_mem[off + i] &= buf[i];
    save_board(b);
    return 0;
}

static int p_ext_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len) {
    persisted_board_t *b = (persisted_board_t *)ctx;
    memcpy(buf, &b->ext_mem[addr], len);
    return 0;
}
static int p_ext_erase(void *ctx, uint32_t addr) {
    persisted_board_t *b = (persisted_board_t *)ctx;
    uint32_t off = addr & ~(EXT_FLASH_SECTOR_SIZE - 1u);
    memset(&b->ext_mem[off], 0xFF, EXT_FLASH_SECTOR_SIZE);
    save_board(b);
    return 0;
}
static int p_ext_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len) {
    persisted_board_t *b = (persisted_board_t *)ctx;
    for (size_t i = 0; i < len; ++i) b->ext_mem[addr + i] &= buf[i];
    save_board(b);
    return 0;
}

static int p_uart_send(void *ctx, const uint8_t *data, size_t len) {
    (void)ctx;
    fwrite(data, 1, len, stdout);
    fflush(stdout);
    return 0;
}

static void init_factory_image(persisted_board_t *b) {
    memset(b->int_mem, 0xFF, sizeof(b->int_mem));
    memset(b->ext_mem, 0xFF, sizeof(b->ext_mem));
    uint8_t v1[4096];
    iap_put_u32_le(&v1[0], STM32_SRAM_END);
    iap_put_u32_le(&v1[4], APP_FLASH_ADDR + 0x101u);
    for (size_t i = 8; i < sizeof(v1); ++i) v1[i] = (uint8_t)(i ^ 0x5Au);
    memcpy(&b->int_mem[APP_FLASH_ADDR - INT_FLASH_BASE], v1, sizeof(v1));

    flash_ops_t ext = { p_ext_read, p_ext_write, p_ext_erase };
    boot_meta_t meta;
    boot_meta_init_default(&meta, 0x00010000u, (uint32_t)sizeof(v1), crc32_calc(v1, sizeof(v1)));
    (void)boot_meta_save(&ext, b, &meta);
    save_board(b);
}

int main(int argc, char **argv) {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    const char *state_file = (argc >= 2) ? argv[1] : "virtual_flash.bin";
    static persisted_board_t board;
    board.state_file = state_file;

    if (!load_board(&board)) {
        init_factory_image(&board);
    }

    boot_platform_t plat;
    memset(&plat, 0, sizeof(plat));
    plat.ext_flash.read         = p_ext_read;
    plat.ext_flash.write        = p_ext_write;
    plat.ext_flash.erase_sector = p_ext_erase;
    plat.ext_ctx                = &board;
    plat.int_flash.read         = p_int_read;
    plat.int_flash.write        = p_int_write;
    plat.int_flash.erase_sector = p_int_erase;
    plat.int_ctx                = &board;
    plat.uart_send              = p_uart_send;

    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);

    iap_parser_t parser;
    iap_parser_init(&parser);
    int ch;
    while ((ch = fgetc(stdin)) != EOF) {
        iap_frame_t frame;
        if (iap_parser_feed(&parser, (uint8_t)ch, &frame) == 1) {
            (void)boot_fsm_handle_frame(&fsm, &frame);
            if (fsm.upgrade_ready_to_boot) {
                break;
            }
        }
    }
    return 0;
}
