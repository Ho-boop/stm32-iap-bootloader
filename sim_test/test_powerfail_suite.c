#include "boot_fsm.h"
#include "boot_meta.h"
#include "crc32.h"
#include "flash_layout.h"
#include "fw_image.h"
#include "iap_protocol.h"

#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * PC 端断电故障注入测试：
 * 模拟 NOR Flash 擦除后全 0xFF、写入仅能 1->0 的约束，
 * 并通过操作计数器 + longjmp 在擦写中途随机触发断电复位。
 */

#define SIM_EXT_FLASH_SIZE (256u * 1024u)

typedef struct {
    uint8_t  mem[INT_FLASH_TOTAL_SIZE];
    uint32_t erase_count;
    uint32_t write_ops;
} sim_int_flash_t;

typedef struct {
    uint8_t  mem[SIM_EXT_FLASH_SIZE];
    uint32_t erase_count;
    uint32_t write_ops;
} sim_ext_flash_t;

typedef struct {
    sim_int_flash_t int_f;
    sim_ext_flash_t ext_f;

    bool     pf_enabled;
    int32_t  pf_ops_left;
    bool     pf_triggered;
    char     pf_where[64];
    jmp_buf  pf_jmp;

    uint8_t  last_tx[IAP_MAX_FRAME_SIZE];
    size_t   last_tx_len;
    bool     has_last_tx;

    bool     iwdg_running;
    uint32_t iwdg_timeout_ms;
    bool     was_iwdg_reset;
    bool     verbose;

    /* 新增故障注入：外部 Flash 写入翻位、SPI 读干扰、供电不足 */
    int32_t  ext_write_flip_left;   /* >0: 接下来 N 次命中区间的写入翻转 bit0；<0: 永久坏位 */
    uint32_t ext_write_flip_lo;
    uint32_t ext_write_flip_hi;
    uint32_t ext_write_flips;
    bool     read_glitch_armed_on_int_erase; /* 内部 Flash 开始擦除后，下一次读暂存区返回翻位数据 */
    bool     read_glitch_pending;
    uint32_t read_glitches;
    bool     supply_low;
} sim_board_t;

static void maybe_power_cut(sim_board_t *b, const char *where) {
    if (!b->pf_enabled) {
        return;
    }
    if (b->pf_ops_left <= 0) {
        b->pf_enabled   = false;
        b->pf_triggered = true;
        snprintf(b->pf_where, sizeof(b->pf_where), "%s", where);
        longjmp(b->pf_jmp, 1);
    }
    b->pf_ops_left--;
}

static int sim_int_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len) {
    sim_board_t *b = (sim_board_t *)ctx;
    if (addr < INT_FLASH_BASE || (addr + len) > (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE)) {
        return -1;
    }
    memcpy(buf, &b->int_f.mem[addr - INT_FLASH_BASE], len);
    return 0;
}

static int sim_int_erase(void *ctx, uint32_t addr) {
    sim_board_t *b = (sim_board_t *)ctx;
    if (addr < APP_FLASH_ADDR || addr >= (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE)) {
        return -1;
    }
    uint32_t off = (addr - INT_FLASH_BASE) & ~(INT_FLASH_PAGE_SIZE - 1u);
    memset(&b->int_f.mem[off], 0xFF, INT_FLASH_PAGE_SIZE / 2u);
    maybe_power_cut(b, "INT_FLASH_ERASE_MID");
    memset(&b->int_f.mem[off + INT_FLASH_PAGE_SIZE / 2u], 0xFF, INT_FLASH_PAGE_SIZE / 2u);
    b->int_f.erase_count++;
    if (b->read_glitch_armed_on_int_erase) {
        b->read_glitch_armed_on_int_erase = false;
        b->read_glitch_pending = true;
    }
    return 0;
}

static int sim_int_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len) {
    sim_board_t *b = (sim_board_t *)ctx;
    if (addr < APP_FLASH_ADDR || (addr + len) > (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE)) {
        return -1;
    }
    uint32_t off = addr - INT_FLASH_BASE;
    for (size_t i = 0u; i < len; ++i) {
        uint8_t old = b->int_f.mem[off + i];
        if ((old & buf[i]) != buf[i]) {
            fprintf(stderr, "[FATAL] 内部 Flash 违反 1->0 约束 @0x%08X: old=0x%02X new=0x%02X\n",
                    addr + (uint32_t)i, old, buf[i]);
            return -1;
        }
        b->int_f.mem[off + i] = old & buf[i];
        if ((i & 31u) == 15u) {
            maybe_power_cut(b, "INT_FLASH_WRITE_MID");
        }
    }
    b->int_f.write_ops++;
    return 0;
}

static int sim_ext_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len) {
    sim_board_t *b = (sim_board_t *)ctx;
    if ((addr + len) > SIM_EXT_FLASH_SIZE) {
        return -1;
    }
    memcpy(buf, &b->ext_f.mem[addr], len);
    if (b->read_glitch_pending && len > 0u &&
        addr >= EXT_STAGING_ADDR && addr < EXT_STAGING_ADDR + EXT_STAGING_SIZE) {
        b->read_glitch_pending = false;
        buf[len / 2u] ^= 0x20u;   /* 模拟 SPI 线上的一次干扰：读到的数据错 1 位，Flash 本身没坏 */
        b->read_glitches++;
    }
    return 0;
}

static int sim_ext_erase(void *ctx, uint32_t addr) {
    sim_board_t *b = (sim_board_t *)ctx;
    uint32_t off = addr & ~(EXT_FLASH_SECTOR_SIZE - 1u);
    if ((off + EXT_FLASH_SECTOR_SIZE) > SIM_EXT_FLASH_SIZE) {
        return -1;
    }
    memset(&b->ext_f.mem[off], 0xFF, EXT_FLASH_SECTOR_SIZE / 2u);
    maybe_power_cut(b, "EXT_FLASH_ERASE_MID");
    memset(&b->ext_f.mem[off + EXT_FLASH_SECTOR_SIZE / 2u], 0xFF, EXT_FLASH_SECTOR_SIZE / 2u);
    b->ext_f.erase_count++;
    return 0;
}

static int sim_ext_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len) {
    sim_board_t *b = (sim_board_t *)ctx;
    if ((addr + len) > SIM_EXT_FLASH_SIZE) {
        return -1;
    }
    for (size_t i = 0u; i < len; ++i) {
        uint8_t old = b->ext_f.mem[addr + i];
        if ((old & buf[i]) != buf[i]) {
            fprintf(stderr, "[FATAL] 外部 Flash 违反 1->0 约束 @0x%08X: old=0x%02X new=0x%02X\n",
                    addr + (uint32_t)i, old, buf[i]);
            return -1;
        }
        uint8_t v = buf[i];
        uint32_t a = addr + (uint32_t)i;
        if (b->ext_write_flip_left != 0 && a >= b->ext_write_flip_lo && a < b->ext_write_flip_hi) {
            v ^= 0x01u;   /* 模拟 RAM->SPI->W25Q64 这一段出错：写进去的和 RAM 里的不一样 */
            b->ext_write_flips++;
            if (b->ext_write_flip_left > 0) b->ext_write_flip_left--;
        }
        b->ext_f.mem[a] = old & v;
        if ((i & 31u) == 15u) {
            maybe_power_cut(b, "EXT_FLASH_WRITE_MID");
        }
    }
    b->ext_f.write_ops++;
    return 0;
}

static int sim_uart_send(void *ctx, const uint8_t *data, size_t len) {
    sim_board_t *b = (sim_board_t *)ctx;
    if (len > sizeof(b->last_tx)) return -1;
    memcpy(b->last_tx, data, len);
    b->last_tx_len = len;
    b->has_last_tx = true;
    return 0;
}

static void sim_iwdg_start(void *ctx, uint32_t timeout_ms) {
    sim_board_t *b = (sim_board_t *)ctx;
    b->iwdg_running    = true;
    b->iwdg_timeout_ms = timeout_ms;
}

static void sim_iwdg_feed(void *ctx) {
    (void)ctx;
}

static bool sim_was_iwdg_reset(void *ctx) {
    sim_board_t *b = (sim_board_t *)ctx;
    return b->was_iwdg_reset;
}

static bool sim_supply_ok(void *ctx) {
    sim_board_t *b = (sim_board_t *)ctx;
    return !b->supply_low;
}

static void sim_log(void *ctx, const char *msg) {
    sim_board_t *b = (sim_board_t *)ctx;
    if (b->verbose) {
        printf("  %s\n", msg);
    }
}

static boot_platform_t make_platform(sim_board_t *b) {
    boot_platform_t p;
    memset(&p, 0, sizeof(p));
    p.ext_flash.read         = sim_ext_read;
    p.ext_flash.write        = sim_ext_write;
    p.ext_flash.erase_sector = sim_ext_erase;
    p.ext_ctx                = b;

    p.int_flash.read         = sim_int_read;
    p.int_flash.write        = sim_int_write;
    p.int_flash.erase_sector = sim_int_erase;
    p.int_ctx                = b;

    p.uart_send      = sim_uart_send;
    p.uart_ctx       = b;
    p.iwdg_start     = sim_iwdg_start;
    p.iwdg_feed      = sim_iwdg_feed;
    p.was_iwdg_reset = sim_was_iwdg_reset;
    p.log_msg        = sim_log;
    p.supply_ok      = sim_supply_ok;
    p.sys_ctx        = b;
    return p;
}

/* 生成带尾部描述块的测试镜像（与 host_tool/make_image.py 的格式一致），size 含 32B 尾部 */
static void append_trailer(uint8_t *buf, size_t size, uint32_t version, uint32_t hw_id, uint32_t link_addr) {
    uint32_t body = (uint32_t)(size - FW_TRAILER_SIZE);
    uint8_t *t = &buf[body];
    iap_put_u32_le(&t[0],  FW_TRAILER_MAGIC);
    iap_put_u32_le(&t[4],  hw_id);
    iap_put_u32_le(&t[8],  version);
    iap_put_u32_le(&t[12], body);
    iap_put_u32_le(&t[16], crc32_calc(buf, body));
    iap_put_u32_le(&t[20], link_addr);
    iap_put_u32_le(&t[24], 0xFFFFFFFFu);
    iap_put_u32_le(&t[28], crc32_calc(t, 28u));
}

static void build_fake_firmware(uint8_t *buf, size_t size, uint32_t seed, uint32_t version) {
    iap_put_u32_le(&buf[0], STM32_SRAM_END);
    iap_put_u32_le(&buf[4], APP_FLASH_ADDR + 0x101u);
    uint32_t x = seed ^ 0xA5A55A5Au;
    for (size_t i = 8u; i < size - FW_TRAILER_SIZE; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        buf[i] = (uint8_t)(x & 0xFFu);
    }
    append_trailer(buf, size, version, BOARD_HW_ID, APP_FLASH_ADDR);
}

static void board_flash_factory_v1(sim_board_t *b, const uint8_t *fw_v1, size_t sz_v1, uint32_t ver_v1) {
    memset(b, 0, sizeof(*b));
    memset(b->int_f.mem, 0xFF, sizeof(b->int_f.mem));
    memset(b->ext_f.mem, 0xFF, sizeof(b->ext_f.mem));

    memcpy(&b->int_f.mem[APP_FLASH_ADDR - INT_FLASH_BASE], fw_v1, sz_v1);
    uint32_t crc_v1 = crc32_calc(fw_v1, sz_v1);

    boot_platform_t plat = make_platform(b);
    boot_meta_t meta;
    boot_meta_init_default(&meta, ver_v1, (uint32_t)sz_v1, crc_v1);
    assert(boot_meta_save(&plat.ext_flash, plat.ext_ctx, &meta) == 0);
}

static iap_frame_t send_cmd_expect_reply(sim_board_t *b, boot_fsm_t *fsm,
                                         uint8_t cmd, uint16_t seq, const uint8_t *pl, uint16_t len) {
    uint8_t wire[IAP_MAX_FRAME_SIZE];
    size_t n = iap_encode_frame(cmd, seq, pl, len, wire);
    assert(n > 0u);

    iap_parser_t rx_p;
    iap_parser_init(&rx_p);
    iap_frame_t req;
    int got = 0;
    for (size_t i = 0u; i < n; ++i) {
        got = iap_parser_feed(&rx_p, wire[i], &req);
    }
    assert(got == 1);

    b->has_last_tx = false;
    (void)boot_fsm_handle_frame(fsm, &req);
    assert(b->has_last_tx);

    iap_parser_t rsp_p;
    iap_parser_init(&rsp_p);
    iap_frame_t rsp;
    got = 0;
    for (size_t i = 0u; i < b->last_tx_len; ++i) {
        got = iap_parser_feed(&rsp_p, b->last_tx[i], &rsp);
    }
    assert(got == 1);
    assert(rsp.seq == seq);
    return rsp;
}

static void test_protocol_robustness(void) {
    printf("[TEST 1] 协议帧编解码、噪声、粘包、半包与翻位检测...\n");
    uint8_t raw1[IAP_MAX_FRAME_SIZE], raw2[IAP_MAX_FRAME_SIZE];
    uint8_t pl1[4] = {1, 2, 3, 4};
    uint8_t pl2[3] = {9, 8, 7};
    size_t n1 = iap_encode_frame(IAP_CMD_HELLO, 10, pl1, 4, raw1);
    size_t n2 = iap_encode_frame(IAP_CMD_FINISH, 11, pl2, 3, raw2);

    uint8_t stream[128];
    size_t pos = 0;
    stream[pos++] = 0x12;
    stream[pos++] = 0xAA;
    stream[pos++] = 0xAA;
    memcpy(&stream[pos], raw1, n1); pos += n1;
    memcpy(&stream[pos], raw2, n2); pos += n2;

    iap_parser_t p;
    iap_parser_init(&p);
    iap_frame_t f;
    int frames_ok = 0;
    for (size_t i = 0; i < pos; ++i) {
        int r = iap_parser_feed(&p, stream[i], &f);
        if (r == 1) {
            frames_ok++;
            if (frames_ok == 1) assert(f.cmd == IAP_CMD_HELLO && f.seq == 10 && f.len == 4);
            if (frames_ok == 2) assert(f.cmd == IAP_CMD_FINISH && f.seq == 11 && f.len == 3);
        }
    }
    assert(frames_ok == 2);

    raw1[8] ^= 0x04u;
    int err_hit = 0;
    for (size_t i = 0; i < n1; ++i) {
        if (iap_parser_feed(&p, raw1[i], &f) == -1) err_hit = 1;
    }
    assert(err_hit == 1 && p.crc_err_count == 1u);
    printf("  PASS: 粘包/双0xAA/翻位检测全部通过。\n");
}

static void test_resume_and_normal_upgrade(void) {
    printf("[TEST 2] 断点续传 + 重复包幂等去重 + 正常升级闭环...\n");
    static uint8_t fw_v1[12288];
    static uint8_t fw_v2[14500]; /* 非 256B 对齐尾包 */
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x101u, 0x00010000u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x202u, 0x00020000u);
    uint32_t crc_v2 = crc32_calc(fw_v2, sizeof(fw_v2));

    sim_board_t board;
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    boot_platform_t plat = make_platform(&board);

    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);
    assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_JUMP_APP);

    uint8_t start_pl[12];
    iap_put_u32_le(&start_pl[0], 0x00020000u);
    iap_put_u32_le(&start_pl[4], (uint32_t)sizeof(fw_v2));
    iap_put_u32_le(&start_pl[8], crc_v2);
    iap_frame_t rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, 1, start_pl, 12);
    assert(rsp.cmd == IAP_RSP_ACK && iap_get_u32_le(rsp.payload) == 0u);

    uint16_t seq = 2;
    for (uint32_t off = 0u; off < 9728u; off += IAP_CHUNK_SIZE) {
        uint8_t dpl[4 + IAP_CHUNK_SIZE];
        iap_put_u32_le(dpl, off);
        memcpy(&dpl[4], &fw_v2[off], IAP_CHUNK_SIZE);
        rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_DATA, seq++, dpl, 4 + IAP_CHUNK_SIZE);
        assert(rsp.cmd == IAP_RSP_ACK && iap_get_u32_le(rsp.payload) == off + IAP_CHUNK_SIZE);
    }

    /* 重发上一包，验证幂等回复 */
    {
        uint8_t dup[4 + IAP_CHUNK_SIZE];
        iap_put_u32_le(dup, 9472u);
        memcpy(&dup[4], &fw_v2[9472u], IAP_CHUNK_SIZE);
        rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_DATA, seq++, dup, 4 + IAP_CHUNK_SIZE);
        assert(rsp.cmd == IAP_RSP_ACK && iap_get_u32_le(rsp.payload) == 9728u);
    }

    /* 中断后重启，旧版应仍可启动 */
    boot_fsm_init(&fsm, &plat);
    assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_JUMP_APP);
    assert(fsm.meta.active_version == 0x00010000u);

    /* 重连续传，应从上一个 4KB 检查点 (8192B) 开始 */
    rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, seq++, start_pl, 12);
    assert(rsp.cmd == IAP_RSP_ACK);
    uint32_t resume_off = iap_get_u32_le(rsp.payload);
    assert(resume_off == 8192u);

    for (uint32_t off = resume_off; off < sizeof(fw_v2); ) {
        uint32_t chunk = ((sizeof(fw_v2) - off) > IAP_CHUNK_SIZE) ? IAP_CHUNK_SIZE : (uint32_t)(sizeof(fw_v2) - off);
        uint8_t dpl[4 + IAP_CHUNK_SIZE];
        iap_put_u32_le(dpl, off);
        memcpy(&dpl[4], &fw_v2[off], chunk);
        rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_DATA, seq++, dpl, (uint16_t)(4u + chunk));
        assert(rsp.cmd == IAP_RSP_ACK);
        off = iap_get_u32_le(rsp.payload);
    }

    rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_FINISH, seq++, NULL, 0);
    assert(rsp.cmd == IAP_RSP_ACK && iap_get_u32_le(rsp.payload) == 0x00020000u);
    assert(board.iwdg_running);

    assert(boot_app_confirm_healthy(&plat.ext_flash, plat.ext_ctx) == 0);
    boot_fsm_init(&fsm, &plat);
    assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_JUMP_APP);
    assert(fsm.meta.state == BOOT_STATE_IDLE);
    assert(fsm.meta.active_version == 0x00020000u);
    printf("  PASS: 断点续传(8192B恢复)、重复包幂等、v1.0->v2.0 升级确认全部通过。\n");
}

static void test_50_random_power_failures(void) {
    printf("[TEST 3] 下载阶段 25 次 + 搬运阶段 25 次 = 50 次随机断电恢复测试...\n");

    static uint8_t fw_v1[12288];
    static uint8_t fw_v2[14336];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x1111u, 0x00010000u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x2222u, 0x00020000u);
    uint32_t crc_v1 = crc32_calc(fw_v1, sizeof(fw_v1));
    uint32_t crc_v2 = crc32_calc(fw_v2, sizeof(fw_v2));

    uint32_t rng = 0x20260915u;
    int recovered_v1 = 0;
    int recovered_v2 = 0;

    for (int trial = 1; trial <= 50; ++trial) {
        bool cut_in_download = (trial <= 25);

        sim_board_t board;
        board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
        boot_platform_t plat = make_platform(&board);
        boot_fsm_t fsm;
        boot_fsm_init(&fsm, &plat);

        rng = rng * 1664525u + 1013904223u;

        if (setjmp(board.pf_jmp) == 0) {
            uint8_t start_pl[12];
            iap_put_u32_le(&start_pl[0], 0x00020000u);
            iap_put_u32_le(&start_pl[4], (uint32_t)sizeof(fw_v2));
            iap_put_u32_le(&start_pl[8], crc_v2);

            if (cut_in_download) {
                board.pf_ops_left = (int32_t)(1u + (rng % 420u));
                board.pf_enabled  = true;
            }

            uint16_t seq = 1;
            iap_frame_t rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, seq++, start_pl, 12);
            assert(rsp.cmd == IAP_RSP_ACK);

            for (uint32_t off = 0u; off < sizeof(fw_v2); off += IAP_CHUNK_SIZE) {
                uint8_t dpl[4 + IAP_CHUNK_SIZE];
                iap_put_u32_le(dpl, off);
                memcpy(&dpl[4], &fw_v2[off], IAP_CHUNK_SIZE);
                rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_DATA, seq++, dpl, 4 + IAP_CHUNK_SIZE);
                assert(rsp.cmd == IAP_RSP_ACK);
            }

            if (!cut_in_download) {
                board.pf_ops_left = (int32_t)(1u + (rng % 900u));
                board.pf_enabled  = true;
            }

            (void)send_cmd_expect_reply(&board, &fsm, IAP_CMD_FINISH, seq++, NULL, 0);
        } else {
            assert(board.pf_triggered);
        }

        board.pf_enabled     = false;
        board.was_iwdg_reset = false;
        boot_fsm_init(&fsm, &plat);
        boot_action_t act = boot_fsm_boot_recovery(&fsm);

        assert(act == BOOT_ACTION_JUMP_APP || act == BOOT_ACTION_JUMP_APP_TRIAL);
        assert(boot_verify_vector_table(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR));

        bool is_v1 = boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v1), crc_v1);
        bool is_v2 = boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v2), crc_v2);
        assert(is_v1 || is_v2);

        if (is_v1) recovered_v1++;
        if (is_v2) recovered_v2++;

        if (trial <= 2 || trial == 25 || (trial >= 26 && trial <= 30) || trial == 50) {
            printf("  #%02d [%s 断电 @ %-19s] -> 复位恢复: %s (ver=0x%08X, state=%s)\n",
                   trial,
                   cut_in_download ? "下载阶段" : "搬运阶段",
                   board.pf_triggered ? board.pf_where : "COMPLETED",
                   is_v2 ? "续搬完成 v2.0" : "保全旧版 v1.0",
                   fsm.meta.active_version,
                   boot_state_name(fsm.meta.state));
        }
    }
    printf("  PASS: 50/50 次随机断电均恢复到可启动固件 (旧版=%d次, 新版=%d次, 失败=0次)\n",
           recovered_v1, recovered_v2);
}

static void test_watchdog_rollback_and_double_fault(void) {
    printf("[TEST 4] 新固件未确认触发 IWDG 自动回滚 + 回滚中断电恢复...\n");
    static uint8_t fw_v1[12288];
    static uint8_t fw_v2_buggy[13312];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x3333u, 0x00010000u);
    build_fake_firmware(fw_v2_buggy, sizeof(fw_v2_buggy), 0xBADFu, 0x00020000u);
    uint32_t crc_v1 = crc32_calc(fw_v1, sizeof(fw_v1));
    uint32_t crc_v2 = crc32_calc(fw_v2_buggy, sizeof(fw_v2_buggy));

    sim_board_t board;
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    boot_platform_t plat = make_platform(&board);
    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);

    uint8_t start_pl[12];
    iap_put_u32_le(&start_pl[0], 0x00020000u);
    iap_put_u32_le(&start_pl[4], (uint32_t)sizeof(fw_v2_buggy));
    iap_put_u32_le(&start_pl[8], crc_v2);
    uint16_t seq = 1;
    assert(send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, seq++, start_pl, 12).cmd == IAP_RSP_ACK);
    for (uint32_t off = 0u; off < sizeof(fw_v2_buggy); off += IAP_CHUNK_SIZE) {
        uint8_t dpl[4 + IAP_CHUNK_SIZE];
        iap_put_u32_le(dpl, off);
        memcpy(&dpl[4], &fw_v2_buggy[off], IAP_CHUNK_SIZE);
        assert(send_cmd_expect_reply(&board, &fsm, IAP_CMD_DATA, seq++, dpl, 4 + IAP_CHUNK_SIZE).cmd == IAP_RSP_ACK);
    }
    assert(send_cmd_expect_reply(&board, &fsm, IAP_CMD_FINISH, seq++, NULL, 0).cmd == IAP_RSP_ACK);
    assert(fsm.meta.state == BOOT_STATE_TRIAL_PENDING && fsm.meta.trial_attempts == 1u);

    /* 模拟试运行超时由 IWDG 复位，且在回滚写内部 Flash 中途再次断电 */
    board.was_iwdg_reset = true;
    if (setjmp(board.pf_jmp) == 0) {
        board.pf_ops_left = 45;
        board.pf_enabled  = true;
        boot_fsm_init(&fsm, &plat);
        (void)boot_fsm_boot_recovery(&fsm);
        assert(!"expected power cut during rollback");
    }
    assert(board.pf_triggered);
    printf("  [故障注入] 回滚擦写中途在 %s 再次断电\n", board.pf_where);

    board.pf_enabled     = false;
    board.was_iwdg_reset = false;
    boot_fsm_init(&fsm, &plat);
    boot_action_t act = boot_fsm_boot_recovery(&fsm);
    assert(act == BOOT_ACTION_JUMP_APP);
    assert(fsm.meta.state == BOOT_STATE_IDLE);
    assert(fsm.meta.active_version == 0x00010000u);
    assert(fsm.meta.rollback_count == 1u);
    assert(boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v1), crc_v1));
    printf("  PASS: IWDG 回滚及回滚中断电恢复成功，回到 v1.0 (rollback_count=%u)\n",
           fsm.meta.rollback_count);
}

/* ---------------------------------------------------------------------------
 * 以下为针对面试反馈新增的测试：数据从 RAM 落到外部 Flash、从外部 Flash 搬到内部
 * Flash 的每一段是否都有校验兜底，以及工程上的低压保护、重发去重。
 * ------------------------------------------------------------------------- */

typedef struct {
    int      nack_verify;
    int      nack_other;
    uint16_t seq;
} upload_stats_t;

/* 像上位机一样发送整包：收到 NACK 时按设备给出的期望偏移重传 */
static iap_frame_t upload_image(sim_board_t *b, boot_fsm_t *fsm, upload_stats_t *st,
                                const uint8_t *fw, uint32_t size, uint32_t ver, uint32_t crc,
                                bool *start_ok, bool *data_ok) {
    uint8_t start_pl[12];
    iap_put_u32_le(&start_pl[0], ver);
    iap_put_u32_le(&start_pl[4], size);
    iap_put_u32_le(&start_pl[8], crc);
    iap_frame_t rsp = send_cmd_expect_reply(b, fsm, IAP_CMD_START, st->seq++, start_pl, 12);
    *start_ok = (rsp.cmd == IAP_RSP_ACK);
    *data_ok  = false;
    if (!*start_ok) return rsp;

    uint32_t off = iap_get_u32_le(rsp.payload);
    int guard = 0;
    while (off < size && guard++ < 2000) {
        uint32_t chunk = (size - off > IAP_CHUNK_SIZE) ? IAP_CHUNK_SIZE : size - off;
        uint8_t dpl[4 + IAP_CHUNK_SIZE];
        iap_put_u32_le(dpl, off);
        memcpy(&dpl[4], &fw[off], chunk);
        rsp = send_cmd_expect_reply(b, fsm, IAP_CMD_DATA, st->seq++, dpl, (uint16_t)(4u + chunk));
        if (rsp.cmd == IAP_RSP_ACK) {
            off = iap_get_u32_le(rsp.payload);
        } else {
            if (rsp.payload[0] == IAP_ERR_VERIFY_FAIL) st->nack_verify++; else st->nack_other++;
            if (rsp.payload[0] != IAP_ERR_VERIFY_FAIL) return rsp;   /* 致命错误：终止 */
            off = iap_get_u32_le(&rsp.payload[1]);
        }
    }
    *data_ok = (off == size);
    return send_cmd_expect_reply(b, fsm, IAP_CMD_FINISH, st->seq++, NULL, 0);
}

static void test_ext_flash_write_readback(void) {
    printf("[TEST 5] RAM -> 外部 Flash：写入后读回比对，出错回退到检查点重传...\n");
    static uint8_t fw_v1[12288];
    static uint8_t fw_v2[14500];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x5151u, 0x00010000u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x5252u, 0x00020000u);
    uint32_t crc_v1 = crc32_calc(fw_v1, sizeof(fw_v1));
    uint32_t crc_v2 = crc32_calc(fw_v2, sizeof(fw_v2));

    /* (a) 偶发错误：第 5000 字节附近写错 1 次 */
    sim_board_t board;
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    boot_platform_t plat = make_platform(&board);
    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);
    board.ext_write_flip_lo   = EXT_STAGING_ADDR + 5000u;
    board.ext_write_flip_hi   = EXT_STAGING_ADDR + 5001u;
    board.ext_write_flip_left = 1;

    upload_stats_t st = { 0, 0, 1 };
    bool s_ok, d_ok;
    iap_frame_t fin = upload_image(&board, &fsm, &st, fw_v2, sizeof(fw_v2), 0x00020000u, crc_v2, &s_ok, &d_ok);
    assert(s_ok && d_ok && board.ext_write_flips == 1u);
    assert(st.nack_verify == 1 && st.nack_other == 0);
    assert(fin.cmd == IAP_RSP_ACK && fsm.meta.state == BOOT_STATE_TRIAL_PENDING);
    assert(boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v2), crc_v2));
    printf("  PASS: 写错 1 次被读回发现 -> NACK(VERIFY_FAIL) 回退到 4096B 检查点 -> 重传后升级成功\n");

    /* (b) 永久坏位：同一扇区连续失败 3 次后终止下载，内部旧固件不受影响 */
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    plat = make_platform(&board);
    boot_fsm_init(&fsm, &plat);
    board.ext_write_flip_lo   = EXT_STAGING_ADDR + 9000u;
    board.ext_write_flip_hi   = EXT_STAGING_ADDR + 9001u;
    board.ext_write_flip_left = -1;
    st = (upload_stats_t){ 0, 0, 1 };
    fin = upload_image(&board, &fsm, &st, fw_v2, sizeof(fw_v2), 0x00020000u, crc_v2, &s_ok, &d_ok);
    assert(!d_ok && st.nack_verify == 2 && st.nack_other == 1);
    assert(fsm.meta.state == BOOT_STATE_IDLE && board.int_f.erase_count == 0u);
    boot_fsm_init(&fsm, &plat);
    assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_JUMP_APP);
    assert(boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v1), crc_v1));
    printf("  PASS: 永久坏位连续 3 次读回失败 -> 终止下载(FLASH_FAIL)，内部 Flash 擦除次数=0，旧版照常启动\n");
}

static void test_resume_prefix_recheck(void) {
    printf("[TEST 6] 断点续传前重新校验已落盘前缀，暂存区被改动则整包重下...\n");
    static uint8_t fw_v1[12288];
    static uint8_t fw_v2[14500];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x6161u, 0x00010000u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x6262u, 0x00020000u);
    uint32_t crc_v2 = crc32_calc(fw_v2, sizeof(fw_v2));

    sim_board_t board;
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    boot_platform_t plat = make_platform(&board);
    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);

    uint8_t start_pl[12];
    iap_put_u32_le(&start_pl[0], 0x00020000u);
    iap_put_u32_le(&start_pl[4], (uint32_t)sizeof(fw_v2));
    iap_put_u32_le(&start_pl[8], crc_v2);
    uint16_t seq = 1;
    assert(send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, seq++, start_pl, 12).cmd == IAP_RSP_ACK);
    for (uint32_t off = 0u; off < 9728u; off += IAP_CHUNK_SIZE) {
        uint8_t dpl[4 + IAP_CHUNK_SIZE];
        iap_put_u32_le(dpl, off);
        memcpy(&dpl[4], &fw_v2[off], IAP_CHUNK_SIZE);
        assert(send_cmd_expect_reply(&board, &fsm, IAP_CMD_DATA, seq++, dpl, 4 + IAP_CHUNK_SIZE).cmd == IAP_RSP_ACK);
    }

    /* 断电期间暂存区第 100 字节发生变化（位翻转 / 被其他代码误写） */
    board.ext_f.mem[EXT_STAGING_ADDR + 100u] &= 0x0Fu;
    boot_fsm_init(&fsm, &plat);
    assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_JUMP_APP);

    iap_frame_t rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, seq++, start_pl, 12);
    assert(rsp.cmd == IAP_RSP_ACK && iap_get_u32_le(rsp.payload) == 0u);
    printf("  PASS: 检测到已落盘前缀 CRC 不符，START 返回 offset=0 而不是 8192\n");

    upload_stats_t st = { 0, 0, seq };
    bool s_ok, d_ok;
    iap_frame_t fin = upload_image(&board, &fsm, &st, fw_v2, sizeof(fw_v2), 0x00020000u, crc_v2, &s_ok, &d_ok);
    assert(fin.cmd == IAP_RSP_ACK && fsm.meta.active_version == 0x00020000u);
    printf("  PASS: 重新下载后升级成功\n");
}

static void test_image_identity_and_integrity(void) {
    printf("[TEST 7] 替换前确认“是完整的、是给这块板子的”镜像...\n");
    static uint8_t fw_v1[12288];
    static uint8_t img[14500];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x7171u, 0x00010000u);
    uint32_t crc_v1 = crc32_calc(fw_v1, sizeof(fw_v1));

    struct {
        const char *name;
        uint32_t    hw_id;
        uint32_t    link;
        uint32_t    send_len;
        bool        bad_reset;
        uint8_t     expect_err;
        uint32_t    expect_detail;
    } cases[] = {
        { "错板固件(hw_id 不符)",     0xF407E601u, APP_FLASH_ADDR, 14500u, false, IAP_ERR_IMAGE_INVALID, FW_IMG_WRONG_HW },
        { "链接地址错(按 0x08000000 链接)", BOARD_HW_ID, 0x08000000u, 14500u, false, IAP_ERR_IMAGE_INVALID, FW_IMG_WRONG_LINK_ADDR },
        { "文件被截断(少 100B)",      BOARD_HW_ID, APP_FLASH_ADDR, 14400u, false, IAP_ERR_IMAGE_INVALID, FW_IMG_BAD_MAGIC },
        { "向量表非法(Reset 偶地址)", BOARD_HW_ID, APP_FLASH_ADDR, 14500u, true,  IAP_ERR_IMAGE_INVALID, FW_IMG_BAD_VECTOR_TABLE },
    };

    for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        build_fake_firmware(img, sizeof(img), 0x7272u + (uint32_t)i, 0x00020000u);
        if (cases[i].bad_reset) iap_put_u32_le(&img[4], APP_FLASH_ADDR + 0x100u);
        append_trailer(img, sizeof(img), 0x00020000u, cases[i].hw_id, cases[i].link);

        sim_board_t board;
        board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
        boot_platform_t plat = make_platform(&board);
        boot_fsm_t fsm;
        boot_fsm_init(&fsm, &plat);

        /* 上位机按“实际发出的字节”现算 CRC：传输层校验全部能通过 */
        uint32_t len = cases[i].send_len;
        upload_stats_t st = { 0, 0, 1 };
        bool s_ok, d_ok;
        iap_frame_t fin = upload_image(&board, &fsm, &st, img, len, 0x00020000u, crc32_calc(img, len), &s_ok, &d_ok);
        assert(s_ok && d_ok);
        assert(fin.cmd == IAP_RSP_NACK && fin.payload[0] == cases[i].expect_err);
        assert(iap_get_u32_le(&fin.payload[1]) == cases[i].expect_detail);
        assert(board.int_f.erase_count == 0u);             /* 内部 Flash 一页都没擦 */
        assert(fsm.meta.state == BOOT_STATE_IDLE && fsm.meta.staging_rx_offset == 0u);
        boot_fsm_init(&fsm, &plat);
        assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_JUMP_APP);
        assert(boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v1), crc_v1));
        printf("  PASS: %-28s -> 拒收(%s)，内部 Flash 未擦除\n",
               cases[i].name, fw_img_result_name((fw_img_result_t)cases[i].expect_detail));
    }

    /* 旧版缺陷回归：镜像长度恰好是 4KB 整数倍、整包 CRC 又不对时，续传会停在末尾反复失败 */
    {
        static uint8_t fw_a[12288];
        build_fake_firmware(fw_a, sizeof(fw_a), 0x7373u, 0x00020000u);
        sim_board_t board;
        board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
        boot_platform_t plat = make_platform(&board);
        boot_fsm_t fsm;
        boot_fsm_init(&fsm, &plat);
        upload_stats_t st = { 0, 0, 1 };
        bool s_ok, d_ok;
        iap_frame_t fin = upload_image(&board, &fsm, &st, fw_a, sizeof(fw_a), 0x00020000u, 0xDEADBEEFu, &s_ok, &d_ok);
        assert(fin.cmd == IAP_RSP_NACK && fin.payload[0] == IAP_ERR_IMAGE_CRC_FAIL);

        uint8_t start_pl[12];
        iap_put_u32_le(&start_pl[0], 0x00020000u);
        iap_put_u32_le(&start_pl[4], (uint32_t)sizeof(fw_a));
        iap_put_u32_le(&start_pl[8], 0xDEADBEEFu);
        iap_frame_t rsp = send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, st.seq++, start_pl, 12);
        assert(rsp.cmd == IAP_RSP_ACK && iap_get_u32_le(rsp.payload) == 0u);
        printf("  PASS: 4KB 对齐镜像整包 CRC 失败后，重新 START 从 0 开始（旧版会停在 12288 死循环）\n");
    }
}

static void test_copy_read_glitch_retry(void) {
    printf("[TEST 8] 外部 -> 内部搬运：SPI 读干扰被源端 CRC 发现，原地重试而不是直接回滚...\n");
    static uint8_t fw_v1[12288];
    static uint8_t fw_v2[14500];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x8181u, 0x00010000u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x8282u, 0x00020000u);
    uint32_t crc_v2 = crc32_calc(fw_v2, sizeof(fw_v2));

    sim_board_t board;
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    boot_platform_t plat = make_platform(&board);
    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);
    board.read_glitch_armed_on_int_erase = true;

    upload_stats_t st = { 0, 0, 1 };
    bool s_ok, d_ok;
    iap_frame_t fin = upload_image(&board, &fsm, &st, fw_v2, sizeof(fw_v2), 0x00020000u, crc_v2, &s_ok, &d_ok);
    assert(board.read_glitches == 1u);
    assert(fin.cmd == IAP_RSP_ACK && fsm.meta.state == BOOT_STATE_TRIAL_PENDING);
    assert(fsm.meta.rollback_count == 0u);
    assert(boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v2), crc_v2));
    printf("  PASS: 搬运中读错 1 位 -> 第 1 次搬运判失败 -> 重试成功，rollback_count=0，内部区 CRC 正确\n");
}

static void test_low_supply_defers_erase(void) {
    printf("[TEST 9] 供电低于 PVD 阈值时不擦内部 Flash，电压恢复后从断点继续...\n");
    static uint8_t fw_v1[12288];
    static uint8_t fw_v2[14500];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x9191u, 0x00010000u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x9292u, 0x00020000u);
    uint32_t crc_v1 = crc32_calc(fw_v1, sizeof(fw_v1));
    uint32_t crc_v2 = crc32_calc(fw_v2, sizeof(fw_v2));

    sim_board_t board;
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    boot_platform_t plat = make_platform(&board);
    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);

    board.supply_low = true;
    upload_stats_t st = { 0, 0, 1 };
    bool s_ok, d_ok;
    iap_frame_t fin = upload_image(&board, &fsm, &st, fw_v2, sizeof(fw_v2), 0x00020000u, crc_v2, &s_ok, &d_ok);
    assert(fin.cmd == IAP_RSP_NACK && fin.payload[0] == IAP_ERR_LOW_VOLTAGE);
    assert(board.int_f.erase_count == 0u && fsm.deferred_low_supply);
    assert(boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v1), crc_v1));

    boot_fsm_init(&fsm, &plat);
    assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_STAY_IN_BOOT && fsm.deferred_low_supply);

    board.supply_low = false;
    assert(boot_fsm_boot_recovery(&fsm) == BOOT_ACTION_JUMP_APP_TRIAL);
    assert(fsm.meta.active_version == 0x00020000u);
    assert(boot_verify_slot_crc(&plat.int_flash, plat.int_ctx, APP_FLASH_ADDR, sizeof(fw_v2), crc_v2));
    printf("  PASS: 低压时 NACK(LOW_VOLTAGE)、内部 Flash 擦除次数=0；电压恢复后继续搬运，进入试运行\n");
}

static void test_retransmit_dedup(void) {
    printf("[TEST 10] 上位机超时重发同一帧：只重发应答，不重复执行...\n");
    static uint8_t fw_v1[12288];
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0xA1A1u, 0x00010000u);
    sim_board_t board;
    board_flash_factory_v1(&board, fw_v1, sizeof(fw_v1), 0x00010000u);
    boot_platform_t plat = make_platform(&board);
    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);

    uint8_t start_pl[12];
    iap_put_u32_le(&start_pl[0], 0x00020000u);
    iap_put_u32_le(&start_pl[4], 48u * 1024u);
    iap_put_u32_le(&start_pl[8], 0x12345678u);
    iap_frame_t r1 = send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, 7, start_pl, 12);
    uint32_t erases = board.ext_f.erase_count;
    iap_frame_t r2 = send_cmd_expect_reply(&board, &fsm, IAP_CMD_START, 7, start_pl, 12);
    assert(r1.cmd == IAP_RSP_ACK && r2.cmd == IAP_RSP_ACK);
    assert(board.ext_f.erase_count == erases);
    printf("  PASS: 48KB 的 START 重发未触发第二轮 12 个扇区擦除 (外部擦除计数保持 %u)\n", erases);
}

int main(void) {
    printf("======================================================================\n");
    printf(" STM32 串口 IAP Bootloader 仿真测试\n");
    printf("======================================================================\n");
    test_protocol_robustness();
    test_resume_and_normal_upgrade();
    test_50_random_power_failures();
    test_watchdog_rollback_and_double_fault();
    test_ext_flash_write_readback();
    test_resume_prefix_recheck();
    test_image_identity_and_integrity();
    test_copy_read_glitch_retry();
    test_low_supply_defers_erase();
    test_retransmit_dedup();
    printf("======================================================================\n");
    printf(" 全部 10 项测试通过\n");
    printf("======================================================================\n");
    return 0;
}
