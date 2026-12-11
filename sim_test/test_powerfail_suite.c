#include "boot_fsm.h"
#include "boot_meta.h"
#include "crc32.h"
#include "flash_layout.h"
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
        b->ext_f.mem[addr + i] = old & buf[i];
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
    p.sys_ctx        = b;
    return p;
}

static void build_fake_firmware(uint8_t *buf, size_t size, uint32_t seed) {
    iap_put_u32_le(&buf[0], STM32_SRAM_END);
    iap_put_u32_le(&buf[4], APP_FLASH_ADDR + 0x101u);
    uint32_t x = seed ^ 0xA5A55A5Au;
    for (size_t i = 8u; i < size; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        buf[i] = (uint8_t)(x & 0xFFu);
    }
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
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x101u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x202u);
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
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x1111u);
    build_fake_firmware(fw_v2, sizeof(fw_v2), 0x2222u);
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
    build_fake_firmware(fw_v1, sizeof(fw_v1), 0x3333u);
    build_fake_firmware(fw_v2_buggy, sizeof(fw_v2_buggy), 0xBADFu);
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

int main(void) {
    printf("======================================================================\n");
    printf(" STM32 串口 IAP Bootloader 仿真测试\n");
    printf("======================================================================\n");
    test_protocol_robustness();
    test_resume_and_normal_upgrade();
    test_50_random_power_failures();
    test_watchdog_rollback_and_double_fault();
    printf("======================================================================\n");
    printf(" 全部 4 项测试通过\n");
    printf("======================================================================\n");
    return 0;
}
