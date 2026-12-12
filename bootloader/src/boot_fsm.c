#include "boot_fsm.h"
#include "crc32.h"
#include "flash_layout.h"
#include "fw_image.h"
#include <stdio.h>
#include <string.h>

#define COPY_BUF_SIZE       256u
/*
 * 检查点步长 = 外部 Flash 扇区大小 (4KB)。依据：
 *   - NOR Flash 只能整扇区擦除，读回校验失败时只能回退到扇区起点重写，
 *     检查点与扇区对齐后“回退点”总是已落盘的检查点，不会丢更多数据；
 *   - 48KB 镜像最多 12 次元数据保存，W25Q64 扇区寿命 10 万次，元数据 A/B 交替，
 *     每次升级只消耗约 6 次/扇区，寿命不是瓶颈。
 */
#define CHECKPOINT_STRIDE   EXT_FLASH_SECTOR_SIZE
#define VERIFY_FAIL_LIMIT   3u     /* 同一扇区连续读回失败 3 次视为坏块，终止本次下载 */
#define COPY_MAX_ATTEMPTS   2u     /* 搬运失败先原地重试一次，仍失败再回滚 */

static void fsm_log(const boot_fsm_t *fsm, const char *msg) {
    if (fsm->plat && fsm->plat->log_msg) {
        fsm->plat->log_msg(fsm->plat->sys_ctx, msg);
    }
}

static void fsm_feed_dog(const boot_fsm_t *fsm) {
    if (fsm->plat && fsm->plat->iwdg_feed) {
        fsm->plat->iwdg_feed(fsm->plat->sys_ctx);
    }
}

bool boot_verify_slot_crc(const flash_ops_t *flash, void *ctx, uint32_t base_addr, uint32_t size, uint32_t expected_crc) {
    if (size == 0u || size > APP_FLASH_MAX_SIZE) {
        return false;
    }
    uint8_t buf[COPY_BUF_SIZE];
    uint32_t crc = crc32_init();
    uint32_t offset = 0u;

    while (offset < size) {
        uint32_t chunk = (size - offset > COPY_BUF_SIZE) ? COPY_BUF_SIZE : (size - offset);
        if (flash->read(ctx, base_addr + offset, buf, chunk) != 0) {
            return false;
        }
        crc = crc32_update(crc, buf, chunk);
        offset += chunk;
    }
    return (crc32_final(crc) == expected_crc);
}

/* 检查 App 向量表前两项：MSP 在 SRAM 内且对齐，Reset_Handler 为 App 区内 Thumb 奇地址 */
bool boot_verify_vector_table(const flash_ops_t *int_flash, void *ctx, uint32_t app_addr) {
    uint8_t vec[8];
    if (int_flash->read(ctx, app_addr, vec, sizeof(vec)) != 0) {
        return false;
    }
    return fw_vector_words_valid(iap_get_u32_le(&vec[0]), iap_get_u32_le(&vec[4]), app_addr);
}

/*
 * 暂存区镜像校验（动内部 Flash 之前的最后一道关）：
 *   1) 尾部描述块：magic / 自身 CRC / 硬件 ID / 链接地址 / 长度 / 版本；
 *   2) 正文 CRC：从外部 Flash 重新读出计算，和构建时写入的 body_crc32 比对；
 *   3) 向量表：MSP、Reset_Handler 合法（以前要搬进内部 Flash 后才检查，
 *      发现不合法时旧固件已经被擦掉，只能回滚）。
 */
int boot_verify_staged_image(const flash_ops_t *ext_flash, void *ctx, uint32_t base_addr,
                             uint32_t total_size, uint32_t expected_version) {
    if (total_size < FW_TRAILER_SIZE + 8u || total_size > APP_FLASH_MAX_SIZE) {
        return FW_IMG_TOO_SMALL;
    }
    uint8_t raw[FW_TRAILER_SIZE];
    if (ext_flash->read(ctx, base_addr + total_size - FW_TRAILER_SIZE, raw, sizeof(raw)) != 0) {
        return FW_IMG_BAD_MAGIC;
    }
    fw_trailer_t t;
    fw_trailer_parse(raw, &t);
    fw_img_result_t r = fw_trailer_check(&t, total_size, expected_version);
    if (r != FW_IMG_OK) {
        return r;
    }
    if (!boot_verify_slot_crc(ext_flash, ctx, base_addr, t.body_size, t.body_crc32)) {
        return FW_IMG_BODY_CRC_MISMATCH;
    }
    uint8_t vec[8];
    if (ext_flash->read(ctx, base_addr, vec, sizeof(vec)) != 0 ||
        !fw_vector_words_valid(iap_get_u32_le(&vec[0]), iap_get_u32_le(&vec[4]), APP_FLASH_ADDR)) {
        return FW_IMG_BAD_VECTOR_TABLE;
    }
    return FW_IMG_OK;
}

static bool supply_ok(const boot_fsm_t *fsm) {
    return (fsm->plat->supply_ok == NULL) || fsm->plat->supply_ok(fsm->plat->sys_ctx);
}

/*
 * 搬运一个镜像。每块数据走过的路径：源 Flash -> RAM 缓冲 -> 目标 Flash -> 读回。
 *   - 读回 memcmp 只能证明“目标 == RAM 缓冲”；
 *   - 若 SPI 读源时受干扰，RAM 缓冲本身就是错的，memcmp 发现不了，
 *     所以同时对“读进 RAM 的源数据”边读边算 CRC，结束时与期望 CRC 比对；
 *   - 最后调用方再对目标区整体重算一次 CRC（三重校验，覆盖读、写、存放三个环节）。
 */
static int copy_slot(const boot_fsm_t *fsm,
                     const flash_ops_t *src_flash, void *src_ctx, uint32_t src_base,
                     const flash_ops_t *dst_flash, void *dst_ctx, uint32_t dst_base,
                     uint32_t dst_erase_unit, uint32_t size, uint32_t expected_crc) {
    if (size == 0u || size > APP_FLASH_MAX_SIZE) {
        return -1;
    }

    for (uint32_t off = 0u; off < size; off += dst_erase_unit) {
        fsm_feed_dog(fsm);
        if (dst_flash->erase_sector(dst_ctx, dst_base + off) != 0) {
            return -1;
        }
    }

    uint8_t src_buf[COPY_BUF_SIZE];
    uint8_t vfy_buf[COPY_BUF_SIZE];
    uint32_t offset = 0u;
    uint32_t src_crc = crc32_init();

    while (offset < size) {
        fsm_feed_dog(fsm);
        uint32_t chunk = (size - offset > COPY_BUF_SIZE) ? COPY_BUF_SIZE : (size - offset);
        if (src_flash->read(src_ctx, src_base + offset, src_buf, chunk) != 0) {
            return -1;
        }
        src_crc = crc32_update(src_crc, src_buf, chunk);
        if (dst_flash->write(dst_ctx, dst_base + offset, src_buf, chunk) != 0) {
            return -1;
        }
        if (dst_flash->read(dst_ctx, dst_base + offset, vfy_buf, chunk) != 0) {
            return -1;
        }
        if (memcmp(src_buf, vfy_buf, chunk) != 0) {
            return -1;
        }
        offset += chunk;
    }
    return (crc32_final(src_crc) == expected_crc) ? 0 : -1;
}

static int perform_backup_active(boot_fsm_t *fsm) {
    const boot_platform_t *p = fsm->plat;

    /* 备份区已是当前版本且校验通过时跳过重复擦写 */
    if (fsm->meta.backup_valid == 1u &&
        fsm->meta.backup_version == fsm->meta.active_version &&
        fsm->meta.backup_size == fsm->meta.active_size &&
        fsm->meta.backup_crc32 == fsm->meta.active_crc32 &&
        boot_verify_slot_crc(&p->ext_flash, p->ext_ctx, EXT_BACKUP_ADDR,
                             fsm->meta.backup_size, fsm->meta.backup_crc32)) {
        return 0;
    }

    if (!boot_verify_slot_crc(&p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                              fsm->meta.active_size, fsm->meta.active_crc32)) {
        return -1;
    }

    fsm_log(fsm, "[BOOT] Backing up current healthy Active firmware to external BACKUP slot...");
    if (copy_slot(fsm,
                  &p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                  &p->ext_flash, p->ext_ctx, EXT_BACKUP_ADDR,
                  EXT_FLASH_SECTOR_SIZE, fsm->meta.active_size, fsm->meta.active_crc32) != 0) {
        return -1;
    }
    if (!boot_verify_slot_crc(&p->ext_flash, p->ext_ctx, EXT_BACKUP_ADDR,
                              fsm->meta.active_size, fsm->meta.active_crc32)) {
        return -1;
    }

    fsm->meta.backup_valid   = 1u;
    fsm->meta.backup_version = fsm->meta.active_version;
    fsm->meta.backup_size    = fsm->meta.active_size;
    fsm->meta.backup_crc32   = fsm->meta.active_crc32;
    return 0;
}

static int perform_copy_staging_to_active(boot_fsm_t *fsm) {
    const boot_platform_t *p = fsm->plat;

    /* 擦内部 Flash 之前再完整校验一次暂存区：期间可能经历过断电、存放，不能只信 FINISH 时的结论 */
    int img = boot_verify_staged_image(&p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                                       fsm->meta.staging_size, fsm->meta.staging_version);
    if (img != FW_IMG_OK ||
        !boot_verify_slot_crc(&p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                              fsm->meta.staging_size, fsm->meta.staging_crc32)) {
        fsm_log(fsm, "[BOOT] ERROR: STAGING image invalid before copy!");
        return -1;
    }

    bool copied = false;
    for (uint32_t attempt = 0u; attempt < COPY_MAX_ATTEMPTS && !copied; ++attempt) {
        fsm_log(fsm, "[BOOT] Copying new firmware from STAGING to internal Active Flash...");
        if (copy_slot(fsm,
                      &p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                      &p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                      INT_FLASH_PAGE_SIZE, fsm->meta.staging_size, fsm->meta.staging_crc32) == 0 &&
            boot_verify_slot_crc(&p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                                 fsm->meta.staging_size, fsm->meta.staging_crc32) &&
            boot_verify_vector_table(&p->int_flash, p->int_ctx, APP_FLASH_ADDR)) {
            copied = true;
        } else {
            fsm_log(fsm, "[BOOT] WARN: copy/verify failed, retrying once before rollback");
        }
    }
    if (!copied) {
        fsm_log(fsm, "[BOOT] ERROR: Internal Active verification failed after copy!");
        return -1;
    }

    fsm->meta.active_version = fsm->meta.staging_version;
    fsm->meta.active_size    = fsm->meta.staging_size;
    fsm->meta.active_crc32   = fsm->meta.staging_crc32;
    fsm->meta.trial_attempts = 0u;
    fsm->meta.state          = BOOT_STATE_TRIAL_PENDING;
    return boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
}

static int perform_rollback(boot_fsm_t *fsm) {
    const boot_platform_t *p = fsm->plat;

    if (fsm->meta.backup_valid != 1u ||
        !boot_verify_slot_crc(&p->ext_flash, p->ext_ctx, EXT_BACKUP_ADDR,
                              fsm->meta.backup_size, fsm->meta.backup_crc32)) {
        fsm_log(fsm, "[BOOT] CRITICAL: BACKUP slot invalid, cannot rollback!");
        return -1;
    }

    bool restored = false;
    for (uint32_t attempt = 0u; attempt < COPY_MAX_ATTEMPTS && !restored; ++attempt) {
        fsm_log(fsm, "[BOOT] Rolling back to Golden BACKUP firmware...");
        restored = (copy_slot(fsm,
                              &p->ext_flash, p->ext_ctx, EXT_BACKUP_ADDR,
                              &p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                              INT_FLASH_PAGE_SIZE, fsm->meta.backup_size, fsm->meta.backup_crc32) == 0) &&
                   boot_verify_slot_crc(&p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                                        fsm->meta.backup_size, fsm->meta.backup_crc32) &&
                   boot_verify_vector_table(&p->int_flash, p->int_ctx, APP_FLASH_ADDR);
    }
    if (!restored) {
        return -1;
    }

    fsm->meta.active_version = fsm->meta.backup_version;
    fsm->meta.active_size    = fsm->meta.backup_size;
    fsm->meta.active_crc32   = fsm->meta.backup_crc32;
    fsm->meta.trial_attempts = 0u;
    fsm->meta.state          = BOOT_STATE_IDLE;
    return boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
}

static void send_rsp(boot_fsm_t *fsm, uint8_t rsp_cmd, uint16_t seq, const uint8_t *payload, uint16_t len) {
    uint8_t tx[IAP_MAX_FRAME_SIZE];
    size_t n = iap_encode_frame(rsp_cmd, seq, payload, len, tx);
    if (n > 0u && fsm->plat->uart_send) {
        fsm->plat->uart_send(fsm->plat->uart_ctx, tx, n);
    }
    /* 缓存应答，用于识别上位机因超时重发的同一帧 */
    fsm->rsp_cache_valid = (len <= BOOT_RSP_CACHE_MAX);
    if (fsm->rsp_cache_valid) {
        fsm->rsp_cache_req_cmd = fsm->cur_req_cmd;
        fsm->rsp_cache_seq     = seq;
        fsm->rsp_cache_cmd     = rsp_cmd;
        fsm->rsp_cache_len     = len;
        if (len > 0u && payload != NULL) {
            memcpy(fsm->rsp_cache_pl, payload, len);
        }
    }
}

static void send_ack(boot_fsm_t *fsm, uint16_t seq, const uint8_t *payload, uint16_t len) {
    send_rsp(fsm, IAP_RSP_ACK, seq, payload, len);
}

static void send_nack(boot_fsm_t *fsm, uint16_t seq, iap_err_t err, uint32_t expected_offset) {
    uint8_t pl[5];
    pl[0] = (uint8_t)err;
    iap_put_u32_le(&pl[1], expected_offset);
    send_rsp(fsm, IAP_RSP_NACK, seq, pl, sizeof(pl));
}

/* 放弃当前暂存内容，下次 START 从 0 开始（修复：整包校验失败后续传会一直停在末尾的死循环） */
static void staging_reset(boot_fsm_t *fsm) {
    fsm->meta.state              = BOOT_STATE_IDLE;
    fsm->meta.staging_rx_offset  = 0u;
    fsm->meta.staging_prefix_crc = crc32_init();
    fsm->rx_run_crc  = crc32_init();
    fsm->ckpt_offset = 0u;
    fsm->ckpt_crc    = crc32_init();
    (void)boot_meta_save(&fsm->plat->ext_flash, fsm->plat->ext_ctx, &fsm->meta);
}

void boot_fsm_init(boot_fsm_t *fsm, const boot_platform_t *plat) {
    memset(fsm, 0, sizeof(*fsm));
    fsm->plat = plat;
    if (boot_meta_load(&plat->ext_flash, plat->ext_ctx, &fsm->meta, NULL) == 0) {
        fsm->meta_loaded = true;
    } else {
        boot_meta_init_default(&fsm->meta, 0u, 0u, 0u);
        fsm->meta_loaded = false;
    }
    fsm->rx_run_crc  = fsm->meta.staging_prefix_crc;
    fsm->ckpt_offset = fsm->meta.staging_rx_offset;
    fsm->ckpt_crc    = fsm->meta.staging_prefix_crc;
}

/* 上电恢复入口：处理上次未完成的备份/搬运/回滚，决定是否跳转 App */
boot_action_t boot_fsm_boot_recovery(boot_fsm_t *fsm) {
    const boot_platform_t *p = fsm->plat;
    bool iwdg_rst = (p->was_iwdg_reset != NULL) ? p->was_iwdg_reset(p->sys_ctx) : false;

    if (!fsm->meta_loaded) {
        if (boot_verify_vector_table(&p->int_flash, p->int_ctx, APP_FLASH_ADDR)) {
            return BOOT_ACTION_JUMP_APP;
        }
        return BOOT_ACTION_FATAL_NO_IMAGE;
    }

    fsm->deferred_low_supply = false;
    for (int step = 0; step < 4; ++step) {
        bool destructive = (fsm->meta.state == BOOT_STATE_BACKUP_ACTIVE ||
                            fsm->meta.state == BOOT_STATE_COPYING_NEW ||
                            fsm->meta.state == BOOT_STATE_ROLLING_BACK);
        if (destructive && !supply_ok(fsm)) {
            /* 电压不足时不开始擦写：状态原样保留，供电恢复后从同一步继续 */
            fsm_log(fsm, "[BOOT] Supply below PVD threshold, deferring flash erase/program.");
            fsm->deferred_low_supply = true;
            return BOOT_ACTION_STAY_IN_BOOT;
        }
        switch (fsm->meta.state) {
            case BOOT_STATE_STAGED:
                fsm->meta.state = BOOT_STATE_BACKUP_ACTIVE;
                if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                    return BOOT_ACTION_STAY_IN_BOOT;
                }
                break;

            case BOOT_STATE_BACKUP_ACTIVE:
                if (fsm->meta.active_size > 0u) {
                    if (perform_backup_active(fsm) != 0) {
                        fsm_log(fsm, "[BOOT] Backup Active failed, aborting upgrade.");
                        fsm->meta.state = BOOT_STATE_IDLE;
                        (void)boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
                        break;
                    }
                }
                fsm->meta.state = BOOT_STATE_COPYING_NEW;
                if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                    return BOOT_ACTION_STAY_IN_BOOT;
                }
                break;

            case BOOT_STATE_COPYING_NEW:
                if (perform_copy_staging_to_active(fsm) != 0) {
                    fsm_log(fsm, "[BOOT] Copy new failed, triggering rollback...");
                    fsm->meta.rollback_count++;
                    fsm->meta.state = BOOT_STATE_ROLLING_BACK;
                    (void)boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
                }
                break;

            case BOOT_STATE_TRIAL_PENDING:
                /* 试运行期间触发看门狗或超过重试上限，切回滚 */
                if ((iwdg_rst && fsm->meta.trial_attempts > 0u) ||
                    (fsm->meta.trial_attempts >= BOOT_MAX_TRIAL_ATTEMPTS)) {
                    fsm_log(fsm, "[BOOT] Trial firmware failed to confirm (IWDG/max attempts)! Rolling back...");
                    fsm->meta.rollback_count++;
                    fsm->meta.last_reset_reason = iwdg_rst ? 1u : 2u;
                    fsm->meta.state = BOOT_STATE_ROLLING_BACK;
                    if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                        return BOOT_ACTION_STAY_IN_BOOT;
                    }
                    break;
                }

                if (!boot_verify_slot_crc(&p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                                          fsm->meta.active_size, fsm->meta.active_crc32) ||
                    !boot_verify_vector_table(&p->int_flash, p->int_ctx, APP_FLASH_ADDR)) {
                    fsm->meta.state = BOOT_STATE_COPYING_NEW;
                    (void)boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
                    break;
                }

                fsm->meta.trial_attempts++;
                if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                    return BOOT_ACTION_STAY_IN_BOOT;
                }
                if (p->iwdg_start) {
                    p->iwdg_start(p->sys_ctx, 4000u);
                }
                return BOOT_ACTION_JUMP_APP_TRIAL;

            case BOOT_STATE_ROLLING_BACK:
                if (perform_rollback(fsm) != 0) {
                    return BOOT_ACTION_FATAL_NO_IMAGE;
                }
                break;

            case BOOT_STATE_DOWNLOADING:
            case BOOT_STATE_IDLE:
            default:
                /* 下载中断电未修改内部区，直接校验启动旧固件 */
                if (fsm->meta.active_size > 0u &&
                    boot_verify_slot_crc(&p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                                         fsm->meta.active_size, fsm->meta.active_crc32) &&
                    boot_verify_vector_table(&p->int_flash, p->int_ctx, APP_FLASH_ADDR)) {
                    return BOOT_ACTION_JUMP_APP;
                }
                if (fsm->meta.backup_valid == 1u) {
                    fsm_log(fsm, "[BOOT] Active slot corrupted, auto-recovering from BACKUP!");
                    fsm->meta.state = BOOT_STATE_ROLLING_BACK;
                    (void)boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
                    break;
                }
                return BOOT_ACTION_FATAL_NO_IMAGE;
        }
    }
    return BOOT_ACTION_STAY_IN_BOOT;
}

int boot_fsm_handle_frame(boot_fsm_t *fsm, const iap_frame_t *req) {
    const boot_platform_t *p = fsm->plat;

    /* 同一 seq + 同一命令的重发：只重发缓存的应答，不重复执行（避免 START 被重复擦除） */
    if (fsm->rsp_cache_valid && req->seq == fsm->rsp_cache_seq && req->cmd == fsm->rsp_cache_req_cmd) {
        uint8_t tx[IAP_MAX_FRAME_SIZE];
        size_t n = iap_encode_frame(fsm->rsp_cache_cmd, fsm->rsp_cache_seq,
                                    fsm->rsp_cache_pl, fsm->rsp_cache_len, tx);
        if (n > 0u && p->uart_send) {
            p->uart_send(p->uart_ctx, tx, n);
        }
        return 0;
    }
    fsm->cur_req_cmd = req->cmd;

    switch (req->cmd) {
        case IAP_CMD_HELLO: {
            uint8_t pl[12];
            iap_put_u32_le(&pl[0], fsm->meta.active_version);
            iap_put_u32_le(&pl[4], (uint32_t)IAP_CHUNK_SIZE);
            iap_put_u32_le(&pl[8], (uint32_t)APP_FLASH_MAX_SIZE);
            send_ack(fsm, req->seq, pl, sizeof(pl));
            return 0;
        }

        case IAP_CMD_START: {
            if (req->len != 12u) {
                send_nack(fsm, req->seq, IAP_ERR_BAD_LEN, 0u);
                return -1;
            }
            uint32_t ver  = iap_get_u32_le(&req->payload[0]);
            uint32_t size = iap_get_u32_le(&req->payload[4]);
            uint32_t crc  = iap_get_u32_le(&req->payload[8]);

            if (size == 0u || size > APP_FLASH_MAX_SIZE) {
                send_nack(fsm, req->seq, IAP_ERR_SIZE_OVERFLOW, 0u);
                return -1;
            }

            bool can_resume = (fsm->meta.state == BOOT_STATE_DOWNLOADING) &&
                              (fsm->meta.staging_version == ver) &&
                              (fsm->meta.staging_size == size) &&
                              (fsm->meta.staging_crc32 == crc) &&
                              (fsm->meta.staging_rx_offset <= size) &&
                              (fsm->meta.staging_rx_offset % EXT_FLASH_SECTOR_SIZE == 0u);

            /* 续传前把已落盘的前缀重新读出算 CRC，与检查点记录比对；不一致就整包重下 */
            if (can_resume && fsm->meta.staging_rx_offset > 0u) {
                uint8_t buf[COPY_BUF_SIZE];
                uint32_t c = crc32_init();
                for (uint32_t off = 0u; off < fsm->meta.staging_rx_offset; off += COPY_BUF_SIZE) {
                    uint32_t n = fsm->meta.staging_rx_offset - off;
                    if (n > COPY_BUF_SIZE) n = COPY_BUF_SIZE;
                    if (p->ext_flash.read(p->ext_ctx, EXT_STAGING_ADDR + off, buf, n) != 0) {
                        can_resume = false;
                        break;
                    }
                    c = crc32_update(c, buf, n);
                }
                if (can_resume && c != fsm->meta.staging_prefix_crc) {
                    fsm_log(fsm, "[BOOT] Staged prefix CRC mismatch, restarting download from 0.");
                    can_resume = false;
                }
            }

            if (can_resume && fsm->meta.staging_rx_offset > 0u) {
                /* 续传前擦除断点之后的扇区，清除上次断电残留的脏数据 */
                for (uint32_t off = fsm->meta.staging_rx_offset; off < size; off += EXT_FLASH_SECTOR_SIZE) {
                    if (p->ext_flash.erase_sector(p->ext_ctx, EXT_STAGING_ADDR + off) != 0) {
                        send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, fsm->meta.staging_rx_offset);
                        return -1;
                    }
                }
                fsm_log(fsm, "[BOOT] Resuming interrupted download from checkpoint!");
            } else {
                for (uint32_t off = 0u; off < size; off += EXT_FLASH_SECTOR_SIZE) {
                    if (p->ext_flash.erase_sector(p->ext_ctx, EXT_STAGING_ADDR + off) != 0) {
                        send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, 0u);
                        return -1;
                    }
                }
                fsm->meta.state              = BOOT_STATE_DOWNLOADING;
                fsm->meta.staging_version    = ver;
                fsm->meta.staging_size       = size;
                fsm->meta.staging_crc32      = crc;
                fsm->meta.staging_rx_offset  = 0u;
                fsm->meta.staging_prefix_crc = crc32_init();
                if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                    send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, 0u);
                    return -1;
                }
                fsm->meta_loaded = true;
            }
            fsm->rx_run_crc        = fsm->meta.staging_prefix_crc;
            fsm->ckpt_offset       = fsm->meta.staging_rx_offset;
            fsm->ckpt_crc          = fsm->meta.staging_prefix_crc;
            fsm->verify_fail_count = 0u;

            uint8_t pl[4];
            iap_put_u32_le(pl, fsm->meta.staging_rx_offset);
            send_ack(fsm, req->seq, pl, sizeof(pl));
            return 0;
        }

        case IAP_CMD_DATA: {
            if (fsm->meta.state != BOOT_STATE_DOWNLOADING) {
                send_nack(fsm, req->seq, IAP_ERR_BAD_STATE, 0u);
                return -1;
            }
            if (req->len <= 4u) {
                send_nack(fsm, req->seq, IAP_ERR_BAD_LEN, fsm->meta.staging_rx_offset);
                return -1;
            }
            uint32_t offset   = iap_get_u32_le(&req->payload[0]);
            uint32_t data_len = (uint32_t)(req->len - 4u);

            /* 上位机因丢 ACK 重发旧包时直接回当前偏移，不重复写 Flash */
            if (offset < fsm->meta.staging_rx_offset) {
                uint8_t pl[4];
                iap_put_u32_le(pl, fsm->meta.staging_rx_offset);
                send_ack(fsm, req->seq, pl, sizeof(pl));
                return 0;
            }
            if (offset != fsm->meta.staging_rx_offset ||
                (offset + data_len) > fsm->meta.staging_size) {
                send_nack(fsm, req->seq, IAP_ERR_BAD_OFFSET, fsm->meta.staging_rx_offset);
                return -1;
            }

            /*
             * 写入后立刻读回与 RAM 中的帧数据比对：帧 CRC 只能保证“串口收到的 == 上位机发的”，
             * 不能保证“RAM -> SPI -> W25Q64”这一段没出错（SPI 干扰、写保护、坏块、供电跌落）。
             */
            bool ok = (p->ext_flash.write(p->ext_ctx, EXT_STAGING_ADDR + offset, &req->payload[4], data_len) == 0);
            if (ok) {
                uint8_t vfy[IAP_CHUNK_SIZE];
                uint32_t done = 0u;
                while (ok && done < data_len) {
                    uint32_t n = data_len - done;
                    if (n > sizeof(vfy)) n = sizeof(vfy);
                    ok = (p->ext_flash.read(p->ext_ctx, EXT_STAGING_ADDR + offset + done, vfy, n) == 0) &&
                         (memcmp(vfy, &req->payload[4 + done], n) == 0);
                    done += n;
                }
            }
            if (!ok) {
                /* NOR 已写入的位不能原地改回，只能擦掉所在扇区，回退到上个检查点（扇区起点）重传 */
                fsm->verify_fail_count++;
                uint32_t rewind = fsm->ckpt_offset;
                for (uint32_t off = rewind; off < offset + data_len; off += EXT_FLASH_SECTOR_SIZE) {
                    (void)p->ext_flash.erase_sector(p->ext_ctx, EXT_STAGING_ADDR + off);
                }
                fsm->meta.staging_rx_offset = rewind;
                fsm->rx_run_crc             = fsm->ckpt_crc;
                if (fsm->verify_fail_count >= VERIFY_FAIL_LIMIT) {
                    fsm_log(fsm, "[BOOT] ERROR: external flash verify failed repeatedly, aborting download.");
                    staging_reset(fsm);
                    send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, 0u);
                    return -1;
                }
                fsm_log(fsm, "[BOOT] WARN: external flash read-back mismatch, rewinding to checkpoint.");
                send_nack(fsm, req->seq, IAP_ERR_VERIFY_FAIL, rewind);
                return -1;
            }

            fsm->rx_run_crc = crc32_update(fsm->rx_run_crc, &req->payload[4], data_len);
            fsm->meta.staging_rx_offset += data_len;

            if ((fsm->meta.staging_rx_offset % CHECKPOINT_STRIDE) == 0u ||
                fsm->meta.staging_rx_offset == fsm->meta.staging_size) {
                fsm->meta.staging_prefix_crc = fsm->rx_run_crc;
                if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                    send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, fsm->ckpt_offset);
                    fsm->meta.staging_rx_offset = fsm->ckpt_offset;
                    fsm->rx_run_crc             = fsm->ckpt_crc;
                    return -1;
                }
                fsm->ckpt_offset       = fsm->meta.staging_rx_offset;
                fsm->ckpt_crc          = fsm->rx_run_crc;
                fsm->verify_fail_count = 0u;
            }

            uint8_t pl[4];
            iap_put_u32_le(pl, fsm->meta.staging_rx_offset);
            send_ack(fsm, req->seq, pl, sizeof(pl));
            return 0;
        }

        case IAP_CMD_FINISH: {
            if (fsm->meta.state != BOOT_STATE_DOWNLOADING ||
                fsm->meta.staging_rx_offset != fsm->meta.staging_size) {
                send_nack(fsm, req->seq, IAP_ERR_BAD_STATE, fsm->meta.staging_rx_offset);
                return -1;
            }

            /* 第 1 关：接收流 CRC（边收边算）；第 2 关：从外部 Flash 重新读出整包 CRC */
            if (crc32_final(fsm->rx_run_crc) != fsm->meta.staging_crc32 ||
                !boot_verify_slot_crc(&p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                                      fsm->meta.staging_size, fsm->meta.staging_crc32)) {
                staging_reset(fsm);
                send_nack(fsm, req->seq, IAP_ERR_IMAGE_CRC_FAIL, 0u);
                return -1;
            }
            /* 第 3 关：构建时写入的尾部描述块 —— 完整性 + 身份（硬件 ID / 链接地址 / 版本）+ 向量表 */
            int img = boot_verify_staged_image(&p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                                               fsm->meta.staging_size, fsm->meta.staging_version);
            if (img != FW_IMG_OK) {
                fsm_log(fsm, fw_img_result_name((fw_img_result_t)img));
                staging_reset(fsm);
                send_nack(fsm, req->seq, IAP_ERR_IMAGE_INVALID, (uint32_t)img);
                return -1;
            }

            fsm->meta.state = BOOT_STATE_STAGED;
            if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, 0u);
                return -1;
            }

            boot_action_t act = boot_fsm_boot_recovery(fsm);
            if (act != BOOT_ACTION_JUMP_APP_TRIAL) {
                send_nack(fsm, req->seq,
                          fsm->deferred_low_supply ? IAP_ERR_LOW_VOLTAGE : IAP_ERR_FLASH_FAIL, 0u);
                return -1;
            }

            fsm->upgrade_ready_to_boot = true;
            uint8_t pl[4];
            iap_put_u32_le(pl, fsm->meta.active_version);
            send_ack(fsm, req->seq, pl, sizeof(pl));
            return 0;
        }

        case IAP_CMD_ABORT: {
            if (fsm->meta.state == BOOT_STATE_DOWNLOADING) {
                staging_reset(fsm);
            }
            send_ack(fsm, req->seq, NULL, 0u);
            return 0;
        }

        default:
            send_nack(fsm, req->seq, IAP_ERR_UNSUPPORTED_CMD, 0u);
            return -1;
    }
}

int boot_app_confirm_healthy(const flash_ops_t *ext_flash, void *ext_ctx) {
    boot_meta_t meta;
    if (boot_meta_load(ext_flash, ext_ctx, &meta, NULL) != 0) {
        return -1;
    }
    if (meta.state != BOOT_STATE_TRIAL_PENDING) {
        return 0;
    }
    meta.state          = BOOT_STATE_IDLE;
    meta.trial_attempts = 0u;
    return boot_meta_save(ext_flash, ext_ctx, &meta);
}
