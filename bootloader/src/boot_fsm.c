#include "boot_fsm.h"
#include "crc32.h"
#include "flash_layout.h"
#include <stdio.h>
#include <string.h>

#define COPY_BUF_SIZE       256u
#define CHECKPOINT_STRIDE   4096u  /* 每 4KB 写一次续传进度，控制元数据扇区擦写次数 */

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
    uint32_t msp   = iap_get_u32_le(&vec[0]);
    uint32_t reset = iap_get_u32_le(&vec[4]);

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

static int copy_slot(const boot_fsm_t *fsm,
                     const flash_ops_t *src_flash, void *src_ctx, uint32_t src_base,
                     const flash_ops_t *dst_flash, void *dst_ctx, uint32_t dst_base,
                     uint32_t dst_erase_unit, uint32_t size) {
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

    while (offset < size) {
        fsm_feed_dog(fsm);
        uint32_t chunk = (size - offset > COPY_BUF_SIZE) ? COPY_BUF_SIZE : (size - offset);
        if (src_flash->read(src_ctx, src_base + offset, src_buf, chunk) != 0) {
            return -1;
        }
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
    return 0;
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
                  EXT_FLASH_SECTOR_SIZE, fsm->meta.active_size) != 0) {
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

    if (!boot_verify_slot_crc(&p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                              fsm->meta.staging_size, fsm->meta.staging_crc32)) {
        fsm_log(fsm, "[BOOT] ERROR: STAGING slot CRC mismatch before copy!");
        return -1;
    }

    fsm_log(fsm, "[BOOT] Copying new firmware from STAGING to internal Active Flash...");
    if (copy_slot(fsm,
                  &p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                  &p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                  INT_FLASH_PAGE_SIZE, fsm->meta.staging_size) != 0) {
        return -1;
    }

    if (!boot_verify_slot_crc(&p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                              fsm->meta.staging_size, fsm->meta.staging_crc32) ||
        !boot_verify_vector_table(&p->int_flash, p->int_ctx, APP_FLASH_ADDR)) {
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

    fsm_log(fsm, "[BOOT] Rolling back to Golden BACKUP firmware...");
    if (copy_slot(fsm,
                  &p->ext_flash, p->ext_ctx, EXT_BACKUP_ADDR,
                  &p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                  INT_FLASH_PAGE_SIZE, fsm->meta.backup_size) != 0) {
        return -1;
    }

    if (!boot_verify_slot_crc(&p->int_flash, p->int_ctx, APP_FLASH_ADDR,
                              fsm->meta.backup_size, fsm->meta.backup_crc32) ||
        !boot_verify_vector_table(&p->int_flash, p->int_ctx, APP_FLASH_ADDR)) {
        return -1;
    }

    fsm->meta.active_version = fsm->meta.backup_version;
    fsm->meta.active_size    = fsm->meta.backup_size;
    fsm->meta.active_crc32   = fsm->meta.backup_crc32;
    fsm->meta.trial_attempts = 0u;
    fsm->meta.state          = BOOT_STATE_IDLE;
    return boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
}

static void send_ack(const boot_fsm_t *fsm, uint16_t seq, const uint8_t *payload, uint16_t len) {
    uint8_t tx[IAP_MAX_FRAME_SIZE];
    size_t n = iap_encode_frame(IAP_RSP_ACK, seq, payload, len, tx);
    if (n > 0u && fsm->plat->uart_send) {
        fsm->plat->uart_send(fsm->plat->uart_ctx, tx, n);
    }
}

static void send_nack(const boot_fsm_t *fsm, uint16_t seq, iap_err_t err, uint32_t expected_offset) {
    uint8_t pl[5];
    pl[0] = (uint8_t)err;
    iap_put_u32_le(&pl[1], expected_offset);
    uint8_t tx[IAP_MAX_FRAME_SIZE];
    size_t n = iap_encode_frame(IAP_RSP_NACK, seq, pl, sizeof(pl), tx);
    if (n > 0u && fsm->plat->uart_send) {
        fsm->plat->uart_send(fsm->plat->uart_ctx, tx, n);
    }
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

    for (int step = 0; step < 4; ++step) {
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
                fsm->meta.state             = BOOT_STATE_DOWNLOADING;
                fsm->meta.staging_version   = ver;
                fsm->meta.staging_size      = size;
                fsm->meta.staging_crc32     = crc;
                fsm->meta.staging_rx_offset = 0u;
                if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                    send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, 0u);
                    return -1;
                }
                fsm->meta_loaded = true;
            }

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

            if (p->ext_flash.write(p->ext_ctx, EXT_STAGING_ADDR + offset, &req->payload[4], data_len) != 0) {
                send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, fsm->meta.staging_rx_offset);
                return -1;
            }

            fsm->meta.staging_rx_offset += data_len;

            if ((fsm->meta.staging_rx_offset % CHECKPOINT_STRIDE) == 0u ||
                fsm->meta.staging_rx_offset == fsm->meta.staging_size) {
                if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                    send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, fsm->meta.staging_rx_offset);
                    return -1;
                }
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

            if (!boot_verify_slot_crc(&p->ext_flash, p->ext_ctx, EXT_STAGING_ADDR,
                                      fsm->meta.staging_size, fsm->meta.staging_crc32)) {
                send_nack(fsm, req->seq, IAP_ERR_IMAGE_CRC_FAIL, 0u);
                return -1;
            }

            fsm->meta.state = BOOT_STATE_STAGED;
            if (boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta) != 0) {
                send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, 0u);
                return -1;
            }

            boot_action_t act = boot_fsm_boot_recovery(fsm);
            if (act != BOOT_ACTION_JUMP_APP_TRIAL) {
                send_nack(fsm, req->seq, IAP_ERR_FLASH_FAIL, 0u);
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
                fsm->meta.state = BOOT_STATE_IDLE;
                fsm->meta.staging_rx_offset = 0u;
                (void)boot_meta_save(&p->ext_flash, p->ext_ctx, &fsm->meta);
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
