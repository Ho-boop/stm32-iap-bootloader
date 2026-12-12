#ifndef SHARED_BOOT_META_H
#define SHARED_BOOT_META_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    BOOT_STATE_IDLE          = 0u, /* 正常状态 */
    BOOT_STATE_DOWNLOADING   = 1u, /* 串口接收中，内部旧固件未改 */
    BOOT_STATE_STAGED        = 2u, /* 外部暂存区校验通过 */
    BOOT_STATE_BACKUP_ACTIVE = 3u, /* 正在备份当前运行区到外部备份槽 */
    BOOT_STATE_COPYING_NEW   = 4u, /* 正在从暂存区搬运到内部运行区 */
    BOOT_STATE_TRIAL_PENDING = 5u, /* 新固件待试运行确认 */
    BOOT_STATE_ROLLING_BACK  = 6u  /* 正在从备份区恢复旧固件 */
} boot_state_t;

/* 存放在外部 Flash 的升级状态记录，commit_magic 放在末尾作为写入完成标记 */
typedef struct {
    uint32_t magic;
    uint32_t seq;                /* 每次保存递增，加载时取较大的有效记录 */
    uint32_t state;

    uint32_t active_version;
    uint32_t active_size;
    uint32_t active_crc32;

    uint32_t staging_version;
    uint32_t staging_size;
    uint32_t staging_crc32;
    uint32_t staging_rx_offset;  /* 已落盘的字节偏移，供断点续传使用 */
    uint32_t staging_prefix_crc; /* [0, staging_rx_offset) 的 CRC32 中间值；续传前重新读回比对，
                                    防止断电/存放期间暂存区数据变化后被当作“已下载”继续用 */

    uint32_t backup_valid;
    uint32_t backup_version;
    uint32_t backup_size;
    uint32_t backup_crc32;

    uint32_t trial_attempts;
    uint32_t rollback_count;
    uint32_t last_reset_reason;

    uint32_t crc32;
    uint32_t commit_magic;
} boot_meta_t;

typedef struct {
    int (*read)(void *ctx, uint32_t addr, uint8_t *buf, size_t len);
    int (*write)(void *ctx, uint32_t addr, const uint8_t *buf, size_t len);
    int (*erase_sector)(void *ctx, uint32_t addr);
} flash_ops_t;

bool boot_meta_is_valid(const boot_meta_t *meta);
int  boot_meta_load(const flash_ops_t *ext_flash, void *ctx, boot_meta_t *out_meta, int *active_slot_idx);
int  boot_meta_save(const flash_ops_t *ext_flash, void *ctx, boot_meta_t *meta);
void boot_meta_init_default(boot_meta_t *meta, uint32_t active_ver, uint32_t active_size, uint32_t active_crc);
const char *boot_state_name(uint32_t state);

#endif /* SHARED_BOOT_META_H */
