#include "boot_meta.h"
#include "crc32.h"
#include "flash_layout.h"
#include <stddef.h>
#include <string.h>

static uint32_t calc_meta_crc(const boot_meta_t *meta) {
    return crc32_calc((const uint8_t *)meta, offsetof(boot_meta_t, crc32));
}

bool boot_meta_is_valid(const boot_meta_t *meta) {
    if (meta == NULL) {
        return false;
    }
    if (meta->magic != BOOT_META_MAGIC) {
        return false;
    }
    if (meta->commit_magic != BOOT_META_COMMIT_MAGIC) {
        return false;
    }
    if (meta->state > BOOT_STATE_ROLLING_BACK) {
        return false;
    }
    return (calc_meta_crc(meta) == meta->crc32);
}

void boot_meta_init_default(boot_meta_t *meta, uint32_t active_ver, uint32_t active_size, uint32_t active_crc) {
    memset(meta, 0, sizeof(*meta));
    meta->magic          = BOOT_META_MAGIC;
    meta->seq            = 0u;
    meta->state          = BOOT_STATE_IDLE;
    meta->active_version = active_ver;
    meta->active_size    = active_size;
    meta->active_crc32   = active_crc;
    meta->staging_prefix_crc = crc32_init();
    meta->commit_magic   = BOOT_META_COMMIT_MAGIC;
    meta->crc32          = calc_meta_crc(meta);
}

/* 读取 Meta-A/B 两份记录，都有效时取 seq 更大的那份 */
int boot_meta_load(const flash_ops_t *ext_flash, void *ctx, boot_meta_t *out_meta, int *active_slot_idx) {
    boot_meta_t meta_a;
    boot_meta_t meta_b;

    if (ext_flash->read(ctx, EXT_META_A_ADDR, (uint8_t *)&meta_a, sizeof(meta_a)) != 0) {
        memset(&meta_a, 0xFF, sizeof(meta_a));
    }
    if (ext_flash->read(ctx, EXT_META_B_ADDR, (uint8_t *)&meta_b, sizeof(meta_b)) != 0) {
        memset(&meta_b, 0xFF, sizeof(meta_b));
    }

    bool valid_a = boot_meta_is_valid(&meta_a);
    bool valid_b = boot_meta_is_valid(&meta_b);

    if (valid_a && valid_b) {
        if (meta_a.seq >= meta_b.seq) {
            *out_meta = meta_a;
            if (active_slot_idx) *active_slot_idx = 0;
        } else {
            *out_meta = meta_b;
            if (active_slot_idx) *active_slot_idx = 1;
        }
        return 0;
    }
    if (valid_a) {
        *out_meta = meta_a;
        if (active_slot_idx) *active_slot_idx = 0;
        return 0;
    }
    if (valid_b) {
        *out_meta = meta_b;
        if (active_slot_idx) *active_slot_idx = 1;
        return 0;
    }
    return -1;
}

/* 始终擦写非当前活跃的那个扇区，最后再写 commit_magic */
int boot_meta_save(const flash_ops_t *ext_flash, void *ctx, boot_meta_t *meta) {
    boot_meta_t cur;
    int cur_slot = -1;
    uint32_t target_addr = EXT_META_A_ADDR;

    if (boot_meta_load(ext_flash, ctx, &cur, &cur_slot) == 0) {
        target_addr = (cur_slot == 0) ? EXT_META_B_ADDR : EXT_META_A_ADDR;
        meta->seq   = cur.seq + 1u;
    } else {
        target_addr = EXT_META_A_ADDR;
        meta->seq   = 1u;
    }

    meta->magic        = BOOT_META_MAGIC;
    meta->commit_magic = BOOT_META_COMMIT_MAGIC;
    meta->crc32        = calc_meta_crc(meta);

    if (ext_flash->erase_sector(ctx, target_addr) != 0) {
        return -1;
    }
    size_t body_len = offsetof(boot_meta_t, commit_magic);
    if (ext_flash->write(ctx, target_addr, (const uint8_t *)meta, body_len) != 0) {
        return -1;
    }
    if (ext_flash->write(ctx,
                         target_addr + (uint32_t)body_len,
                         (const uint8_t *)&meta->commit_magic,
                         sizeof(meta->commit_magic)) != 0) {
        return -1;
    }

    boot_meta_t verify;
    if (ext_flash->read(ctx, target_addr, (uint8_t *)&verify, sizeof(verify)) != 0) {
        return -1;
    }
    if (memcmp(&verify, meta, sizeof(verify)) != 0) {
        return -1;
    }
    return 0;
}

const char *boot_state_name(uint32_t state) {
    switch (state) {
        case BOOT_STATE_IDLE:          return "IDLE";
        case BOOT_STATE_DOWNLOADING:   return "DOWNLOADING";
        case BOOT_STATE_STAGED:        return "STAGED";
        case BOOT_STATE_BACKUP_ACTIVE: return "BACKUP_ACTIVE";
        case BOOT_STATE_COPYING_NEW:   return "COPYING_NEW";
        case BOOT_STATE_TRIAL_PENDING: return "TRIAL_PENDING";
        case BOOT_STATE_ROLLING_BACK:  return "ROLLING_BACK";
        default:                       return "UNKNOWN";
    }
}
