#ifndef SHARED_FLASH_LAYOUT_H
#define SHARED_FLASH_LAYOUT_H

#include <stdint.h>

/* 内部 Flash (STM32F103C8T6, 64KB, 1KB/页) */
#define INT_FLASH_BASE          0x08000000u
#define INT_FLASH_TOTAL_SIZE    (64u * 1024u)
#define INT_FLASH_PAGE_SIZE     1024u

#define BOOT_FLASH_ADDR         0x08000000u
#define BOOT_FLASH_SIZE         (16u * 1024u)

#define APP_FLASH_ADDR          0x08004000u
#define APP_FLASH_MAX_SIZE      (48u * 1024u)

/* SRAM 范围 */
#define STM32_SRAM_BASE         0x20000000u
#define STM32_SRAM_SIZE         (20u * 1024u)
#define STM32_SRAM_END          (STM32_SRAM_BASE + STM32_SRAM_SIZE)

/* 外部 SPI Flash (W25Q64, 4KB 扇区 / 256B 页) */
#define EXT_FLASH_SECTOR_SIZE   4096u
#define EXT_FLASH_PAGE_SIZE     256u

/* 元数据双扇区，交替写入防止擦写中途掉电丢失状态 */
#define EXT_META_A_ADDR         0x00000000u
#define EXT_META_B_ADDR         0x00001000u

/* 新固件下载暂存区与旧固件备份区，各 48KB */
#define EXT_STAGING_ADDR        0x00010000u
#define EXT_STAGING_SIZE        APP_FLASH_MAX_SIZE

#define EXT_BACKUP_ADDR         0x00020000u
#define EXT_BACKUP_SIZE         APP_FLASH_MAX_SIZE

#define BOOT_META_MAGIC         0x424F4F54u     /* "BOOT" */
#define BOOT_META_COMMIT_MAGIC  0x5A5AA5A5u

#define BOOT_MAX_TRIAL_ATTEMPTS 2u

#endif /* SHARED_FLASH_LAYOUT_H */
