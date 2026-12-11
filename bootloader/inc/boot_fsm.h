#ifndef BOOTLOADER_BOOT_FSM_H
#define BOOTLOADER_BOOT_FSM_H

#include "boot_meta.h"
#include "iap_protocol.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BOOT_ACTION_STAY_IN_BOOT     = 0,
    BOOT_ACTION_JUMP_APP         = 1,
    BOOT_ACTION_JUMP_APP_TRIAL   = 2,
    BOOT_ACTION_FATAL_NO_IMAGE   = 3
} boot_action_t;

/* 平台适配接口，隔离具体外设实现以便在 PC 端做断电仿真测试 */
typedef struct {
    flash_ops_t ext_flash;
    flash_ops_t int_flash; /* 内部 Flash 的 erase_sector 按 1KB 页擦除 */
    void       *ext_ctx;
    void       *int_ctx;

    int  (*uart_send)(void *uart_ctx, const uint8_t *data, size_t len);
    void *uart_ctx;

    void (*iwdg_start)(void *sys_ctx, uint32_t timeout_ms);
    void (*iwdg_feed)(void *sys_ctx);
    bool (*was_iwdg_reset)(void *sys_ctx);
    void (*log_msg)(void *sys_ctx, const char *msg);
    void *sys_ctx;
} boot_platform_t;

typedef struct {
    const boot_platform_t *plat;
    boot_meta_t            meta;
    bool                   meta_loaded;
    bool                   upgrade_ready_to_boot;
} boot_fsm_t;

void          boot_fsm_init(boot_fsm_t *fsm, const boot_platform_t *plat);
boot_action_t boot_fsm_boot_recovery(boot_fsm_t *fsm);
int           boot_fsm_handle_frame(boot_fsm_t *fsm, const iap_frame_t *req);

bool boot_verify_slot_crc(const flash_ops_t *flash, void *ctx, uint32_t base_addr, uint32_t size, uint32_t expected_crc);
bool boot_verify_vector_table(const flash_ops_t *int_flash, void *ctx, uint32_t app_addr);

/* App 启动自检通过后调用，将试运行状态切回 IDLE */
int  boot_app_confirm_healthy(const flash_ops_t *ext_flash, void *ext_ctx);

#endif /* BOOTLOADER_BOOT_FSM_H */
