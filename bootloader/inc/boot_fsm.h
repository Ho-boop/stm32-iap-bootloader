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
    /* 供电是否足以安全擦写（STM32 片内 PVD，零 BOM 成本）；为 NULL 时视为始终正常 */
    bool (*supply_ok)(void *sys_ctx);
    void *sys_ctx;
} boot_platform_t;

#define BOOT_RSP_CACHE_MAX 12u

typedef struct {
    const boot_platform_t *plat;
    boot_meta_t            meta;
    bool                   meta_loaded;
    bool                   upgrade_ready_to_boot;
    bool                   deferred_low_supply;  /* 因供电不足推迟了内部 Flash 擦写，主循环需稍后重试 */

    /* 接收侧 CRC：边收边算，与检查点一起推进，校验失败时回退到检查点 */
    uint32_t rx_run_crc;
    uint32_t ckpt_offset;
    uint32_t ckpt_crc;
    uint32_t verify_fail_count;

    /* 最近一次应答缓存：上位机超时重发同一 seq 时直接重发应答，不重复执行（START 不会重复擦除） */
    bool     rsp_cache_valid;
    uint8_t  rsp_cache_req_cmd;
    uint16_t rsp_cache_seq;
    uint8_t  rsp_cache_cmd;
    uint16_t rsp_cache_len;
    uint8_t  rsp_cache_pl[BOOT_RSP_CACHE_MAX];
    uint8_t  cur_req_cmd;
} boot_fsm_t;

void          boot_fsm_init(boot_fsm_t *fsm, const boot_platform_t *plat);
boot_action_t boot_fsm_boot_recovery(boot_fsm_t *fsm);
int           boot_fsm_handle_frame(boot_fsm_t *fsm, const iap_frame_t *req);

bool boot_verify_slot_crc(const flash_ops_t *flash, void *ctx, uint32_t base_addr, uint32_t size, uint32_t expected_crc);
bool boot_verify_vector_table(const flash_ops_t *int_flash, void *ctx, uint32_t app_addr);
/* 校验暂存区镜像：尾部描述块 + 正文 CRC + 向量表，全部通过才允许动内部 Flash */
int  boot_verify_staged_image(const flash_ops_t *ext_flash, void *ctx, uint32_t base_addr,
                              uint32_t total_size, uint32_t expected_version);

/* App 启动自检通过后调用，将试运行状态切回 IDLE */
int  boot_app_confirm_healthy(const flash_ops_t *ext_flash, void *ext_ctx);

#endif /* BOOTLOADER_BOOT_FSM_H */
