#include "boot_fsm.h"
#include "flash_layout.h"
#include "iap_protocol.h"
#include "stm32f103_regs.h"
#include <stdbool.h>
#include <stdint.h>

extern void     stm32_reset_reason_latch(void);
extern bool     stm32_was_iwdg_reset(void *ctx);
extern void     stm32_iwdg_start(void *ctx, uint32_t timeout_ms);
extern void     stm32_iwdg_feed(void *ctx);
extern void     w25q64_hw_init(void);
extern uint32_t w25q64_read_jedec_id(void);
extern int      w25q64_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len);
extern int      w25q64_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len);
extern int      w25q64_erase_sector(void *ctx, uint32_t addr);
extern int      stm32_int_flash_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len);
extern int      stm32_int_flash_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len);
extern int      stm32_int_flash_erase_page(void *ctx, uint32_t addr);
extern void     uart1_init_115200(void);
extern bool     uart1_pop_byte(uint8_t *out_byte);
extern int      uart1_send_blocking(void *ctx, const uint8_t *data, size_t len);
extern bool     boot_jump_to_app(uint32_t app_base_addr);
extern void     stm32_pvd_init(void);
extern bool     stm32_supply_ok(void *ctx);

static volatile uint32_t s_tick_ms = 0u;

void SysTick_Handler(void) {
    s_tick_ms++;
}

static void systick_init_1ms(void) {
    SYST_RVR = 72000u - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 0x07u;
}

/* HSE 8MHz -> PLL x9 = 72MHz, APB1 = 36MHz */
void SystemInit(void) {
    RCC_CR |= RCC_CR_HSEON;
    for (volatile uint32_t t = 0u; t < 100000u; ++t) {
        if ((RCC_CR & RCC_CR_HSERDY) != 0u) {
            break;
        }
    }
    if ((RCC_CR & RCC_CR_HSERDY) == 0u) {
        return;
    }

    FLASH_ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;

    RCC_CFGR &= ~(0x003F0703u);
    RCC_CFGR |= RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PLLSRC_HSE | RCC_CFGR_PLLMUL9;

    RCC_CR |= RCC_CR_PLLON;
    while ((RCC_CR & RCC_CR_PLLRDY) == 0u) { }

    RCC_CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC_CFGR & RCC_CFGR_SWS_MASK) != RCC_CFGR_SWS_PLL) { }
}

int main(void) {
    stm32_reset_reason_latch();
    systick_init_1ms();
    uart1_init_115200();
    stm32_pvd_init();
    w25q64_hw_init();

    volatile uint32_t jedec = w25q64_read_jedec_id();
    (void)jedec;

    boot_platform_t plat = {
        .ext_flash = {
            .read         = w25q64_read,
            .write        = w25q64_write,
            .erase_sector = w25q64_erase_sector,
        },
        .int_flash = {
            .read         = stm32_int_flash_read,
            .write        = stm32_int_flash_write,
            .erase_sector = stm32_int_flash_erase_page,
        },
        .uart_send      = uart1_send_blocking,
        .iwdg_start     = stm32_iwdg_start,
        .iwdg_feed      = stm32_iwdg_feed,
        .was_iwdg_reset = stm32_was_iwdg_reset,
        .log_msg        = NULL,
        .supply_ok      = stm32_supply_ok,
    };

    boot_fsm_t fsm;
    boot_fsm_init(&fsm, &plat);

    boot_action_t action = boot_fsm_boot_recovery(&fsm);

    iap_parser_t parser;
    iap_parser_init(&parser);
    uint32_t wait_deadline = s_tick_ms + 1500u;
    bool stay_in_iap = (action == BOOT_ACTION_STAY_IN_BOOT || action == BOOT_ACTION_FATAL_NO_IMAGE);

    uint32_t next_retry = s_tick_ms + 1000u;

    /* 上电等待 1.5s，收到有效帧则停留在 Bootloader 完成升级 */
    while (stay_in_iap || (int32_t)(wait_deadline - s_tick_ms) > 0) {
        /* 因供电不足推迟的搬运/回滚：每秒重试一次，电压恢复后从中断的那一步继续 */
        if (fsm.deferred_low_supply && (int32_t)(s_tick_ms - next_retry) >= 0) {
            next_retry = s_tick_ms + 1000u;
            action = boot_fsm_boot_recovery(&fsm);
            if (action == BOOT_ACTION_JUMP_APP || action == BOOT_ACTION_JUMP_APP_TRIAL) {
                break;
            }
        }
        uint8_t ch;
        if (uart1_pop_byte(&ch)) {
            iap_frame_t frame;
            if (iap_parser_feed(&parser, ch, &frame) == 1) {
                stay_in_iap = true;
                (void)boot_fsm_handle_frame(&fsm, &frame);
                if (fsm.upgrade_ready_to_boot) {
                    SCB_AIRCR = SCB_AIRCR_VECTKEY | SCB_AIRCR_SYSRESET;
                    while (1) { }
                }
            }
        }
    }

    if (action == BOOT_ACTION_JUMP_APP || action == BOOT_ACTION_JUMP_APP_TRIAL) {
        (void)boot_jump_to_app(APP_FLASH_ADDR);
    }

    /* 无有效镜像或跳转失败，保持串口等待 */
    while (1) {
        uint8_t ch;
        if (uart1_pop_byte(&ch)) {
            iap_frame_t frame;
            if (iap_parser_feed(&parser, ch, &frame) == 1) {
                (void)boot_fsm_handle_frame(&fsm, &frame);
            }
        }
    }
}
