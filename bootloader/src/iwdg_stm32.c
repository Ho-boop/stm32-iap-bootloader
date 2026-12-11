#include "stm32f103_regs.h"
#include <stdbool.h>
#include <stdint.h>

static bool s_cached_iwdg_reset = false;

/* 读取后立刻清 RMVF，避免下次普通复位仍残留旧的看门狗标志 */
void stm32_reset_reason_latch(void) {
    s_cached_iwdg_reset = ((RCC_CSR & RCC_CSR_IWDGRSTF) != 0u);
    RCC_CSR |= RCC_CSR_RMVF;
}

bool stm32_was_iwdg_reset(void *ctx) {
    (void)ctx;
    return s_cached_iwdg_reset;
}

/* LSI 约 40kHz，PR=/256 -> 约 6.4ms/tick */
void stm32_iwdg_start(void *ctx, uint32_t timeout_ms) {
    (void)ctx;
    uint32_t reload = (timeout_ms * 40u) / 256u;
    if (reload == 0u)    reload = 1u;
    if (reload > 4095u)  reload = 4095u;

    IWDG_KR  = IWDG_KEY_UNLOCK;
    IWDG_PR  = 6u;
    IWDG_RLR = reload;
    while (IWDG_SR != 0u) { }
    IWDG_KR  = IWDG_KEY_RELOAD;
    IWDG_KR  = IWDG_KEY_ENABLE;
}

void stm32_iwdg_feed(void *ctx) {
    (void)ctx;
    IWDG_KR = IWDG_KEY_RELOAD;
}
