#include "boot_fsm.h"
#include "flash_layout.h"
#include "stm32f103_regs.h"
#include <stdbool.h>
#include <stdint.h>

extern void     w25q64_hw_init(void);
extern uint32_t w25q64_read_jedec_id(void);
extern int      w25q64_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len);
extern int      w25q64_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len);
extern int      w25q64_erase_sector(void *ctx, uint32_t addr);
extern void     stm32_iwdg_feed(void *ctx);

static bool app_self_test(void) {
    if (w25q64_read_jedec_id() != 0x00EF4017u) {
        return false;
    }
    return true;
}

int app_main(void) {
    /* 单独调试 App 时也确保 VTOR 指向 App 向量表 */
    SCB_VTOR = APP_FLASH_ADDR;

    w25q64_hw_init();
    stm32_iwdg_feed(NULL);

    flash_ops_t ext_flash = {
        .read         = w25q64_read,
        .write        = w25q64_write,
        .erase_sector = w25q64_erase_sector,
    };

    /* 自检通过后确认新版本，否则停止喂狗等待看门狗复位回滚 */
    if (app_self_test()) {
        (void)boot_app_confirm_healthy(&ext_flash, NULL);
    } else {
        while (1) { }
    }

    while (1) {
        stm32_iwdg_feed(NULL);
    }
}
