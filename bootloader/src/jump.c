#include "flash_layout.h"
#include "stm32f103_regs.h"
#include <stdbool.h>
#include <stdint.h>

typedef void (*pfn_entry_t)(void);

/* 跳转前清理 Bootloader 开启的中断、SysTick 和外设，重设 VTOR 与 MSP */
bool boot_jump_to_app(uint32_t app_base_addr) {
    uint32_t app_msp   = REG32(app_base_addr);
    uint32_t app_reset = REG32(app_base_addr + 4u);

    /* 校验目标向量表：MSP 在 SRAM 内且 4 字节对齐，Reset 入口为 Thumb 奇地址且在 App 区内 */
    if (app_msp < STM32_SRAM_BASE || app_msp > STM32_SRAM_END || (app_msp & 0x3u) != 0u) {
        return false;
    }
    if ((app_reset & 0x1u) == 0u) {
        return false;
    }
    uint32_t reset_pc = app_reset & ~1u;
    if (reset_pc < app_base_addr || reset_pc >= (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE)) {
        return false;
    }

#if defined(__arm__) || defined(__thumb__)
    __asm volatile ("cpsid i" ::: "memory");
#endif

    SYST_CSR = 0u;
    SYST_RVR = 0u;
    SYST_CVR = 0u;

    /* 关闭全部 NVIC 中断并清除挂起标志 */
    for (uint32_t i = 0u; i < 8u; ++i) {
        NVIC_ICER(i) = 0xFFFFFFFFu;
        NVIC_ICPR(i) = 0xFFFFFFFFu;
    }

    /* 复位 Bootloader 用过的串口和 SPI1 */
    USART1_CR1 = 0u;
    SPI1_CR1   = 0u;
    RCC_APB2RSTR |=  (RCC_APB2ENR_USART1EN | RCC_APB2ENR_SPI1EN);
    RCC_APB2RSTR &= ~(RCC_APB2ENR_USART1EN | RCC_APB2ENR_SPI1EN);

    SCB_VTOR = app_base_addr;
#if defined(__arm__) || defined(__thumb__)
    __asm volatile ("dsb 0xF" ::: "memory");
    __asm volatile ("isb 0xF" ::: "memory");
#endif

    pfn_entry_t app_entry = (pfn_entry_t)(uintptr_t)app_reset;
#if defined(__arm__) || defined(__thumb__)
    __asm volatile ("msr msp, %0" :: "r" (app_msp) : "memory");
    __asm volatile ("cpsie i" ::: "memory");
#endif

    app_entry();
    return true;
}
