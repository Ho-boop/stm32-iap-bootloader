#include "flash_layout.h"
#include "stm32f103_regs.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static int int_flash_wait_ready(uint32_t timeout) {
    while ((FLASH_SR & FLASH_SR_BSY) != 0u) {
        if (timeout-- == 0u) {
            return -1;
        }
    }
    if ((FLASH_SR & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) != 0u) {
        FLASH_SR = FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
        return -1;
    }
    return 0;
}

static void int_flash_unlock(void) {
    if ((FLASH_CR & FLASH_CR_LOCK) != 0u) {
        FLASH_KEYR = FLASH_KEY1;
        FLASH_KEYR = FLASH_KEY2;
    }
}

static void int_flash_lock(void) {
    FLASH_CR |= FLASH_CR_LOCK;
}

int stm32_int_flash_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len) {
    (void)ctx;
    if (addr < INT_FLASH_BASE || (addr + len) > (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE)) {
        return -1;
    }
    memcpy(buf, (const void *)(uintptr_t)addr, len);
    return 0;
}

/* 擦除 1KB 页，禁止操作 App 起始地址之前的 Bootloader 区域 */
int stm32_int_flash_erase_page(void *ctx, uint32_t addr) {
    (void)ctx;
    if (addr < APP_FLASH_ADDR || addr >= (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE)) {
        return -1;
    }
    int_flash_unlock();
    if (int_flash_wait_ready(500000u) != 0) {
        int_flash_lock();
        return -1;
    }

    FLASH_CR |= FLASH_CR_PER;
    FLASH_AR  = addr & ~(INT_FLASH_PAGE_SIZE - 1u);
    FLASH_CR |= FLASH_CR_STRT;

    int rc = int_flash_wait_ready(500000u);
    FLASH_CR &= ~FLASH_CR_PER;
    FLASH_SR  = FLASH_SR_EOP;
    int_flash_lock();
    return rc;
}

/* F103 内部 Flash 仅支持 16-bit 半字编程，奇数长度末尾补 0xFF */
int stm32_int_flash_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len) {
    (void)ctx;
    if (addr < APP_FLASH_ADDR || (addr + len) > (INT_FLASH_BASE + INT_FLASH_TOTAL_SIZE) || (addr & 1u) != 0u) {
        return -1;
    }
    int_flash_unlock();
    if (int_flash_wait_ready(500000u) != 0) {
        int_flash_lock();
        return -1;
    }

    FLASH_CR |= FLASH_CR_PG;
    int rc = 0;
    for (size_t i = 0u; i < len; i += 2u) {
        uint16_t lo = buf[i];
        uint16_t hi = (i + 1u < len) ? buf[i + 1u] : 0xFFu;
        uint16_t hw = (uint16_t)(lo | (hi << 8));

        *(volatile uint16_t *)(uintptr_t)(addr + i) = hw;
        if (int_flash_wait_ready(100000u) != 0) {
            rc = -1;
            break;
        }
    }
    FLASH_CR &= ~FLASH_CR_PG;
    FLASH_SR  = FLASH_SR_EOP;
    int_flash_lock();
    return rc;
}
