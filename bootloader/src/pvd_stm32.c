#include "stm32f103_regs.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * 用片内 PVD（可编程电压检测器）判断供电是否足以安全擦写 —— 不加任何外部器件。
 *
 * 阈值依据：W25Q64 工作电压下限 2.7 V，STM32F103 内部 Flash 擦写要求 VDD >= 2.0 V，
 * 取两者较高者 2.7 V，再留约 0.1~0.2 V 余量，选 PLS = 111（上升 2.9 V / 下降 2.8 V）。
 * 低于阈值时 Bootloader 不开始任何内部 Flash 擦写，状态原样保留，供电恢复后再继续。
 *
 * 为什么不加掉电保持电容 / 外部电压监控芯片：断电安全已由“元数据双扇区 + 每步先落盘
 * 再动作 + 备份回滚”在软件上保证，PVD 只是把“明知电压不够还去擦”的情况挡掉，
 * 两者结合不需要增加 BOM。
 */
#define RCC_APB1ENR         REG32(0x40021000u + 0x1Cu)
#define RCC_APB1ENR_PWREN   (1u << 28)

#define PWR_BASE            0x40007000u
#define PWR_CR              REG32(PWR_BASE + 0x00u)
#define PWR_CSR             REG32(PWR_BASE + 0x04u)
#define PWR_CR_PVDE         (1u << 4)
#define PWR_CR_PLS_MASK     (7u << 5)
#define PWR_CR_PLS_2V9      (7u << 5)
#define PWR_CSR_PVDO        (1u << 2)   /* 1 = VDD 低于阈值 */

void stm32_pvd_init(void) {
    RCC_APB1ENR |= RCC_APB1ENR_PWREN;
    PWR_CR = (PWR_CR & ~PWR_CR_PLS_MASK) | PWR_CR_PLS_2V9 | PWR_CR_PVDE;
    for (volatile uint32_t i = 0u; i < 1000u; ++i) { }   /* 等 PVD 比较器稳定 */
}

bool stm32_supply_ok(void *ctx) {
    (void)ctx;
    return (PWR_CSR & PWR_CSR_PVDO) == 0u;
}
