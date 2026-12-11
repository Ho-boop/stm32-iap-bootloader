#ifndef BOOTLOADER_STM32F103_REGS_H
#define BOOTLOADER_STM32F103_REGS_H

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

/* Cortex-M3 内核寄存器 */
#define SCB_VTOR            REG32(0xE000ED08u)
#define SCB_AIRCR           REG32(0xE000ED0Cu)
#define SCB_AIRCR_VECTKEY   (0x05FA0000u)
#define SCB_AIRCR_SYSRESET  (1u << 2)

#define SYST_CSR            REG32(0xE000E010u)
#define SYST_RVR            REG32(0xE000E014u)
#define SYST_CVR            REG32(0xE000E018u)

#define NVIC_ICER(n)        REG32(0xE000E180u + 4u * (n))
#define NVIC_ICPR(n)        REG32(0xE000E280u + 4u * (n))
#define NVIC_ISER(n)        REG32(0xE000E100u + 4u * (n))

/* RCC */
#define RCC_BASE            0x40021000u
#define RCC_CR              REG32(RCC_BASE + 0x00u)
#define RCC_CFGR            REG32(RCC_BASE + 0x04u)
#define RCC_APB2RSTR        REG32(RCC_BASE + 0x0Cu)
#define RCC_APB2ENR         REG32(RCC_BASE + 0x18u)
#define RCC_CSR             REG32(RCC_BASE + 0x24u)

#define RCC_CR_HSEON        (1u << 16)
#define RCC_CR_HSERDY       (1u << 17)
#define RCC_CR_PLLON        (1u << 24)
#define RCC_CR_PLLRDY       (1u << 25)

#define RCC_CFGR_SW_PLL     (2u << 0)
#define RCC_CFGR_SWS_MASK   (3u << 2)
#define RCC_CFGR_SWS_PLL    (2u << 2)
#define RCC_CFGR_PPRE1_DIV2 (4u << 8)   /* APB1 上限 36MHz */
#define RCC_CFGR_PLLSRC_HSE (1u << 16)
#define RCC_CFGR_PLLMUL9    (7u << 18)

#define RCC_APB2ENR_IOPAEN   (1u << 2)
#define RCC_APB2ENR_SPI1EN   (1u << 12)
#define RCC_APB2ENR_USART1EN (1u << 14)

#define RCC_CSR_RMVF        (1u << 24)
#define RCC_CSR_IWDGRSTF    (1u << 29)

/* GPIOA */
#define GPIOA_BASE          0x40010800u
#define GPIOA_CRL           REG32(GPIOA_BASE + 0x00u)
#define GPIOA_CRH           REG32(GPIOA_BASE + 0x04u)
#define GPIOA_ODR           REG32(GPIOA_BASE + 0x0Cu)
#define GPIOA_BSRR          REG32(GPIOA_BASE + 0x10u)
#define GPIOA_BRR           REG32(GPIOA_BASE + 0x14u)

/* SPI1 (PA4=CS, PA5=SCK, PA6=MISO, PA7=MOSI) */
#define SPI1_BASE           0x40013000u
#define SPI1_CR1            REG32(SPI1_BASE + 0x00u)
#define SPI1_SR             REG32(SPI1_BASE + 0x08u)
#define SPI1_DR             REG32(SPI1_BASE + 0x0Cu)

#define SPI_CR1_MSTR        (1u << 2)
#define SPI_CR1_BR_DIV4     (1u << 3)   /* 72MHz / 4 = 18MHz */
#define SPI_CR1_SPE         (1u << 6)
#define SPI_CR1_SSI         (1u << 8)
#define SPI_CR1_SSM         (1u << 9)

#define SPI_SR_RXNE         (1u << 0)
#define SPI_SR_TXE          (1u << 1)
#define SPI_SR_BSY          (1u << 7)

/* USART1 (PA9=TX, PA10=RX) */
#define USART1_BASE         0x40013800u
#define USART1_SR           REG32(USART1_BASE + 0x00u)
#define USART1_DR           REG32(USART1_BASE + 0x04u)
#define USART1_BRR          REG32(USART1_BASE + 0x08u)
#define USART1_CR1          REG32(USART1_BASE + 0x0Cu)

#define USART_SR_ORE        (1u << 3)
#define USART_SR_RXNE       (1u << 5)
#define USART_SR_TC         (1u << 6)
#define USART_SR_TXE        (1u << 7)

#define USART_CR1_RE        (1u << 2)
#define USART_CR1_TE        (1u << 3)
#define USART_CR1_RXNEIE    (1u << 5)
#define USART_CR1_UE        (1u << 13)

/* 内部 Flash (FPEC) */
#define FLASH_BASE_REG      0x40022000u
#define FLASH_ACR           REG32(FLASH_BASE_REG + 0x00u)
#define FLASH_KEYR          REG32(FLASH_BASE_REG + 0x04u)
#define FLASH_SR            REG32(FLASH_BASE_REG + 0x0Cu)
#define FLASH_CR            REG32(FLASH_BASE_REG + 0x10u)
#define FLASH_AR            REG32(FLASH_BASE_REG + 0x14u)

#define FLASH_ACR_LATENCY_2 (2u << 0)   /* 72MHz 需设 2 个等待周期 */
#define FLASH_ACR_PRFTBE    (1u << 4)

#define FLASH_KEY1          0x45670123u
#define FLASH_KEY2          0xCDEF89ABu

#define FLASH_SR_BSY        (1u << 0)
#define FLASH_SR_PGERR      (1u << 2)
#define FLASH_SR_WRPRTERR   (1u << 4)
#define FLASH_SR_EOP        (1u << 5)

#define FLASH_CR_PG         (1u << 0)
#define FLASH_CR_PER        (1u << 1)
#define FLASH_CR_STRT       (1u << 6)
#define FLASH_CR_LOCK       (1u << 7)

/* IWDG (LSI 约 40kHz) */
#define IWDG_BASE           0x40003000u
#define IWDG_KR             REG32(IWDG_BASE + 0x00u)
#define IWDG_PR             REG32(IWDG_BASE + 0x04u)
#define IWDG_RLR            REG32(IWDG_BASE + 0x08u)
#define IWDG_SR             REG32(IWDG_BASE + 0x0Cu)

#define IWDG_KEY_RELOAD     0xAAAAu
#define IWDG_KEY_ENABLE     0xCCCCu
#define IWDG_KEY_UNLOCK     0x5555u

#endif /* BOOTLOADER_STM32F103_REGS_H */
