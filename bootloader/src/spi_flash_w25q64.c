#include "flash_layout.h"
#include "stm32f103_regs.h"
#include <stddef.h>
#include <stdint.h>

#define W25Q_CMD_WRITE_ENABLE   0x06u
#define W25Q_CMD_READ_SR1       0x05u
#define W25Q_CMD_READ_DATA      0x03u
#define W25Q_CMD_PAGE_PROGRAM   0x02u
#define W25Q_CMD_SECTOR_ERASE   0x20u
#define W25Q_CMD_JEDEC_ID       0x9Fu

#define W25Q_SR1_BUSY           (1u << 0)

static inline void cs_low(void)  { GPIOA_BRR  = (1u << 4); }
static inline void cs_high(void) { GPIOA_BSRR = (1u << 4); }

/* SPI1 Mode 0, 8-bit, MSB first, 软件控制 PA4 片选 */
void w25q64_hw_init(void) {
    RCC_APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_SPI1EN;

    /* PA4=推挽输出(CS), PA5/PA7=复用推挽(SCK/MOSI), PA6=浮空输入(MISO) */
    GPIOA_CRL &= ~(0xFFFFu << 16);
    GPIOA_CRL |=  (0x3u << 16)
               |  (0xBu << 20)
               |  (0x4u << 24)
               |  (0xBu << 28);
    cs_high();

    SPI1_CR1 = 0u;
    SPI1_CR1 = SPI_CR1_MSTR | SPI_CR1_BR_DIV4 | SPI_CR1_SSM | SPI_CR1_SSI;
    SPI1_CR1 |= SPI_CR1_SPE;
}

static uint8_t spi1_xfer_byte(uint8_t tx) {
    while ((SPI1_SR & SPI_SR_TXE) == 0u) { }
    SPI1_DR = tx;
    while ((SPI1_SR & SPI_SR_RXNE) == 0u) { }
    return (uint8_t)(SPI1_DR & 0xFFu);
}

static void w25q64_write_enable(void) {
    cs_low();
    (void)spi1_xfer_byte(W25Q_CMD_WRITE_ENABLE);
    cs_high();
}

static int w25q64_wait_busy(uint32_t max_loops) {
    cs_low();
    (void)spi1_xfer_byte(W25Q_CMD_READ_SR1);
    while (max_loops-- > 0u) {
        uint8_t sr1 = spi1_xfer_byte(0xFFu);
        if ((sr1 & W25Q_SR1_BUSY) == 0u) {
            cs_high();
            return 0;
        }
    }
    cs_high();
    return -1;
}

/* W25Q64 正常返回 0xEF4017 */
uint32_t w25q64_read_jedec_id(void) {
    cs_low();
    (void)spi1_xfer_byte(W25Q_CMD_JEDEC_ID);
    uint32_t id = ((uint32_t)spi1_xfer_byte(0xFFu) << 16)
                | ((uint32_t)spi1_xfer_byte(0xFFu) << 8)
                |  (uint32_t)spi1_xfer_byte(0xFFu);
    cs_high();
    return id;
}

int w25q64_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len) {
    (void)ctx;
    cs_low();
    (void)spi1_xfer_byte(W25Q_CMD_READ_DATA);
    (void)spi1_xfer_byte((uint8_t)(addr >> 16));
    (void)spi1_xfer_byte((uint8_t)(addr >> 8));
    (void)spi1_xfer_byte((uint8_t)(addr));
    for (size_t i = 0u; i < len; ++i) {
        buf[i] = spi1_xfer_byte(0xFFu);
    }
    cs_high();
    return 0;
}

int w25q64_erase_sector(void *ctx, uint32_t addr) {
    (void)ctx;
    uint32_t aligned = addr & ~(EXT_FLASH_SECTOR_SIZE - 1u);
    w25q64_write_enable();
    cs_low();
    (void)spi1_xfer_byte(W25Q_CMD_SECTOR_ERASE);
    (void)spi1_xfer_byte((uint8_t)(aligned >> 16));
    (void)spi1_xfer_byte((uint8_t)(aligned >> 8));
    (void)spi1_xfer_byte((uint8_t)(aligned));
    cs_high();
    return w25q64_wait_busy(2000000u);
}

/* 按 256B 页边界拆包写入，避免单次 Page Program 跨页时地址回绕覆盖页首 */
int w25q64_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len) {
    (void)ctx;
    size_t written = 0u;
    while (written < len) {
        uint32_t cur_addr    = addr + (uint32_t)written;
        uint32_t page_remain = EXT_FLASH_PAGE_SIZE - (cur_addr % EXT_FLASH_PAGE_SIZE);
        size_t   chunk       = ((len - written) < page_remain) ? (len - written) : page_remain;

        w25q64_write_enable();
        cs_low();
        (void)spi1_xfer_byte(W25Q_CMD_PAGE_PROGRAM);
        (void)spi1_xfer_byte((uint8_t)(cur_addr >> 16));
        (void)spi1_xfer_byte((uint8_t)(cur_addr >> 8));
        (void)spi1_xfer_byte((uint8_t)(cur_addr));
        for (size_t i = 0u; i < chunk; ++i) {
            (void)spi1_xfer_byte(buf[written + i]);
        }
        cs_high();

        if (w25q64_wait_busy(500000u) != 0) {
            return -1;
        }
        written += chunk;
    }
    return 0;
}
