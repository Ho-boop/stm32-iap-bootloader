#include "stm32f103_regs.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UART_RX_RING_SIZE 1024u
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1u)

static volatile uint8_t  s_rx_buf[UART_RX_RING_SIZE];
static volatile uint32_t s_rx_head = 0u; /* ISR 写 */
static volatile uint32_t s_rx_tail = 0u; /* 主循环写 */
static volatile uint32_t s_rx_overflow = 0u;

/* USART1 115200 8N1 (PCLK2=72MHz -> BRR=625=0x0271) */
void uart1_init_115200(void) {
    RCC_APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9=复用推挽(TX), PA10=上拉输入(RX) */
    GPIOA_CRH &= ~(0xFFu << 4);
    GPIOA_CRH |=  (0xBu << 4) | (0x8u << 8);
    GPIOA_ODR |=  (1u << 10);

    USART1_BRR = 0x0271u;
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    /* IRQ37 = USART1 */
    NVIC_ISER(1) = (1u << 5);
}

void USART1_IRQHandler(void) {
    uint32_t sr = USART1_SR;
    /* 同时处理 ORE，先读 SR 再读 DR 清除溢出标志 */
    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
        uint8_t ch = (uint8_t)(USART1_DR & 0xFFu);
        uint32_t next_head = (s_rx_head + 1u) & UART_RX_RING_MASK;
        if (next_head != s_rx_tail) {
            s_rx_buf[s_rx_head] = ch;
            s_rx_head = next_head;
        } else {
            s_rx_overflow++;
        }
    }
}

bool uart1_pop_byte(uint8_t *out_byte) {
    if (s_rx_head == s_rx_tail) {
        return false;
    }
    *out_byte = s_rx_buf[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1u) & UART_RX_RING_MASK;
    return true;
}

int uart1_send_blocking(void *ctx, const uint8_t *data, size_t len) {
    (void)ctx;
    for (size_t i = 0u; i < len; ++i) {
        while ((USART1_SR & USART_SR_TXE) == 0u) { }
        USART1_DR = data[i];
    }
    while ((USART1_SR & USART_SR_TC) == 0u) { }
    return 0;
}
