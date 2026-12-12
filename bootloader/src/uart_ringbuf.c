#include "iap_protocol.h"
#include "stm32f103_regs.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * 接收环形缓冲区大小的依据（不是拍脑袋的 1KB）：
 *
 * 1) 协议是停等式（stop-and-wait）：上位机发一帧，等到 ACK/NACK 才发下一帧。
 *    正常情况下缓冲区里最多只有 1 帧 = IAP_MAX_FRAME_SIZE = 7 + 260 + 4 = 271 B。
 *
 * 2) 最坏情况：设备正在做耗时操作，上位机超时重发了同一帧。
 *    主循环在擦 W25Q64 扇区时 (tSE 典型 45 ms / 最大 400 ms) 不取数据，但 USART 中断
 *    照常收字节（外部 Flash 操作不会让 CPU 停顿）。115200 8N1 = 11.52 B/ms，
 *    400 ms 内线路最多能来 4.6 KB，所以“按线速算”没有意义，关键是限制上位机：
 *    上位机每条命令的超时都按最坏擦写时间设置（见 host_tool/iap_uploader.py），
 *    保证同一时刻缓冲区里最多是“正在处理的 1 帧 + 1 次重发”= 2 × 271 = 542 B。
 *
 * 3) 取不小于 542 B 的 2 的幂 = 1024 B，便于用掩码代替取模；占 F103 20 KB RAM 的 5%。
 *    若改为 512 B，一次重发就可能溢出；若改为 2 KB 则多占 1 KB RAM 且没有收益。
 *
 * 4) 内部 Flash 擦写时 CPU 取指停顿，中断也进不来，期间到达的字节会丢失 (ORE)。
 *    协议上内部 Flash 只在 FINISH 之后搬运，此时上位机在等应答、线路空闲，
 *    因此不会撞上；溢出次数仍计入 s_rx_overflow，供调试读取。
 */
#define UART_RX_RING_SIZE 1024u
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1u)
#define UART_RX_MIN_BYTES (2u * IAP_MAX_FRAME_SIZE)

_Static_assert((UART_RX_RING_SIZE & UART_RX_RING_MASK) == 0u, "ring size must be a power of two");
_Static_assert(UART_RX_RING_SIZE - 1u >= UART_RX_MIN_BYTES,
               "ring must hold one frame in progress plus one host retransmission");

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

uint32_t uart1_rx_overflow_count(void) {
    return s_rx_overflow;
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
