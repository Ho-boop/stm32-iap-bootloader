#include <stdint.h>

extern int  main(void);
extern void SystemInit(void);
extern void USART1_IRQHandler(void);
extern void SysTick_Handler(void);

void Reset_Handler(void);
void Default_Handler(void);
void HardFault_Handler(void);

/* 兼容 Keil armlink (.sct) 和 GCC (.ld) 两种链接符号 */
#if defined(__ARMCC_VERSION)
extern uint32_t Image$$ARM_LIB_STACK$$ZI$$Limit;
extern uint32_t Load$$RW_IRAM1$$Base;
extern uint32_t Image$$RW_IRAM1$$Base;
extern uint32_t Image$$RW_IRAM1$$Length;
extern uint32_t Image$$RW_IRAM1$$ZI$$Base;
extern uint32_t Image$$RW_IRAM1$$ZI$$Limit;
#define STACK_TOP_ADDR ((uint32_t)&Image$$ARM_LIB_STACK$$ZI$$Limit)
#else
extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
#define STACK_TOP_ADDR ((uint32_t)&_estack)
#endif

__attribute__((section(".isr_vector"), used))
const uint32_t g_isr_vector[68] = {
    STACK_TOP_ADDR,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler,      /* NMI */
    (uint32_t)HardFault_Handler,
    (uint32_t)Default_Handler,      /* MemManage */
    (uint32_t)Default_Handler,      /* BusFault */
    (uint32_t)Default_Handler,      /* UsageFault */
    0, 0, 0, 0,
    (uint32_t)Default_Handler,      /* SVCall */
    (uint32_t)Default_Handler,      /* DebugMonitor */
    0,
    (uint32_t)Default_Handler,      /* PendSV */
    (uint32_t)SysTick_Handler,
    [53] = (uint32_t)USART1_IRQHandler, /* IRQ37: USART1 */
};

void Reset_Handler(void) {
#if defined(__ARMCC_VERSION)
    uint8_t       *dst = (uint8_t *)&Image$$RW_IRAM1$$Base;
    const uint8_t *src = (const uint8_t *)&Load$$RW_IRAM1$$Base;
    uint32_t       len = (uint32_t)(uintptr_t)&Image$$RW_IRAM1$$Length;
    for (uint32_t i = 0u; i < len; ++i) {
        dst[i] = src[i];
    }
    uint32_t *zi = &Image$$RW_IRAM1$$ZI$$Base;
    while (zi < &Image$$RW_IRAM1$$ZI$$Limit) {
        *zi++ = 0u;
    }
#else
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0u;
    }
#endif

    SystemInit();
    (void)main();

    while (1) {
    }
}

void Default_Handler(void) {
    while (1) {
    }
}

void HardFault_Handler(void) {
    while (1) {
    }
}
