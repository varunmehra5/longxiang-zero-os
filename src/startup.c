/*
 * Clean-room Cortex-M0 startup & vector table for MindMotion MM32SPIN05PF.
 * Hardware-verified IRQ slots:
 *   IRQ  7 : EXTI4_15_IRQHandler            (PB12 hardware OCP, Priority 1)
 *   IRQ 13 : TIM1_BRK_UP_TRG_COM_IRQHandler (15,625 Hz FOC loop, Priority 2)
 *   IRQ 15 : TIM2_IRQHandler                (390.625 Hz outer loop, Priority 3)
 *   IRQ 28 : UART2_IRQHandler               (115.2k RX parser, Priority 3)
 */
#include <stddef.h>
#include <stdint.h>
#include "mm32spin05_regs.h"

/* Minimal freestanding memory primitives for -nostdlib struct copies/clears */
void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t       *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n-- > 0u) {
        *d++ = *s++;
    }
    return dst;
}

void *memset(void *dst, int val, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    uint8_t  v = (uint8_t)val;
    while (n-- > 0u) {
        *d++ = v;
    }
    return dst;
}

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void NMI_Handler(void);
void HardFault_Handler(void);

void SVC_Handler(void)                 __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)              __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)             __attribute__((weak, alias("Default_Handler")));

void EXTI4_15_IRQHandler(void)         __attribute__((weak, alias("Default_Handler")));
void TIM1_BRK_UP_TRG_COM_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void)             __attribute__((weak, alias("Default_Handler")));
void UART2_IRQHandler(void)            __attribute__((weak, alias("Default_Handler")));

/* Fail-safe bridge shutdown before trapping on any unexpected fault or exception */
static void failsafe_kill_inverter_and_halt(void)
{
    cpu_disable_irq();
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    cpu_dsb();
    for (;;) {
        cpu_nop();
    }
}

void NMI_Handler(void)
{
    failsafe_kill_inverter_and_halt();
}

void HardFault_Handler(void)
{
    failsafe_kill_inverter_and_halt();
}

void Default_Handler(void)
{
    failsafe_kill_inverter_and_halt();
}

void Reset_Handler(void)
{
    cpu_disable_irq();

    /* Copy initialized .data section from Flash to SRAM */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    /* Zero-initialize .bss section in SRAM */
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0u;
    }

    (void)main();

    failsafe_kill_inverter_and_halt();
}

/* Cortex-M0 vector table: 16 core exceptions + 32 external IRQs (48 entries) */
__attribute__((section(".isr_vector"), used))
const uint32_t g_vector_table[48] = {
    /* Core Exceptions (0..15) */
    (uint32_t)&_estack,                     /*  0: Initial MSP (0x20001000) */
    (uint32_t)Reset_Handler,                /*  1: Reset */
    (uint32_t)NMI_Handler,                  /*  2: NMI */
    (uint32_t)HardFault_Handler,            /*  3: HardFault */
    0u, 0u, 0u, 0u, 0u, 0u, 0u,             /*  4..10: Reserved on Cortex-M0 */
    (uint32_t)SVC_Handler,                  /* 11: SVCall */
    0u, 0u,                                 /* 12..13: Reserved */
    (uint32_t)PendSV_Handler,               /* 14: PendSV */
    (uint32_t)SysTick_Handler,              /* 15: SysTick */

    /* External IRQs (0..31 -> table slots 16..47) */
    (uint32_t)Default_Handler,              /* IRQ  0: WWDG */
    (uint32_t)Default_Handler,              /* IRQ  1: PVD */
    (uint32_t)Default_Handler,              /* IRQ  2: Reserved */
    (uint32_t)Default_Handler,              /* IRQ  3: FLASH */
    (uint32_t)Default_Handler,              /* IRQ  4: RCC */
    (uint32_t)Default_Handler,              /* IRQ  5: EXTI0_1 */
    (uint32_t)Default_Handler,              /* IRQ  6: EXTI2_3 */
    (uint32_t)EXTI4_15_IRQHandler,          /* IRQ  7: EXTI4_15 (PB12 OCP) */
    (uint32_t)Default_Handler,              /* IRQ  8: Reserved */
    (uint32_t)Default_Handler,              /* IRQ  9: DMA1_CH1 */
    (uint32_t)Default_Handler,              /* IRQ 10: DMA1_CH2_3 */
    (uint32_t)Default_Handler,              /* IRQ 11: DMA1_CH4_5 */
    (uint32_t)Default_Handler,              /* IRQ 12: ADC1_COMP */
    (uint32_t)TIM1_BRK_UP_TRG_COM_IRQHandler, /* IRQ 13: TIM1 Update (15,625 Hz) */
    (uint32_t)Default_Handler,              /* IRQ 14: TIM1_CC */
    (uint32_t)TIM2_IRQHandler,              /* IRQ 15: TIM2 (390.625 Hz) */
    (uint32_t)Default_Handler,              /* IRQ 16: TIM3 */
    (uint32_t)Default_Handler,              /* IRQ 17: Reserved */
    (uint32_t)Default_Handler,              /* IRQ 18: Reserved */
    (uint32_t)Default_Handler,              /* IRQ 19: TIM14 */
    (uint32_t)Default_Handler,              /* IRQ 20: Reserved */
    (uint32_t)Default_Handler,              /* IRQ 21: TIM16 */
    (uint32_t)Default_Handler,              /* IRQ 22: TIM17 */
    (uint32_t)Default_Handler,              /* IRQ 23: I2C1 */
    (uint32_t)Default_Handler,              /* IRQ 24: Reserved */
    (uint32_t)Default_Handler,              /* IRQ 25: SPI1 */
    (uint32_t)Default_Handler,              /* IRQ 26: SPI2 */
    (uint32_t)Default_Handler,              /* IRQ 27: UART1 */
    (uint32_t)UART2_IRQHandler,             /* IRQ 28: UART2 (115.2k link) */
    (uint32_t)Default_Handler,              /* IRQ 29: Reserved */
    (uint32_t)Default_Handler,              /* IRQ 30: Reserved */
    (uint32_t)Default_Handler               /* IRQ 31: Reserved */
};
