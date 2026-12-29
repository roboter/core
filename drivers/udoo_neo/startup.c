#include "MCIMX6X_M4.h"

extern uint32_t _estack;
extern uint32_t _sitcm, _stcm, _etcm;
extern uint32_t _sidata, _sdata, _edata;
extern uint32_t _sbss, _ebss;

extern int grbl_enter(void);

void Default_Handler(void) {
    *(volatile uint32_t *)0xBFF0FFF4u = 0xDEAD0000u | (SCB->ICSR & 0x1FFu);
    __DSB();
    while (1) {
        __WFI();
    }
}

void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void EPIT1_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void EPIT2_Handler(void)   __attribute__((weak, alias("Default_Handler")));

extern const uint32_t vector_table[16 + 112];

void Reset_Handler(void) {
    /* Signal udooneo-m4uploader immediately that M4 booted */
    *(volatile uint32_t *)0xBFF0FFF4u = 0x000001FFu;
    __DSB();

    SCB->VTOR = (uint32_t)vector_table;
    __DSB();
    __ISB();

    /* Copy .tcm_code to TCML (0x1FFF_8000) */
    uint32_t *src = &_sitcm;
    uint32_t *dst = &_stcm;
    while (dst < &_etcm) {
        *dst++ = *src++;
    }

    /* Copy .data to TCMU (0x2000_0000) */
    src = &_sidata;
    dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    /* Zero .bss */
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0;
    }

    /* Enable Cortex-M4 FPU (CP10 & CP11) */
    SCB->CPACR |= (0xFu << 20);
    __DSB();
    __ISB();

    grbl_enter();
    while (1) { __WFI(); }
}

__attribute__((section(".vectors")))
const uint32_t vector_table[16 + 112] = {
    (uint32_t)&_estack,         /* 0: Initial SP */
    (uint32_t)Reset_Handler,    /* 1: Reset */
    (uint32_t)Default_Handler,  /* 2: NMI */
    (uint32_t)Default_Handler,  /* 3: HardFault */
    (uint32_t)Default_Handler,  /* 4: MemManage */
    (uint32_t)Default_Handler,  /* 5: BusFault */
    (uint32_t)Default_Handler,  /* 6: UsageFault */
    0, 0, 0, 0,                 /* 7..10: Reserved */
    (uint32_t)Default_Handler,  /* 11: SVCall */
    (uint32_t)Default_Handler,  /* 12: DebugMon */
    0,                          /* 13: Reserved */
    (uint32_t)Default_Handler,  /* 14: PendSV */
    (uint32_t)SysTick_Handler,  /* 15: SysTick */
    /* External IRQs (16 + IRQn): */
    [16 + 56] = (uint32_t)EPIT1_Handler, /* EPIT1_IRQn = 56 */
    [16 + 57] = (uint32_t)EPIT2_Handler, /* EPIT2_IRQn = 57 */
};
