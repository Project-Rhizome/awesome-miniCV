/* ============================================================================
 * Minimal Cortex-M7 Startup Code for STM32H743 (minorCV)
 * ============================================================================ */

    .syntax unified
    .cpu cortex-m7
    .fpu fpv5-d16
    .thumb

    .global g_pfnVectors
    .global Reset_Handler
    .global Default_Handler

    .extern _estack
    .extern _siitcm
    .extern _sitcm
    .extern _eitcm
    .extern _sidata
    .extern _sdata
    .extern _edata
    .extern _sbss
    .extern _ebss
    .extern board_early_init
    .extern __libc_init_array
    .extern main

/* ----------------------------------------------------------------------------
 * Reset Handler
 * ---------------------------------------------------------------------------- */
    .section .text.Reset_Handler, "ax", %progbits
    .type Reset_Handler, %function
Reset_Handler:
    /* 1. Disable interrupts during early runtime initialization */
    cpsid   i

    /* 2. Explicitly initialize MSP (defensive against bootloaders/simulators) */
    ldr     r0, =_estack
    mov     sp, r0

    /* 3. Point SCB->VTOR (0xE000ED08) to our Flash vector table */
    ldr     r0, =0xE000ED08
    ldr     r1, =g_pfnVectors
    str     r1, [r0]

    /* 4. Enable FPU CP10 & CP11 full access in SCB->CPACR (0xE000ED88)
     *    Mandatory when compiled with -mfpu=fpv5-d16 -mfloat-abi=hard */
    ldr     r0, =0xE000ED88
    ldr     r1, [r0]
    orr     r1, r1, #(0xF << 20)
    str     r1, [r0]
    dsb
    isb

    /* 4b. Copy .itcm_code from FLASH (_siitcm) to ITCM (_sitcm .. _eitcm) */
    ldr     r0, =_sitcm
    ldr     r1, =_eitcm
    ldr     r2, =_siitcm
10:
    cmp     r0, r1
    bhs     11f
    ldr     r3, [r2], #4
    str     r3, [r0], #4
    b       10b
11:
    dsb
    isb

    /* 5. Copy .data section from FLASH (_sidata) to DTCM (_sdata .. _edata) */
    ldr     r0, =_sdata
    ldr     r1, =_edata
    ldr     r2, =_sidata
1:
    cmp     r0, r1
    bhs     2f
    ldr     r3, [r2], #4
    str     r3, [r0], #4
    b       1b
2:

    /* 6. Zero-initialize .bss section in DTCM (_sbss .. _ebss) */
    ldr     r0, =_sbss
    ldr     r1, =_ebss
    movs    r2, #0
3:
    cmp     r0, r1
    bhs     4f
    str     r2, [r0], #4
    b       3b
4:

    /* 7. Target-specific early clock / power init (isolated by TARGET_RENODE / TARGET_STM32H7_HW) */
    bl      board_early_init

    /* 8. Run C/C++ static constructors */
    bl      __libc_init_array

    /* 9. Re-enable interrupts and jump to main() */
    cpsie   i
    bl      main

    /* Trap if main() ever returns */
5:
    wfi
    b       5b
    .size Reset_Handler, .-Reset_Handler

/* ----------------------------------------------------------------------------
 * Default Fault / IRQ Trap
 * ---------------------------------------------------------------------------- */
    .section .text.Default_Handler, "ax", %progbits
    .type Default_Handler, %function
Default_Handler:
    b       Default_Handler
    .size Default_Handler, .-Default_Handler

/* ----------------------------------------------------------------------------
 * Weak Core Exception Aliases
 * ---------------------------------------------------------------------------- */
    .macro WEAK_IRQ name
    .weak \name
    .thumb_set \name, Default_Handler
    .endm

    WEAK_IRQ NMI_Handler
    WEAK_IRQ HardFault_Handler
    WEAK_IRQ MemManage_Handler
    WEAK_IRQ BusFault_Handler
    WEAK_IRQ UsageFault_Handler
    WEAK_IRQ SVC_Handler
    WEAK_IRQ DebugMon_Handler
    WEAK_IRQ PendSV_Handler
    WEAK_IRQ SysTick_Handler
    WEAK_IRQ DMA1_Stream0_IRQHandler
    WEAK_IRQ DMA2_Stream1_IRQHandler
    WEAK_IRQ DCMI_IRQHandler
    WEAK_IRQ OTG_FS_IRQHandler

/* ----------------------------------------------------------------------------
 * STM32H743 Vector Table (placed at 0x08000000)
 * ---------------------------------------------------------------------------- */
    .section .isr_vector, "a", %progbits
    .type g_pfnVectors, %object
g_pfnVectors:
    /* Cortex-M7 Core Exceptions (0..15) */
    .word _estack               /*  0: Initial Main Stack Pointer (DTCM top) */
    .word Reset_Handler         /*  1: Reset                                 */
    .word NMI_Handler           /*  2: NMI                                   */
    .word HardFault_Handler     /*  3: Hard Fault                            */
    .word MemManage_Handler     /*  4: MPU Fault                             */
    .word BusFault_Handler      /*  5: Bus Fault                             */
    .word UsageFault_Handler    /*  6: Usage Fault                           */
    .word 0                     /*  7: Reserved                              */
    .word 0                     /*  8: Reserved                              */
    .word 0                     /*  9: Reserved                              */
    .word 0                     /* 10: Reserved                              */
    .word SVC_Handler           /* 11: SVCall                                */
    .word DebugMon_Handler      /* 12: Debug Monitor                         */
    .word 0                     /* 13: Reserved                              */
    .word PendSV_Handler        /* 14: PendSV                                */
    .word SysTick_Handler       /* 15: SysTick                               */

    /* STM32H743 External Interrupts (IRQ 0..149 -> 150 vectors) */
    .rept 11
    .word Default_Handler
    .endr
    .word DMA1_Stream0_IRQHandler   /* IRQ 11: DMA1 Stream0 (Console UART TX DMA) */
    .rept 45
    .word Default_Handler
    .endr
    .word DMA2_Stream1_IRQHandler   /* IRQ 57: DMA2 Stream1 (DCMI Camera DMA)     */
    .rept 20
    .word Default_Handler
    .endr
    .word DCMI_IRQHandler           /* IRQ 78: DCMI Frame / VSYNC / Overrun       */
    .rept 22
    .word Default_Handler
    .endr
    .word OTG_FS_IRQHandler         /* IRQ 101: USB2 OTG FS Global Interrupt      */
    .rept 48
    .word Default_Handler
    .endr

    .size g_pfnVectors, .-g_pfnVectors
