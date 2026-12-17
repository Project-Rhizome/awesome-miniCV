/* ============================================================================
 * STM32H743 Linker Script for minorCV
 *
 * Strict Multi-Domain Memory Layout (ST RM0433):
 *   ITCM      : 0x00000000 - 0x0000FFFF (  64 KB) - Reserved for ultra-hot code/ISR
 *   FLASH     : 0x08000000 - 0x081FFFFF (2048 KB) - Vector table, .text, .rodata
 *   DTCM      : 0x20000000 - 0x2001FFFF ( 128 KB) - .data, .bss, hot vars, Main Stack
 *   AXI_SRAM  : 0x24000000 - 0x2407FFFF ( 512 KB) - Framebuffer (320 KB) + fb_alloc (192 KB)
 *   D2_SRAM   : 0x30000000 - 0x30047FFF ( 288 KB) - DMA/UART buffers (32 KB) + Small Heap (64 KB) + Free D2
 *   D3_SRAM   : 0x38000000 - 0x3800FFFF (  64 KB) - Reserved for BDMA / low-power domain
 * ============================================================================ */

ENTRY(Reset_Handler)

/* Memory region sizing constants */
_MIN_STACK_SIZE  = 0x00008000; /*  32 KB minimum reserved main stack in DTCM      */
_BOOT_MAGIC_SIZE = 0x00000020; /*  32 B reserved cross-reset DFU/USB magic slots  */
_FB_POOL_SIZE    = 0x00064000; /* 400 KB shared vision pool (_fb_base .. _fb_end) */
_D2_DMA_SIZE     = 0x00008000; /*  32 KB UART / peripheral DMA pool in D2 SRAM    */
_D2_HEAP_SIZE    = 0x00010000; /*  64 KB hard-capped newlib small heap in D2 SRAM */
_D2_MPY_GC_SIZE  = 0x00020000; /* 128 KB MicroPython GC Heap strictly in D2 SRAM  */

MEMORY
{
    ITCM        (rx) : ORIGIN = 0x00000000, LENGTH = 64K
    FLASH       (rx) : ORIGIN = 0x08000000, LENGTH = 1792K
    USER_CFG    (rx) : ORIGIN = 0x081C0000, LENGTH = 128K
    USER_SCRIPT (rx) : ORIGIN = 0x081E0000, LENGTH = 128K
    DTCM        (rw) : ORIGIN = 0x20000000, LENGTH = 128K
    AXI_SRAM    (rw) : ORIGIN = 0x24000000, LENGTH = 512K
    D2_SRAM     (rw) : ORIGIN = 0x30000000, LENGTH = 288K
    D3_SRAM     (rw) : ORIGIN = 0x38000000, LENGTH = 64K
}

/* Export exact physical region boundaries for runtime diagnostics */
__itcm_start__        = ORIGIN(ITCM);
__itcm_end__          = ORIGIN(ITCM)        + LENGTH(ITCM);
__flash_start__       = ORIGIN(FLASH);
__flash_end__         = ORIGIN(FLASH)       + LENGTH(FLASH);
__user_cfg_start__    = ORIGIN(USER_CFG);
__user_cfg_end__      = ORIGIN(USER_CFG)    + LENGTH(USER_CFG);
__user_script_start__ = ORIGIN(USER_SCRIPT);
__user_script_end__   = ORIGIN(USER_SCRIPT) + LENGTH(USER_SCRIPT);
__dtcm_start__     = ORIGIN(DTCM);
__dtcm_end__       = ORIGIN(DTCM)     + LENGTH(DTCM);
__axi_sram_start__ = ORIGIN(AXI_SRAM);
__axi_sram_end__   = ORIGIN(AXI_SRAM) + LENGTH(AXI_SRAM);
__d2_sram_start__  = ORIGIN(D2_SRAM);
__d2_sram_end__    = ORIGIN(D2_SRAM)  + LENGTH(D2_SRAM);
__d3_sram_start__  = ORIGIN(D3_SRAM);
__d3_sram_end__    = ORIGIN(D3_SRAM)  + LENGTH(D3_SRAM);

/* Main stack top at top of DTCM (8-byte aligned) + 32 B reserved boot magic slot */
_estack              = (__dtcm_end__ & ~7);
__stack_top__        = _estack;
__stack_limit__      = _estack - _MIN_STACK_SIZE;
__boot_magic_start__ = __stack_limit__ - _BOOT_MAGIC_SIZE;
__boot_magic_end__   = __stack_limit__;

SECTIONS
{
    /* ------------------------------------------------------------------------
     * 1. FLASH: Vector table, code, read-only data
     * ------------------------------------------------------------------------ */
    .isr_vector :
    {
        . = ALIGN(4);
        __vector_start__ = .;
        KEEP(*(.isr_vector))
        . = ALIGN(4);
        __vector_end__ = .;
    } > FLASH

    /* ------------------------------------------------------------------------
     * 1b. ITCM (0x00000000, 64 KB): Zero-wait-state hot CV kernels & MPY VM
     *     Stored in FLASH (LMA) and copied to ITCM (VMA) by Reset_Handler.
     * ------------------------------------------------------------------------ */
    _siitcm = LOADADDR(.itcm_code);

    .itcm_code :
    {
        . = ALIGN(4);
        _sitcm = .;
        __itcm_code_start__ = .;
        *(.itcm_code)
        *(.itcm_code*)
        *libmicropython_core.a:vm.c.obj(.text.mp_execute_bytecode*)
        . = ALIGN(4);
        _eitcm = .;
        __itcm_code_end__ = .;
    } > ITCM AT > FLASH

    .text :
    {
        . = ALIGN(4);
        __text_start__ = .;
        *(.text)
        *(.text*)
        *(.glue_7)
        *(.glue_7t)
        *(.eh_frame)

        KEEP(*(.init))
        KEEP(*(.fini))

        . = ALIGN(4);
        __text_end__ = .;
    } > FLASH

    .rodata :
    {
        . = ALIGN(4);
        __rodata_start__ = .;
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
        __rodata_end__ = .;
    } > FLASH

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > FLASH

    .ARM.exidx :
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH

    .preinit_array (READONLY) :
    {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > FLASH

    .init_array (READONLY) :
    {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > FLASH

    .fini_array (READONLY) :
    {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > FLASH

    /* ------------------------------------------------------------------------
     * 2. DTCM: Initialized globals (.data), zeroed globals (.bss), hot data,
     *          and Main Stack (MSP) growing down from 0x20020000
     * ------------------------------------------------------------------------ */
    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        __data_start__ = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
        __data_end__ = .;
    } > DTCM AT > FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = .;
    } > DTCM

    .dtcm_hot (NOLOAD) :
    {
        . = ALIGN(32);
        __dtcm_hot_start__ = .;
        *(.dtcm_hot)
        *(.dtcm_hot*)
        . = ALIGN(32);
        __dtcm_hot_end__ = .;
    } > DTCM

    /* Link-time guard: ensure DTCM static data never collides with boot magic or 32 KB stack */
    ASSERT(__dtcm_hot_end__ <= __boot_magic_start__,
           "ERROR: DTCM static usage exceeds limit (must preserve 32 B boot magic + 32 KB main stack)!")

    /* ------------------------------------------------------------------------
     * 3. AXI SRAM (D1, 512 KB):
     *    - _fb_base .. _fb_end (400 KB): Unified OpenMV-style vision pool
     *        * Framebuffer vbuffers grow UPWARD   from _fb_base (0x24000000)
     *        * fb_alloc temp stack  grows DOWNWARD from _fb_end (0x24064000)
     *    - Remaining 112 KB: Reserved AXI SRAM tail (JPEG / DMA2D / future)
     *    All boundaries 32-byte aligned for Cortex-M7 D-Cache coherency.
     * ------------------------------------------------------------------------ */
    .fb_memory (NOLOAD) :
    {
        . = ALIGN(32);
        _fb_base = .;
        __fb_start__ = _fb_base;
        *(.fb_memory)
        *(.fb_memory*)
        __fb_static_end__ = .;
        . = _fb_base + _FB_POOL_SIZE;
        . = ALIGN(32);
        _fb_end = .;
        __fb_end__ = _fb_end;
    } > AXI_SRAM

    _fb_size = _fb_end - _fb_base;

    ASSERT((__fb_static_end__ - _fb_base) <= _FB_POOL_SIZE,
           "ERROR: Static .fb_memory objects exceed 400 KB vision pool!")
    ASSERT((_fb_base & 31) == 0 && (_fb_end & 31) == 0,
           "ERROR: _fb_base and _fb_end must be 32-byte aligned!")

    .axi_sram_reserved (NOLOAD) :
    {
        . = ALIGN(32);
        __axi_reserved_start__ = .;
        *(.axi_sram_reserved)
        *(.axi_sram_reserved*)
        . = __axi_reserved_start__ + (LENGTH(AXI_SRAM) - _FB_POOL_SIZE);
        . = ALIGN(32);
        __axi_reserved_end__ = .;
    } > AXI_SRAM

    ASSERT(__axi_reserved_end__ == __axi_sram_end__,
           "ERROR: AXI SRAM partition does not cover exact 512 KB AXI SRAM!")

    /* ------------------------------------------------------------------------
     * 4. D2 SRAM (SRAM1+2+3): DMA/UART Buffers + Hard-Capped Small Heap
     * ------------------------------------------------------------------------ */
    .d2_dma (NOLOAD) :
    {
        . = ALIGN(32);
        __d2_dma_start__ = .;
        *(.d2_dma)
        *(.d2_dma*)
        __d2_dma_static_end__ = .;
        . = __d2_dma_start__ + _D2_DMA_SIZE;
        . = ALIGN(32);
        __d2_dma_end__ = .;
    } > D2_SRAM

    ASSERT((__d2_dma_static_end__ - __d2_dma_start__) <= _D2_DMA_SIZE,
           "ERROR: Static .d2_dma buffers exceed 32 KB D2 DMA pool!")

    .d2_heap (NOLOAD) :
    {
        . = ALIGN(8);
        __heap_start__ = .;
        PROVIDE(end = __heap_start__);
        PROVIDE(_end = __heap_start__);
        . = __heap_start__ + _D2_HEAP_SIZE;
        . = ALIGN(8);
        __heap_limit__ = .;
    } > D2_SRAM

    .d2_mpy_heap (NOLOAD) :
    {
        . = ALIGN(16);
        __mpy_heap_start__ = .;
        *(.d2_mpy_heap)
        *(.d2_mpy_heap*)
        . = __mpy_heap_start__ + _D2_MPY_GC_SIZE;
        . = ALIGN(16);
        __mpy_heap_end__ = .;
    } > D2_SRAM

    ASSERT(__mpy_heap_end__ <= __d2_sram_end__,
           "ERROR: D2 SRAM DMA + C Heap + 128 KB MPY GC Heap exceed 288 KB D2 SRAM!")

    /* ------------------------------------------------------------------------
     * 5. D3 SRAM (SRAM4): Reserved for BDMA / low-power buffers
     * ------------------------------------------------------------------------ */
    .d3_sram (NOLOAD) :
    {
        . = ALIGN(32);
        __d3_used_start__ = .;
        *(.d3_sram)
        *(.d3_sram*)
        . = ALIGN(32);
        __d3_used_end__ = .;
    } > D3_SRAM

    /* Discard unneeded stack-note sections */
    /DISCARD/ :
    {
        *(.note.GNU-stack)
    }
}
