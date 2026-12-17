#ifndef MINORCV_MEM_LAYOUT_H
#define MINORCV_MEM_LAYOUT_H

#include <stdint.h>
#include <stddef.h>

/* ============================================================================
 * Linker-Exported Memory Region & Section Symbols (stm32h743.ld)
 * ============================================================================ */

/* Physical memory region boundaries */
extern uint8_t __itcm_start__[];
extern uint8_t __itcm_end__[];
extern uint8_t __flash_start__[];
extern uint8_t __flash_end__[];
extern uint8_t __dtcm_start__[];
extern uint8_t __dtcm_end__[];
extern uint8_t __axi_sram_start__[];
extern uint8_t __axi_sram_end__[];
extern uint8_t __d2_sram_start__[];
extern uint8_t __d2_sram_end__[];
extern uint8_t __d3_sram_start__[];
extern uint8_t __d3_sram_end__[];

/* ITCM & FLASH sub-sections */
extern uint8_t __itcm_code_start__[];
extern uint8_t __itcm_code_end__[];
extern uint8_t __vector_start__[];
extern uint8_t __vector_end__[];
extern uint8_t __text_start__[];
extern uint8_t __text_end__[];
extern uint8_t __rodata_start__[];
extern uint8_t __rodata_end__[];

/* DTCM sub-sections & Main Stack (MSP) */
extern uint8_t __data_start__[];
extern uint8_t __data_end__[];
extern uint8_t __bss_start__[];
extern uint8_t __bss_end__[];
extern uint8_t __dtcm_hot_start__[];
extern uint8_t __dtcm_hot_end__[];
extern uint8_t __boot_magic_start__[];
extern uint8_t __boot_magic_end__[];
extern uint8_t __stack_limit__[];
extern uint8_t __stack_top__[];

/* Linker-reserved 32-byte DTCM cross-reset magic slots (survive SYSRESETREQ) */
#define BOOT_MAGIC_USB_RETRY_ADDR   (mem_addr(__boot_magic_start__) + 8U)
#define BOOT_MAGIC_USB_RETRY_VAL    (0x55534252UL) /* "USBR" */
#define BOOT_MAGIC_DFU_ADDR         (mem_addr(__boot_magic_start__) + 16U)
#define BOOT_MAGIC_DFU_VAL          (0xDF00B007UL)

/* AXI SRAM vision pool: _fb_base .. _fb_end (400 KB shared FB + fb_alloc) */
extern uint8_t _fb_base[];
extern uint8_t _fb_end[];
extern uint8_t __fb_start__[];
extern uint8_t __fb_end__[];
extern uint8_t __axi_reserved_start__[];
extern uint8_t __axi_reserved_end__[];

/* D2 SRAM sub-sections: DMA/UART buffers + C small heap + 128 KB MicroPython GC heap */
extern uint8_t __d2_dma_start__[];
extern uint8_t __d2_dma_end__[];
extern uint8_t __heap_start__[];
extern uint8_t __heap_limit__[];
extern uint8_t __mpy_heap_start__[];
extern uint8_t __mpy_heap_end__[];

/* D3 SRAM usage */
extern uint8_t __d3_used_start__[];
extern uint8_t __d3_used_end__[];

/* Explicit placement attributes enforcing the STM32H743 memory iron law */
#define MEM_SECTION_ITCM        __attribute__((section(".itcm_code"), noinline))
#define MEM_SECTION_DTCM_HOT    __attribute__((section(".dtcm_hot"), aligned(32)))
#define MEM_SECTION_FB          __attribute__((section(".fb_memory"), aligned(32)))
#define MEM_SECTION_AXI_RSVD    __attribute__((section(".axi_sram_reserved"), aligned(32)))
#define MEM_SECTION_D2_DMA      __attribute__((section(".d2_dma"), aligned(32)))
#define MEM_SECTION_D3_SRAM     __attribute__((section(".d3_sram"), aligned(32)))

static inline uintptr_t mem_addr(const void *sym) {
    return (uintptr_t)sym;
}

static inline size_t mem_span(const void *start, const void *end) {
    return (size_t)((uintptr_t)end - (uintptr_t)start);
}

#endif /* MINORCV_MEM_LAYOUT_H */
