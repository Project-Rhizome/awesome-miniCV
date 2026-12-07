#ifndef MINORCV_CORTEX_M7_CACHE_H
#define MINORCV_CORTEX_M7_CACHE_H

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Self-Contained Cortex-M7 I-Cache, D-Cache & MPU Region Helpers
 *
 * Memory domain policy for STM32H743 silicon:
 *   - Region 0: AXI_SRAM (0x24000000, 512 KB) -> Normal, Write-Back, R/W-Alloc
 *               (High-speed CPU vision processing; invalidate on DCMI DMA RX)
 *   - Region 1: D2_SRAM  (0x30000000, 256 KB) -> Normal, Write-Back, R/W-Alloc
 *               (Fast C heap + 128 KB MicroPython GC heap)
 *   - Region 2: .d2_dma  (0x30000000,  32 KB) -> Normal, Non-Cacheable (override!)
 *               (Zero manual cache maintenance for USART1 DMA & descriptors)
 * ============================================================================ */

#define SCB_CCR             (*(volatile uint32_t *)0xE000ED14UL)
#define SCB_CLIDR           (*(volatile uint32_t *)0xE000ED78UL)
#define SCB_CCSIDR          (*(volatile uint32_t *)0xE000ED80UL)
#define SCB_CSSELR          (*(volatile uint32_t *)0xE000ED84UL)
#define SCB_ICIALLU         (*(volatile uint32_t *)0xE000EF50UL)
#define SCB_DCISW           (*(volatile uint32_t *)0xE000EF60UL)
#define SCB_DCIMVAC         (*(volatile uint32_t *)0xE000EF5CUL)
#define SCB_DCCMVAC         (*(volatile uint32_t *)0xE000EF68UL)
#define SCB_DCCIMVAC        (*(volatile uint32_t *)0xE000EF70UL)

#define SCB_CCR_IC_Msk      (1UL << 17)
#define SCB_CCR_DC_Msk      (1UL << 16)
#define DCACHE_LINE_SIZE    (32U)

#define MPU_CTRL            (*(volatile uint32_t *)0xE000ED94UL)
#define MPU_RNR             (*(volatile uint32_t *)0xE000ED98UL)
#define MPU_RBAR            (*(volatile uint32_t *)0xE000ED9CUL)
#define MPU_RASR            (*(volatile uint32_t *)0xE000EDA0UL)

#define MPU_CTRL_ENABLE         (1UL << 0)
#define MPU_CTRL_PRIVDEFENA     (1UL << 2)

/* RASR field helpers */
#define MPU_RASR_ENABLE         (1UL << 0)
#define MPU_RASR_SIZE_32KB      (14UL << 1)
#define MPU_RASR_SIZE_256KB     (17UL << 1)
#define MPU_RASR_SIZE_512KB     (18UL << 1)
#define MPU_RASR_AP_FULL        (3UL << 24)
#define MPU_RASR_TEX_WB_RWA     ((1UL << 19) | (1UL << 17) | (1UL << 16)) /* TEX=1,C=1,B=1 */
#define MPU_RASR_TEX_NONCACHE   ((1UL << 19))                             /* TEX=1,C=0,B=0 */
#define MPU_RASR_XN             (1UL << 28)

static inline void mpu_configure_stm32h7_domains(void) {
    __asm__ volatile("dmb" ::: "memory");
    MPU_CTRL = 0U;

    /* Region 0: AXI_SRAM (0x24000000, 512 KB) -> Write-Back, R/W-Allocate */
    MPU_RNR  = 0U;
    MPU_RBAR = 0x24000000UL;
    MPU_RASR = MPU_RASR_ENABLE | MPU_RASR_SIZE_512KB | MPU_RASR_AP_FULL |
               MPU_RASR_TEX_WB_RWA | MPU_RASR_XN;

    /* Region 1: D2_SRAM SRAM1+SRAM2 (0x30000000, 256 KB) -> Write-Back, R/W-Allocate */
    MPU_RNR  = 1U;
    MPU_RBAR = 0x30000000UL;
    MPU_RASR = MPU_RASR_ENABLE | MPU_RASR_SIZE_256KB | MPU_RASR_AP_FULL |
               MPU_RASR_TEX_WB_RWA | MPU_RASR_XN;

    /* Region 2 (higher priority): .d2_dma (0x30000000, 32 KB) -> Non-Cacheable */
    MPU_RNR  = 2U;
    MPU_RBAR = 0x30000000UL;
    MPU_RASR = MPU_RASR_ENABLE | MPU_RASR_SIZE_32KB | MPU_RASR_AP_FULL |
               MPU_RASR_TEX_NONCACHE | MPU_RASR_XN;

    MPU_CTRL = MPU_CTRL_ENABLE | MPU_CTRL_PRIVDEFENA;
    __asm__ volatile("dsb\nisb" ::: "memory");
}

static inline void scb_enable_icache(void) {
    if ((SCB_CCR & SCB_CCR_IC_Msk) != 0U) {
        return;
    }
    __asm__ volatile("dsb\nisb" ::: "memory");
    SCB_ICIALLU = 0U;
    __asm__ volatile("dsb\nisb" ::: "memory");
    SCB_CCR |= SCB_CCR_IC_Msk;
    __asm__ volatile("dsb\nisb" ::: "memory");
}

static inline void scb_enable_dcache(void) {
    if ((SCB_CCR & SCB_CCR_DC_Msk) != 0U) {
        return;
    }
    SCB_CSSELR = 0U; /* Select Level 1 Data Cache */
    __asm__ volatile("dsb" ::: "memory");

    uint32_t ccsidr = SCB_CCSIDR;
    uint32_t sets   = ((ccsidr >> 13) & 0x7FFFUL) + 1UL;
    uint32_t ways   = ((ccsidr >> 3)  & 0x3FFUL)  + 1UL;

    for (uint32_t set = 0U; set < sets; ++set) {
        for (uint32_t way = 0U; way < ways; ++way) {
            SCB_DCISW = (way << 30) | (set << 5);
        }
    }
    __asm__ volatile("dsb" ::: "memory");
    SCB_CCR |= SCB_CCR_DC_Msk;
    __asm__ volatile("dsb\nisb" ::: "memory");
}

static inline void scb_invalidate_dcache_by_addr(void *addr, size_t size) {
    if (size == 0U || (SCB_CCR & SCB_CCR_DC_Msk) == 0U) {
        return;
    }
    uintptr_t start = (uintptr_t)addr & ~(uintptr_t)(DCACHE_LINE_SIZE - 1U);
    uintptr_t end   = (uintptr_t)addr + size;
    __asm__ volatile("dsb" ::: "memory");
    for (uintptr_t p = start; p < end; p += DCACHE_LINE_SIZE) {
        SCB_DCIMVAC = (uint32_t)p;
    }
    __asm__ volatile("dsb\nisb" ::: "memory");
}

static inline void scb_clean_dcache_by_addr(const void *addr, size_t size) {
    if (size == 0U || (SCB_CCR & SCB_CCR_DC_Msk) == 0U) {
        return;
    }
    uintptr_t start = (uintptr_t)addr & ~(uintptr_t)(DCACHE_LINE_SIZE - 1U);
    uintptr_t end   = (uintptr_t)addr + size;
    __asm__ volatile("dsb" ::: "memory");
    for (uintptr_t p = start; p < end; p += DCACHE_LINE_SIZE) {
        SCB_DCCMVAC = (uint32_t)p;
    }
    __asm__ volatile("dsb\nisb" ::: "memory");
}

#endif /* MINORCV_CORTEX_M7_CACHE_H */
