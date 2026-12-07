#ifndef MINORCV_DWT_PERF_H
#define MINORCV_DWT_PERF_H

#include <stdint.h>

/* ============================================================================
 * Cortex-M7 DWT CYCCNT Precision Cycle Counter (0xE0001000 / 0xE000EDFC)
 *
 * Works identically on real STM32H743 silicon and Renode (stm32h7.repl mounts
 * Miscellaneous.DWT @ 0xE0001000 @ 480 MHz).
 * ============================================================================ */

#define COREDEBUG_DEMCR     (*(volatile uint32_t *)0xE000EDFCUL)
#define COREDEBUG_TRCENA    (1UL << 24)

#define DWT_CTRL            (*(volatile uint32_t *)0xE0001000UL)
#define DWT_CYCCNT          (*(volatile uint32_t *)0xE0001004UL)
#define DWT_LAR             (*(volatile uint32_t *)0xE0001FB0UL)
#define DWT_CTRL_CYCCNTENA  (1UL << 0)
#define DWT_LAR_UNLOCK_KEY  (0xC5ACCE55UL)

static inline void dwt_init(void) {
    /* Enable trace & debug blocks */
    COREDEBUG_DEMCR |= COREDEBUG_TRCENA;
#if !defined(TARGET_RENODE)
    /* Unlock DWT registers (required on Cortex-M7 r0p1/r1p1 silicon) */
    DWT_LAR = DWT_LAR_UNLOCK_KEY;
#endif
    /* Reset and start cycle counter */
    DWT_CYCCNT = 0U;
    DWT_CTRL |= DWT_CTRL_CYCCNTENA;
}

static inline uint32_t dwt_cycles(void) {
    return DWT_CYCCNT;
}

static inline uint32_t dwt_cycles_to_us(uint32_t cycles, uint32_t sysclk_hz) {
    uint32_t mhz = sysclk_hz / 1000000UL;
    return (mhz > 0U) ? (cycles / mhz) : 0U;
}

#endif /* MINORCV_DWT_PERF_H */
