#ifndef MINORCV_ARM_DSP_H
#define MINORCV_ARM_DSP_H

#include <stdint.h>

/* ============================================================================
 * Native Cortex-M7 (ARMv7E-M) SIMD / DSP Inline Assembly Intrinsics
 *
 * Self-contained (zero CMSIS-DSP dependency) and compiled directly into single
 * Thumb-2 DSP instructions under -mcpu=cortex-m7 -mthumb.
 * ============================================================================ */

#if defined(__ARM_FEATURE_DSP) || defined(__ARM_ARCH_7EM__)

/* Sum of 4 unsigned byte absolute differences: |a0-b0|+|a1-b1|+|a2-b2|+|a3-b3| */
static inline uint32_t arm_usad8(uint32_t a, uint32_t b) {
    uint32_t res;
    __asm__ volatile("usad8 %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
    return res;
}

/* Dual 16-bit signed multiply-accumulate: acc + a_lo*b_lo + a_hi*b_hi */
static inline int32_t arm_smlad(uint32_t a, uint32_t b, int32_t acc) {
    int32_t res;
    __asm__ volatile("smlad %0, %1, %2, %3" : "=r"(res) : "r"(a), "r"(b), "r"(acc));
    return res;
}

/* 4-way saturating unsigned byte addition */
static inline uint32_t arm_uqadd8(uint32_t a, uint32_t b) {
    uint32_t res;
    __asm__ volatile("uqadd8 %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
    return res;
}

/* 4-way parallel unsigned byte MAX using USUB8 + SEL (2 instructions / 4 pixels) */
static inline uint32_t arm_max4_u8(uint32_t a, uint32_t b) {
    uint32_t tmp, res;
    __asm__ volatile(
        "usub8 %0, %2, %3\n"
        "sel   %1, %2, %3\n"
        : "=&r"(tmp), "=r"(res)
        : "r"(a), "r"(b)
        : "cc"
    );
    return res;
}

/* 4-way parallel unsigned byte MIN using USUB8 + SEL (2 instructions / 4 pixels) */
static inline uint32_t arm_min4_u8(uint32_t a, uint32_t b) {
    uint32_t tmp, res;
    __asm__ volatile(
        "usub8 %0, %2, %3\n"
        "sel   %1, %3, %2\n"
        : "=&r"(tmp), "=r"(res)
        : "r"(a), "r"(b)
        : "cc"
    );
    return res;
}

/* 4-way parallel per-pixel |a[i] - b[i]| using USUB8 + SEL + USUB8 */
static inline uint32_t arm_absdiff4_u8(uint32_t a, uint32_t b) {
    uint32_t hi, lo, res;
    __asm__ volatile(
        "usub8 %0, %3, %4\n"
        "sel   %0, %3, %4\n"
        "sel   %1, %4, %3\n"
        "usub8 %2, %0, %1\n"
        : "=&r"(hi), "=&r"(lo), "=r"(res)
        : "r"(a), "r"(b)
        : "cc"
    );
    return res;
}

/* 4-way branchless compare-and-swap: (*a, *b) -> (min4(*a,*b), max4(*a,*b)) in 3 insns */
static inline void arm_sort2_4x_u8(uint32_t *a, uint32_t *b) {
    uint32_t va = *a;
    uint32_t vb = *b;
    uint32_t tmp, lo, hi;
    __asm__ volatile(
        "usub8 %0, %3, %4\n"
        "sel   %1, %4, %3\n"
        "sel   %2, %3, %4\n"
        : "=&r"(tmp), "=&r"(lo), "=r"(hi)
        : "r"(va), "r"(vb)
        : "cc"
    );
    *a = lo;
    *b = hi;
}

/* Unpack byte[0] and byte[2] into dual 16-bit unsigned lanes (1 cycle) */
static inline uint32_t arm_uxtb16(uint32_t a) {
    uint32_t res;
    __asm__ volatile("uxtb16 %0, %1" : "=r"(res) : "r"(a));
    return res;
}

/* Unpack byte[1] and byte[3] into dual 16-bit unsigned lanes (1 cycle) */
static inline uint32_t arm_uxtb16_ror8(uint32_t a) {
    uint32_t res;
    __asm__ volatile("uxtb16 %0, %1, ror #8" : "=r"(res) : "r"(a));
    return res;
}

/* Dual 16-bit signed parallel addition (1 cycle) */
static inline uint32_t arm_sadd16(uint32_t a, uint32_t b) {
    uint32_t res;
    __asm__ volatile("sadd16 %0, %1, %2" : "=r"(res) : "r"(a), "r"(b) : "cc");
    return res;
}

/* Dual 16-bit signed parallel subtraction (1 cycle) */
static inline uint32_t arm_ssub16(uint32_t a, uint32_t b) {
    uint32_t res;
    __asm__ volatile("ssub16 %0, %1, %2" : "=r"(res) : "r"(a), "r"(b) : "cc");
    return res;
}

/* Hardware D-Cache prefetch hint (zero-overhead on Renode, hides AXI latency on HW) */
static inline void arm_pld(const void *addr) {
    __asm__ volatile("pld [%0]" :: "r"(addr));
}

#else

/* Portable C fallback for host testing */
static inline uint32_t arm_usad8(uint32_t a, uint32_t b) {
    uint32_t sum = 0U;
    for (int i = 0; i < 4; ++i) {
        int32_t d = (int32_t)((a >> (i * 8)) & 0xFFU) - (int32_t)((b >> (i * 8)) & 0xFFU);
        sum += (uint32_t)(d < 0 ? -d : d);
    }
    return sum;
}

static inline uint32_t arm_max4_u8(uint32_t a, uint32_t b) {
    uint32_t res = 0U;
    for (int i = 0; i < 4; ++i) {
        uint32_t va = (a >> (i * 8)) & 0xFFU;
        uint32_t vb = (b >> (i * 8)) & 0xFFU;
        res |= ((va >= vb) ? va : vb) << (i * 8);
    }
    return res;
}

static inline uint32_t arm_min4_u8(uint32_t a, uint32_t b) {
    uint32_t res = 0U;
    for (int i = 0; i < 4; ++i) {
        uint32_t va = (a >> (i * 8)) & 0xFFU;
        uint32_t vb = (b >> (i * 8)) & 0xFFU;
        res |= ((va <= vb) ? va : vb) << (i * 8);
    }
    return res;
}

static inline uint32_t arm_absdiff4_u8(uint32_t a, uint32_t b) {
    uint32_t res = 0U;
    for (int i = 0; i < 4; ++i) {
        int32_t d = (int32_t)((a >> (i * 8)) & 0xFFU) - (int32_t)((b >> (i * 8)) & 0xFFU);
        res |= (uint32_t)(d < 0 ? -d : d) << (i * 8);
    }
    return res;
}

static inline void arm_sort2_4x_u8(uint32_t *a, uint32_t *b) {
    uint32_t lo = arm_min4_u8(*a, *b);
    uint32_t hi = arm_max4_u8(*a, *b);
    *a = lo;
    *b = hi;
}

static inline uint32_t arm_uxtb16(uint32_t a) {
    return (a & 0x00FF00FFUL);
}

static inline uint32_t arm_uxtb16_ror8(uint32_t a) {
    return ((a >> 8) & 0x00FF00FFUL);
}

static inline uint32_t arm_sadd16(uint32_t a, uint32_t b) {
    int16_t lo = (int16_t)((int16_t)(a & 0xFFFFU) + (int16_t)(b & 0xFFFFU));
    int16_t hi = (int16_t)((int16_t)(a >> 16) + (int16_t)(b >> 16));
    return ((uint32_t)(uint16_t)lo) | ((uint32_t)(uint16_t)hi << 16);
}

static inline uint32_t arm_ssub16(uint32_t a, uint32_t b) {
    int16_t lo = (int16_t)((int16_t)(a & 0xFFFFU) - (int16_t)(b & 0xFFFFU));
    int16_t hi = (int16_t)((int16_t)(a >> 16) - (int16_t)(b >> 16));
    return ((uint32_t)(uint16_t)lo) | ((uint32_t)(uint16_t)hi << 16);
}

static inline void arm_pld(const void *addr) {
    (void)addr;
}

#endif

/* Hardware count-trailing-zeros (RBIT + CLZ = 2 cycles on Cortex-M7) */
static inline uint32_t arm_ctz32(uint32_t x) {
    return (uint32_t)__builtin_ctz(x);
}

/* Safe unaligned 32-bit load/store (single-cycle LDR/STR on Cortex-M7) */
static inline uint32_t load_u32_unaligned(const void *ptr) {
    uint32_t v;
    __builtin_memcpy(&v, ptr, sizeof(v));
    return v;
}

static inline void store_u32_unaligned(void *ptr, uint32_t v) {
    __builtin_memcpy(ptr, &v, sizeof(v));
}

#endif /* MINORCV_ARM_DSP_H */
