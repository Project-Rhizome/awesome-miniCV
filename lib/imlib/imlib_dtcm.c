#include "imlib_dtcm.h"
#include "arm_dsp.h"
#include "mem_layout.h"

#include <string.h>

/* ============================================================================
 * Zero-Wait-State DTCM LUT & Scratch Arena Implementation
 * ============================================================================ */

MEM_SECTION_DTCM_HOT __attribute__((aligned(32))) uint8_t g_imlib_rgb565_lut[65536];
MEM_SECTION_DTCM_HOT __attribute__((aligned(32))) uint8_t g_imlib_gray_lut[256];
MEM_SECTION_DTCM_HOT __attribute__((aligned(32))) uint8_t g_imlib_dtcm_scratch[IMLIB_DTCM_SCRATCH_BYTES];

/* Memoization state (kept in DTCM .bss, zero-initialized at boot) */
static uint8_t           s_rgb_cache_valid = 0U;
static size_t            s_rgb_cache_n     = 0U;
static imlib_threshold_t s_rgb_cache_th[IMLIB_DIRECT_MAX_THRESH];

static uint8_t           s_gray_cache_valid = 0U;
static size_t            s_gray_cache_n     = 0U;
static imlib_threshold_t s_gray_cache_th[IMLIB_DIRECT_MAX_THRESH];

void imlib_lut_cache_invalidate(void) {
    s_rgb_cache_valid  = 0U;
    s_gray_cache_valid = 0U;
}

MEM_SECTION_ITCM const uint8_t *imlib_prepare_rgb565_lut8(const imlib_threshold_t *th, size_t n) {
    if (n > IMLIB_DIRECT_MAX_THRESH) {
        n = IMLIB_DIRECT_MAX_THRESH;
    }

    if (s_rgb_cache_valid &&
        s_rgb_cache_n == n &&
        memcmp(s_rgb_cache_th, th, n * sizeof(imlib_threshold_t)) == 0) {
        return g_imlib_rgb565_lut;
    }

    uint8_t r_lut[32];
    uint8_t g_lut[64];
    uint8_t b_lut[32];
    memset(r_lut, 0, sizeof(r_lut));
    memset(g_lut, 0, sizeof(g_lut));
    memset(b_lut, 0, sizeof(b_lut));

    for (size_t t = 0U; t < n; ++t) {
        const uint8_t bit = (uint8_t)(1U << t);
        for (uint32_t r5 = 0U; r5 < 32U; ++r5) {
            uint8_t r8 = (uint8_t)((r5 << 3) | (r5 >> 2));
            if (r8 >= th[t].min0 && r8 <= th[t].max0) { r_lut[r5] |= bit; }
        }
        for (uint32_t g6 = 0U; g6 < 64U; ++g6) {
            uint8_t g8 = (uint8_t)((g6 << 2) | (g6 >> 4));
            if (g8 >= th[t].min1 && g8 <= th[t].max1) { g_lut[g6] |= bit; }
        }
        for (uint32_t b5 = 0U; b5 < 32U; ++b5) {
            uint8_t b8 = (uint8_t)((b5 << 3) | (b5 >> 2));
            if (b8 >= th[t].min2 && b8 <= th[t].max2) { b_lut[b5] |= bit; }
        }
    }

    /* Fast sparse fill: clear 64 KB with 32-bit stores, then write ONLY active (r5, g6) slices */
    memset(g_imlib_rgb565_lut, 0, sizeof(g_imlib_rgb565_lut));

    /* Pre-pack b_lut[32] as 8 x uint32_t words for 4-byte-at-a-time AND fill */
    uint32_t b_words[8];
    for (uint32_t i = 0U; i < 8U; ++i) {
        b_words[i] = load_u32_unaligned(&b_lut[i * 4U]);
    }

    for (uint32_t r5 = 0U; r5 < 32U; ++r5) {
        uint8_t rm = r_lut[r5];
        if (rm == 0U) {
            continue;
        }
        uint32_t r_base = r5 << 11;
        for (uint32_t g6 = 0U; g6 < 64U; ++g6) {
            uint8_t rgm = (uint8_t)(rm & g_lut[g6]);
            if (rgm == 0U) {
                continue;
            }
            uint32_t rg_rep = (uint32_t)rgm * 0x01010101UL;
            uint32_t *dst32 = (uint32_t *)(void *)&g_imlib_rgb565_lut[r_base | (g6 << 5)];
            dst32[0] = rg_rep & b_words[0];
            dst32[1] = rg_rep & b_words[1];
            dst32[2] = rg_rep & b_words[2];
            dst32[3] = rg_rep & b_words[3];
            dst32[4] = rg_rep & b_words[4];
            dst32[5] = rg_rep & b_words[5];
            dst32[6] = rg_rep & b_words[6];
            dst32[7] = rg_rep & b_words[7];
        }
    }

    memcpy(s_rgb_cache_th, th, n * sizeof(imlib_threshold_t));
    s_rgb_cache_n     = n;
    s_rgb_cache_valid = 1U;
    return g_imlib_rgb565_lut;
}

MEM_SECTION_ITCM const uint8_t *imlib_prepare_gray_lut8(const imlib_threshold_t *th, size_t n) {
    if (n > IMLIB_DIRECT_MAX_THRESH) {
        n = IMLIB_DIRECT_MAX_THRESH;
    }

    if (s_gray_cache_valid &&
        s_gray_cache_n == n &&
        memcmp(s_gray_cache_th, th, n * sizeof(imlib_threshold_t)) == 0) {
        return g_imlib_gray_lut;
    }

    memset(g_imlib_gray_lut, 0, sizeof(g_imlib_gray_lut));
    for (size_t t = 0U; t < n; ++t) {
        const uint8_t bit = (uint8_t)(1U << t);
        for (uint32_t v = th[t].min0; v <= th[t].max0; ++v) {
            g_imlib_gray_lut[v] |= bit;
        }
    }

    memcpy(s_gray_cache_th, th, n * sizeof(imlib_threshold_t));
    s_gray_cache_n     = n;
    s_gray_cache_valid = 1U;
    return g_imlib_gray_lut;
}
