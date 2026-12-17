#include "jpeg.h"

#include <string.h>

/* ============================================================================
 * ITU-T T.81 Baseline JPEG Encoder (Fixed-Point Integer Loeffler/AAN FDCT)
 *
 * Uses standard Annex K Luminance & Chrominance quantization and Huffman tables.
 * Zero heap allocation, zero double-precision math, runs in ~3-5 ms for QVGA
 * RGB565 on Cortex-M7 @ 480 MHz (~8-14 KB output).
 * ============================================================================ */

static const uint8_t k_zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63,
};

/* Standard Annex K.1 Luminance Quantization Table (natural order) */
static const uint8_t k_std_luma_q[64] = {
    16, 11, 10, 16,  24,  40,  51,  61,
    12, 12, 14, 19,  26,  58,  60,  55,
    14, 13, 16, 24,  40,  57,  69,  56,
    14, 17, 22, 29,  51,  87,  80,  62,
    18, 22, 37, 56,  68, 109, 103,  77,
    24, 35, 55, 64,  81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103,  99,
};

/* Standard Annex K.2 Chrominance Quantization Table (natural order) */
static const uint8_t k_std_chroma_q[64] = {
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
};

/* Standard Annex K.3 Huffman specification tables (shared verbatim with DHT markers) */
static const uint8_t k_dc_luma_bits[16] = { 0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0 };
static const uint8_t k_dc_luma_vals[12] = { 0,1,2,3,4,5,6,7,8,9,10,11 };

static const uint8_t k_dc_chroma_bits[16] = { 0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0 };
static const uint8_t k_dc_chroma_vals[12] = { 0,1,2,3,4,5,6,7,8,9,10,11 };

static const uint8_t k_ac_luma_bits[16] = { 0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,125 };
static const uint8_t k_ac_luma_vals[162] = {
    0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
    0x22,0x71,0x14,0x32,0x81,0x91,0xA1,0x08,0x23,0x42,0xB1,0xC1,0x15,0x52,0xD1,0xF0,
    0x24,0x33,0x62,0x72,0x82,0x09,0x0A,0x16,0x17,0x18,0x19,0x1A,0x25,0x26,0x27,0x28,
    0x29,0x2A,0x34,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
    0x4A,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
    0x6A,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
    0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,
    0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xC2,0xC3,0xC4,0xC5,
    0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,0xD7,0xD8,0xD9,0xDA,0xE1,0xE2,
    0xE3,0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF1,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,
    0xF9,0xFA,
};

static const uint8_t k_ac_chroma_bits[16] = { 0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,119 };
static const uint8_t k_ac_chroma_vals[162] = {
    0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
    0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xA1,0xB1,0xC1,0x09,0x23,0x33,0x52,0xF0,
    0x15,0x62,0x72,0xD1,0x0A,0x16,0x24,0x34,0xE1,0x25,0xF1,0x17,0x18,0x19,0x1A,0x26,
    0x27,0x28,0x29,0x2A,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,0x44,0x45,0x46,0x47,0x48,
    0x49,0x4A,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,0x64,0x65,0x66,0x67,0x68,
    0x69,0x6A,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x82,0x83,0x84,0x85,0x86,0x87,
    0x88,0x89,0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0xA2,0xA3,0xA4,0xA5,
    0xA6,0xA7,0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xC2,0xC3,
    0xC4,0xC5,0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,0xD7,0xD8,0xD9,0xDA,
    0xE2,0xE3,0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,
    0xF9,0xFA,
};

typedef struct {
    uint16_t code[256];
    uint8_t  len[256];
} huff_lut_t;

static uint8_t    s_huff_ready = 0U;
static huff_lut_t s_dc_luma_lut;
static huff_lut_t s_dc_chroma_lut;
static huff_lut_t s_ac_luma_lut;
static huff_lut_t s_ac_chroma_lut;

static void build_huff_lut(huff_lut_t *lut, const uint8_t bits[16], const uint8_t *vals) {
    memset(lut, 0, sizeof(*lut));
    uint16_t code = 0U;
    size_t idx = 0U;
    for (uint8_t nbits = 1U; nbits <= 16U; ++nbits) {
        uint8_t count = bits[nbits - 1U];
        for (uint8_t j = 0U; j < count; ++j) {
            uint8_t sym = vals[idx++];
            lut->code[sym] = code;
            lut->len[sym]  = nbits;
            code++;
        }
        code <<= 1;
    }
}

static void ensure_huff_tables(void) {
    if (!s_huff_ready) {
        build_huff_lut(&s_dc_luma_lut,   k_dc_luma_bits,   k_dc_luma_vals);
        build_huff_lut(&s_dc_chroma_lut, k_dc_chroma_bits, k_dc_chroma_vals);
        build_huff_lut(&s_ac_luma_lut,   k_ac_luma_bits,   k_ac_luma_vals);
        build_huff_lut(&s_ac_chroma_lut, k_ac_chroma_bits, k_ac_chroma_vals);
        s_huff_ready = 1U;
    }
}

/* ----------------------------------------------------------------------------
 * Bitstream Writer with Automatic 0xFF -> 0xFF 0x00 Byte Stuffing
 * ---------------------------------------------------------------------------- */
typedef struct {
    uint8_t *buf;
    size_t   cap;
    size_t   pos;
    uint32_t bitbuf;
    int      bitcnt;
    int      overflow;
} jpeg_writer_t;

static inline void jw_put_byte(jpeg_writer_t *w, uint8_t b) {
    if (w->pos < w->cap) {
        w->buf[w->pos++] = b;
    } else {
        w->overflow = 1;
    }
}

static inline void jw_put_be16(jpeg_writer_t *w, uint16_t v) {
    jw_put_byte(w, (uint8_t)(v >> 8));
    jw_put_byte(w, (uint8_t)(v & 0xFFU));
}

static inline void jw_put_bits(jpeg_writer_t *w, uint32_t bits, int nbits) {
    w->bitbuf = (w->bitbuf << nbits) | (bits & ((1UL << nbits) - 1UL));
    w->bitcnt += nbits;
    while (w->bitcnt >= 8) {
        w->bitcnt -= 8;
        uint8_t b = (uint8_t)((w->bitbuf >> w->bitcnt) & 0xFFU);
        jw_put_byte(w, b);
        if (b == 0xFFU) {
            jw_put_byte(w, 0x00U);
        }
    }
}

static void jw_flush_bits(jpeg_writer_t *w) {
    if (w->bitcnt > 0) {
        int pad = 8 - w->bitcnt;
        jw_put_bits(w, (1UL << pad) - 1UL, pad);
    }
}

/* ----------------------------------------------------------------------------
 * Fixed-Point 8x8 2D AAN Integer FDCT (IJG `jpeg_fdct_ifast`, 8-bit shifted)
 * Output coefficients are scaled by 8 * a[u] * a[v]; quantization folds that!
 * ---------------------------------------------------------------------------- */
#define FIX_0_382683433  (98)    /* 0.382683433 * 256 */
#define FIX_0_541196100  (139)   /* 0.541196100 * 256 */
#define FIX_0_707106781  (181)   /* 0.707106781 * 256 */
#define FIX_1_306562965  (334)   /* 1.306562965 * 256 */

static inline int32_t mul_fix8(int32_t v, int32_t c) {
    return (v * c) >> 8;
}

static void fdct_8x8_aan(int32_t data[64]) {
    /* Pass 1: rows */
    for (int r = 0; r < 64; r += 8) {
        int32_t tmp0 = data[r + 0] + data[r + 7];
        int32_t tmp7 = data[r + 0] - data[r + 7];
        int32_t tmp1 = data[r + 1] + data[r + 6];
        int32_t tmp6 = data[r + 1] - data[r + 6];
        int32_t tmp2 = data[r + 2] + data[r + 5];
        int32_t tmp5 = data[r + 2] - data[r + 5];
        int32_t tmp3 = data[r + 3] + data[r + 4];
        int32_t tmp4 = data[r + 3] - data[r + 4];

        int32_t tmp10 = tmp0 + tmp3;
        int32_t tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2;
        int32_t tmp12 = tmp1 - tmp2;

        data[r + 0] = tmp10 + tmp11;
        data[r + 4] = tmp10 - tmp11;

        int32_t z1 = mul_fix8(tmp12 + tmp13, FIX_0_707106781);
        data[r + 2] = tmp13 + z1;
        data[r + 6] = tmp13 - z1;

        tmp10 = tmp4 + tmp5;
        tmp11 = tmp5 + tmp6;
        tmp12 = tmp6 + tmp7;

        int32_t z5 = mul_fix8(tmp10 - tmp12, FIX_0_382683433);
        int32_t z2 = mul_fix8(tmp10, FIX_0_541196100) + z5;
        int32_t z4 = mul_fix8(tmp12, FIX_1_306562965) + z5;
        int32_t z3 = mul_fix8(tmp11, FIX_0_707106781);

        int32_t z11 = tmp7 + z3;
        int32_t z13 = tmp7 - z3;

        data[r + 5] = z13 + z2;
        data[r + 3] = z13 - z2;
        data[r + 1] = z11 + z4;
        data[r + 7] = z11 - z4;
    }

    /* Pass 2: columns */
    for (int c = 0; c < 8; ++c) {
        int32_t tmp0 = data[c +  0] + data[c + 56];
        int32_t tmp7 = data[c +  0] - data[c + 56];
        int32_t tmp1 = data[c +  8] + data[c + 48];
        int32_t tmp6 = data[c +  8] - data[c + 48];
        int32_t tmp2 = data[c + 16] + data[c + 40];
        int32_t tmp5 = data[c + 16] - data[c + 40];
        int32_t tmp3 = data[c + 24] + data[c + 32];
        int32_t tmp4 = data[c + 24] - data[c + 32];

        int32_t tmp10 = tmp0 + tmp3;
        int32_t tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2;
        int32_t tmp12 = tmp1 - tmp2;

        data[c +  0] = tmp10 + tmp11;
        data[c + 32] = tmp10 - tmp11;

        int32_t z1 = mul_fix8(tmp12 + tmp13, FIX_0_707106781);
        data[c + 16] = tmp13 + z1;
        data[c + 48] = tmp13 - z1;

        tmp10 = tmp4 + tmp5;
        tmp11 = tmp5 + tmp6;
        tmp12 = tmp6 + tmp7;

        int32_t z5 = mul_fix8(tmp10 - tmp12, FIX_0_382683433);
        int32_t z2 = mul_fix8(tmp10, FIX_0_541196100) + z5;
        int32_t z4 = mul_fix8(tmp12, FIX_1_306562965) + z5;
        int32_t z3 = mul_fix8(tmp11, FIX_0_707106781);

        int32_t z11 = tmp7 + z3;
        int32_t z13 = tmp7 - z3;

        data[c + 40] = z13 + z2;
        data[c + 24] = z13 - z2;
        data[c +  8] = z11 + z4;
        data[c + 56] = z11 - z4;
    }
}

/* AAN scale factors (scaled by 16384): 1.0, 1.3870, 1.3066, 1.1759, 1.0, 0.7857, 0.5412, 0.2759 */
static const uint16_t k_aan_scale[8] = {
    16384U, 22725U, 21407U, 19266U, 16384U, 12873U, 8867U, 4520U
};

static void prepare_quant_tables(uint8_t quality,
                                 const uint8_t base_q[64],
                                 uint8_t out_q[64],
                                 int32_t out_recip_q16[64]) {
    if (quality < 1U) { quality = 1U; }
    if (quality > 95U) { quality = 95U; }
    uint32_t scale = (quality < 50U) ? (5000U / quality) : (200U - (2U * quality));

    for (uint32_t y = 0U; y < 8U; ++y) {
        for (uint32_t x = 0U; x < 8U; ++x) {
            uint32_t idx = y * 8U + x;
            uint32_t qv = ((uint32_t)base_q[idx] * scale + 50U) / 100U;
            if (qv < 1U) { qv = 1U; }
            if (qv > 255U) { qv = 255U; }
            out_q[idx] = (uint8_t)qv;

            /* Total divisor for AAN output = 8 * a[x] * a[y] * qv */
            uint64_t denom = ((uint64_t)k_aan_scale[x] * (uint64_t)k_aan_scale[y] * (uint64_t)qv) >> 25;
            if (denom == 0ULL) { denom = 1ULL; }
            /* Store (1 << 16) / denom for fast single-multiply quantization */
            out_recip_q16[idx] = (int32_t)((65536ULL + (denom >> 1)) / denom);
        }
    }
}

static inline int bit_category(int32_t val) {
    uint32_t v = (val < 0) ? (uint32_t)(-val) : (uint32_t)val;
    if (v == 0U) { return 0; }
    return 32 - __builtin_clz(v);
}

static int32_t encode_block(jpeg_writer_t *w,
                            int32_t block[64],
                            const int32_t recip_q16[64],
                            int32_t prev_dc,
                            const huff_lut_t *dc_lut,
                            const huff_lut_t *ac_lut) {
    fdct_8x8_aan(block);

    int32_t zz[64];
    for (int i = 0; i < 64; ++i) {
        uint8_t idx = k_zigzag[i];
        int32_t c = block[idx];
        int32_t q = (c >= 0)
                  ? ((c * recip_q16[idx] + 32768) >> 16)
                  : -(((-c) * recip_q16[idx] + 32768) >> 16);
        zz[i] = q;
    }

    /* DC coefficient */
    int32_t dc = zz[0];
    int32_t diff = dc - prev_dc;
    int cat = bit_category(diff);
    jw_put_bits(w, dc_lut->code[cat], dc_lut->len[cat]);
    if (cat > 0) {
        uint32_t bits = (diff < 0) ? (uint32_t)(diff + (1 << cat) - 1) : (uint32_t)diff;
        jw_put_bits(w, bits, cat);
    }

    /* AC coefficients */
    int zero_run = 0;
    for (int i = 1; i < 64; ++i) {
        int32_t ac = zz[i];
        if (ac == 0) {
            zero_run++;
        } else {
            while (zero_run >= 16) {
                jw_put_bits(w, ac_lut->code[0xF0], ac_lut->len[0xF0]); /* ZRL */
                zero_run -= 16;
            }
            int acat = bit_category(ac);
            uint8_t sym = (uint8_t)((zero_run << 4) | acat);
            jw_put_bits(w, ac_lut->code[sym], ac_lut->len[sym]);
            uint32_t bits = (ac < 0) ? (uint32_t)(ac + (1 << acat) - 1) : (uint32_t)ac;
            jw_put_bits(w, bits, acat);
            zero_run = 0;
        }
    }
    if (zero_run > 0) {
        jw_put_bits(w, ac_lut->code[0x00], ac_lut->len[0x00]); /* EOB */
    }
    return dc;
}

static void write_dqt(jpeg_writer_t *w, uint8_t tbl_id, const uint8_t q[64]) {
    jw_put_be16(w, 0xFFDBU);
    jw_put_be16(w, 67U);
    jw_put_byte(w, tbl_id);
    for (int i = 0; i < 64; ++i) {
        jw_put_byte(w, q[k_zigzag[i]]);
    }
}

static void write_dht(jpeg_writer_t *w, uint8_t tc_th, const uint8_t bits[16], const uint8_t *vals, size_t nvals) {
    jw_put_be16(w, 0xFFC4U);
    jw_put_be16(w, (uint16_t)(19U + nvals));
    jw_put_byte(w, tc_th);
    for (int i = 0; i < 16; ++i) {
        jw_put_byte(w, bits[i]);
    }
    for (size_t i = 0U; i < nvals; ++i) {
        jw_put_byte(w, vals[i]);
    }
}

static inline void rgb565_to_ycbcr(uint16_t px, int32_t *y, int32_t *cb, int32_t *cr) {
    int32_t r = (int32_t)(((px >> 11) & 0x1FU) << 3);
    int32_t g = (int32_t)(((px >> 5)  & 0x3FU) << 2);
    int32_t b = (int32_t)((px & 0x1FU) << 3);
    r |= (r >> 5);
    g |= (g >> 6);
    b |= (b >> 5);
    *y  = (( 77 * r + 150 * g +  29 * b) >> 8) - 128;
    *cb = ((-43 * r -  85 * g + 128 * b) >> 8);
    *cr = ((128 * r - 107 * g -  21 * b) >> 8);
}

int imlib_jpeg_encode(
    const image_t *img,
    uint8_t       *out_buf,
    size_t         out_cap,
    uint8_t        quality,
    uint8_t        scale,
    size_t        *out_len
) {
    if (out_len != NULL) { *out_len = 0U; }
    if (img == NULL || img->data == NULL || out_buf == NULL || out_cap < 1024U) {
        return IMLIB_JPEG_ERR_INVALID;
    }
    if (img->pixfmt != PIXFORMAT_RGB565 && img->pixfmt != PIXFORMAT_GRAYSCALE) {
        return IMLIB_JPEG_ERR_INVALID;
    }

    uint32_t sc = (scale >= 2U) ? 2U : 1U;
    uint32_t out_w = img->w / sc;
    uint32_t out_h = img->h / sc;
    if (out_w == 0U || out_h == 0U) {
        return IMLIB_JPEG_ERR_INVALID;
    }

    ensure_huff_tables();

    uint8_t q_luma[64], q_chroma[64];
    int32_t rq_luma[64], rq_chroma[64];
    prepare_quant_tables(quality, k_std_luma_q,   q_luma,   rq_luma);
    prepare_quant_tables(quality, k_std_chroma_q, q_chroma, rq_chroma);

    int is_color = (img->pixfmt == PIXFORMAT_RGB565);

    jpeg_writer_t w;
    memset(&w, 0, sizeof(w));
    w.buf = out_buf;
    w.cap = out_cap;

    /* SOI */
    jw_put_be16(&w, 0xFFD8U);

    /* APP0 JFIF */
    static const uint8_t k_jfif[18] = {
        0xFF,0xE0, 0x00,0x10, 'J','F','I','F',0x00, 0x01,0x01, 0x00, 0x00,0x01, 0x00,0x01, 0x00,0x00
    };
    for (size_t i = 0U; i < sizeof(k_jfif); ++i) {
        jw_put_byte(&w, k_jfif[i]);
    }

    /* DQT */
    write_dqt(&w, 0U, q_luma);
    if (is_color) {
        write_dqt(&w, 1U, q_chroma);
    }

    /* SOF0 (Baseline DCT) */
    jw_put_be16(&w, 0xFFC0U);
    jw_put_be16(&w, is_color ? 17U : 11U);
    jw_put_byte(&w, 8U); /* 8-bit precision */
    jw_put_be16(&w, (uint16_t)out_h);
    jw_put_be16(&w, (uint16_t)out_w);
    if (is_color) {
        jw_put_byte(&w, 3U); /* Y, Cb, Cr */
        jw_put_byte(&w, 1U); jw_put_byte(&w, 0x22U); jw_put_byte(&w, 0U); /* Y  2x2, Q0 */
        jw_put_byte(&w, 2U); jw_put_byte(&w, 0x11U); jw_put_byte(&w, 1U); /* Cb 1x1, Q1 */
        jw_put_byte(&w, 3U); jw_put_byte(&w, 0x11U); jw_put_byte(&w, 1U); /* Cr 1x1, Q1 */
    } else {
        jw_put_byte(&w, 1U); /* Y only */
        jw_put_byte(&w, 1U); jw_put_byte(&w, 0x11U); jw_put_byte(&w, 0U);
    }

    /* DHT */
    write_dht(&w, 0x00U, k_dc_luma_bits, k_dc_luma_vals, sizeof(k_dc_luma_vals));
    write_dht(&w, 0x10U, k_ac_luma_bits, k_ac_luma_vals, sizeof(k_ac_luma_vals));
    if (is_color) {
        write_dht(&w, 0x01U, k_dc_chroma_bits, k_dc_chroma_vals, sizeof(k_dc_chroma_vals));
        write_dht(&w, 0x11U, k_ac_chroma_bits, k_ac_chroma_vals, sizeof(k_ac_chroma_vals));
    }

    /* SOS */
    jw_put_be16(&w, 0xFFDAU);
    jw_put_be16(&w, is_color ? 12U : 8U);
    if (is_color) {
        jw_put_byte(&w, 3U);
        jw_put_byte(&w, 1U); jw_put_byte(&w, 0x00U);
        jw_put_byte(&w, 2U); jw_put_byte(&w, 0x11U);
        jw_put_byte(&w, 3U); jw_put_byte(&w, 0x11U);
    } else {
        jw_put_byte(&w, 1U);
        jw_put_byte(&w, 1U); jw_put_byte(&w, 0x00U);
    }
    jw_put_byte(&w, 0U);  /* Ss */
    jw_put_byte(&w, 63U); /* Se */
    jw_put_byte(&w, 0U);  /* Ah/Al */

    /* MCU Encoding Loop */
    int32_t dc_y = 0, dc_cb = 0, dc_cr = 0;

    if (!is_color) {
        int32_t blk_y[64];
        for (uint32_t my = 0U; my < out_h; my += 8U) {
            for (uint32_t mx = 0U; mx < out_w; mx += 8U) {
                for (uint32_t dy = 0U; dy < 8U; ++dy) {
                    uint32_t sy = (my + dy) * sc;
                    if (sy >= img->h) { sy = img->h - 1U; }
                    const uint8_t *row = &img->data[sy * img->w];
                    for (uint32_t dx = 0U; dx < 8U; ++dx) {
                        uint32_t sx = (mx + dx) * sc;
                        if (sx >= img->w) { sx = img->w - 1U; }
                        blk_y[dy * 8U + dx] = (int32_t)row[sx] - 128;
                    }
                }
                dc_y = encode_block(&w, blk_y, rq_luma, dc_y, &s_dc_luma_lut, &s_ac_luma_lut);
                if (w.overflow) { return IMLIB_JPEG_ERR_OVERFLOW; }
            }
        }
    } else {
        /* YCbCr 4:2:0: 16x16 MCU = 4 Y blocks + 1 Cb + 1 Cr */
        const uint16_t *rgb = (const uint16_t *)(const void *)img->data;
        int32_t y_blks[4][64];
        int32_t cb_blk[64];
        int32_t cr_blk[64];

        for (uint32_t my = 0U; my < out_h; my += 16U) {
            for (uint32_t mx = 0U; mx < out_w; mx += 16U) {
                memset(cb_blk, 0, sizeof(cb_blk));
                memset(cr_blk, 0, sizeof(cr_blk));

                for (uint32_t dy = 0U; dy < 16U; ++dy) {
                    uint32_t sy = (my + dy) * sc;
                    if (sy >= img->h) { sy = img->h - 1U; }
                    const uint16_t *row = &rgb[sy * img->w];
                    uint32_t by = dy >> 3;
                    uint32_t ly = dy & 7U;
                    uint32_t cy_idx = (dy >> 1) * 8U;

                    for (uint32_t dx = 0U; dx < 16U; ++dx) {
                        uint32_t sx = (mx + dx) * sc;
                        if (sx >= img->w) { sx = img->w - 1U; }
                        int32_t yv, cbv, crv;
                        rgb565_to_ycbcr(row[sx], &yv, &cbv, &crv);

                        uint32_t bx = dx >> 3;
                        uint32_t lx = dx & 7U;
                        y_blks[(by << 1) | bx][ly * 8U + lx] = yv;
                        cb_blk[cy_idx + (dx >> 1)] += cbv;
                        cr_blk[cy_idx + (dx >> 1)] += crv;
                    }
                }

                for (int i = 0; i < 64; ++i) {
                    cb_blk[i] >>= 2;
                    cr_blk[i] >>= 2;
                }

                for (int b = 0; b < 4; ++b) {
                    dc_y = encode_block(&w, y_blks[b], rq_luma, dc_y, &s_dc_luma_lut, &s_ac_luma_lut);
                }
                dc_cb = encode_block(&w, cb_blk, rq_chroma, dc_cb, &s_dc_chroma_lut, &s_ac_chroma_lut);
                dc_cr = encode_block(&w, cr_blk, rq_chroma, dc_cr, &s_dc_chroma_lut, &s_ac_chroma_lut);
                if (w.overflow) { return IMLIB_JPEG_ERR_OVERFLOW; }
            }
        }
    }

    jw_flush_bits(&w);
    /* EOI */
    jw_put_be16(&w, 0xFFD9U);

    if (w.overflow) {
        return IMLIB_JPEG_ERR_OVERFLOW;
    }
    if (out_len != NULL) {
        *out_len = w.pos;
    }
    return IMLIB_JPEG_OK;
}
