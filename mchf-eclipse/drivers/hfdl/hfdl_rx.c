/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   HFDL receiver for the mcHF modern UI - see hfdl_rx.h.                         **
 **   Reference: dumphfdl (Tomasz Lemiech, GPL-3.0) and liquid-dsp conventions     **
 **   (modem mapping, bsequence, msequence, eqlms). The DSP chain is reimplemented **
 **   here from scratch without liquid-dsp (no dynamic allocation, fixed-size      **
 **   state in the shared FT8 scratch buffer): 12 kHz USB audio -> mix 1440 Hz ->  **
 **   channel lowpass -> resample to 5400 Hz (3 samples/symbol) -> AGC -> matched  **
 **   filter (19 taps) -> Gardner symbol timing -> Costas loop -> 15 tap LMS       **
 **   equalizer -> BPSK/PSK4/PSK8 demod -> framer (A1/A2/M1 preamble, 9 training   **
 **   sequences, 30 data symbols + 15 training symbols per data frame, single or   **
 **   double slot) -> descrambler (LFSR 0x4001) -> soft bits -> deinterleaver ->   **
 **   streaming Viterbi K=7 r=1/2 (polys 0x6d/0x4f) -> CRC-16 FCS -> SPDU squitter **
 **   / MPDU -> LPDU -> HFNPDU (performance data: flight id, lat/lon, UTC time).   **
 ************************************************************************************/

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "hfdl_rx.h"

/* shared FT8 scratch buffer (37.5 kB, available while FT8 is not running) */
extern uint8_t* Ft8_ScratchBuffer(uint32_t* size);

#define HFDL_PI          3.14159265358979f
#define HFDL_SYM_RATE    1800.0f
#define HFDL_FS_IN       12000.0f
#define HFDL_FS_BB       5400.0f            /* 3 samples per symbol */
#define HFDL_NCO_HZ      1440.0f            /* signal centre in the SSB audio */
#define HFDL_SPB         3.0f               /* samples per symbol at 5400 Hz */
#define LP_TAPS          41
#define MF_TAPS          19
#define EQ_TAPS          15
#define YRING            32
#define AUD_RING_N       2048
#define T_LEN            15
#define A_LEN            127
#define M1_LEN           127
#define M2_LEN           15
#define DATA_FRAME_LEN   30
#define SEG_SINGLE       72
#define SEG_DOUBLE       168
#define FRAME_MAX_SYMB   (SEG_DOUBLE * (DATA_FRAME_LEN + T_LEN))
#define PDU_BUF_MAX      1024
#define VIT_W            64
#define VIT_RING         96
#define RING_MASK_Y      (YRING - 1)

/* ---------------------------------------------------------------- tables */
static const float hfdl_lp_taps[LP_TAPS] = {
    0.000000f, 0.001012f, 0.001809f, 0.001719f, 0.000000f, -0.003215f, -0.006116f, -0.005720f,
    0.000000f, 0.009555f, 0.017149f, 0.015269f, 0.000000f, -0.024023f, -0.042893f, -0.038861f,
    0.000000f, 0.071101f, 0.155213f, 0.223289f, 0.249424f, 0.223289f, 0.155213f, 0.071101f,
    0.000000f, -0.038861f, -0.042893f, -0.024023f, 0.000000f, 0.015269f, 0.017149f, 0.009555f,
    0.000000f, -0.005720f, -0.006116f, -0.003215f, 0.000000f, 0.001719f, 0.001809f, 0.001012f,
    0.000000f
};
static const float hfdl_mf_taps[MF_TAPS] = {
    -0.0170974647427123f, 0.01148231492068473f, 0.03138375667422348f, 0.009454398851680437f,
    -0.04161644170893816f, -0.06451564801420356f, -0.005495792933327306f, 0.1316404671361545f,
    0.2759693160697777f, 0.3375901874933208f, 0.2759693160697777f, 0.1316404671361545f,
    -0.005495792933327306f, -0.06451564801420356f, -0.04161644170893816f, 0.009454398851680437f,
    0.03138375667422348f, 0.01148231492068473f, -0.0170974647427123f
};
/* training sequence T (row 1 is the negation, selected by the phase ambiguity bitmask) */
static const int8_t hfdl_tseq[2][T_LEN] = {
    { 1, 1, 1, -1, 1, 1, -1, -1, 1, -1, 1, -1, -1, -1, -1 },
    { -1, -1, -1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1 }
};
static const uint8_t hfdl_a_octets[16] = {
    0x5B, 0xBC, 0x74, 0x57, 0x03, 0xD9, 0x89, 0x39, 0xF2, 0x08, 0xD5, 0x36, 0x94, 0x2C, 0x32, 0xFE
};
static const uint8_t hfdl_m1_bits[M1_LEN] = {
    0,1,1,1,0,1,1,0,1,1,1,1,0,1,0,0,0,1,0,1,1,0,0,
    1,0,1,1,1,1,1,0,0,0,1,0,0,0,0,0,0,1,1,0,0,1,1,0,1,1,
    0,0,0,1,1,1,0,0,1,1,1,0,1,0,1,1,1,0,0,0,0,1,0,0,1,1,
    0,0,0,0,0,1,0,1,0,1,0,1,1,0,1,0,0,1,0,0,1,0,1,0,0,1,
    1,1,1,0,0,1,0,0,0,1,1,0,1,0,1,0,0,0,0,1,1,1,1,1,1,1
};
static const uint8_t hfdl_m_shifts[8] = { 72, 82, 113, 123, 61, 103, 93, 9 };

typedef struct { uint8_t arity, segs, code_rate, col_shift; } hfdl_params_t;
static const hfdl_params_t hfdl_params[8] = {
    { 1, SEG_SINGLE, 4, 17 }, { 1, SEG_SINGLE, 2, 17 }, { 2, SEG_SINGLE, 2, 17 }, { 3, SEG_SINGLE, 2, 17 },
    { 1, SEG_DOUBLE, 4, 23 }, { 1, SEG_DOUBLE, 2, 23 }, { 2, SEG_DOUBLE, 2, 23 }, { 3, SEG_DOUBLE, 2, 23 }
};

static const uint16_t hfdl_crc_table[256] = {
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF, 0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E, 0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
    0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD, 0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C, 0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
    0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB, 0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
    0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A, 0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9, 0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
    0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738, 0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
    0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7, 0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036, 0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
    0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5, 0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
    0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134, 0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3, 0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
    0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232, 0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
    0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1, 0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330, 0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1EF1, 0x0F78
};

static uint16_t hfdl_crc16(const uint8_t* d, uint32_t len, uint16_t crc)
{
    while (len--) crc = (uint16_t)((crc >> 8) ^ hfdl_crc_table[(crc ^ *d++) & 0xFF]);
    return crc;
}
static int hfdl_fcs_ok(const uint8_t* buf, uint32_t hdr_len)
{
    const uint16_t fcs = (uint16_t)(buf[hdr_len] | ((uint16_t)buf[hdr_len + 1] << 8));
    return fcs == (uint16_t)(hfdl_crc16(buf, hdr_len, 0xFFFFu) ^ 0xFFFFu);
}

/* ---------------------------------------------------------------- state */
enum { ST_A1 = 1, ST_A2, ST_M1, ST_M2, ST_EQT, ST_D1, ST_D2 };

typedef struct {
    hfdl_status_t  st;
    hfdl_squitter_t sq;
    hfdl_ac_t      ac[HFDL_AC_MAX];
    uint32_t       ac_seq;
    uint32_t       icao_cache[128];
    uint8_t        a_bits[A_LEN];
    uint8_t        br0[32], br1[32];
    uint8_t        psk_neigh[4][8][2];
    /* ---- audio / DSP ---- */
    float          osc_re, osc_im, osc_n;
    float          lp_re[LP_TAPS], lp_im[LP_TAPS]; uint8_t lp_pos;
    float          rs_prev_re, rs_prev_im, rs_next_t; uint32_t rs_i; uint8_t rs_first;
    float          agc_avg;
    float          mf_re[MF_TAPS], mf_im[MF_TAPS]; uint8_t mf_pos;
    float          y_re[YRING], y_im[YRING]; uint32_t y_count;
    float          tk, t_rate, t_adj;
    uint8_t        half;
    float          sym_prev_re, sym_prev_im, mid_re, mid_im; uint8_t have_prev;
    float          c_phi, c_dphi;
    float          w_re[EQ_TAPS], w_im[EQ_TAPS];
    float          eq_re[EQ_TAPS], eq_im[EQ_TAPS]; uint8_t eq_pos;
    /* ---- framer ---- */
    uint8_t        fr_state;
    int16_t        symbols_wanted;
    uint8_t        search_retries;
    uint8_t        cur_arity, data_arity, M1;
    int16_t        data_segments, data_seg_left;
    uint32_t       bitmask;
    uint8_t        t_idx, eq_train_cnt;
    uint8_t        win[A_LEN];
    uint8_t        data_sym_cnt;
    /* descrambler */
    uint16_t       dsc_state, dsc_pos, dsc_save_state, dsc_save_pos;
    /* deinterleaver */
    int16_t        deint_cols, deint_row, deint_col, deint_shift;
    /* viterbi streaming */
    uint64_t       vit_dec[VIT_RING];
    int32_t        vit_old[64], vit_new[64];
    uint32_t       vit_t, vit_D, vit_next_nb;
    uint8_t        vit_pdu[PDU_BUF_MAX];
    /* signal level estimate */
    float          lvl_acc; uint16_t lvl_n;
} hf_state_t;

static volatile uint8_t  hf_running;
static float*            hf_ring;
static volatile uint16_t hf_rhead, hf_rtail;
static uint8_t*          hf_scratch;
static hf_state_t*       hf;
static uint8_t*          hf_deint;
static int16_t           hf_deint_cap_cols;

#define DEINT(row, col) hf_deint[(uint32_t)(row) * (uint32_t)hf->deint_cols + (uint32_t)(col)]

/* ---------------------------------------------------------------- liquid math helpers */
static uint8_t hf_parity8(uint32_t x)
{
    x ^= x >> 16; x ^= x >> 8; x ^= x >> 4; x ^= x >> 2; x ^= x >> 1;
    return (uint8_t)(x & 1u);
}
static uint32_t hf_gray_decode(uint32_t g)
{
    uint32_t b = g;
    b ^= b >> 1; b ^= b >> 2; b ^= b >> 4;
    return b & 0xFFu;
}
static uint32_t hf_gray_encode(uint32_t s) { return s ^ (s >> 1); }
static void hf_psk_point(int M, int sym, float* xr, float* xi)
{
    const float ph = (float)hf_gray_decode((uint32_t)sym) * (2.0f * HFDL_PI / (float)M);
    *xr = cosf(ph);
    *xi = sinf(ph);
}

/* ---------------------------------------------------------------- descrambler (LFSR 15, poly 0x4001) */
static uint8_t hf_dsc_advance(void)
{
    if (hf->dsc_pos == 120u) { hf->dsc_pos = 0; hf->dsc_state = 0x4D4Bu; }
    hf->dsc_pos++;
    const uint8_t b = hf_parity8((uint32_t)hf->dsc_state & 0x4001u);
    hf->dsc_state = (uint16_t)(((hf->dsc_state << 1) | b) & 0x7FFFu);
    return b;
}

/* ---------------------------------------------------------------- deinterleaver */
static void hf_deint_push(uint8_t v)
{
    DEINT(hf->deint_row, hf->deint_col) = v;
    hf->deint_row++;
    if (hf->deint_row == 40) { hf->deint_row = 0; hf->deint_col++; }
    hf->deint_col -= hf->deint_shift;
    if (hf->deint_col < 0) hf->deint_col += hf->deint_cols;
}
static uint8_t hf_deint_pop(void)
{
    const uint8_t v = DEINT(hf->deint_row, hf->deint_col);
    hf->deint_row = (int16_t)((hf->deint_row + 9) % 40);
    if (hf->deint_row == 0) hf->deint_col++;
    return v;
}

/* ---------------------------------------------------------------- modem soft/hard demod (liquid conventions) */
/* hard demodulate current symbol: returns symbol_out, remodulated point and phase error */
static void hf_demod_hard(uint8_t arity, float xr, float xi, uint32_t* sym_out, float* xhr, float* xhi, float* perr)
{
    if (arity <= 1) {
        const int bit = (xr > 0.0f) ? 0 : 1;
        const float xh = (bit == 0) ? 1.0f : -1.0f;
        *sym_out = (uint32_t)bit; *xhr = xh; *xhi = 0.0f;
        *perr = xi * xh;
        return;
    }
    const int M = 1 << arity;
    const int m = arity;
    const float alpha = HFDL_PI / (float)M;
    const float d_phi = HFDL_PI * (1.0f - 1.0f / (float)M);
    float theta = atan2f(xi, xr) - d_phi;
    if (theta < -HFDL_PI) theta += 2.0f * HFDL_PI;
    if (theta >= HFDL_PI) theta -= 2.0f * HFDL_PI;
    float v = theta;
    uint32_t sraw = 0;
    for (int i = 0; i < m; i++) {
        sraw <<= 1;
        const float r = (float)(1 << (m - 1 - i)) * alpha;
        if (v > 0.0f) { sraw |= 1u; v -= r; } else { v += r; }
    }
    const uint32_t sym = hf_gray_encode(sraw);
    float px, py;
    hf_psk_point(M, (int)sym, &px, &py);
    *sym_out = sym; *xhr = px; *xhi = py;
    *perr = xi * px - xr * py;
}

static uint8_t hf_soft_clamp(float v)
{
    int s = (int)v;
    if (s > 255) s = 255;
    if (s < 0) s = 0;
    return (uint8_t)s;
}

/* soft demodulate (same computation as liquid modem_demodulate_soft) */
static void hf_soft_demod(uint8_t arity, float xr, float xi, uint8_t* soft)
{
    if (arity <= 1) {
        /* BPSK: LLR = -8*Re(x), soft = LLR*16 + 127 */
        soft[0] = hf_soft_clamp(127.0f - 128.0f * xr);
        return;
    }
    const int M = 1 << arity;
    const int m = arity;
    uint32_t s;
    float xhr, xhi, perr;
    hf_demod_hard(arity, xr, xi, &s, &xhr, &xhi, &perr);
    float dmin0[3] = { 8.0f, 8.0f, 8.0f }, dmin1[3] = { 8.0f, 8.0f, 8.0f };
    float dx = xr - xhr, dy = xi - xhi;
    float d = dx * dx + dy * dy;
    for (int k = 0; k < m; k++) {
        if ((s >> (m - 1 - k)) & 1u) dmin1[k] = d; else dmin0[k] = d;
    }
    for (int n = 0; n < 2; n++) {
        const int nb = hf->psk_neigh[arity][s][n];
        if (nb >= M) continue;
        float px, py;
        hf_psk_point(M, nb, &px, &py);
        dx = xr - px; dy = xi - py;
        d = dx * dx + dy * dy;
        for (int k = 0; k < m; k++) {
            if ((nb >> (m - 1 - k)) & 1u) { if (d < dmin1[k]) dmin1[k] = d; }
            else { if (d < dmin0[k]) dmin0[k] = d; }
        }
    }
    const float gamma = 1.2f * (float)M;
    for (int k = 0; k < m; k++) {
        soft[k] = hf_soft_clamp(((dmin0[k] - dmin1[k]) * gamma) * 16.0f + 127.0f);
    }
}

/* ---------------------------------------------------------------- Viterbi (streaming traceback, libfec compatible) */
static void hf_vit_init(uint32_t D)
{
    for (int i = 0; i < 64; i++) hf->vit_old[i] = 63;
    hf->vit_old[0] = 0;
    hf->vit_t = 0;
    hf->vit_D = D;
    hf->vit_next_nb = 0;
    memset(hf->vit_dec, 0, sizeof(hf->vit_dec));
    if (D > (uint32_t)(PDU_BUF_MAX * 8)) { /* safety */ hf->vit_D = PDU_BUF_MAX * 8; }
    memset(hf->vit_pdu, 0, (hf->vit_D + 7u) / 8u);
}

static void hf_vit_emit_bit(uint32_t nb, uint64_t k)
{
    if (nb < hf->vit_D && nb < (uint32_t)(PDU_BUF_MAX * 8)) {
        if (k & 1ull) hf->vit_pdu[nb >> 3] |= (uint8_t)(1u << (nb & 7u));
    }
}

static void hf_vit_step(uint8_t sym0, uint8_t sym1)
{
    const uint32_t t = hf->vit_t;
    int32_t* old = hf->vit_old;
    int32_t* nw = hf->vit_new;
    uint64_t d = 0;
    for (int i = 0; i < 32; i++) {
        const int metric = (int)(hf->br0[i] ^ sym0) + (int)(hf->br1[i] ^ sym1);
        int32_t m0 = old[i] + metric;
        int32_t m1 = old[i + 32] + (510 - metric);
        int dec = (m0 - m1) > 0;
        nw[2 * i] = dec ? m1 : m0;
        if (dec) d |= (1ull << (2 * i));
        m0 -= (metric + metric - 510);
        m1 += (metric + metric - 510);
        dec = (m0 - m1) > 0;
        nw[2 * i + 1] = dec ? m1 : m0;
        if (dec) d |= (1ull << (2 * i + 1));
    }
    for (int i = 0; i < 64; i++) old[i] = nw[i];
    hf->vit_dec[t % VIT_RING] = d;
    hf->vit_t = t + 1;
    /* online traceback: finalize the bit for trellis time t-W+1 (output bit nb = t-W-5) */
    if (t >= (uint32_t)(VIT_W + 5)) {
        int best = 0;
        for (int i = 1; i < 64; i++) if (old[i] < old[best]) best = i;
        uint32_t s = (uint32_t)best;
        uint64_t k = 0;
        for (int j = 0; j < VIT_W; j++) {
            const uint64_t w = hf->vit_dec[(t - (uint32_t)j) % VIT_RING];
            k = (w >> s) & 1ull;
            s = (s >> 1) | ((uint32_t)k << 5);
        }
        const uint32_t nb = t - (uint32_t)(VIT_W + 5);
        if (nb < hf->vit_next_nb) return;
        hf->vit_next_nb = nb + 1;
        hf_vit_emit_bit(nb, k);
    }
}

/* exact chainback of the remaining bits from the terminal state 0 (like chainback_viterbi27) */
static void hf_vit_finish(uint8_t* out_bytes, uint32_t* out_len)
{
    const uint32_t D = hf->vit_D;
    uint8_t es = 0;
    uint32_t nb = D;
    while (nb > hf->vit_next_nb) {
        nb--;
        const uint32_t tt = nb + 6u;
        const uint64_t w = (tt < D) ? hf->vit_dec[tt % VIT_RING] : 0ull;
        const uint64_t k = (w >> (es >> 2)) & 1ull;
        es = (uint8_t)((es >> 1) | ((uint32_t)k << 7));
        hf_vit_emit_bit(nb, k);
    }
    *out_len = (D + 7u) / 8u;
    if (*out_len > PDU_BUF_MAX) *out_len = PDU_BUF_MAX;
    memcpy(out_bytes, hf->vit_pdu, *out_len);
}

/* ---------------------------------------------------------------- PDU parsing */
static int32_t hf_coord_mdeg(uint32_t c)
{
    int32_t r = (int32_t)(c << 12) >> 12;           /* sign extend 20 bit */
    return (int32_t)lroundf((float)r * (180.0f / (float)0x7FFFF) * 1000.0f);
}
static uint32_t hf_parse_icao(const uint8_t* b)
{
    uint32_t r = 0;
    for (int i = 0; i < 3; i++) {
        uint8_t v = b[i], rev = 0;
        for (int k = 0; k < 8; k++) { rev = (uint8_t)((rev << 1) | ((v >> k) & 1u)); }
        r |= (uint32_t)rev << (8 * (2 - i));
    }
    return r;
}

static void hf_ac_update(const uint8_t* b, uint8_t ac_id, uint8_t gs_id)
{
    char fid[8];
    int n = 0;
    for (int i = 0; i < 6; i++) {
        char c = (char)b[2 + i];
        if (c < 0x20 || c > 0x7E) c = ' ';
        fid[n++] = c;
    }
    while (n > 0 && fid[n - 1] == ' ') n--;
    fid[n] = 0;
    if (n == 0) return;
    const uint32_t c1 = (uint32_t)b[8] | ((uint32_t)b[9] << 8) | (((uint32_t)b[10] & 0x0Fu) << 16);
    const uint32_t c2 = (((uint32_t)b[10] & 0xF0u) >> 4) | ((uint32_t)b[11] << 4) | ((uint32_t)b[12] << 12);
    const uint32_t utc = 2u * (uint32_t)((uint16_t)b[13] | ((uint16_t)b[14] << 8));
    /* find existing entry (by flight id and ac id) or reuse the oldest */
    int idx = -1, oldest = 0;
    for (int i = 0; i < HFDL_AC_MAX; i++) {
        if (hf->ac[i].flight[0] && strcmp(hf->ac[i].flight, fid) == 0) { idx = i; break; }
        if (hf->ac[i].seq < hf->ac[oldest].seq) oldest = i;
    }
    if (idx < 0) {
        for (int i = 0; i < HFDL_AC_MAX; i++) if (!hf->ac[i].flight[0]) { idx = i; break; }
    }
    if (idx < 0) idx = oldest;
    hfdl_ac_t* a = &hf->ac[idx];
    uint8_t icao_ok = 0; uint32_t icao = 0;
    if (ac_id < 128 && hf->icao_cache[ac_id]) { icao_ok = 1; icao = hf->icao_cache[ac_id]; }
    memset(a, 0, sizeof(*a));
    memcpy(a->flight, fid, (size_t)n + 1);
    a->lat_mdeg = hf_coord_mdeg(c1);
    a->lon_mdeg = hf_coord_mdeg(c2);
    a->hour = (uint8_t)((utc / 3600u) % 24u);
    a->min = (uint8_t)((utc / 60u) % 60u);
    a->sec = (uint8_t)(utc % 60u);
    a->ac_id = ac_id;
    a->gs_id = gs_id;
    a->icao_valid = icao_ok;
    a->icao = icao;
    a->seq = ++hf->ac_seq;
    hf->st.ac_updates++;
    hf->st.last_kind = 2;
}

static void hf_parse_spdu(const uint8_t* buf, uint32_t len)
{
    if (len < 66) return;
    if (!hfdl_fcs_ok(buf, 64)) { hf->st.frames_bad++; return; }
    hfdl_squitter_t* s = &hf->sq;
    memset(s, 0, sizeof(*s));
    s->valid = 1;
    s->gs_id = (uint8_t)(buf[1] & 0x7F);
    s->utc_sync = (uint8_t)((buf[1] & 0x80) ? 1 : 0);
    s->rls = (uint8_t)((buf[0] & 0x02) ? 1 : 0);
    s->version = (uint8_t)((buf[0] >> 2) & 3);
    s->iso = (uint8_t)((buf[0] & 0x20) ? 1 : 0);
    s->change_note = (uint8_t)((buf[0] >> 6) & 3);
    s->frame_index = (uint16_t)(buf[2] | ((uint16_t)(buf[3] & 0x0F) << 8));
    s->frame_offset = (uint8_t)(buf[3] >> 4);
    s->min_priority = (uint8_t)(buf[52] & 0x0F);
    s->systable_version = (uint16_t)(buf[53] | ((uint16_t)(buf[54] & 0x0F) << 8));
    s->gs1_freqs = ((uint32_t)(buf[54] >> 4)) | ((uint32_t)buf[55] << 4) | ((uint32_t)buf[56] << 12);
    s->gs2_id = (uint8_t)(buf[57] & 0x7F);
    s->gs2_utc = (uint8_t)((buf[57] & 0x80) ? 1 : 0);
    s->gs2_freqs = (uint32_t)buf[58] | ((uint32_t)buf[59] << 8) | (((uint32_t)buf[60] & 0x0F) << 16);
    s->gs3_id = (uint8_t)((buf[60] >> 4) | ((buf[61] & 0x07) << 4));
    s->gs3_utc = (uint8_t)((buf[61] & 0x08) ? 1 : 0);
    s->gs3_freqs = ((uint32_t)(buf[61] >> 4)) | ((uint32_t)buf[62] << 4) | ((uint32_t)buf[63] << 12);
    hf->st.frames_ok++;
    hf->st.last_kind = 1;
}

/* one LPDU inside a downlink MPDU */
static void hf_parse_lpdu(const uint8_t* buf, uint32_t len, uint8_t src_ac, uint8_t dst_gs)
{
    if (len < 3) return;
    if (!hfdl_fcs_ok(buf, len - 2)) return;
    hf->st.lpdus_ok++;
    const uint8_t type = buf[0];
    uint32_t off = 0;
    if (type == 0x0D || type == 0x1D) {
        off = 1;
    } else if (type == 0x9F || type == 0x5F) {          /* logon confirm / resume confirm */
        if (len >= 8) {
            const uint32_t icao = hf_parse_icao(buf + 1);
            const uint8_t acid = buf[4];
            if (acid < 128 && icao) hf->icao_cache[acid] = icao;
            for (int i = 0; i < HFDL_AC_MAX; i++) {
                if (hf->ac[i].flight[0] && hf->ac[i].ac_id == acid) { hf->ac[i].icao = icao; hf->ac[i].icao_valid = 1; }
            }
        }
        return;
    } else {
        return;
    }
    if (len - 2 <= off + 2) return;
    const uint8_t* hp = buf + off;
    const uint32_t hlen = (len - 2) - off;
    if (hp[0] != 0xFF) return;
    const uint8_t htype = hp[1];
    if ((htype == 0xD1 && hlen >= 47) || (htype == 0xD5 && hlen >= 15)) {
        hf_ac_update(hp, src_ac, dst_gs);
    }
}

static void hf_parse_mpdu(const uint8_t* buf, uint32_t len)
{
    uint32_t hdr_len;
    uint32_t lpdu_cnt;
    uint8_t src_id, dst_id;
    if (buf[0] & 0x02) {                             /* downlink: aircraft -> ground */
        lpdu_cnt = (uint32_t)((buf[0] >> 2) & 0x0F);
        hdr_len = 6 + lpdu_cnt;
        if (len < hdr_len + 2) { hf->st.frames_bad++; return; }
        if (!hfdl_fcs_ok(buf, hdr_len)) { hf->st.frames_bad++; return; }
        src_id = buf[2];
        dst_id = (uint8_t)(buf[1] & 0x7F);
        const uint8_t* data = buf + hdr_len + 2;
        const uint8_t* sizes = buf + 6;
        const uint8_t* end = buf + len;
        for (uint32_t j = 0; j < lpdu_cnt; j++) {
            const uint32_t ll = (uint32_t)sizes[j] + 1u;
            if (data + ll > end) break;
            hf_parse_lpdu(data, ll, src_id, dst_id);
            data += ll;
        }
        hf->st.frames_ok++;
    } else {                                         /* uplink: ground -> aircraft */
        uint32_t aircraft_cnt = (uint32_t)(((buf[0] & 0x70) >> 4) + 1);
        hdr_len = 2;
        for (uint32_t i = 0; i < aircraft_cnt; i++) {
            if (len < hdr_len + 2) { hf->st.frames_bad++; return; }
            lpdu_cnt = (uint32_t)(buf[hdr_len + 1] >> 4);
            hdr_len += 2 + lpdu_cnt;
        }
        if (len < hdr_len + 2) { hf->st.frames_bad++; return; }
        if (!hfdl_fcs_ok(buf, hdr_len)) { hf->st.frames_bad++; return; }
        hf->st.frames_ok++;
    }
}

static void hf_dispatch_pdu(const uint8_t* buf, uint32_t len)
{
    if (len < 3) return;
    if (buf[0] & 0x01) hf_parse_mpdu(buf, len);
    else hf_parse_spdu(buf, len);
}

/* ---------------------------------------------------------------- framer */
static void hf_framer_reset(void)
{
    hf->fr_state = ST_A1;
    hf->symbols_wanted = 1;
    hf->search_retries = 0;
    hf->cur_arity = 1;
    hf->t_idx = 0;
    hf->eq_train_cnt = 0;
    hf->data_sym_cnt = 0;
    hf->deint_row = hf->deint_col = 0;
    memset(hf->eq_re, 0, sizeof(hf->eq_re));
    memset(hf->eq_im, 0, sizeof(hf->eq_im));
    hf->eq_pos = 0;
    memset(hf->win, 0, sizeof(hf->win));
    hf->dsc_state = hf->dsc_save_state;
    hf->dsc_pos = hf->dsc_save_pos;
}

static void hf_win_push(uint8_t b)
{
    memmove(hf->win, hf->win + 1, A_LEN - 1);
    hf->win[A_LEN - 1] = b;
}
static int hf_corr_bits(const uint8_t* tpl)
{
    int matches = 0;
    for (int i = 0; i < A_LEN; i++) if (hf->win[i] == tpl[i]) matches++;
    return matches;
}
static float hf_corr_norm(int matches) { return 2.0f * (float)matches / (float)A_LEN - 1.0f; }

/* decode collected deinterleaver content (end of frame) */
static void hf_decode_frame(void)
{
    const hfdl_params_t* p = &hfdl_params[hf->M1];
    const uint32_t num_symbols = (uint32_t)p->segs * DATA_FRAME_LEN;
    const uint32_t encoded = num_symbols * (uint32_t)p->arity;
    uint32_t in_len = encoded;
    if (p->code_rate == 4) in_len /= 2;
    const uint32_t out_len = in_len / 2;
    if (out_len > 7560u) return;
    hf_vit_init(out_len);
    for (uint32_t t = 0; t < out_len; t++) {
        uint8_t s0, s1;
        if (p->code_rate == 4) {
            uint8_t a = hf_deint_pop(), b = hf_deint_pop();
            s0 = (uint8_t)((a & b) + ((a ^ b) >> 1));
            a = hf_deint_pop(); b = hf_deint_pop();
            s1 = (uint8_t)((a & b) + ((a ^ b) >> 1));
        } else {
            s0 = hf_deint_pop();
            s1 = hf_deint_pop();
        }
        hf_vit_step(s0, s1);
    }
    uint32_t plen = 0;
    uint8_t pdu[PDU_BUF_MAX];
    hf_vit_finish(pdu, &plen);
    hf->st.last_m1 = hf->M1;
    hf_dispatch_pdu(pdu, plen);
}

/* one equalized symbol at the symbol instant */
static void hf_data_symbol(float sr, float si)
{
    const uint8_t arity = hf->data_arity;
    if (hf_dsc_advance()) { sr = -sr; si = -si; }
    if (hf->bitmask & 1u) { sr = -sr; si = -si; }
    uint8_t soft[3] = { 0, 0, 0 };
    hf_soft_demod(arity, sr, si, soft);
    for (int j = 0; j < arity; j++) hf_deint_push(soft[j]);
    hf->data_sym_cnt++;
}

/* framer state machine at the end of each symbol */
static void hf_symbol(float sre, float sim)
{
    /* Costas loop step / rotate */
    hf->c_phi += hf->c_dphi;
    if (hf->c_phi > HFDL_PI) hf->c_phi -= 2.0f * HFDL_PI;
    else if (hf->c_phi < -HFDL_PI) hf->c_phi += 2.0f * HFDL_PI;
    const float cp = cosf(hf->c_phi), sp = sinf(hf->c_phi);
    float rr = sre * cp + sim * sp;                 /* in * exp(-j phi) */
    float ri = sim * cp - sre * sp;
    /* push into equalizer delay line */
    hf->eq_pos = (uint8_t)((hf->eq_pos + 1) % EQ_TAPS);
    hf->eq_re[hf->eq_pos] = rr;
    hf->eq_im[hf->eq_pos] = ri;
    /* LMS equalizer output */
    float er = 0.0f, ei = 0.0f;
    for (int k = 0; k < EQ_TAPS; k++) {
        const int idx = (int)hf->eq_pos - k;
        const int ii = (idx < 0) ? idx + EQ_TAPS : idx;
        er += hf->w_re[k] * hf->eq_re[ii] - hf->w_im[k] * hf->eq_im[ii];
        ei += hf->w_re[k] * hf->eq_im[ii] + hf->w_im[k] * hf->eq_re[ii];
    }
    const uint8_t cur_ar = hf->cur_arity;
    if (hf->fr_state == ST_EQT) {
        /* LMS training toward the known T sequence symbol */
        const float ref = (float)hfdl_tseq[hf->bitmask & 1u][hf->t_idx];
        const float d_r = ref - er, d_i = -ei;
        const float mu = 0.03f;
        for (int k = 0; k < EQ_TAPS; k++) {
            const int idx = (int)hf->eq_pos - k;
            const int ii = (idx < 0) ? idx + EQ_TAPS : idx;
            const float hr = hf->eq_re[ii], hi = hf->eq_im[ii];
            hf->w_re[k] += mu * (d_r * hr + d_i * hi);
            hf->w_im[k] += mu * (d_i * hr - d_r * hi);
        }
        hf->t_idx++;
        if (hf->t_idx >= T_LEN) hf->t_idx = 0;
    }
    uint32_t sym_out = 0; float xhr = 1.0f, xhi = 0.0f, perr = 0.0f;
    hf_demod_hard(cur_ar, er, ei, &sym_out, &xhr, &xhi, &perr);
    /* Costas loop adjust */
    if (perr > 1.0f) perr = 1.0f; else if (perr < -1.0f) perr = -1.0f;
    hf->c_phi += 0.1f * perr;
    hf->c_dphi += 0.047f * 0.1f * 0.1f * perr;
    /* signal level averaging while inside a frame */
    if (hf->fr_state > ST_A1) {
        const float mag = sqrtf(sre * sre + sim * sim);
        hf->lvl_acc += mag; hf->lvl_n++;
        if (hf->lvl_n >= 256) {
            const float v = hf->lvl_acc / (float)hf->lvl_n;
            int pct = (int)(v * 50.0f);
            if (pct > 100) pct = 100;
            hf->st.level = (int16_t)pct;
            hf->lvl_acc = 0.0f; hf->lvl_n = 0;
        }
    }
    const uint8_t emitting = (hf->fr_state >= ST_EQT) ? 1 : 0;   /* symbols vs preamble bits */
    if (!emitting) {
        const uint8_t b = (uint8_t)((sym_out & 1u) ^ (hf->bitmask & 1u));
        hf_win_push(b);
    } else if ((hf->fr_state == ST_D1 || hf->fr_state == ST_D2) && cur_ar == hf->data_arity) {
        hf_data_symbol(er, ei);
    }
    if (hf->symbols_wanted > 1) { hf->symbols_wanted--; return; }
    switch (hf->fr_state) {
    case ST_A1: {
        const float c = hf_corr_norm(hf_corr_bits(hf->a_bits));
        if (fabsf(c) > 0.36f) {
            hf->bitmask = (c > 0.0f) ? 0u : 0xFFFFFFFFu;
            hf->symbols_wanted = A_LEN;
            hf->search_retries = 0;
            hf->fr_state = ST_A2;
        }
        break;
    }
    case ST_A2: {
        const float c = hf_corr_norm(hf_corr_bits(hf->a_bits));
        if (fabsf(c) > 0.3f) {
            hf->symbols_wanted = M1_LEN;
            hf->search_retries = 0;
            hf->fr_state = ST_M1;
        } else if (++hf->search_retries >= 3) {
            hf_framer_reset();
        }
        break;
    }
    case ST_M1: {
        int best = -1; float bestc = 0.0f;
        for (int s = 0; s < 8; s++) {
            int matches = 0;
            const int sh = hfdl_m_shifts[s];
            for (int i = 0; i < A_LEN; i++) {
                int j = sh + i; if (j >= A_LEN) j -= A_LEN;
                if (hf->win[i] == hfdl_m1_bits[j]) matches++;
            }
            const float c = fabsf(hf_corr_norm(matches));
            if (c > bestc) { bestc = c; best = s; }
        }
        if (bestc > 0.3f && best >= 0) {
            const hfdl_params_t* p = &hfdl_params[best];
            hf->M1 = (uint8_t)best;
            hf->data_segments = p->segs;
            hf->data_seg_left = p->segs;
            hf->data_arity = p->arity;
            hf->deint_cols = (int16_t)(((uint32_t)p->segs * DATA_FRAME_LEN * p->arity) / 40u);
            hf->deint_shift = p->col_shift;
            if (hf->deint_cols > hf_deint_cap_cols) { hf_framer_reset(); break; }
            hf->symbols_wanted = M2_LEN;
            hf->search_retries = 0;
            hf->fr_state = ST_M2;
            hf->cur_arity = 1;
        } else {
            hf_framer_reset();
        }
        break;
    }
    case ST_M2:
        hf->symbols_wanted = T_LEN;
        hf->eq_train_cnt = 9;
        hf->fr_state = ST_EQT;
        hf->t_idx = 0;
        hf->cur_arity = 1;
        hf->deint_row = hf->deint_col = 0;
        hf->dsc_state = hf->dsc_save_state;
        hf->dsc_pos = hf->dsc_save_pos;
        break;
    case ST_EQT:
        if (hf->eq_train_cnt > 1) {
            hf->eq_train_cnt--;
            hf->symbols_wanted = T_LEN;
            hf->t_idx = 0;
        } else if (hf->data_seg_left > 0) {
            hf->symbols_wanted = DATA_FRAME_LEN / 2;
            hf->fr_state = ST_D1;
            hf->cur_arity = hf->data_arity;
        } else {
            hf_decode_frame();
            hf_framer_reset();
        }
        break;
    case ST_D1:
        hf->symbols_wanted = DATA_FRAME_LEN / 2;
        hf->fr_state = ST_D2;
        break;
    case ST_D2:
        hf->data_seg_left--;
        hf->cur_arity = 1;
        hf->fr_state = ST_EQT;
        hf->eq_train_cnt = 1;
        hf->symbols_wanted = T_LEN;
        hf->t_idx = 0;
        break;
    default:
        hf_framer_reset();
        break;
    }
}

/* ---------------------------------------------------------------- timing loop output */
static void hf_timing_out(float re, float im)
{
    if (hf->half == 0) {
        /* symbol instant: Gardner error with previous symbol and the mid sample */
        if (hf->have_prev) {
            const float d_re = re - hf->sym_prev_re, d_im = im - hf->sym_prev_im;
            float e = hf->mid_re * d_re + hf->mid_im * d_im;
            const float p = re * re + im * im + hf->sym_prev_re * hf->sym_prev_re + hf->sym_prev_im * hf->sym_prev_im
                          + hf->mid_re * hf->mid_re + hf->mid_im * hf->mid_im + 1e-6f;
            e /= p;
            /* negative feedback: e > 0 means the symbol instant is late (simulation: the
               opposite sign runs the timing loop to the rail and no frame ever locks) */
            hf->t_rate -= 0.002f * e;
            if (hf->t_rate > 0.05f) hf->t_rate = 0.05f;
            else if (hf->t_rate < -0.05f) hf->t_rate = -0.05f;
            hf->tk -= 0.25f * e;
        }
        hf->sym_prev_re = re; hf->sym_prev_im = im; hf->have_prev = 1;
        hf->half = 1;
        hf_symbol(re, im);
    } else {
        hf->mid_re = re; hf->mid_im = im;
        hf->half = 0;
    }
}

/* ---------------------------------------------------------------- DSP chain */
static float hf_y_get(uint32_t idx) { return hf->y_re[idx & RING_MASK_Y]; }

static void hf_process_bb(float zr, float zi)
{
    /* AGC */
    const float mag = fabsf(zr) + fabsf(zi);
    hf->agc_avg += (mag - hf->agc_avg) * 0.001f;
    const float g = 1.0f / (hf->agc_avg + 0.02f);
    zr *= g; zi *= g;
    /* matched filter */
    hf->mf_pos = (uint8_t)((hf->mf_pos + 1) % MF_TAPS);
    hf->mf_re[hf->mf_pos] = zr; hf->mf_im[hf->mf_pos] = zi;
    float yr = 0.0f, yi = 0.0f;
    for (int k = 0; k < MF_TAPS; k++) {
        int idx = (int)hf->mf_pos - k;
        if (idx < 0) idx += MF_TAPS;
        yr += hfdl_mf_taps[k] * hf->mf_re[idx];
        yi += hfdl_mf_taps[k] * hf->mf_im[idx];
    }
    hf->y_re[hf->y_count & RING_MASK_Y] = yr;
    hf->y_im[hf->y_count & RING_MASK_Y] = yi;
    hf->y_count++;
    /* timing interpolator: emit outputs (2 per symbol) at fractional positions tk */
    while ((uint32_t)hf->tk + 1u < hf->y_count) {
        const uint32_t i0 = (uint32_t)hf->tk;
        const float f = hf->tk - (float)i0;
        const float a_re = hf_y_get(i0), a_im = hf->y_im[i0 & RING_MASK_Y];
        const float b_re = hf_y_get(i0 + 1u), b_im = hf->y_im[(i0 + 1u) & RING_MASK_Y];
        const float re = a_re + (b_re - a_re) * f;
        const float im = a_im + (b_im - a_im) * f;
        hf_timing_out(re, im);
        hf->tk += 1.5f + hf->t_rate * 0.5f;
        if (hf->tk < 0.0f) hf->tk = 0.0f;
    }
}

static void hf_process_sample(float x)
{
    /* NCO mix down by 1440 Hz */
    const float zr = x * hf->osc_re, zi = x * hf->osc_im;
    const float c1 = 0.7289686f, s1 = -0.6845471f;  /* cos/sin(-2*pi*1440/12000) */
    const float nr = hf->osc_re * c1 - hf->osc_im * s1;
    const float ni = hf->osc_re * s1 + hf->osc_im * c1;
    hf->osc_re = nr; hf->osc_im = ni;
    if ((++hf->osc_n >= 1024.0f)) {
        hf->osc_n = 0.0f;
        const float inv = 1.0f / sqrtf(nr * nr + ni * ni);
        hf->osc_re *= inv; hf->osc_im *= inv;
    }
    /* channel lowpass FIR (41 taps) */
    hf->lp_pos = (uint8_t)((hf->lp_pos + 1) % LP_TAPS);
    hf->lp_re[hf->lp_pos] = zr; hf->lp_im[hf->lp_pos] = zi;
    float fr = 0.0f, fi = 0.0f;
    for (int k = 0; k < LP_TAPS; k++) {
        int idx = (int)hf->lp_pos - k;
        if (idx < 0) idx += LP_TAPS;
        fr += hfdl_lp_taps[k] * hf->lp_re[idx];
        fi += hfdl_lp_taps[k] * hf->lp_im[idx];
    }
    /* resample 12 kHz -> 5400 Hz (linear interpolation at fractional times) */
    if (!hf->rs_first) {
        hf->rs_first = 1;
        hf->rs_prev_re = fr; hf->rs_prev_im = fi;
        hf->rs_i = 0; hf->rs_next_t = 0.0f;
        hf_process_bb(fr, fi);
        hf->rs_next_t += HFDL_FS_IN / HFDL_FS_BB;
    } else {
        hf->rs_i++;
        while (hf->rs_next_t <= (float)hf->rs_i) {
            float f = hf->rs_next_t - (float)(hf->rs_i - 1u);
            if (f < 0.0f) f = 0.0f; else if (f > 1.0f) f = 1.0f;
            hf_process_bb(hf->rs_prev_re + (fr - hf->rs_prev_re) * f,
                          hf->rs_prev_im + (fi - hf->rs_prev_im) * f);
            hf->rs_next_t += HFDL_FS_IN / HFDL_FS_BB;
        }
        hf->rs_prev_re = fr; hf->rs_prev_im = fi;
    }
}

/* ---------------------------------------------------------------- init / API */
static void hf_init_tables(void)
{
    for (int i = 0; i < A_LEN; i++) hf->a_bits[i] = (uint8_t)((hfdl_a_octets[i >> 3] >> (7 - (i & 7))) & 1u);
    for (int s = 0; s < 32; s++) {
        hf->br0[s] = hf_parity8((uint32_t)(2 * s) & 0x6Du) ? 255u : 0u;
        hf->br1[s] = hf_parity8((uint32_t)(2 * s) & 0x4Fu) ? 255u : 0u;
    }
    for (int ar = 2; ar <= 3; ar++) {
        const int M = 1 << ar;
        float cx[8], cy[8];
        for (int i = 0; i < M; i++) hf_psk_point(M, i, &cx[i], &cy[i]);
        for (int i = 0; i < M; i++) {
            hf->psk_neigh[ar][i][0] = (uint8_t)M;
            hf->psk_neigh[ar][i][1] = (uint8_t)M;
            for (int k = 0; k < 2; k++) {
                float dmin = 1e9f; int best = M;
                for (int j = 0; j < M; j++) {
                    if (j == i) continue;
                    if (hf->psk_neigh[ar][i][0] == j) continue;
                    const float dx = cx[i] - cx[j], dy = cy[i] - cy[j];
                    const float d = dx * dx + dy * dy;
                    if (d < dmin) { dmin = d; best = j; }
                }
                hf->psk_neigh[ar][i][k] = (uint8_t)best;
            }
        }
    }
}

void Hfdl_Start(void)
{
    if (hf_running) return;
    uint32_t sz = 0;
    uint8_t* base = Ft8_ScratchBuffer(&sz);
    const uint32_t off = AUD_RING_N * sizeof(float);
    const uint32_t st_sz = (uint32_t)((sizeof(hf_state_t) + 3u) & ~3u);
    if (base == 0 || sz < off + st_sz + 15120u + 64u) return;
    hf_scratch = base;
    hf_ring = (float*)base;
    hf = (hf_state_t*)(base + off);
    hf_deint = (uint8_t*)(base + off + st_sz);
    hf_deint_cap_cols = (int16_t)((sz - off - st_sz - 64u) / 40u);
    if (hf_deint_cap_cols > 378) hf_deint_cap_cols = 378;
    memset(hf, 0, sizeof(*hf));
    hf_init_tables();
    hf->osc_re = 1.0f; hf->osc_im = 0.0f;
    hf->tk = 0.0f; hf->t_rate = 0.0f; hf->half = 0;
    for (int k = 0; k < EQ_TAPS; k++) { hf->w_re[k] = 0.0f; hf->w_im[k] = 0.0f; }
    hf->w_re[EQ_TAPS / 2] = 1.0f;
    hf->dsc_state = 0x4D4Bu; hf->dsc_pos = 0; hf->dsc_save_state = hf->dsc_state; hf->dsc_save_pos = 0;
    hf_framer_reset();
    hf_rhead = hf_rtail = 0;
    hf_running = 1;
}

void Hfdl_Stop(void)
{
    hf_running = 0;
}

void Hfdl_Clear(void)
{
    if (!hf_running || hf == 0) return;
    const uint32_t keep_seq = hf->ac_seq;
    memset(hf->ac, 0, sizeof(hf->ac));
    hf->ac_seq = keep_seq;
    memset(&hf->sq, 0, sizeof(hf->sq));
    hf->st.last_kind = 0;
    hf->st.ac_updates = 0;
    hf->st.lpdus_ok = 0;
    hf->st.frames_ok = 0;
    hf->st.frames_bad = 0;
}

uint8_t Hfdl_Active(void) { return hf_running; }

void Hfdl_AudioPush(const float* a, uint16_t n)
{
    if (!hf_running || a == 0) return;
    for (uint16_t i = 0; i < n; i++) {
        const uint16_t nh = (uint16_t)((hf_rhead + 1u) % AUD_RING_N);
        if (nh == hf_rtail) break;                  /* ring full: drop */
        hf_ring[hf_rhead] = a[i];
        hf_rhead = nh;
    }
}

void Hfdl_Task(void)
{
    if (!hf_running || hf == 0) return;
    uint16_t n = 0;
    while (hf_rtail != hf_rhead) {
        const float x = hf_ring[hf_rtail];
        hf_rtail = (uint16_t)((hf_rtail + 1u) % AUD_RING_N);
        hf_process_sample(x);
        if (++n >= 512) break;                      /* yield to the main loop */
    }
}

void Hfdl_Status(hfdl_status_t* st)
{
    if (st == 0) return;
    if (!hf_running || hf == 0) { memset(st, 0, sizeof(*st)); return; }
    st->active = 1;
    st->state = (uint8_t)((hf->fr_state == ST_A1) ? 1 : (uint8_t)(hf->fr_state + 1));
    st->last_m1 = hf->st.last_m1;
    st->frames_ok = hf->st.frames_ok;
    st->frames_bad = hf->st.frames_bad;
    st->lpdus_ok = hf->st.lpdus_ok;
    st->ac_updates = hf->st.ac_updates;
    st->last_kind = hf->st.last_kind;
    st->level = hf->st.level;
}

void Hfdl_Squitter(hfdl_squitter_t* sq)
{
    if (sq == 0) return;
    if (!hf_running || hf == 0) { memset(sq, 0, sizeof(*sq)); return; }
    *sq = hf->sq;
}

int Hfdl_AircraftList(hfdl_ac_t* out, int max)
{
    if (!hf_running || hf == 0 || out == 0 || max <= 0) return 0;
    int idx[HFDL_AC_MAX];
    int n = 0;
    for (int i = 0; i < HFDL_AC_MAX; i++) if (hf->ac[i].flight[0]) idx[n++] = i;
    for (int i = 1; i < n; i++) {
        for (int j = i; j > 0 && hf->ac[idx[j]].seq > hf->ac[idx[j - 1]].seq; j--) {
            int t = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = t;
        }
    }
    int k = 0;
    for (int i = 0; i < n && k < max; i++) out[k++] = hf->ac[idx[i]];
    return k;
}
