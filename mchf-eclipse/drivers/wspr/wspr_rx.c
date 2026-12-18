/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* WSPR receiver for the mcHF - see wspr_rx.h.
   Port of the RadioPulse Mini (resonik-ats-mini) WsprRx core (MIT-licensed yodel algorithm:
   Fano sequential decoder, deinterleave, unpack) to plain C with a RAM budget that fits the
   mcHF: the 113 s complex baseband is stored packed as 6-bit I/Q in the shared FT8 scratch
   buffer, the filter delay lines and decode arrays live in the remaining scratch + the shared
   FT4 work buffer (Ft8_AuxScratchBuffer). Front end: 12 kHz -> mix 1500 Hz -> 3 FIR decimation
   stages -> 187.5 Hz complex (128 samples = 0.6827 s symbol, 256 point zero-padded FFT gives
   0.7324 Hz bins, tone spacing = 2 bins, exactly the RadioPulse geometry at half the rate). */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "uhsdr_board.h"
#include "ui_swclock.h"
#include "wspr_rx.h"
#include "ft8_rx.h"

#define WRX_NCO_FS      12000.0f
#define WRX_FS_BB       187.5f
#define WRX_SYM         128                 /* samples per symbol at 187.5 Hz (0.6827 s) */
#define WRX_NSYM        162
#define WRX_NN          (WRX_NSYM * WRX_SYM)  /* 20736 samples = 110.592 s */
/* Stored complex samples: 21624 = 115.328 s. The two first decimation filter states moved
   to CCM RAM, freeing 512 bytes in the shared scratch buffer for +440 samples (~2.35 s) of
   extra capture slack. Together with a trigger placed WRX_TRIG_EARLY_MS before the even
   minute this centres the UTC clock tolerance at roughly +-2.4 s instead of -1.2..+1.3 s. */
#define WRX_BB_MAX      21624
#define WRX_MAX_OFF     (WRX_BB_MAX - WRX_NN)
#define WRX_OFF_STEP    8                   /* 42.7 ms timing grid */
#define WRX_PACKED      ((WRX_BB_MAX * 3) / 2)   /* 12 bit per complex sample: 32436 bytes */
#define WRX_FFT         256
#define WRX_BIN_HZ      (WRX_FS_BB / (float)WRX_FFT)       /* 0.732421875 Hz */
#define WRX_TONE_HZ     (12000.0f / 8192.0f)               /* 1.46484375 Hz */
#define WRX_GAIN        60.0f
#define WRX_TRIG_EARLY_MS 1065u             /* capture starts 1.065 s BEFORE the even UTC minute (radio clock) */
#define WRX_TRIG_WIN_MS   250u              /* accept a slightly late main-loop tick within this window */
/* capture start -> nominal WSPR signal start (+1.0 s after the even minute) when the clock is exact UTC */
#define WRX_NOMINAL_DELAY_MS (1000.0f + (float)WRX_TRIG_EARLY_MS)
#define WRX_FILTER_DELAY_MS 266.3f          /* linear-phase delay of the three decimation FIRs */

#define WRX_MAIN_NEED   (WRX_PACKED + 16 + WRX_FFT * 8 + WRX_NSYM * 4 + WRX_DEC_SIZE + 1536)
#define WRX_AUX_NEED    (256 * 4 * 3 + 256 + 128 * 8 + 16)

/* decimation FIRs (int16 Q15, sum = 32767, Blackman windowed sinc; designed offline) */
static const int16_t wspr_h1[32] = {
         0,      7,     32,     80,    158,    273,    431,    637,    886,   1171,   1477,   1785,   2071,   2312,   2486,   2577,
      2578,   2486,   2312,   2071,   1785,   1477,   1171,    886,    637,    431,    273,    158,     80,     32,      7,      0
};
static const int16_t wspr_h2[32] = {
         0,      2,     12,     27,     29,    -15,   -133,   -317,   -484,   -474,    -94,    789,   2144,   3733,   5159,   6005,
      6006,   5159,   3733,   2144,    789,    -94,   -474,   -484,   -317,   -133,    -15,     29,     27,     12,      2,      0
};
static const int16_t wspr_h3[192] = {
         0,      0,      0,      0,      0,      0,      0,      0,     -1,     -1,      1,      1,     -1,     -2,      2,      2,
        -3,     -3,      3,      4,     -4,     -5,      6,      6,     -7,     -8,      9,     10,    -10,    -12,     13,     14,
       -15,    -17,     18,     20,    -22,    -23,     25,     28,    -30,    -32,     35,     37,    -40,    -43,     46,     50,
       -53,    -57,     61,     65,    -70,    -75,     80,     85,    -91,    -97,    103,    109,   -116,   -124,    132,    140,
      -149,   -158,    168,    179,   -190,   -203,    216,    230,   -245,   -261,    279,    298,   -319,   -342,    367,    396,
      -427,   -463,    504,    550,   -605,   -669,    746,    840,   -959,  -1114,   1323,   1624,  -2096,  -2942,   4912,  14749,
     14752,   4912,  -2942,  -2096,   1624,   1323,  -1114,   -959,    840,    746,   -669,   -605,    550,    504,   -463,   -427,
       396,    367,   -342,   -319,    298,    279,   -261,   -245,    230,    216,   -203,   -190,    179,    168,   -158,   -149,
       140,    132,   -124,   -116,    109,    103,    -97,    -91,     85,     80,    -75,    -70,     65,     61,    -57,    -53,
        50,     46,    -43,    -40,     37,     35,    -32,    -30,     28,     25,    -23,    -22,     20,     18,    -17,    -15,
        14,     13,    -12,    -10,     10,      9,     -8,     -7,      6,      6,     -5,     -4,      4,      3,     -3,     -3,
         2,      2,     -2,     -1,      1,      1,     -1,     -1,      0,      0,      0,      0,      0,      0,      0,      0
};

/* local oscillator e^{-j 2 pi 1500 n / 12000}, period 8 */
static const float wrx_cos8[8] = { 1.0f, 0.70710678f, 0.0f, -0.70710678f, -1.0f, -0.70710678f, 0.0f, 0.70710678f };
static const float wrx_sin8[8] = { 0.0f, -0.70710678f, -1.0f, -0.70710678f, 0.0f, 0.70710678f, 1.0f, 0.70710678f };

/* WSPR sync vector, MSB first (21 bytes, last six bits padding) */
static const uint8_t wrx_sync_bytes[21] = {
    0xC0, 0x8E, 0x25, 0xE0, 0x25, 0x02, 0xCD, 0x1A,
    0x1A, 0xA9, 0x2C, 0x6A, 0x20, 0x93, 0xB3, 0x47,
    0x05, 0x30, 0x1A, 0xC6, 0x00
};

typedef struct { float r[32], i[32]; } wrx_fil32_t;
typedef struct { float r[192], i[192]; } wrx_fil192_t;

/* stage 1 and 2 filter states (512 B) live in CCM RAM: this frees enough of the shared
   FT8 scratch buffer to lengthen the WSPR capture window by ~2.35 s */
static wrx_fil32_t wrx_f1_ccm __attribute__((section(".ccm")));
static wrx_fil32_t wrx_f2_ccm __attribute__((section(".ccm")));

/* scratch pointers (inside the shared FT8 buffers) */
static uint8_t*      wrx_pk;
static float*        wrx_fftr;
static float*        wrx_ffti;
static int16_t*      wrx_metrics;     /* [WRX_NSYM][2] */
static wrx_fil32_t*  wrx_f1;
static wrx_fil32_t*  wrx_f2;
static wrx_fil192_t* wrx_f3;
static float*        wrx_cur;
static float*        wrx_best;
static uint8_t*      wrx_boff;
static float*        wrx_p;
static float*        wrx_twr;
static float*        wrx_twi;

/* incremental decode state (carved from the free tail of the shared FT8 scratch buffer):
   the decode is split into small steps run from the main loop so the UI/UTC clock never
   freezes for seconds at the end of a slot (Fano decoder runs a bounded number of visits
   per call, the 57 timing offsets are processed a few per call). */
typedef struct {
    int32_t  f_cum[82];
    uint32_t f_reg[82];
    uint32_t f_tried[3];
    uint32_t f_bits[3];
    int32_t  f_T;
    int32_t  f_k;
    uint32_t f_visits;
    uint8_t  f_busy;
    uint8_t  phase;             /* 0 idle, 1 offsets, 2 candidate prepare, 3 Fano, 4 finish */
    uint8_t  pad[2];
    int32_t  bin, off;
    int32_t  oi, offsets;
    int32_t  ci, nc, found;
    int32_t  cand_bin[8];
    int32_t  cand_oi[8];
    float    cand_score[8];
    float    sig_sum, noise_sum;
    int32_t  hits;
} wrx_dec_t;
#define WRX_DEC_SIZE   ((uint32_t)((sizeof(wrx_dec_t) + 3u) & ~3u))
static wrx_dec_t*    wrx_dec;

/* front end state (audio ISR) */
static volatile uint8_t  wrx_active;      /* page open */
static volatile uint8_t  wrx_capturing;   /* storing baseband samples */
static volatile uint32_t wrx_nsamp;       /* complex samples stored */
static volatile uint8_t  wrx_audio_flag;
static uint32_t          wrx_last_audio_tick;
static uint8_t           wrx_nco;
static uint8_t           wrx_w1, wrx_c1, wrx_w2, wrx_c2, wrx_c3;
static uint16_t          wrx_w3;
static uint8_t*          wrx_pack_ptr;
static uint32_t          wrx_pack_acc;
static uint8_t           wrx_pack_nb;

/* task state */
static uint8_t  wrx_state;               /* 0 waiting, 1 capturing, 2 decode pending/decoding */
static uint32_t wrx_slot_min;
static uint8_t  wrx_slot_hour;
static uint8_t  wrx_trig_guard;          /* minute whose capture was already started */
static wspr_rx_msg_t wrx_msgs[8];
static uint8_t  wrx_count;
/* cumulative log of every decode across slots (ring, newest at wrx_log_head-1) */
static wspr_rx_msg_t wrx_log[WSPR_RX_LOG_MAX];
static uint8_t  wrx_log_n;
static uint8_t  wrx_log_head;
static uint8_t  wrx_have_result;
static uint8_t  wrx_last_cand;
static uint8_t  wrx_last_hits[8];
static uint8_t  wrx_audio_ok;
static int32_t  wrx_clock_fix;          /* pending UTC clock correction (ms) from decoded DT */

int32_t WsprRxTakeClockFixMs(void)
{
    const int32_t v = wrx_clock_fix;
    wrx_clock_fix = 0;
    return v;
}

/* ---------------------------------------------------------------- front end (ISR) */
static void wrx_get(uint32_t idx, float* re, float* im)
{
    const uint32_t bp = idx * 12u;
    const uint8_t* p = wrx_pk + (bp >> 3);
    const uint32_t sh = bp & 7u;
    uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    v = (v >> sh) & 0xFFFu;
    int i6 = (int)(v & 0x3Fu);
    int q6 = (int)((v >> 6) & 0x3Fu);
    if (i6 >= 32) i6 -= 64;
    if (q6 >= 32) q6 -= 64;
    *re = (float)i6;
    *im = (float)q6;
}

static void wrx_stage3(float xr, float xi)
{
    const uint16_t p = wrx_w3;
    wrx_f3->r[p] = xr;
    wrx_f3->i[p] = xi;
    wrx_w3 = (p + 1u >= 192u) ? 0u : (uint16_t)(p + 1u);
    if (++wrx_c3 < 2u) return;
    wrx_c3 = 0;
    float yr = 0.0f, yi = 0.0f;
    int j = (int)p;
    for (int k = 0; k < 192; k++) {
        const float h = (float)wspr_h3[k];
        yr += h * wrx_f3->r[j];
        yi += h * wrx_f3->i[j];
        if (--j < 0) j = 191;
    }
    yr *= (1.0f / 32767.0f);
    yi *= (1.0f / 32767.0f);
    const uint32_t ns = wrx_nsamp;
    if (ns >= WRX_BB_MAX) { wrx_capturing = 0; return; }
    int qi = (int)lroundf(yr * WRX_GAIN);
    int qq = (int)lroundf(yi * WRX_GAIN);
    if (qi < -32) qi = -32; else if (qi > 31) qi = 31;
    if (qq < -32) qq = -32; else if (qq > 31) qq = 31;
    const uint32_t bits = ((uint32_t)(qi & 0x3F)) | ((uint32_t)(qq & 0x3F) << 6);
    wrx_pack_acc |= bits << wrx_pack_nb;
    wrx_pack_nb = (uint8_t)(wrx_pack_nb + 12u);
    while (wrx_pack_nb >= 8u) {
        *wrx_pack_ptr++ = (uint8_t)(wrx_pack_acc & 0xFFu);
        wrx_pack_acc >>= 8;
        wrx_pack_nb = (uint8_t)(wrx_pack_nb - 8u);
    }
    wrx_nsamp = ns + 1u;
    if (wrx_nsamp >= WRX_BB_MAX) {
        while (wrx_pack_nb > 0u) {
            *wrx_pack_ptr++ = (uint8_t)(wrx_pack_acc & 0xFFu);
            wrx_pack_acc >>= 8;
            wrx_pack_nb = (uint8_t)(wrx_pack_nb - 8u);
        }
        wrx_capturing = 0;
    }
}

static void wrx_stage2(float xr, float xi)
{
    const uint8_t p = wrx_w2;
    wrx_f2->r[p] = xr;
    wrx_f2->i[p] = xi;
    wrx_w2 = (uint8_t)((p + 1u) & 31u);
    if (++wrx_c2 < 4u) return;
    wrx_c2 = 0;
    float yr = 0.0f, yi = 0.0f;
    int j = (int)p;
    for (int k = 0; k < 32; k++) {
        const float h = (float)wspr_h2[k];
        yr += h * wrx_f2->r[j];
        yi += h * wrx_f2->i[j];
        if (--j < 0) j = 31;
    }
    const float sc = 1.0f / 32767.0f;
    wrx_stage3(yr * sc, yi * sc);
}

static void wrx_stage1(float xr, float xi)
{
    const uint8_t p = wrx_w1;
    wrx_f1->r[p] = xr;
    wrx_f1->i[p] = xi;
    wrx_w1 = (uint8_t)((p + 1u) & 31u);
    if (++wrx_c1 < 8u) return;
    wrx_c1 = 0;
    float yr = 0.0f, yi = 0.0f;
    int j = (int)p;
    for (int k = 0; k < 32; k++) {
        const float h = (float)wspr_h1[k];
        yr += h * wrx_f1->r[j];
        yi += h * wrx_f1->i[j];
        if (--j < 0) j = 31;
    }
    const float sc = 1.0f / 32767.0f;
    wrx_stage2(yr * sc, yi * sc);
}

void WsprRxAudio_Push(const float* src12k, int n)
{
    if (!wrx_active || src12k == 0 || n <= 0) return;
    wrx_audio_flag = 1;
    if (!wrx_capturing) return;
    for (int i = 0; i < n; i++) {
        const float x = src12k[i];
        const uint8_t ph = wrx_nco;
        wrx_nco = (uint8_t)((ph + 1u) & 7u);
        wrx_stage1(x * wrx_cos8[ph], x * wrx_sin8[ph]);
    }
}

/* ---------------------------------------------------------------- FFT 256 complex */
static void wrx_fft(float* re, float* im)
{
    for (int i = 1, j = 0; i < 256; i++) {
        int bit = 128;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= 256; len <<= 1) {
        const int half = len >> 1, tstep = 256 / len;
        for (int base = 0; base < 256; base += len) {
            for (int j = 0; j < half; j++) {
                const float wr = wrx_twr[j * tstep], wi = wrx_twi[j * tstep];
                const int a = base + j, b = a + half;
                const float xr = re[b] * wr - im[b] * wi;
                const float xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr; im[b] = im[a] - xi;
                re[a] += xr; im[a] += xi;
            }
        }
    }
}

static void wrx_symbol_fft(uint32_t start, int zeropad)
{
    for (int n = 0; n < WRX_SYM; n++) wrx_get(start + (uint32_t)n, &wrx_fftr[n], &wrx_ffti[n]);
    if (zeropad) {
        for (int n = WRX_SYM; n < WRX_FFT; n++) { wrx_fftr[n] = 0.0f; wrx_ffti[n] = 0.0f; }
    }
    wrx_fft(wrx_fftr, wrx_ffti);
    for (int b = 0; b < WRX_FFT; b++) wrx_p[b] = wrx_fftr[b] * wrx_fftr[b] + wrx_ffti[b] * wrx_ffti[b];
}

/* ---------------------------------------------------------------- Fano + unpack */
static int wrx_rev8(int i)
{
    int j = 0;
    for (int k = 0; k < 8; k++) { j = (j << 1) | (i & 1); i >>= 1; }
    return j;
}

static int wrx_parity32(uint32_t x)
{
    x ^= x >> 16; x ^= x >> 8; x ^= x >> 4; x &= 0xFu;
    return (0x6996 >> x) & 1;
}

static int32_t wrx_branch(int k, uint32_t reg, int u)
{
    const uint32_t r = (reg << 1) | (uint32_t)u;
    const int c0 = wrx_parity32(r & 0xF2D05351UL);
    const int c1 = wrx_parity32(r & 0xE4613C47UL);
    /* deinterleaved symbol kk -> original metric symbol wrx_boff[kk] (sequence built before
       the Fano run, reusing the no longer needed best-offset table) */
    const int j0 = (int)wrx_boff[(2 * k) & 255];
    const int j1 = (int)wrx_boff[(2 * k + 1) & 255];
    return (int32_t)wrx_metrics[2 * j0 + c0] + (int32_t)wrx_metrics[2 * j1 + c1];
}

#define WRX_FANO_DEPTH  81
#define WRX_FANO_DELTA  32
#define WRX_FANO_CAP    400000u
#define WRX_FANO_CHUNK  6000u

static int wrx_bit_get(const uint32_t w[3], int i)
{
    return (int)((w[i >> 5] >> (i & 31)) & 1u);
}

static void wrx_bit_put(uint32_t w[3], int i, int v)
{
    if (v) w[i >> 5] |= (1u << (i & 31));
    else w[i >> 5] &= ~(1u << (i & 31));
}

static void wrx_fano_begin(void)
{
    wrx_dec_t* d = wrx_dec;
    memset(d->f_tried, 0, sizeof(d->f_tried));
    memset(d->f_bits, 0, sizeof(d->f_bits));
    d->f_reg[0] = 0;
    d->f_cum[0] = 0;
    d->f_k = 0;
    d->f_T = 0;
    d->f_visits = 0;
    d->f_busy = 0;
}

/* incremental Fano decoder: runs at most WRX_FANO_CHUNK visits per call.
   returns 1 = decoded, -1 = gave up, 0 = paused (call again) */
static int wrx_fano_step(void)
{
    wrx_dec_t* d = wrx_dec;
    const uint32_t stop = d->f_visits + WRX_FANO_CHUNK;
    for (;;) {
        if (d->f_busy) {
            if (++d->f_visits > WRX_FANO_CAP) return -1;
            const int32_t prev = d->f_k ? d->f_cum[d->f_k - 1] : (-2147483647 - 1);
            if (prev >= d->f_T) {
                d->f_k--;
                if (wrx_bit_get(d->f_tried, d->f_k) == 0 && d->f_k < 50) {
                    wrx_bit_put(d->f_tried, d->f_k, 1);
                    d->f_busy = 0;
                }
            } else {
                d->f_T -= WRX_FANO_DELTA;
                wrx_bit_put(d->f_tried, d->f_k, 0);
                d->f_busy = 0;
            }
        } else {
            if (++d->f_visits > WRX_FANO_CAP) return -1;
            if (d->f_k == WRX_FANO_DEPTH) return 1;
            int u = -1;
            int32_t bm = 0;
            if (d->f_k < 50) {
                const int tr = wrx_bit_get(d->f_tried, d->f_k);
                if (tr < 2) {
                    const int32_t m0 = wrx_branch(d->f_k, d->f_reg[d->f_k], 0);
                    const int32_t m1 = wrx_branch(d->f_k, d->f_reg[d->f_k], 1);
                    if (tr == 0) { if (m0 >= m1) { u = 0; bm = m0; } else { u = 1; bm = m1; } }
                    else { if (m0 >= m1) { u = 1; bm = m1; } else { u = 0; bm = m0; } }
                }
            } else if (wrx_bit_get(d->f_tried, d->f_k) == 0) {
                u = 0;
                bm = wrx_branch(d->f_k, d->f_reg[d->f_k], 0);
            }
            if (u >= 0 && d->f_cum[d->f_k] + bm >= d->f_T) {
                const int32_t old = d->f_cum[d->f_k], next = old + bm;
                wrx_bit_put(d->f_bits, d->f_k, u);
                d->f_reg[d->f_k + 1] = (d->f_reg[d->f_k] << 1) | (uint32_t)u;
                d->f_cum[d->f_k + 1] = next;
                if (old < d->f_T + WRX_FANO_DELTA) {
                    while (next >= d->f_T + WRX_FANO_DELTA) d->f_T += WRX_FANO_DELTA;
                }
                d->f_k++;
                if (d->f_k == WRX_FANO_DEPTH) return 1;
                wrx_bit_put(d->f_tried, d->f_k, 0);
            } else {
                d->f_busy = 1;
            }
        }
        if (d->f_visits >= stop) return 0;
    }
}

static bool wrx_unpack(const uint8_t packed[11], char* call, char* grid, uint8_t* power)
{
    for (int i = 7; i < 11; i++) if (packed[i]) return false;
    uint64_t left = 0;
    for (int i = 0; i < 7; i++) left |= (uint64_t)packed[i] << (56 - 8 * i);
    if (left & 0x3FFFu) return false;
    const uint64_t bits = left >> 14;
    uint32_t n = (uint32_t)(bits >> 22);
    const uint32_t m = (uint32_t)(bits & 0x3FFFFFu);

    char a[6];
    for (int pos = 5; pos >= 3; pos--) {
        const uint32_t v = n % 27u; n /= 27u;
        if (v > 26u) return false;
        a[pos] = (v < 26u) ? (char)('A' + v) : ' ';
    }
    const uint32_t d = n % 10u; n /= 10u;
    a[2] = (char)('0' + d);
    for (int pos = 1; pos >= 0; pos--) {
        const uint32_t v = n % 36u; n /= 36u;
        if (v < 10u) a[pos] = (char)('0' + v);
        else if (v < 36u) a[pos] = (char)('A' + v - 10u);
        else a[pos] = ' ';
    }

    int len = 0;
    for (int i = 0; i < 6; i++) if (a[i] != ' ') call[len++] = a[i];
    call[len] = 0;
    if (len < 3 || len > 6) return false;
    bool digit = false;
    for (int i = 0; i < len; i++) {
        const char c = call[i];
        if (c >= '0' && c <= '9') digit = true;
        else if (c < 'A' || c > 'Z') return false;
    }
    if (!digit) return false;

    const uint32_t pw = m % 128u;
    if (pw < 64u || pw > 124u) return false;
    *power = (uint8_t)(pw - 64u);
    const uint32_t g = m / 128u;
    if (g >= 32400u) return false;
    const int lat = (int)(g % 180u);
    const int lon = 179 - (int)(g / 180u);
    const int g0 = lon / 10, g1 = lat / 10, g2 = lon % 10, g3 = lat % 10;
    if (g0 < 0 || g0 > 17 || g1 < 0 || g1 > 17) return false;
    grid[0] = (char)('A' + g0);
    grid[1] = (char)('A' + g1);
    grid[2] = (char)('0' + g2);
    grid[3] = (char)('0' + g3);
    grid[4] = 0;
    return true;
}

/* ---------------------------------------------------------------- decode */
/* the slot is decoded incrementally (wrx_decode_task, called every main loop pass by
   WsprRxTask): timing-offset search, candidate metrics and the Fano decoder are all
   time-sliced so the UI and the UTC clock keep updating during the decode */

static void wrx_candidate_prepare(void)
{
    wrx_dec_t* d = wrx_dec;
    const int bin = d->bin;
    const int off = d->off;
    float sigSum = 0.0f, noiseSum = 0.0f;
    int hits = 0;
    for (int i = 0; i < WRX_NSYM; i++) {
        wrx_symbol_fft((uint32_t)off + (uint32_t)i * WRX_SYM, 1);
        const int s = (int)((wrx_sync_bytes[i >> 3] >> (7 - (i & 7))) & 1);
        int strongest = 0;
        float bestE = -1.0f;
        for (int k = 0; k < 4; k++) {
            const float e = wrx_p[(bin + 2 * k) & 255];
            if (e > bestE) { bestE = e; strongest = k; }
        }
        if ((strongest & 1) == s) hits++;
        const float e0 = wrx_p[(bin + 2 * s) & 255];
        const float e1 = wrx_p[(bin + 2 * (s + 2)) & 255];
        const float other = wrx_p[(bin + 2 * (1 - s)) & 255] + wrx_p[(bin + 2 * (3 - s)) & 255];
        const float total = e0 + e1 + other + 1e-30f;
        const float m0 = 16.0f * (log2f(2.0f * e0 / total + 1e-12f) - 0.5f);
        const float m1 = 16.0f * (log2f(2.0f * e1 / total + 1e-12f) - 0.5f);
        wrx_metrics[2 * i] = (int16_t)lroundf(m0);
        wrx_metrics[2 * i + 1] = (int16_t)lroundf(m1);

        /* noise floor: bins away from the four tones and their leakage */
        float ns = 0.0f;
        int nk = 0;
        for (int b = 0; b < WRX_FFT; b++) {
            bool near = false;
            for (int k = 0; k < 4; k++) {
                int dd = b - ((bin + 2 * k) & 255);
                if (dd < 0) dd = -dd;
                if (dd > 128) dd = 256 - dd;
                if (dd <= 8) { near = true; break; }
            }
            if (!near) { ns += wrx_p[b]; nk++; }
        }
        const float nb = nk ? (ns / (float)nk) : 0.0f;
        sigSum += (e0 + e1) - 2.0f * nb;
        noiseSum += nb;
    }
    d->sig_sum = sigSum;
    d->noise_sum = noiseSum;
    d->hits = hits;

    /* deinterleave sequence: deinterleaved symbol kk -> original metric symbol j
       (stored in the no longer needed best-offset table) */
    int kk = 0;
    for (int i = 0; i < 256 && kk < WRX_NSYM; i++) {
        const int j = wrx_rev8(i);
        if (j < WRX_NSYM) wrx_boff[kk++] = (uint8_t)j;
    }
    wrx_fano_begin();
}

static void wrx_candidate_complete(void)
{
    wrx_dec_t* d = wrx_dec;
    uint8_t packed[11];
    memset(packed, 0, sizeof(packed));
    for (int i = 0; i < 50; i++) {
        if (wrx_bit_get(d->f_bits, i)) packed[i / 8] |= (uint8_t)(1u << (7 - (i % 8)));
    }
    char call[12], grid[6];
    uint8_t power = 0;
    if (!wrx_unpack(packed, call, grid, &power)) return;

    wspr_rx_msg_t m;
    memset(&m, 0, sizeof(m));
    memcpy(m.call, call, 7);
    memcpy(m.grid, grid, 5);
    m.power_dbm = power;
    m.hits = (uint8_t)(d->hits > 255 ? 255 : d->hits);
    /* capture starts WRX_TRIG_MS after the even minute = WRX_NOMINAL_DELAY_MS before the
       nominal WSPR start (+1.0 s) when the radio clock is exact UTC */
    const int off = d->off;
    m.dt_ms = (int16_t)lroundf((float)off * (1000.0f / WRX_FS_BB) - WRX_FILTER_DELAY_MS - WRX_NOMINAL_DELAY_MS);
    {
        float fres = (float)d->bin * WRX_BIN_HZ;
        if (fres > WRX_FS_BB * 0.5f) fres -= WRX_FS_BB;
        const float ahz = 1500.0f + fres + 1.5f * WRX_TONE_HZ;
        m.audio_hz = (uint16_t)lroundf(ahz);
    }
    /* signal over noise in one 1.46 Hz bin, scaled to 2500 Hz */
    const float sig = d->sig_sum / (float)WRX_NSYM;
    const float noise = d->noise_sum / (float)WRX_NSYM;
    const float ratio = (noise > 0.0f && sig > 0.0f)
        ? sig / (noise * (2500.0f / WRX_TONE_HZ)) : 0.0f;
    float snr = (ratio > 0.0f) ? 10.0f * log10f(ratio) : -30.0f;
    if (snr < -30.0f) snr = -30.0f;
    if (snr > 40.0f) snr = 40.0f;
    m.snr = (int8_t)lroundf(snr);

    bool dup = false;
    for (int j = 0; j < d->found; j++) {
        if (!strcmp(wrx_msgs[j].call, m.call) &&
            (int)wrx_msgs[j].audio_hz - (int)m.audio_hz < 3 &&
            (int)m.audio_hz - (int)wrx_msgs[j].audio_hz < 3) dup = true;
    }
    if (dup) return;
    if (d->found < 8) wrx_msgs[d->found++] = m;
}

static void wrx_decode_finish(void)
{
    wrx_dec_t* d = wrx_dec;
    const int found = d->found;
    wrx_count = (uint8_t)found;
    wrx_have_result = 1;
    for (int i = 0; i < found; i++) {
        wrx_msgs[i].slot_hour = wrx_slot_hour;
        wrx_msgs[i].slot_min = (uint8_t)(wrx_slot_min & 0xFFu);
        wrx_log[wrx_log_head] = wrx_msgs[i];
        wrx_log_head = (uint8_t)((wrx_log_head + 1u) % (uint8_t)WSPR_RX_LOG_MAX);
        if (wrx_log_n < (uint8_t)WSPR_RX_LOG_MAX) wrx_log_n++;
    }
    /* clock fine-sync from the decoded stations: DT is the signal start relative to the radio's
       nominal WSPR start, so a positive DT means the UTC clock is ahead by that much (the search
       grid is 42.7 ms, a few tens of ms remain). Correct only on real (Fano/CRC valid) decodes */
    if (found > 0) {
        int32_t sum = 0;
        for (int i = 0; i < found; i++) sum += (int32_t)wrx_msgs[i].dt_ms;
        int32_t corr = -(sum / found);
        if (corr > -40 && corr < 40) corr = 0;
        if (corr > 1500 || corr < -1500) corr = 0;
        wrx_clock_fix += corr;
    }
    d->phase = 0;
}

static void wrx_decode_begin(void)
{
    wrx_dec_t* d = wrx_dec;
    if (d == 0) return;
    const int bbN = (int)WRX_BB_MAX;
    int maxOff = bbN - WRX_NN;
    if (maxOff > WRX_MAX_OFF) maxOff = WRX_MAX_OFF;
    d->offsets = maxOff / WRX_OFF_STEP + 1;
    for (int b = 0; b < WRX_FFT; b++) { wrx_best[b] = -1e30f; wrx_boff[b] = 0; }
    d->oi = 0;
    d->nc = 0;
    d->ci = 0;
    d->found = 0;
    d->phase = 1;
}

static void wrx_decode_task(void)
{
    wrx_dec_t* d = wrx_dec;
    if (d == 0) return;
    if (d->phase == 1) {
        /* timing-offset search: a few offsets per call (<= 10 ms of work) */
        const uint32_t t0 = ts.sysclock;
        int done = 0;
        while (d->oi < d->offsets) {
            const int off = d->oi * WRX_OFF_STEP;
            for (int b = 0; b < WRX_FFT; b++) wrx_cur[b] = 0.0f;
            for (int i = 0; i < WRX_NSYM; i++) {
                wrx_symbol_fft((uint32_t)off + (uint32_t)i * WRX_SYM, 1);
                const int s = (int)((wrx_sync_bytes[i >> 3] >> (7 - (i & 7))) & 1);
                const int o0 = 2 * s, o1 = o0 + 4;
                const int o2 = 2 * (1 - s), o3 = 2 * (3 - s);
                for (int b = 0; b < WRX_FFT; b++) {
                    wrx_cur[b] += wrx_p[(b + o0) & 255] + wrx_p[(b + o1) & 255]
                                - wrx_p[(b + o2) & 255] - wrx_p[(b + o3) & 255];
                }
            }
            for (int b = 0; b < WRX_FFT; b++) {
                if (wrx_cur[b] > wrx_best[b]) {
                    wrx_best[b] = wrx_cur[b];
                    wrx_boff[b] = (uint8_t)d->oi;
                }
            }
            d->oi++;
            done++;
            if ((uint32_t)(ts.sysclock - t0) >= 1u || done >= 4) break;
        }
        if (d->oi < d->offsets) return;

        /* up to 8 frequency peaks: circular bin space, at least 4 bins apart */
        int nc = 0;
        float top = 0.0f;
        for (int b = 0; b < WRX_FFT; b++) if (wrx_best[b] > top) top = wrx_best[b];
        if (top > 0.0f) {
            for (int b = 0; b < WRX_FFT && nc < 8; b++) {
                const int prev = (b + WRX_FFT - 1) & 255, next = (b + 1) & 255;
                if (wrx_best[b] < top * 0.05f) continue;
                if (wrx_best[b] < wrx_best[prev] || wrx_best[b] <= wrx_best[next]) continue;
                bool near = false;
                for (int j = 0; j < nc; j++) {
                    int dd = d->cand_bin[j] - b;
                    if (dd < 0) dd = -dd;
                    if (dd > 128) dd = 256 - dd;
                    if (dd < 4) near = true;
                }
                if (near) continue;
                d->cand_bin[nc] = b;
                d->cand_oi[nc] = (int)wrx_boff[b];
                d->cand_score[nc] = wrx_best[b];
                nc++;
            }
        }
        d->nc = nc;
        wrx_last_cand = (uint8_t)nc;
        for (int i = 1; i < nc; i++) {
            for (int j = i; j > 0 && d->cand_score[j] > d->cand_score[j - 1]; j--) {
                const int tb = d->cand_bin[j]; d->cand_bin[j] = d->cand_bin[j - 1]; d->cand_bin[j - 1] = tb;
                const int to = d->cand_oi[j]; d->cand_oi[j] = d->cand_oi[j - 1]; d->cand_oi[j - 1] = to;
                const float ts_ = d->cand_score[j]; d->cand_score[j] = d->cand_score[j - 1]; d->cand_score[j - 1] = ts_;
            }
        }
        d->ci = 0;
        d->found = 0;
        if (nc == 0) {
            wrx_decode_finish();
        } else {
            d->phase = 2;
        }
        return;
    }
    if (d->phase == 2) {
        if (d->ci >= d->nc || d->found >= 8) { wrx_decode_finish(); return; }
        d->bin = d->cand_bin[d->ci];
        d->off = d->cand_oi[d->ci] * WRX_OFF_STEP;
        wrx_candidate_prepare();
        d->phase = 3;
        return;
    }
    if (d->phase == 3) {
        const int r = wrx_fano_step();
        if (r == 0) return;                     /* paused: continue on the next main loop pass */
        if (r > 0) wrx_candidate_complete();
        wrx_last_hits[d->ci < 8 ? d->ci : 0] = (uint8_t)(d->hits > 255 ? 255 : d->hits);
        d->ci++;
        d->phase = (d->ci < d->nc && d->found < 8) ? 2 : 4;
        if (d->phase == 4) wrx_decode_finish();
    }
}

/* ---------------------------------------------------------------- lifecycle / task */
static void wrx_begin_capture(void)
{
    memset(wrx_f1, 0, sizeof(*wrx_f1));
    memset(wrx_f2, 0, sizeof(*wrx_f2));
    memset(wrx_f3, 0, sizeof(*wrx_f3));
    wrx_nco = 0;
    wrx_w1 = wrx_c1 = wrx_w2 = wrx_c2 = wrx_c3 = 0;
    wrx_w3 = 0;
    wrx_pack_ptr = wrx_pk;
    wrx_pack_acc = 0;
    wrx_pack_nb = 0;
    wrx_nsamp = 0;
    wrx_capturing = 1;
    wrx_state = 1;
}

void WsprRxStart(void)
{
    wrx_active = 0;
    wrx_capturing = 0;
    wrx_state = 0;
    wrx_count = 0;
    wrx_have_result = 0;
    wrx_nsamp = 0;
    wrx_slot_min = 0xFF;                    /* no slot triggered yet (minute guard in WsprRxTask) */
    wrx_trig_guard = 0xFF;
    wrx_audio_ok = 0;
    wrx_last_audio_tick = ts.sysclock - 1000u;
    wrx_dec = 0;

    uint32_t sz = 0, asz = 0;
    uint8_t* base = Ft8_ScratchBuffer(&sz);
    uint8_t* aux = Ft8_AuxScratchBuffer(&asz);
    if (base == 0 || aux == 0 || sz < (uint32_t)WRX_MAIN_NEED || asz < (uint32_t)WRX_AUX_NEED + 64u) {
        return;
    }
    uintptr_t p = (uintptr_t)base;
    uintptr_t end = p + sz;
    p = (p + 3u) & ~(uintptr_t)3u;
    wrx_pk = (uint8_t*)p; p += WRX_PACKED + 2;
    p = (p + 3u) & ~(uintptr_t)3u;
    if (p + WRX_FFT * 8u + WRX_NSYM * 4u + WRX_DEC_SIZE + sizeof(wrx_fil192_t) + 16u > end) return;
    wrx_fftr = (float*)p; p += WRX_FFT * 4u;
    wrx_ffti = (float*)p; p += WRX_FFT * 4u;
    wrx_metrics = (int16_t*)p; p += WRX_NSYM * 4u;
    p = (p + 3u) & ~(uintptr_t)3u;
    if (p + WRX_DEC_SIZE + sizeof(wrx_fil192_t) + 16u > end) return;
    wrx_dec = (wrx_dec_t*)p; p += WRX_DEC_SIZE;
    memset(wrx_dec, 0, sizeof(wrx_dec_t));
    wrx_f1 = &wrx_f1_ccm;
    wrx_f2 = &wrx_f2_ccm;
    wrx_f3 = (wrx_fil192_t*)p; p += sizeof(wrx_fil192_t);
    if (p > end) return;

    uintptr_t q = (uintptr_t)aux;
    uintptr_t qend = q + asz;
    q = (q + 3u) & ~(uintptr_t)3u;
    if (q + 256u * 4u * 3u + 256u + 128u * 8u + 16u > qend) return;
    wrx_cur = (float*)q; q += 256u * 4u;
    wrx_best = (float*)q; q += 256u * 4u;
    wrx_p = (float*)q; q += 256u * 4u;
    wrx_boff = (uint8_t*)q; q += 256u;
    q = (q + 3u) & ~(uintptr_t)3u;
    wrx_twr = (float*)q; q += 128u * 4u;
    wrx_twi = (float*)q; q += 128u * 4u;
    if (q > qend) return;

    for (int k = 0; k < 128; k++) {
        const float ang = -2.0f * 3.14159265358979f * (float)k / 256.0f;
        wrx_twr[k] = cosf(ang);
        wrx_twi[k] = sinf(ang);
    }
    wrx_active = 1;
}

void WsprRxStop(void)
{
    wrx_active = 0;
    wrx_capturing = 0;
    wrx_state = 0;
    if (wrx_dec != 0) wrx_dec->phase = 0;
}

uint8_t WsprRxActive(void)
{
    return wrx_active;
}

void WsprRxTask(void)
{
    if (!wrx_active) return;
    if (wrx_audio_flag) {
        wrx_audio_flag = 0;
        wrx_last_audio_tick = ts.sysclock;
    }
    wrx_audio_ok = ((uint32_t)(ts.sysclock - wrx_last_audio_tick) < 200u) ? 1u : 0u;

    if (wrx_state == 0) {
        uint8_t h = 0, m = 0, s = 0;
        UiSwClock_GetUtc(0, 0, 0, &h, &m, &s);
        const uint32_t ms = (uint32_t)s * 1000u + UiSwClock_GetMsFrac();
        /* WSPR transmissions start at even UTC minutes (+1 s) and last 110.6 s. The capture
           starts WRX_TRIG_EARLY_MS BEFORE the even minute (end of the preceding odd minute) by
           the radio's UTC clock and lasts 115.3 s: the timing search then covers a clock that is
           about 2.4 s BEHIND to 2.4 s AHEAD of real UTC (previously only -1.2..+1.3 s; the
           earlier confirmed decode had dt +1182 ms, right at the old edge, so a clock a little
           ahead stopped decoding completely). The guard stops a re-trigger within the same odd
           minute; a delayed main-loop tick is accepted only inside a short window so the
           nominal capture time stays accurate for the DT clock correction. */
        const uint32_t trig_at = 60000u - WRX_TRIG_EARLY_MS;
        if ((m & 1u) != 0u && ms >= trig_at && ms <= trig_at + WRX_TRIG_WIN_MS && wrx_trig_guard != m) {
            wrx_trig_guard = m;
            wrx_slot_min = (uint32_t)((m + 1u) % 60u);
            wrx_slot_hour = (m == 59u) ? (uint8_t)((h + 1u) % 24u) : h;
            wrx_begin_capture();
        }
    } else if (wrx_state == 1) {
        if (!wrx_capturing && wrx_nsamp >= WRX_BB_MAX) {
            wrx_state = 2;
            wrx_decode_begin();
        }
    }
    if (wrx_state == 2) {
        wrx_decode_task();
        if (wrx_dec == 0 || wrx_dec->phase == 0) wrx_state = 0;
    }
}

int WsprRxHistory(wspr_rx_msg_t* out, int max)
{
    int n = (int)wrx_count;
    if (n > max) n = max;
    if (out == 0) return n;
    for (int i = 0; i < n; i++) out[i] = wrx_msgs[i];
    return n;
}

int WsprRxLogCount(void)
{
    return (int)wrx_log_n;
}

void WsprRxClearLog(void)
{
    wrx_log_n = 0;
    wrx_log_head = 0;
}

int WsprRxLogGet(int idx, wspr_rx_msg_t* msg)
{
    if (msg == 0 || idx < 0 || idx >= (int)wrx_log_n) return 0;
    const int i = ((int)wrx_log_head - 1 - idx + (int)WSPR_RX_LOG_MAX * 2) % (int)WSPR_RX_LOG_MAX;
    *msg = wrx_log[i];
    return 1;
}

int WsprRxLog(wspr_rx_msg_t* out, int max)
{
    int n = (int)wrx_log_n;
    if (n > max) n = max;
    if (out == 0) return n;
    for (int i = 0; i < n; i++) WsprRxLogGet(i, &out[i]);
    return n;
}

void WsprRxStatus(wspr_rx_status_t* st)
{
    if (st == 0) return;
    memset(st, 0, sizeof(*st));
    st->state = wrx_state;
    st->capture_pct = (wrx_nsamp >= WRX_BB_MAX) ? 100u : (uint8_t)((wrx_nsamp * 100u) / (uint32_t)WRX_BB_MAX);
    st->audio_ok = wrx_audio_ok;
    st->have_result = wrx_have_result;
    st->count = wrx_count;
    st->last_cand = wrx_last_cand;
    st->slot_min = wrx_slot_min;
}
