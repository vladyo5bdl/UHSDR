/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* FT8 receive decoder for the mcHF - see ft8_rx.h.
   Decoder core: ft8_lib (Karlis Goba, MIT) - decode.c/message.c/ldpc.c/encode.c/crc.c/constants.c/
   text.c copied into this folder; the RadioPulse Mini (resonik-ats-mini) Ft8Rx logic (slot
   collection with time_osr=1/freq_osr=1, no-clock slot sync, SNR, message field extraction)
   ported to C. The FFT is our own 1024 point real FFT (complex 512 point radix-2) at 6400 Hz:
   tone spacing 6400/1024 = 6.25 Hz exactly like the 6 kHz / 960 FFT of the original. */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#include "ft8_rx.h"
#include "ft8_tw.h"
#include "ft4_tw.h"
#include "constants.h"
#include "decode.h"
#include "message.h"
#include "encode.h"
#include "crc.h"
#include "ldpc.h"

/* current radio time in milliseconds (main loop context, implemented in ui_handheld.c) */
extern uint32_t UiModern_Ft8NowMs(void);

#define FT8_FS              6400.0f
#define FT8_BLOCK           1024            /* samples per 0.16 s symbol == FFT size */
#define FT8_SLOT_MS         15000
#define FT8_MAX_BLOCKS      FT8_MAX_BLOCKS_VAL
#define FT8_MIN_BIN         32              /* (int)(200 Hz * 0.16 s) */
#define FT8_NUM_BINS        417             /* bins 32..448: 200..2800 Hz */
#define FT8_SYM_PERIOD      0.16f
/* FT4: 12 kHz audio directly (no resampling): symbol 0.048 s = 576 samples, FFT 576 real
   (via a 288 point complex mixed-radix 32x9 FFT), bin = 12000/576 = 20.833 Hz = tone spacing */
#define FT4_FS              12000.0f
#define FT4_BLOCK           576
#define FT4_SLOT_MS         7500
#define FT4_MAX_BLOCKS      FT4_MAX_BLOCKS_VAL
#define FT4_MIN_BIN         9               /* (int)(200 Hz * 0.048 s) */
#define FT4_NUM_BINS        126             /* bins 9..134: 187.5..2791 Hz */
#define FT4_SYM_PERIOD      0.048f
#define FT4_NC              288             /* complex FFT size for the 576 point real transform */
#define FT4_TIME_OSR        2               /* waterfall rows every half symbol (24 ms) */
#define FT4_DECODE_BUDGET_MS 280u           /* < 0.384 s ring at 12 kHz */
#define FT4_SEARCH_STEP_MS  1000            /* empty slot while searching: move window 1 s earlier */
#define FT8_CAND_MAX        120
#define FT8_MIN_SCORE       10
#define FT8_LDPC_ITERS      25
#define FT8_RING            4608            /* int8 ring: 0.72 s at 6400 Hz (FT8) / 0.384 s at 12 kHz (FT4,
                                               covers the 280 ms FT4 decode budget) */
#define FT8_HASH_SIZE       32
#define FT8_SLOT_FOUND_MAX  12
#define FT8_DECODE_BUDGET_MS 500u           /* total time box for candidate search + decode; the new slot
                                               audio keeps arriving in the 0.72 s ring meanwhile (must stay < ring) */
#define FT8_AUDIO_TIMEOUT   200u            /* 100 ms units = 2 s without audio -> "no 12k audio" hint */
/* The FT8 slot window starts 0.6 s BEFORE the UTC edge. The signal starts 0.5 s after the edge and
   lasts 12.64 s, so a window [edge-0.6, edge+13.8] still contains the whole signal when the hand-set
   UTC clock is up to ~1.2 s behind (the usual reaction time when setting Clock Second by hand) or
   ~0.5 s ahead. Without this margin a late clock cut the first Costas symbols and nothing decoded. */
#define FT8_WINDOW_EARLY_MS 600

/* ---------------------------------------------------------------- memory */
static uint8_t   ft8_mag[FT8_NUM_BINS * FT8_MAX_BLOCKS];        /* the slot waterfall (37.5 KB; shared: FT4 uses
                                                                   126 x 156 = 19.7 KB of it) */
static float     ft8_frame[FT8_BLOCK];                          /* samples / FFT work buffer */
/* FT4 sliding sample window + mixed-radix FFT scratch. Kept as one array and exposed through
   Ft8_AuxScratchBuffer() so the WSPR receiver page can reuse these 4.6 KB while FT8 is not running */
static float     ft4_aux[FT4_BLOCK + 2 * FT4_NC];
#define ft4_work (ft4_aux)                                      /* FT4 sliding sample window (2.3 KB) */
#define ft4_b    (ft4_aux + FT4_BLOCK)                          /* FT4 mixed-radix FFT scratch (2.3 KB) */
static int       ft8_sub;                                       /* FT4 time_osr sub-block (0 / 1) */

/* protocol + geometry of the running mode (set by ft8_apply_config) */
static bool      ft8_ft4;
static float     ft8_sr;
static int       ft8_block;
static int       ft8_slot_ms;
static int       ft8_max_blocks;
static int       ft8_min_bin;
static int       ft8_num_bins;
static int       ft8_nn;
static float     ft8_sym_period;
static uint32_t  ft8_budget_ms;
static int32_t   ft8_search_step_ms;
static volatile int8_t   ft8_ring[FT8_RING];
static volatile uint16_t ft8_rhead, ft8_rtail;
static volatile uint32_t ft8_written;                           /* samples stored into the ring */
static uint32_t  ft8_consumed;                                  /* samples pumped into the monitor */

static ftx_waterfall_t ft8_wf;
static ftx_candidate_t ft8_cand[FT8_CAND_MAX];
static ft8_msg_t ft8_slot_found[FT8_SLOT_FOUND_MAX];
static ft8_msg_t ft8_hist[FT8_HIST_MAX];
static int       ft8_hist_count;
static int       ft8_hist_head;
static struct { char call[12]; uint32_t hash; } ft8_hash[FT8_HASH_SIZE];

/* audio resampler / DC tracker state */
static float     ft8_dec_prev, ft8_dec_phase;
static bool      ft8_dec_have;
static float     ft8_dc, ft8_dev;
static bool      ft8_dc_set;
static int       ft8_fill;

/* task state */
static bool      ft8_active;
static bool      ft8_started;
static bool      ft8_collecting;        /* current window is a full slot (RadioPulse "collecting") */
static uint32_t  ft8_cur_slot;
static int32_t   ft8_offset_ms;
static int32_t   ft8_early_ms;          /* window bias: FT8 starts the slot window this much before
                                           the UTC edge (0 for FT4, whose frame fills the slot) */
static uint8_t   ft8_scan_idx;          /* SEARCH state: index into the UTC window scan table */
static uint8_t   ft8_trusted;           /* a signal was decoded since the page opened: the UTC clock
                                           is correct now (clock nudged by the decode), keep the
                                           window at the biased UTC edge, do not scan away from it
                                           (the scan stays for the first slots until a decode) */
static uint8_t   ft8_sync_state;        /* 0 SEARCH, 1 LOCKED */
static uint8_t   ft8_empty_slots;       /* decoded slots with no messages since the last decode */
static uint8_t   ft8_lost_recover;      /* locked but silent for too long: soft restart requested */
#define FT8_LOST_SLOTS 4                /* empty decoded slots while LOCKED before the soft restart
                                           (FT8 4 x 15 s = 60 s, FT4 4 x 7.5 s = 30 s) */
static uint32_t  ft8_wf_sig;
static uint16_t  ft8_audio_seen_flag;
static uint32_t  ft8_audio_last_ms;     /* now_ms of the last 12 kHz audio block received */
static volatile uint32_t ft8_audio_count;   /* 6400 Hz samples produced (diagnostic) */

static ft8_status_t ft8_st;

/* ---------------------------------------------------------------- FFT 1024 real (FT8) */
/* in-place complex radix-2 FFT of N points on interleaved floats d[2i], d[2i+1]; the twiddle
   table is W_512 (period 512), so the generic step is 512/len (also used for the 32 point
   sub-FFTs of the FT4 mixed-radix transform) */
static void ft8_fft_radix2(float* d, int N)
{
    for (int i = 1, j = 0; i < N; i++) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = d[2 * i], ti = d[2 * i + 1];
            d[2 * i] = d[2 * j]; d[2 * i + 1] = d[2 * j + 1];
            d[2 * j] = tr; d[2 * j + 1] = ti;
        }
    }
    for (int len = 2; len <= N; len <<= 1) {
        const int half = len >> 1;
        const int step = 512 / len;
        for (int i = 0; i < N; i += len) {
            for (int j = 0; j < half; j++) {
                const float wr = ft8_fft512_re[j * step];
                const float wi = ft8_fft512_im[j * step];
                const int a = 2 * (i + j);
                const int b = 2 * (i + j + half);
                const float ur = d[a], ui = d[a + 1];
                const float vr = d[b], vi = d[b + 1];
                const float tr = vr * wr - vi * wi;
                const float ti = vr * wi + vi * wr;
                d[a] = ur + tr; d[a + 1] = ui + ti;
                d[b] = ur - tr; d[b + 1] = ui - ti;
            }
        }
    }
}

static void ft8_fft512(float* d)
{
    ft8_fft_radix2(d, 512);
}

/* ---------------------------------------------------------------- FFT 576 real (FT4) */
/* in-place complex FFT of 288 points = 9 x 32: nine 32 point radix-2 FFTs (stride 9), twiddle
   W_288^(n2*k1), then a 9 point DFT across n2 for every k1 (mixed radix Cooley-Tukey) */
static void ft4_fft288(float* z)
{
    for (int n2 = 0; n2 < 9; n2++) {
        float t[64];
        for (int n1 = 0; n1 < 32; n1++) {
            const int idx = 2 * (n1 * 9 + n2);
            t[2 * n1] = z[idx];
            t[2 * n1 + 1] = z[idx + 1];
        }
        ft8_fft_radix2(t, 32);
        for (int k1 = 0; k1 < 32; k1++) {
            const int ti = n2 * 32 + k1;
            const float wr = ft4_w288_re[ti], wi = ft4_w288_im[ti];
            const float br = t[2 * k1], bi = t[2 * k1 + 1];
            ft4_b[2 * ti] = br * wr - bi * wi;
            ft4_b[2 * ti + 1] = br * wi + bi * wr;
        }
    }
    for (int k1 = 0; k1 < 32; k1++) {
        for (int k2 = 0; k2 < 9; k2++) {
            float sr = 0.0f, si = 0.0f;
            for (int n2 = 0; n2 < 9; n2++) {
                const int m = (n2 * k2) % 9;
                const float wr = ft4_w9_re[m], wi = ft4_w9_im[m];
                const int bi_idx = 2 * (n2 * 32 + k1);
                const float br = ft4_b[bi_idx], bi = ft4_b[bi_idx + 1];
                sr += br * wr - bi * wi;
                si += br * wi + bi * wr;
            }
            const int out = 2 * (k2 * 32 + k1);
            z[out] = sr;
            z[out + 1] = si;
        }
    }
}

/* squared magnitude of the 576 point real-FFT bin b (1..144) from the packed 288 point complex
   FFT of z[n] = x[2n] + i*x[2n+1] (super twiddle exp(-i*pi*(k/288 + 0.5)), k = b) */
static float ft4_mag2_bin(int b, const float* z)
{
    const int k = b;
    const int j = FT4_NC - k;
    const float zr = z[2 * k], zi = z[2 * k + 1];
    const float nr = z[2 * j], ni = -z[2 * j + 1];
    const float f1r = zr + nr, f1i = zi + ni;
    const float f2r = zr - nr, f2i = zi - ni;
    const float twr = ft4_stw_re[k], twi = ft4_stw_im[k];
    const float tr = f2r * twr - f2i * twi;
    const float ti = f2r * twi + f2i * twr;
    const float xr = 0.5f * (f1r + tr), xi = 0.5f * (f1i + ti);
    return xr * xr + xi * xi;
}

/* windowed 576 point FFT of the FT4 sliding window -> waterfall row for symbol block `block`,
   half symbol `sub` (layout [block][time_sub][bin], time_osr = 2) */
static void ft4_process_block(int block, int sub)
{
    const float norm = 2.0f / (float)FT4_BLOCK;
    /* sin^2(pi*n/N) = (1 - cos(2*pi*n/N)) / 2 via cosine recurrence (no 576 sinf per FFT) */
    const float two_c = 2.0f * cosf(6.283185307179586f / (float)FT4_BLOCK);
    float c0 = 1.0f;                                  /* cos(phi * n) */
    float c1 = 0.5f * two_c;                          /* cos(phi * (n+1)) */
    for (int n = 0; n < FT4_BLOCK; n++) {
        const float w = 0.5f - 0.5f * c0;
        ft8_frame[n] = ft4_work[n] * norm * w;
        const float cn = two_c * c1 - c0;
        c0 = c1;
        c1 = cn;
    }
    ft4_fft288(ft8_frame);
    uint8_t* row = ft8_mag + ((uint32_t)block * (uint32_t)FT4_TIME_OSR + (uint32_t)sub) * (uint32_t)ft8_num_bins;
    for (int b = 0; b < ft8_num_bins; b++) {
        const int bin = ft8_min_bin + b;
        const float m2 = ft4_mag2_bin(bin, ft8_frame);
        const float db = 10.0f * log10f(1e-12f + m2);
        const int scaled = (int)(2.0f * db + 240.0f);
        row[b] = (uint8_t)(scaled < 0 ? 0 : (scaled > 255 ? 255 : scaled));
    }
}

/* squared magnitude of real-FFT bin b (0..512) from the 512-point complex FFT of the packed
   real signal (same unpacking as kiss_fftr: super twiddle exp(-i*pi*(k/512 + 0.5))) */
static float ft8_mag2_bin(int b, const float* z)
{
    const int ncfft = 512;
    if (b == 0) { float v = z[0] + z[1]; return v * v; }
    if (b == ncfft) { float v = z[0] - z[1]; return v * v; }
    const int k = (b <= 256) ? b : (ncfft - b);
    const int j = (ncfft - k) & (ncfft - 1);
    const float zr = z[2 * k], zi = z[2 * k + 1];
    const float nr = z[2 * j], ni = -z[2 * j + 1];
    const float f1r = zr + nr, f1i = zi + ni;
    const float f2r = zr - nr, f2i = zi - ni;
    const float twr = ft8_stw_re[k], twi = ft8_stw_im[k];
    const float tr = f2r * twr - f2i * twi;
    const float ti = f2r * twi + f2i * twr;
    float xr, xi;
    if (b <= 256) { xr = 0.5f * (f1r + tr); xi = 0.5f * (f1i + ti); }
    else { xr = 0.5f * (f1r - tr); xi = 0.5f * (ti - f1i); }
    return xr * xr + xi * xi;
}

/* windowed FFT of the 1024 collected samples -> one waterfall row (417 uint8 dB/0.5 units) */
static void ft8_process_block(void)
{
    const float norm = 2.0f / (float)FT8_BLOCK;
    for (int n = 0; n < FT8_BLOCK; n++) {
        const float s = sinf(3.14159265358979f * (float)n / (float)FT8_BLOCK);
        ft8_frame[n] *= norm * s * s;
    }
    ft8_fft512(ft8_frame);
    uint8_t* row = ft8_mag + (uint32_t)ft8_wf.num_blocks * (uint32_t)ft8_num_bins;
    for (int b = 0; b < ft8_num_bins; b++) {
        const int bin = ft8_min_bin + b;
        const float m2 = ft8_mag2_bin(bin, ft8_frame);
        const float db = 10.0f * log10f(1e-12f + m2);
        const int scaled = (int)(2.0f * db + 240.0f);
        row[b] = (uint8_t)(scaled < 0 ? 0 : (scaled > 255 ? 255 : scaled));
    }
}

/* ---------------------------------------------------------------- audio ring (ISR side) */
void Ft8Audio_Push(const float* src12k, int n)
{
    if (!ft8_active || src12k == 0 || n <= 0) return;
    if (ft8_ft4) {
        /* FT4 runs at 12 kHz directly: no resampling, one ring sample per input sample */
        for (int i = 0; i < n; i++) {
            int v = (int)(src12k[i] * 127.0f);
            if (v > 127) v = 127;
            else if (v < -128) v = -128;
            ft8_audio_count++;
            const uint16_t nh = (uint16_t)((ft8_rhead + 1u) % FT8_RING);
            if (nh != ft8_rtail) {
                ft8_ring[ft8_rhead] = (int8_t)v;
                ft8_rhead = nh;
                ft8_written++;
            }
        }
        ft8_audio_seen_flag = 1;
        return;
    }
    for (int i = 0; i < n; i++) {
        const float x = src12k[i];
        if (!ft8_dec_have) { ft8_dec_prev = x; ft8_dec_have = true; }
        while (ft8_dec_phase < 1.0f) {
            const float y = ft8_dec_prev + (x - ft8_dec_prev) * ft8_dec_phase;
            int v = (int)(y * 127.0f);
            if (v > 127) v = 127;
            else if (v < -128) v = -128;
            ft8_audio_count++;
            const uint16_t nh = (uint16_t)((ft8_rhead + 1u) % FT8_RING);
            if (nh != ft8_rtail) {
                ft8_ring[ft8_rhead] = (int8_t)v;
                ft8_rhead = nh;
                ft8_written++;
            }
            /* advance by fs_in / fs_out = 12000 / 6400 = 1.875 input samples per output
               sample -> 0.5333 outputs per input sample = 6400 Hz (the old inverted ratio
               FT8_FS/12000 produced ~22.5 kHz into the decoder: audio too fast, no decode) */
            ft8_dec_phase += 12000.0f / (float)FT8_FS;
        }
        ft8_dec_phase -= 1.0f;
        ft8_dec_prev = x;
    }
    ft8_audio_seen_flag = 1;
}

/* ---------------------------------------------------------------- pump + monitor */
static void ft8_pump_until(uint32_t limit)
{
    while (ft8_rtail != ft8_rhead && (int32_t)(limit - ft8_consumed) > 0) {
        const int8_t s = ft8_ring[ft8_rtail];
        ft8_rtail = (uint16_t)((ft8_rtail + 1u) % FT8_RING);
        ft8_consumed++;
        const float x = (float)s * (1.0f / 127.0f);
        if (!ft8_dc_set) { ft8_dc = x; ft8_dc_set = true; }
        ft8_dc += (x - ft8_dc) * 0.002f;
        const float xn = x - ft8_dc;
        ft8_dev += (fabsf(xn) - ft8_dev) * 0.0005f;
        if (ft8_ft4) {
            /* FT4: sliding 576 sample window stepped by half a symbol (288 samples) -> two
               waterfall rows (time_sub 0 / 1) per 48 ms symbol block */
            ft4_work[ft8_fill++] = xn;
            if (ft8_fill >= FT4_BLOCK) {
                if (ft8_wf.num_blocks < ft8_max_blocks) {
                    ft4_process_block(ft8_wf.num_blocks, ft8_sub);
                    ft8_wf_sig++;
                    if (ft8_sub) {
                        ft8_sub = 0;
                        ft8_wf.num_blocks++;
                    } else {
                        ft8_sub = 1;
                    }
                }
                memmove(ft4_work, ft4_work + FT4_NC, (size_t)FT4_NC * sizeof(float));
                ft8_fill = FT4_NC;
            }
        } else {
            ft8_frame[ft8_fill++] = xn;
            if (ft8_fill >= ft8_block) {
                ft8_fill = 0;
                if (ft8_wf.num_blocks < ft8_max_blocks) {
                    ft8_process_block();
                    ft8_wf.num_blocks++;
                    ft8_wf_sig++;
                }
            }
        }
    }
}

/* ---------------------------------------------------------------- decode (ft8_lib) */
static void ft8_hash_reset(void)
{
    memset(ft8_hash, 0, sizeof(ft8_hash));
}

static void ft8_hash_save(const char* call, uint32_t hash)
{
    int idx = (int)((((hash >> 12) & 0x3FFu) * 23u) % FT8_HASH_SIZE);
    for (int k = 0; k < FT8_HASH_SIZE; k++, idx = (idx + 1) % FT8_HASH_SIZE) {
        if (!ft8_hash[idx].call[0] ||
            (((ft8_hash[idx].hash & 0x3FFFFFu) == (hash & 0x3FFFFFu)) && !strcmp(ft8_hash[idx].call, call))) {
            snprintf(ft8_hash[idx].call, sizeof(ft8_hash[idx].call), "%s", call);
            ft8_hash[idx].hash = hash;
            return;
        }
    }
}

static bool ft8_hash_lookup(ftx_callsign_hash_type_t type, uint32_t hash, char* call)
{
    const uint8_t shift = (type == FTX_CALLSIGN_HASH_10_BITS) ? 12 : (type == FTX_CALLSIGN_HASH_12_BITS) ? 10 : 0;
    int idx = (int)((((hash >> (12u - shift)) & 0x3FFu) * 23u) % FT8_HASH_SIZE);
    for (int k = 0; k < FT8_HASH_SIZE; k++, idx = (idx + 1) % FT8_HASH_SIZE) {
        if (!ft8_hash[idx].call[0]) return false;
        if (((ft8_hash[idx].hash & 0x3FFFFFu) >> shift) == hash) {
            strcpy(call, ft8_hash[idx].call);
            return true;
        }
    }
    return false;
}

static ftx_callsign_hash_interface_t ft8_hash_if = { ft8_hash_lookup, ft8_hash_save };

static int ft8_noise_level(int blocks)
{
    static uint16_t hist[256];
    memset(hist, 0, sizeof(hist));
    const int total = blocks * ft8_wf.block_stride;
    for (int i = 0; i < total; i++) hist[ft8_mag[i]]++;
    uint32_t acc = 0;
    for (int v = 0; v < 256; v++) {
        acc += hist[v];
        if (acc * 2u >= (uint32_t)total) return v;
    }
    return 0;
}

static int8_t ft8_snr(const ftx_message_t* msg, const ftx_candidate_t* c, int noise)
{
    uint8_t tones[FT4_NN];              /* >= FT8_NN */
    if (ft8_ft4) ft4_encode(msg->payload, tones);
    else ft8_encode(msg->payload, tones);
    int sum = 0, count = 0;
    for (int s = 0; s < ft8_nn; s++) {
        const int block = c->time_offset + s;
        const int bin = c->freq_offset + tones[s];
        if (block < 0 || block >= ft8_wf.num_blocks || bin < 0 || bin >= ft8_wf.num_bins) continue;
        const uint32_t idx = (uint32_t)block * (uint32_t)ft8_wf.block_stride
                           + (uint32_t)c->time_sub * (uint32_t)ft8_num_bins * (uint32_t)ft8_wf.freq_osr
                           + (uint32_t)c->freq_sub * (uint32_t)ft8_num_bins
                           + (uint32_t)bin;
        sum += ft8_mag[idx];
        count++;
    }
    if (!count) return -30;
    const float db = ((float)sum / (float)count - (float)noise) / 2.0f - 1.6f;
    const float ratio = powf(10.0f, db / 10.0f) - 1.0f;
    const float bandDb = 10.0f * log10f(2500.0f * ft8_sym_period);
    float s = (ratio > 0.001f) ? 10.0f * log10f(ratio) - bandDb : -30.0f;
    if (s < -30.0f) s = -30.0f;
    if (s > 40.0f) s = 40.0f;
    return (int8_t)lroundf(s);
}

/* median DT (signal start after window start) of the slot's decoded messages -> edge correction */
static int32_t ft8_edge_correction_ms(const ft8_msg_t* m, int n)
{
    if (n <= 0) return 0;
    float d[FT8_SLOT_FOUND_MAX];
    if (n > FT8_SLOT_FOUND_MAX) n = FT8_SLOT_FOUND_MAX;
    for (int i = 0; i < n; i++) d[i] = m[i].dt;
    for (int i = 1; i < n; i++)
        for (int j = i; j > 0 && d[j] < d[j - 1]; j--) { float t = d[j]; d[j] = d[j - 1]; d[j - 1] = t; }
    const float med = (n & 1) ? d[n / 2] : (d[n / 2 - 1] + d[n / 2]) / 2.0f;
    /* target DT: RadioPulse signals start ~0.5 s after the UTC slot edge. m->dt is already
       slot-relative (the window start offset was subtracted in ft8_decode_slot_sync), so the
       correction is simply the measured DT error: fix = clock error (negative = clock behind).
       (The old -1 block empirical offset made this target miss by ~160 ms; every decoded slot
       then nudged the UTC clock forward and the clock ran ahead of real time.) */
    const float target = 0.5f;
    return (int32_t)lroundf((med - target) * 1000.0f);
}

/* SEARCH (no decode yet) window candidates for the UTC-aligned FT8 decoder: offsets relative
   to the slot boundary in ms, the first one is the normal biased position (window 0.6 s early).
   One window can decode when the clock error is within about [-1.26, +0.5] s (the 14.4 s window
   must contain the 12.64 s signal), so the sweep uses 1.6 s steps across the whole 15 s slot:
   whatever the UTC clock error is (even a completely unset clock), after at most one full
   sweep the decoder locks onto the signals, and then auto-syncs the slot phase/clock from
   them (see ft8_sync_after_slot). Order: small errors first, then alternating both sides. */
static const int16_t ft8_scan_off_ms[] = { 600, -1000, 2200, -2600, 3800, -4200, 5400, -5800, 7000, -7400 };
#define FT8_SCAN_N ((int)(sizeof(ft8_scan_off_ms) / sizeof(ft8_scan_off_ms[0])))

/* no-clock slot sync (RadioPulse Mini Ft8Sync): signals start 0.5 s after the UTC edge, so a
   window on the edge sees dt = 0.5; a decoded slot gives the real edge (fix) and locks the
   windows; empty slots while searching move the window by 3 s (less than the +-1.6..2.4 s one
   window can decode). Returns true when the offset changed. */
/* fine synchronisation of the radio UTC clock from decoded FT8/FT4 signals: when the slot
   offset is small (the clock was set roughly right), the remaining offset is handed to the
   main loop (Ft8_RxTakeClockFixMs) to shift the software UTC clock instead of only the
   decoder window, so after TX->RX the receiver is still aligned with the UTC slots */
static int32_t ft8_clock_fix_ms;
static uint8_t ft8_clock_fix_pending;

int32_t Ft8_RxTakeClockFixMs(void)
{
    const int32_t v = ft8_clock_fix_ms;
    ft8_clock_fix_ms = 0;
    return v;
}

static bool ft8_sync_after_slot(int n)
{
    int32_t fix = 0;
    if (n > 0) {
        ft8_empty_slots = 0;
        fix = ft8_edge_correction_ms(ft8_slot_found, n);
        if (ft8_sync_state == 1) fix /= 2;
        ft8_sync_state = 1;
        ft8_trusted = 1;
        if (fix > -40 && fix < 40) fix = 0;
        ft8_clock_fix_pending = 1;
        if (!fix) return false;
        ft8_offset_ms -= fix;
        return true;
    }
    if (ft8_sync_state == 1 || ft8_trusted) {
        /* locked, but this slot had no decodes: if that goes on for a few slots the window /
           clock has slipped out of the capture range (auto-sync drift, ring hiccup ...) and
           a locked decoder would stay silent forever - soft restart into SEARCH like reopening
           the page (the decode list is kept, see Ft8_RxTask) */
        ft8_empty_slots++;
        if (ft8_empty_slots >= FT8_LOST_SLOTS) {
            ft8_empty_slots = 0;
            ft8_lost_recover = 1;
        }
        return false;
    }
    if (ft8_ft4) {
        /* FT4 frame leaves little slack: keep the original 1 s search step */
        if (!ft8_search_step_ms) return false;
        ft8_offset_ms -= ft8_search_step_ms;
        return true;
    }
    ft8_scan_idx++;
    if (ft8_scan_idx >= (uint8_t)FT8_SCAN_N) ft8_scan_idx = 0;
    const int32_t newoff = ft8_scan_off_ms[ft8_scan_idx];
    if (newoff == ft8_offset_ms) return false;
    ft8_offset_ms = newoff;
    return true;
}

static void ft8_decode_slot_sync(uint32_t slot_index, int blocks)
{
    const uint32_t t0 = UiModern_Ft8NowMs();
    const uint32_t deadline = t0 + ft8_budget_ms;     /* includes the candidate search time */
    int n = 0;
    int candn = 0;
    if (blocks >= ft8_nn / 2) {
        const int noise = ft8_noise_level(blocks);
        ft8_hash_reset();
        ft8_wf.num_blocks = blocks;
        candn = ftx_find_candidates(&ft8_wf, FT8_CAND_MAX, ft8_cand, FT8_MIN_SCORE);
        for (int i = 0; i < candn && n < FT8_SLOT_FOUND_MAX; i++) {
            if ((int32_t)(UiModern_Ft8NowMs() - deadline) >= 0) break;   /* time budget: keep strongest */
            ftx_message_t msg;
            ftx_decode_status_t status;
            if (!ftx_decode_candidate(&ft8_wf, &ft8_cand[i], FT8_LDPC_ITERS, &msg, &status)) continue;
            if (status.crc_calculated != status.crc_extracted) continue;
            char text[64];
            ftx_message_offsets_t offsets;
            if (ftx_message_decode(&msg, &ft8_hash_if, text, &offsets) != FTX_MESSAGE_RC_OK) continue;

            char to[16] = "", de[16] = "", extra[16] = "";
            ftx_field_t kinds[FTX_MAX_MESSAGE_FIELDS];
            const ftx_message_type_t type = ftx_message_get_type(&msg);
            ftx_message_rc_t rc = FTX_MESSAGE_RC_ERROR_TYPE;
            if (type == FTX_MESSAGE_TYPE_STANDARD)
                rc = ftx_message_decode_std(&msg, &ft8_hash_if, to, de, extra, kinds);
            else if (type == FTX_MESSAGE_TYPE_NONSTD_CALL)
                rc = ftx_message_decode_nonstd(&msg, &ft8_hash_if, to, de, extra, kinds);

            bool dup = false;
            for (int j = 0; j < n && !dup; j++) dup = !strcmp(ft8_slot_found[j].text, text);
            if (dup) continue;

            ft8_msg_t* m = &ft8_slot_found[n++];
            memset(m, 0, sizeof(*m));
            snprintf(m->text, sizeof(m->text), "%.35s", text);
            snprintf(m->call, sizeof(m->call), "%.11s", (rc == FTX_MESSAGE_RC_OK) ? de : "");
            const bool gridField = (rc == FTX_MESSAGE_RC_OK) && (kinds[2] == FTX_FIELD_GRID) &&
                                   strcmp(extra, "RR73") != 0;
            snprintf(m->grid, sizeof(m->grid), "%.5s", gridField ? extra : "");
            const float bin = (float)ft8_cand[i].freq_offset + (float)ft8_min_bin;
            m->freq = (uint16_t)(bin / ft8_sym_period + 0.5f);
            m->snr = ft8_snr(&msg, &ft8_cand[i], noise);
            /* DT relative to the UTC slot edge as seen by the radio clock: the candidate
               time_offset is relative to the start of the captured window, and the window
               itself starts ft8_offset_ms relative to the slot boundary (window bias while
               locked, scan offset while searching). Subtract the window offset so m->dt is
               the true slot-relative signal start (~0.5 s after the edge, RadioPulse
               convention) - the edge correction can then move the UTC clock by exactly the
               measured error. */
            {
                const float win_off = (float)ft8_offset_ms * 0.001f;
                if (ft8_ft4) {
                    m->dt = ((float)ft8_cand[i].time_offset +
                             (float)ft8_cand[i].time_sub / (float)FT4_TIME_OSR) * ft8_sym_period - win_off;
                } else {
                    m->dt = (float)ft8_cand[i].time_offset * ft8_sym_period - win_off;
                }
            }
            m->slot = (uint16_t)slot_index;
        }
    }
    /* strongest first */
    for (int i = 1; i < n; i++)
        for (int j = i; j > 0 && ft8_slot_found[j].snr > ft8_slot_found[j - 1].snr; j--) {
            ft8_msg_t tmp = ft8_slot_found[j];
            ft8_slot_found[j] = ft8_slot_found[j - 1];
            ft8_slot_found[j - 1] = tmp;
        }
    /* append to the history newest-slot-first: push weakest->strongest so the newest-first
       iteration returns the strongest message of the newest slot at the top */
    for (int i = n - 1; i >= 0; i--) {
        ft8_hist[ft8_hist_head] = ft8_slot_found[i];
        ft8_hist_head = (ft8_hist_head + 1) % FT8_HIST_MAX;
        if (ft8_hist_count < FT8_HIST_MAX) ft8_hist_count++;
    }
    ft8_st.last_cand = (uint16_t)candn;
    ft8_st.last_decoded = (uint8_t)n;
    ft8_st.last_decode_ms = (uint16_t)(UiModern_Ft8NowMs() - t0);
    ft8_st.have_result = 1;
    ft8_sync_after_slot(n);
}

/* ---------------------------------------------------------------- task */
static void ft8_apply_config(void)
{
    ft8_sr = ft8_ft4 ? FT4_FS : FT8_FS;
    ft8_block = ft8_ft4 ? FT4_BLOCK : FT8_BLOCK;
    ft8_slot_ms = ft8_ft4 ? FT4_SLOT_MS : FT8_SLOT_MS;
    ft8_max_blocks = ft8_ft4 ? FT4_MAX_BLOCKS : FT8_MAX_BLOCKS;
    ft8_min_bin = ft8_ft4 ? FT4_MIN_BIN : FT8_MIN_BIN;
    ft8_num_bins = ft8_ft4 ? FT4_NUM_BINS : FT8_NUM_BINS;
    ft8_nn = ft8_ft4 ? FT4_NN : FT8_NN;
    ft8_sym_period = ft8_ft4 ? FT4_SYM_PERIOD : FT8_SYM_PERIOD;
    ft8_budget_ms = ft8_ft4 ? FT4_DECODE_BUDGET_MS : FT8_DECODE_BUDGET_MS;
    ft8_search_step_ms = ft8_ft4 ? FT4_SEARCH_STEP_MS : 3000;
    ft8_early_ms = ft8_ft4 ? 0 : FT8_WINDOW_EARLY_MS;
}

static void ft8_reset_state(uint8_t clear_hist)
{
    /* stop the audio callback first, reset the ring, only then let it push again */
    ft8_active = false;
    ft8_apply_config();
    ft8_dec_have = false;
    ft8_dec_phase = 0.0f;
    ft8_dc_set = false;
    ft8_dc = 0.0f;
    ft8_dev = 0.0f;
    ft8_fill = 0;
    ft8_rhead = 0;
    ft8_rtail = 0;
    ft8_written = 0;
    ft8_consumed = 0;
    ft8_audio_count = 0;
    ft8_audio_seen_flag = 0;
    ft8_started = false;
    ft8_offset_ms = ft8_early_ms;
    ft8_scan_idx = 0;
    /* a full restart goes back to SEARCH; the post-TX resync (clear_hist == 0) keeps the
       LOCKED state learned before the transmission, so the status does not drop back to
       "SEARCHING" after every TX (the window is still aligned to UTC) */
    if (clear_hist) {
        ft8_sync_state = 0;
        ft8_trusted = 0;
    }
    if (clear_hist) {
        ft8_hist_count = 0;
        ft8_hist_head = 0;
    }
    ft8_clock_fix_pending = 0;
    ft8_clock_fix_ms = 0;
    ft8_empty_slots = 0;
    ft8_lost_recover = 0;
    ft8_audio_last_ms = UiModern_Ft8NowMs() - 5000u;    /* no audio yet */
    ft8_wf_sig++;
    memset(&ft8_wf, 0, sizeof(ft8_wf));
    ft8_wf.max_blocks = ft8_max_blocks;
    ft8_wf.num_blocks = 0;
    ft8_wf.num_bins = ft8_num_bins;
    ft8_wf.time_osr = ft8_ft4 ? FT4_TIME_OSR : 1;
    ft8_wf.freq_osr = 1;
    ft8_wf.mag = ft8_mag;
    ft8_wf.block_stride = ft8_num_bins * ft8_wf.time_osr;
    ft8_wf.protocol = ft8_ft4 ? FTX_PROTOCOL_FT4 : FTX_PROTOCOL_FT8;
    ft8_wf.fast = 0;
    ft8_sub = 0;
    memset(&ft8_st, 0, sizeof(ft8_st));
    ft8_st.max_blocks = (uint8_t)ft8_max_blocks;
    if (clear_hist) ft8_hash_reset();
    ft8_active = true;
}

void Ft8_RxStart(void)
{
    ft8_reset_state(1);
}

/* restart the slot capture/sync without clearing the decode list: called after the radio
   transmitted (the RX audio stream was interrupted by the TX frame) */
void Ft8_RxResync(void)
{
    if (ft8_active) ft8_reset_state(0);
}

void Ft8_RxSetProtocol(uint8_t ft4)
{
    const bool nf = (ft4 != 0);
    if (nf == ft8_ft4) return;
    const bool was = ft8_active;
    ft8_active = false;             /* stop the audio ISR before swapping the protocol */
    ft8_ft4 = nf;
    if (was) Ft8_RxStart();         /* clears the list, resets the ring/sync for the new mode */
}

uint8_t Ft8_RxIsFt4(void)
{
    return ft8_ft4 ? 1u : 0u;
}

uint16_t Ft8_RxSlotMs(void)
{
    return (uint16_t)(ft8_ft4 ? FT4_SLOT_MS : FT8_SLOT_MS);
}

void Ft8_RxStop(void)
{
    ft8_active = false;
}

uint8_t Ft8_RxActive(void)
{
    return ft8_active ? 1u : 0u;
}

uint8_t* Ft8_ScratchBuffer(uint32_t* size)
{
    if (ft8_active) {
        if (size != 0) *size = 0;
        return 0;
    }
    if (size != 0) *size = (uint32_t)sizeof(ft8_mag);
    return ft8_mag;
}

uint8_t* Ft8_AuxScratchBuffer(uint32_t* size)
{
    if (ft8_active) {
        if (size != 0) *size = 0;
        return 0;
    }
    if (size != 0) *size = (uint32_t)sizeof(ft4_aux);
    return (uint8_t*)ft4_aux;
}

void Ft8_RxClear(void)
{
    ft8_hist_count = 0;
    ft8_hist_head = 0;
}

void Ft8_RxTask(uint32_t now_ms)
{
    if (!ft8_active) return;
    /* audio watchdog: the audio tap sets a flag from the audio callback context. The flag is
       sticky for 2 s (this task can run much faster than the audio callbacks, so a plain
       "flag cleared on every call" made the status alternate to "NO AUDIO!" spuriously) */
    if (ft8_audio_seen_flag) {
        ft8_audio_seen_flag = 0;
        ft8_audio_last_ms = now_ms;
    }
    ft8_st.synced_audio = ((uint32_t)(now_ms - ft8_audio_last_ms) < 2000u) ? 1u : 0u;
    ft8_st.level = (int16_t)(ft8_dev * 127.0f);
    ft8_st.audio_samples = ft8_audio_count;

    int64_t sm = (int64_t)now_ms + (int64_t)ft8_offset_ms;
    if (sm < 0) sm = 0;
    const int64_t slot_now = sm / ft8_slot_ms;
    const uint32_t ms_in = (uint32_t)(sm - slot_now * ft8_slot_ms);
    ft8_st.ms_in_slot = (uint16_t)ms_in;
    ft8_st.offset_ms = ft8_offset_ms;
    ft8_st.sync_state = ft8_sync_state;

    if (!ft8_started) {
        ft8_started = true;
        ft8_cur_slot = (uint32_t)slot_now;
        /* like RadioPulse: a window that starts mid-slot is not decoded, wait for the next edge */
        ft8_collecting = (ms_in < 500u);
        ft8_wf.num_blocks = 0;
        ft8_fill = 0;
        ft8_sub = 0;
        /* ignore audio from before the page was opened: DROP what is in the ring too
           (consumed = written alone left the ring full forever: pump needed written > consumed,
           but with a full ring the audio callback could not store any new sample -> BLK 0/90) */
        ft8_rtail = ft8_rhead;
        ft8_consumed = ft8_written;
    } else if ((uint32_t)slot_now != ft8_cur_slot) {
        /* slot edge: pump the last samples of the finished slot up to the edge */
        const uint32_t back = (ms_in * (uint32_t)ft8_sr) / 1000u;   /* samples at the decoder rate in ms_in */
        const uint32_t edge = (ft8_written >= back) ? (ft8_written - back) : 0;
        if ((int32_t)(edge - ft8_consumed) > 0) ft8_pump_until(edge);
        const uint32_t finished = ft8_cur_slot;
        ft8_cur_slot = (uint32_t)slot_now;
        const int blocks = ft8_wf.num_blocks;
        const int32_t old_off = ft8_offset_ms;
        const bool do_decode = ft8_collecting;
        ft8_collecting = true;          /* the window starting at this edge is a full slot */
        if (do_decode) ft8_decode_slot_sync(finished, blocks);
        /* start collecting the new slot */
        ft8_wf.num_blocks = 0;
        ft8_fill = 0;
        ft8_sub = 0;
        ft8_wf_sig++;
        if (ft8_offset_ms != old_off) {
            /* slot clock moved (search step / lock): align fresh from now like the RadioPulse
               generation restart - the partial new slot is dropped and, when the new window
               starts mid-slot, it is skipped (not decoded) at its end */
            int64_t sm2 = (int64_t)now_ms + (int64_t)ft8_offset_ms;
            if (sm2 < 0) sm2 = 0;
            const int64_t slot2 = sm2 / ft8_slot_ms;
            const uint32_t ms2 = (uint32_t)(sm2 - slot2 * ft8_slot_ms);
            ft8_cur_slot = (uint32_t)slot2;
            ft8_collecting = (ms2 < 500u);
            ft8_rtail = ft8_rhead;          /* drop the buffered fragment, keep the ring usable */
            ft8_consumed = ft8_written;
            ft8_st.ms_in_slot = (uint16_t)ms2;
            ft8_st.slot = ft8_cur_slot;
            ft8_fill = 0;
            ft8_sub = 0;
        }
    }
    if (ft8_clock_fix_pending) {
        ft8_clock_fix_pending = 0;
        /* the caller shifts the UTC clock by the same amount right after this task returns
           (Ft8_RxTakeClockFixMs): sm = now_ms + offset_ms stays continuous when the part of
           offset_ms beyond the window bias is moved into the clock and offset_ms returns to
           the bias (the window keeps its early margin) */
        if (ft8_sync_state == 1) {
            const int32_t d = ft8_offset_ms - ft8_early_ms;
            /* the full-slot scan can lock with any clock error up to +-7.5 s: hand all of it
               to the software UTC clock so the display follows the real time as well */
            if (d > -7600 && d < 7600 && d != 0) {
                ft8_clock_fix_ms += d;
                ft8_offset_ms = ft8_early_ms;
                ft8_st.offset_ms = ft8_offset_ms;
            }
        }
    }
    if (ft8_lost_recover) {
        /* locked but no decodes for FT8_LOST_SLOTS slots: self-heal exactly like reopening
           the FT8 page (soft resync: ring/resampler/window reset, decode list kept) and drop
           the lock so the offset scan (SEARCH) finds the signals / re-aligns the window again */
        ft8_sync_state = 0;
        ft8_trusted = 0;
        ft8_scan_idx = 0;
        ft8_offset_ms = ft8_early_ms;
        ft8_reset_state(0);
        return;
    }
    ft8_pump_until(ft8_written);
    ft8_st.slot = ft8_cur_slot;
    ft8_st.blocks = (uint8_t)ft8_wf.num_blocks;
}

void Ft8_RxStatus(ft8_status_t* st)
{
    if (st != 0) *st = ft8_st;
    ft8_st.blocks = (uint8_t)ft8_wf.num_blocks;
}

int Ft8_RxBlocks(void)
{
    return ft8_wf.num_blocks;
}

uint32_t Ft8_RxWfSig(void)
{
    return ft8_wf_sig;
}

int Ft8_RxHistoryCount(void)
{
    return ft8_hist_count;
}

int Ft8_RxHistoryAt(int idx, ft8_msg_t* out)
{
    if (out == 0 || idx < 0 || idx >= ft8_hist_count) return 0;
    const int i = (ft8_hist_head - 1 - idx + FT8_HIST_MAX * 2) % FT8_HIST_MAX;
    *out = ft8_hist[i];
    return 1;
}

int Ft8_RxHistory(ft8_msg_t* out, int max)
{
    int n = 0;
    if (out == 0 || max <= 0) return 0;
    for (int i = 1; i <= ft8_hist_count && n < max; i++) {
        const int idx = (ft8_hist_head - i + FT8_HIST_MAX * 2) % FT8_HIST_MAX;
        out[n++] = ft8_hist[idx];
    }
    return n;
}

void Ft8_RxRenderWfRow(uint16_t* dst, int w, int row, int rows, const uint16_t* pal)
{
    if (dst == 0 || w <= 0 || rows <= 0) return;
    const int nb = ft8_wf.num_blocks;
    /* v145: scrolling waterfall - one block (0.16 s FT8 / 0.048 s FT4) per display row, newest
       block at the bottom row; older rows move up by one line per block and the display fills
       from the bottom to the top (the old code compressed the whole slot into the rows: the
       lines only crept up and the picture was re-mapped completely on every block) */
    const int blk = nb - rows + row;
    if (blk < 0 || nb == 0) {
        for (int x = 0; x < w; x++) dst[x] = 0x0000;
        return;
    }
    const int stride = ft8_wf.block_stride;
    const uint8_t* line = ft8_mag + (uint32_t)blk * (uint32_t)stride;
    const uint8_t* line2 = (ft8_wf.time_osr > 1) ? (line + (uint32_t)ft8_num_bins) : 0;
    for (int x = 0; x < w; x++) {
        int b0 = (x * ft8_num_bins) / w;
        int b1 = ((x + 1) * ft8_num_bins) / w;
        if (b1 <= b0) b1 = b0 + 1;
        if (b1 > ft8_num_bins) b1 = ft8_num_bins;
        uint8_t v = 0;
        for (int b = b0; b < b1; b++) {
            if (line[b] > v) v = line[b];
            if (line2 != 0 && line2[b] > v) v = line2[b];
        }
        int ci = ((int)v - 55) * 63 / 150;  /* noise ~ dark, +20 dB signals bright */
        if (ci < 0) ci = 0;
        if (ci > 63) ci = 63;
        dst[x] = pal[ci];
    }
}

/* v142: noise-floor reference of the current slot (median magnitude, the same estimate the
   decoder uses); -1 while the slot has no blocks yet */
int Ft8_RxWfNoise(void)
{
    if (ft8_wf.num_blocks <= 0) return -1;
    return ft8_noise_level(ft8_wf.num_blocks);
}

/* v142: like Ft8_RxRenderWfRow but the colour index is RELATIVE to the slot noise floor
   (noise median -> index 5 = blue, +11 dB -> cyan, +21 dB -> green/yellow, +36 dB ->
   white) instead of the absolute (v-55) mapping: with typical RX audio levels the absolute
   mapping put the whole noise floor around index 40-50 of the weak DX ramp = yellow, which
   made the main-screen FT8 waterfall look yellow instead of the blue of the reference photo.
   Used by the main-screen FT8 view together with the fixed weak DX ramp. */
void Ft8_RxRenderWfRowRel(uint16_t* dst, int w, int row, int rows, const uint16_t* pal, int noise)
{
    if (dst == 0 || w <= 0 || rows <= 0) return;
    const int nb = ft8_wf.num_blocks;
    /* v145: scrolling waterfall, one block per row, newest at the bottom (like the photo) */
    const int blk = nb - rows + row;
    if (blk < 0 || nb == 0 || noise < 0) {
        for (int x = 0; x < w; x++) dst[x] = 0x0000;
        return;
    }
    const int stride = ft8_wf.block_stride;
    const uint8_t* line = ft8_mag + (uint32_t)blk * (uint32_t)stride;
    const uint8_t* line2 = (ft8_wf.time_osr > 1) ? (line + (uint32_t)ft8_num_bins) : 0;
    for (int x = 0; x < w; x++) {
        int b0 = (x * ft8_num_bins) / w;
        int b1 = ((x + 1) * ft8_num_bins) / w;
        if (b1 <= b0) b1 = b0 + 1;
        if (b1 > ft8_num_bins) b1 = ft8_num_bins;
        uint8_t v = 0;
        for (int b = b0; b < b1; b++) {
            if (line[b] > v) v = line[b];
            if (line2 != 0 && line2[b] > v) v = line2[b];
        }
        int ci = 5 + (((int)v - noise) * 4) / 5;
        if (ci < 0) ci = 0;
        if (ci > 63) ci = 63;
        dst[x] = pal[ci];
    }
}

void Ft8_RxSpectrum(uint8_t* dst, int w, int blocks_back)
{
    if (dst == 0 || w <= 0) return;
    const int nb = ft8_wf.num_blocks;
    if (nb <= 0) {
        for (int x = 0; x < w; x++) dst[x] = 0;
        return;
    }
    if (blocks_back <= 0) blocks_back = 8;
    int b0 = nb - blocks_back;
    if (b0 < 0) b0 = 0;
    const int stride = ft8_wf.block_stride;
    const int sub = (ft8_wf.time_osr > 1) ? ft8_wf.time_osr : 1;
    for (int x = 0; x < w; x++) {
        int bin0 = (x * ft8_num_bins) / w;
        int bin1 = ((x + 1) * ft8_num_bins) / w;
        if (bin1 <= bin0) bin1 = bin0 + 1;
        if (bin1 > ft8_num_bins) bin1 = ft8_num_bins;
        uint8_t v = 0;
        for (int blk = b0; blk < nb; blk++) {
            const uint8_t* line = ft8_mag + (uint32_t)blk * (uint32_t)stride;
            for (int s = 0; s < sub; s++) {
                const uint8_t* ln = line + (uint32_t)s * (uint32_t)ft8_num_bins;
                for (int b = bin0; b < bin1; b++) {
                    if (ln[b] > v) v = ln[b];
                }
            }
        }
        int a = ((int)v - 55) * 255 / 150;
        if (a < 0) a = 0;
        if (a > 255) a = 255;
        dst[x] = (uint8_t)a;
    }
}
