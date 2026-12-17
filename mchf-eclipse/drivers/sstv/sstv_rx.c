/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* SSTV receive decoder for the mcHF - see sstv_rx.h.
   Port of RadioPulse Mini (resonik-ats-mini) Digi::Sstv (DigiDecoders.h) to plain C:
   VIS detection (300 ms 1900 Hz leader, 1200 Hz start bit, 8 bits LSB first at 1100/1300 Hz,
   even parity), line by line decoding with 1200 Hz sync tracking (line start and line length
   follow the sync pulse so a sample rate difference does not slant the picture), Martin M1/M2,
   Scottie S1/S2/DX, Robot 36 and PD120. The original kept the whole picture in PSRAM; here
   every decoded line is rendered to RGB565 and handed straight to the UI (LCD). */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "sstv_rx.h"
#include "ft8_rx.h"

/* hooks implemented in ui_handheld.c */
extern uint32_t UiModern_Ft8NowMs(void);
extern void Sstv_UiPictureStart(void);
extern void Sstv_UiLine(int line, int total, const uint16_t* px, int w);

#define SSTV_FS         6000.0f      /* decoder sample rate (audio decimated /2 from 12 kHz) */
#define SSTV_W          320
#define SSTV_FR_N       8192         /* frequency ring: 1.365 s at 6 kHz (longest line: Scottie DX 1050 ms) */
#define SSTV_RAW_N      4096         /* raw audio ring: 0.68 s at 6 kHz */
#define SSTV_NT         15           /* low-pass FIR taps */
/* scratch layout inside the shared FT8 buffer: fr(16384) + raw(8192) + rgb(960) + chroma(640)
   + ry(640) + by(640) + row(640) = 28096 bytes */
#define SSTV_MEM_BYTES  (SSTV_FR_N * 2 + SSTV_RAW_N * 2 + SSTV_W + SSTV_W * 2 * 4 + SSTV_W * 2)

typedef struct { float startMs, durMs; uint16_t px; uint8_t ch; } sstv_seg_t;   /* ch: 0 R, 1 G, 2 B, 3 Y, 4 chroma */
typedef struct {
    uint8_t vis;
    const char* name;
    float lineMs, syncAtMs, syncMs;
    uint16_t lines;
    uint8_t nseg;
    sstv_seg_t seg[3];
    float preMs;
} sstv_mode_t;

static const sstv_mode_t sstv_modes[] = {
    { 44, "Martin M1", 446.446f, 0.0f,    4.862f, 256, 3, { { 5.434f, 146.432f, 320, 1 }, { 152.438f, 146.432f, 320, 2 }, { 299.442f, 146.432f, 320, 0 } }, 0.0f },
    { 40, "Martin M2", 226.798f, 0.0f,    4.862f, 256, 3, { { 5.434f, 73.216f, 320, 1 }, { 79.222f, 73.216f, 320, 2 }, { 153.010f, 73.216f, 320, 0 } }, 0.0f },
    { 60, "Scottie S1", 428.220f, 279.480f, 9.0f, 256, 3, { { 1.5f, 138.240f, 320, 1 }, { 141.240f, 138.240f, 320, 2 }, { 289.980f, 138.240f, 320, 0 } }, 9.0f },
    { 56, "Scottie S2", 277.692f, 179.128f, 9.0f, 256, 3, { { 1.5f, 88.064f, 320, 1 }, { 91.064f, 88.064f, 320, 2 }, { 189.628f, 88.064f, 320, 0 } }, 9.0f },
    { 76, "Scottie DX", 1050.300f, 693.6f, 9.0f, 256, 3, { { 1.5f, 345.600f, 320, 1 }, { 348.6f, 345.600f, 320, 2 }, { 703.2f, 345.600f, 320, 0 } }, 9.0f },
    { 8,  "Robot 36", 150.0f, 0.0f,       9.0f, 240, 2, { { 12.0f, 88.0f, 320, 3 }, { 106.0f, 44.0f, 160, 4 } }, 0.0f },
    /* PD120 (VIS 95): 20 ms sync before each pair of lines, then the odd line's Y, the pair's
       R-Y and B-Y, then the even line's Y; four 121.609 ms channels at 190 us per sample. Kept
       at 320 x 248 rows: two samples and the two Y lines averaged per row. */
    { 95, "PD120", 508.516f, 0.0f, 20.0f, 248, 0, { { 0, 0, 0, 0 }, { 0, 0, 0, 0 }, { 0, 0, 0, 0 } }, 0.0f },
};
#define SSTV_MODE_COUNT ((int)(sizeof(sstv_modes) / sizeof(sstv_modes[0])))

/* buffers carved from the shared FT8 scratch buffer */
static int16_t*          sstv_freq_ring;
static volatile int16_t* sstv_raw;
static volatile uint16_t sstv_raw_head, sstv_raw_tail;
static uint8_t*          sstv_rgb;          /* 3 planes of 320 (R, G, B; R is reused as Y for Robot) */
static int16_t*          sstv_chroma;       /* Robot: 320 chroma samples of the current line (0..255) */
static int16_t*          sstv_ry;           /* Robot: R-Y of the last even line (value - 128) */
static int16_t*          sstv_by;           /* Robot: B-Y of the last odd line (value - 128) */
static uint16_t*         sstv_row;          /* decoded RGB565 row handed to the UI */

/* one sync-pulse hypothesis of the automatic mode recognition (threshold 1350 + offset) */
typedef struct {
    uint8_t  low;
    uint32_t lowStart;
    float    sum;
    uint32_t cnt;
    uint8_t  havePrev;
    uint32_t prevStart;
    int8_t   cand;
    uint8_t  hits;
} sstv_ash_t;
#define SSTV_AS_N 13
static const int16_t sstv_as_off[SSTV_AS_N] = { -600, -500, -400, -300, -200, -100, 0, 100, 200, 300, 400, 500, 600 };

static volatile bool     sstv_active;
static volatile uint8_t  sstv_audio_seen;
static uint32_t          sstv_audio_last_ms;
static float             sstv_dec_acc;
static bool              sstv_dec_half;

static struct {
    float ph, pRe, pIm;
    float tap[SSTV_NT], bRe[SSTV_NT], bIm[SSTV_NT];
    int bPos;
    int state;                  /* 0 HUNT, 2 IMAGE, 3 reading VIS bits */
    int manual;                 /* -1 = auto (VIS), else mode index */
    int mode;                   /* current/last mode index, -1 none */
    bool inSync;
    uint32_t syncStart;
    uint32_t n;                 /* samples seen (6 kHz) */
    int line;
    double lineStart;           /* sample index where the current line starts */
    double lineLen;
    float winAcc;
    int winN, leaderWins, lowWins, misses;
    uint32_t visEnd;            /* sample index of the end of the start bit */
    uint32_t lastLineDone;
    float offset_hz;            /* estimated audio frequency offset (received tone - nominal Hz) */
    uint8_t sync_miss;          /* consecutive lines without a 1200 Hz sync pulse */
    /* automatic mode recognition from the 1200 Hz line sync pulses (no VIS needed: joining a
       picture in the middle or a missed VIS): consecutive plausible pulses whose spacing
       matches a mode's line length lock onto that mode after two matching periods. The same
       detector runs at several frequency-offset hypotheses so a receiver whose dial / BFO is
       a few hundred Hz off the transmitting station still locks (and learns the offset). */
    sstv_ash_t as[SSTV_AS_N];
} st;

/* back to hunting: clear the sync detectors and the VIS detector state. In AUTO mode the learned
   frequency offset is cleared too (the next lock measures it again); a manually selected mode
   keeps it so the following picture of the same station is still tolerated */
static void sstv_auto_reset(void)
{
    memset(st.as, 0, sizeof(st.as));
    for (int i = 0; i < SSTV_AS_N; i++) st.as[i].cand = -1;
    if (st.manual < 0) st.offset_hz = 0.0f;
    st.inSync = false;
    st.leaderWins = 0;
    st.lowWins = 0;
    st.misses = 0;
    st.winAcc = 0.0f;
    st.winN = 0;
    st.sync_miss = 0;
}

static float sstv_f(uint32_t k)
{
    return (float)sstv_freq_ring[k & (SSTV_FR_N - 1)];
}

static float sstv_avg(double a, double b)
{
    uint32_t i0 = (uint32_t)a, i1 = (uint32_t)b;
    if (i1 <= i0) i1 = i0 + 1;
    float s = 0.0f;
    for (uint32_t k = i0; k < i1; k++) s += sstv_f(k);
    return s / (float)(i1 - i0);
}

static uint8_t sstv_lum(float hz)
{
    float v = (hz - (1500.0f + st.offset_hz)) * (255.0f / 800.0f);
    return (uint8_t)(v < 0.0f ? 0 : (v > 255.0f ? 255 : (int)v));
}

static uint16_t sstv_rgb565(int R, int G, int B)
{
    if (R < 0) R = 0; else if (R > 255) R = 255;
    if (G < 0) G = 0; else if (G > 255) G = 255;
    if (B < 0) B = 0; else if (B > 255) B = 255;
    return (uint16_t)(((R & 0xF8) << 8) | ((G & 0xFC) << 3) | (B >> 3));
}

static void sstv_picture_start(void)
{
    st.line = 0;
    for (int i = 0; i < SSTV_W; i++) {
        sstv_ry[i] = 0;
        sstv_by[i] = 0;
    }
    Sstv_UiPictureStart();
}

/* PD120: one row (pair of lines) into sstv_row */
static void sstv_readline_pd(void)
{
    const sstv_mode_t* mode = &sstv_modes[st.mode];
    const double ms = (double)SSTV_FS / 1000.0;
    const double base = st.lineStart + 22.08 * ms;      /* after the 20 ms sync and 2.08 ms porch */
    const double chan = 121.609 * ms;
    const double step = chan / (double)SSTV_W;
    for (int x = 0; x < SSTV_W; x++) {
        const double a = base + (double)x * step;
        const float yOdd = (float)sstv_lum(sstv_avg(a, a + step));
        const float v = (float)sstv_lum(sstv_avg(a + chan, a + chan + step)) - 128.0f;            /* R-Y */
        const float u = (float)sstv_lum(sstv_avg(a + 2.0 * chan, a + 2.0 * chan + step)) - 128.0f; /* B-Y */
        const float yEven = (float)sstv_lum(sstv_avg(a + 3.0 * chan, a + 3.0 * chan + step));
        const float y = (yOdd + yEven) * 0.5f;
        sstv_row[x] = sstv_rgb565((int)(y + 1.402f * v),
                                  (int)(y - 0.344f * u - 0.714f * v),
                                  (int)(y + 1.772f * u));
    }
    Sstv_UiLine(st.line, (int)mode->lines, sstv_row, SSTV_W);
}

/* Martin / Scottie (RGB segments) and Robot 36 (Y + shared chroma line) */
static void sstv_readline(void)
{
    const sstv_mode_t* mode = &sstv_modes[st.mode];
    const bool robot = (mode->vis == 8);
    for (int s = 0; s < (int)mode->nseg; s++) {
        const sstv_seg_t* g = &mode->seg[s];
        const double a = st.lineStart + (double)g->startMs * (double)SSTV_FS / 1000.0;
        const double step = (double)g->durMs * (double)SSTV_FS / 1000.0 / (double)g->px;
        for (int p = 0; p < (int)g->px; p++) {
            const uint8_t v = sstv_lum(sstv_avg(a + (double)p * step, a + (double)(p + 1) * step));
            if (g->ch < 3) sstv_rgb[g->ch * SSTV_W + p] = v;
            else if (g->ch == 3) sstv_rgb[p] = v;                                   /* Y (into the R plane) */
            else { sstv_chroma[p * 2] = sstv_chroma[p * 2 + 1] = (int16_t)v; }      /* R-Y (even) or B-Y (odd) */
        }
    }
    if (!robot) {
        for (int x = 0; x < SSTV_W; x++) {
            sstv_row[x] = (uint16_t)(((sstv_rgb[x] & 0xF8) << 8) | ((sstv_rgb[SSTV_W + x] & 0xFC) << 3) |
                                     (sstv_rgb[2 * SSTV_W + x] >> 3));
        }
    } else {
        int16_t* c = (st.line & 1) ? sstv_by : sstv_ry;
        for (int x = 0; x < SSTV_W; x++) c[x] = (int16_t)(sstv_chroma[x] - 128);
        for (int x = 0; x < SSTV_W; x++) {
            const float y = (float)sstv_rgb[x];
            const float v = (float)sstv_ry[x], u = (float)sstv_by[x];
            sstv_row[x] = sstv_rgb565((int)(y + 1.402f * v),
                                      (int)(y - 0.344f * u - 0.714f * v),
                                      (int)(y + 1.772f * u));
        }
    }
    Sstv_UiLine(st.line, (int)mode->lines, sstv_row, SSTV_W);
}

static void sstv_image(void)
{
    const sstv_mode_t* mode = &sstv_modes[st.mode];
    /* A line is read once its last sample (and a little more) has arrived. First its sync pulse
       is looked for near where it is due, and the line start follows half the difference (the
       first lines follow it fully) */
    if ((double)st.n < st.lineStart + st.lineLen + (double)SSTV_FS * 0.012) return;
    const double due = st.lineStart + (double)mode->syncAtMs * (double)SSTV_FS / 1000.0;
    const double sl = (double)mode->syncMs * (double)SSTV_FS / 1000.0;
    const double win = (double)SSTV_FS * (st.line < 3 ? 0.008 : 0.003);
    double best = due;
    int bestCount = -1;
    for (double s = due - win; s <= due + win; s += 1.0) {
        int c = 0;
        for (uint32_t k = (uint32_t)s; k < (uint32_t)(s + sl); k++) if (sstv_f(k) < 1450.0f + st.offset_hz) c++;
        if (c > bestCount) { bestCount = c; best = s; }
    }
    /* Follow the sync: the line start by half the difference, and the line length a little, so a
       sample rate that differs keeps the picture straight. The mean frequency of the sync pulse
       also refines the audio offset (frequency + offset = nominal tone). */
    if ((double)bestCount > sl * 0.5) {
        st.sync_miss = 0;
        float tgt = sstv_avg(best, best + sl) - 1200.0f;
        if (tgt < -600.0f) tgt = -600.0f;
        if (tgt > 600.0f) tgt = 600.0f;
        st.offset_hz += (tgt - st.offset_hz) * 0.25f;
        const double d = best - due;
        st.lineStart += d * (st.line < 3 ? 1.0 : 0.5);
        if (st.line >= 3) {
            const double nominal = (double)mode->lineMs * (double)SSTV_FS / 1000.0;
            st.lineLen += d * 0.15;
            if (st.lineLen > nominal * 1.006) st.lineLen = nominal * 1.006;
            if (st.lineLen < nominal * 0.994) st.lineLen = nominal * 0.994;
        }
    } else if (++st.sync_miss >= 2) {
        /* two lines in a row without a sync pulse: the transmission has ended (this also catches
           a lock picked up late in a picture when the VIS was missed - without this the decoder
           would keep counting lines into the next picture and swallow it). Back to hunting. */
        st.state = 0;
        sstv_auto_reset();
        return;
    }
    if (st.line < (int)mode->lines) {
        if (mode->vis == 95) sstv_readline_pd();
        else sstv_readline();
    }
    st.line++;
    st.lastLineDone++;
    st.lineStart += st.lineLen;
    if (st.line >= (int)mode->lines) {
        st.state = 0;                                   /* picture done: back to hunting */
        sstv_auto_reset();
    }
}

static void sstv_sample(float x)
{
    /* Frequency of the sound: mix 1900 Hz to zero, low-pass, the phase step from one sample to
       the next */
    st.ph += 2.0f * (float)M_PI * 1900.0f / SSTV_FS;
    if (st.ph > (float)M_PI) st.ph -= 2.0f * (float)M_PI;
    st.bRe[st.bPos] = x * cosf(st.ph);
    st.bIm[st.bPos] = -x * sinf(st.ph);
    st.bPos = (st.bPos == SSTV_NT - 1) ? 0 : st.bPos + 1;
    float aRe = 0.0f, aIm = 0.0f;
    for (int i = 0, k = st.bPos; i < SSTV_NT; i++, k = (k == SSTV_NT - 1) ? 0 : k + 1) {
        aRe += st.tap[i] * st.bRe[k];
        aIm += st.tap[i] * st.bIm[k];
    }
    const float dRe = aRe * st.pRe + aIm * st.pIm;
    const float dIm = aIm * st.pRe - aRe * st.pIm;
    st.pRe = aRe;
    st.pIm = aIm;
    float hz = 1900.0f + atan2f(dIm, dRe) * SSTV_FS / (2.0f * (float)M_PI);
    if (hz < 900.0f) hz = 900.0f;
    if (hz > 2600.0f) hz = 2600.0f;
    sstv_freq_ring[st.n & (SSTV_FR_N - 1)] = (int16_t)hz;
    st.n++;

    /* a mode chosen by hand: the next 1200 Hz line sync starts the picture (mid-image tune-in) */
    if (st.state == 0 && st.manual >= 0) {
        const bool low = hz < 1350.0f + st.offset_hz;
        if (low && !st.inSync) { st.inSync = true; st.syncStart = st.n - 1; }
        else if (!low && st.inSync) {
            st.inSync = false;
            if (st.manual < SSTV_MODE_COUNT) {
                const sstv_mode_t* mm = &sstv_modes[st.manual];
                const uint32_t want = (uint32_t)(mm->syncMs * SSTV_FS / 1000.0f);
                const uint32_t len = st.n - st.syncStart;
                if (len >= want * 6 / 10 && len <= want * 14 / 10) {
                    st.mode = st.manual;
                    st.lineLen = (double)mm->lineMs * (double)SSTV_FS / 1000.0;
                    st.lineStart = (double)st.syncStart - (double)mm->syncAtMs * (double)SSTV_FS / 1000.0;
                    if (st.lineStart < 0.0) st.lineStart = 0.0;
                    sstv_picture_start();
                    st.state = 2;
                }
            }
        }
        return;
    }

    if (st.state == 2) { sstv_image(); return; }

    /* AUTO mode: besides waiting for the VIS header, look for the 1200 Hz line sync pulses
       themselves and identify the mode from the pulse length and the line period. This lets
       a picture be decoded when tuning in mid-transmission or when the VIS is missed. The
       detector runs at several frequency-offset hypotheses (buttons / stations are rarely
       exactly on 1200 Hz at the receiver) so a few hundred Hz of dial offset is tolerated;
       once locked, the mean frequency of the sync pulse gives the offset for the brightness
       mapping. The VIS state machine below keeps running in parallel and wins when a valid
       VIS arrives. */
    if (st.state == 0 && st.manual < 0) {
        for (int hi = 0; hi < SSTV_AS_N; hi++) {
            sstv_ash_t* h = &st.as[hi];
            const float thr = 1350.0f + (float)sstv_as_off[hi];
            const bool low = hz < thr;
            if (low) {
                if (!h->low) { h->low = 1; h->lowStart = st.n - 1u; h->sum = 0.0f; h->cnt = 0; }
                h->sum += hz;
                h->cnt++;
            } else if (h->low) {
                h->low = 0;
                const uint32_t start = h->lowStart;
                const uint32_t dur = (st.n - 1u) - start;
                const float dur_ms = (float)dur * 1000.0f / SSTV_FS;
                /* only pulses close to one of the modes' sync lengths are considered */
                bool plausible = false;
                for (int k = 0; k < SSTV_MODE_COUNT; k++) {
                    if (fabsf(dur_ms - sstv_modes[k].syncMs) <= 2.0f) { plausible = true; break; }
                }
                if (plausible) {
                    if (h->havePrev) {
                        const uint32_t period = start - h->prevStart;
                        const float period_ms = (float)period * 1000.0f / SSTV_FS;
                        int match = -1;
                        for (int k = 0; k < SSTV_MODE_COUNT; k++) {
                            const sstv_mode_t* m = &sstv_modes[k];
                            if (fabsf(dur_ms - m->syncMs) > 2.0f) continue;
                            if (fabsf(period_ms - m->lineMs) > m->lineMs * 0.006f) continue;
                            match = k;
                            break;
                        }
                        if (match >= 0) {
                            if (match == h->cand) h->hits++;
                            else { h->cand = (int8_t)match; h->hits = 1; }
                            if (h->hits >= 2) {
                                /* two matching periods (three sync pulses): lock and decode */
                                float off = ((h->cnt > 0) ? (h->sum / (float)h->cnt) : (1200.0f + (float)sstv_as_off[hi])) - 1200.0f;
                                if (off < -600.0f) off = -600.0f;
                                if (off > 600.0f) off = 600.0f;
                                const sstv_mode_t* mm = &sstv_modes[match];
                                st.mode = match;
                                st.lineLen = (double)mm->lineMs * (double)SSTV_FS / 1000.0;
                                st.lineStart = (double)start - (double)mm->syncAtMs * (double)SSTV_FS / 1000.0;
                                if (st.lineStart < 0.0) st.lineStart = 0.0;
                                sstv_auto_reset();
                                st.offset_hz = off;
                                sstv_picture_start();
                                st.state = 2;
                                return;
                            }
                        } else {
                            h->cand = -1;
                            h->hits = 0;
                        }
                    }
                    h->prevStart = start;
                    h->havePrev = 1;
                }
            }
        }
    }

    /* 10 ms windows for the VIS code */
    st.winAcc += hz;
    st.winN++;
    if (st.winN < (int)(SSTV_FS * 0.010f)) return;
    const float fw = st.winAcc / (float)st.winN;
    st.winAcc = 0.0f;
    st.winN = 0;
    if (st.state == 0) {
        /* Leader: 1900 Hz windows; a window or two that straddle the 10 ms break, or that noise
           spoils, do not end it */
        if (fabsf(fw - 1900.0f) < 150.0f) { st.leaderWins++; st.lowWins = 0; st.misses = 0; return; }
        if (fabsf(fw - 1200.0f) < 150.0f && st.leaderWins >= 15) {
            if (++st.lowWins < 2) return;
            /* in the start bit: it began where the leader's 1900 Hz ended - the point that best
               splits 15 ms of high from 15 ms of low before it */
            const uint32_t h = (uint32_t)(SSTV_FS * 0.015f), lim = st.n - (uint32_t)(SSTV_FS * 0.070f);
            uint32_t best = st.n - h;
            float bestD = -1e9f;
            for (uint32_t t = st.n - h; t > lim; t--) {
                const float d = sstv_avg((double)(t - h), (double)t) - sstv_avg((double)t, (double)(t + h));
                if (d > bestD) { bestD = d; best = t; }
            }
            st.visEnd = best + (uint32_t)(SSTV_FS * 0.030f);
            st.state = 3;
            st.leaderWins = 0;
            st.lowWins = 0;
            st.misses = 0;
            return;
        }
        if (++st.misses > 2) { st.leaderWins = 0; st.lowWins = 0; st.misses = 0; }
        return;
    }
    if (st.state == 3 && st.n >= st.visEnd + (uint32_t)(SSTV_FS * 0.270f)) {
        /* seven data bits, LSB first, and even parity: 1100 Hz is 1. Noise pulls every reading
           toward the middle, so the threshold is halfway between the lowest and the highest of
           the eight bits (or the start bit's own reading when they are all alike) */
        int code = 0, ones = 0;
        float v[8], lo = 1e9f, hi = -1e9f;
        for (int b = 0; b < 8; b++) {
            v[b] = sstv_avg((double)st.visEnd + (double)SSTV_FS * (0.030 * b + 0.006),
                            (double)st.visEnd + (double)SSTV_FS * (0.030 * b + 0.024));
            if (v[b] < lo) lo = v[b];
            if (v[b] > hi) hi = v[b];
        }
        const float thr = (hi - lo > 60.0f) ? (hi + lo) / 2.0f
                          : sstv_avg((double)st.visEnd - (double)SSTV_FS * 0.024,
                                     (double)st.visEnd - (double)SSTV_FS * 0.006);
        for (int b = 0; b < 8; b++) {
            const bool one = v[b] < thr;
            if (one) {
                ones++;
                if (b < 7) code |= 1 << b;
            }
        }
        int found = -1;
        if (!(ones & 1)) {
            for (int k = 0; k < SSTV_MODE_COUNT; k++) {
                if (sstv_modes[k].vis == (uint8_t)code) { found = k; break; }
            }
        }
        if (found < 0) { st.state = 0; return; }
        st.mode = found;
        /* picture starts after the stop bit (and, in Scottie, its first sync) */
        st.lineLen = (double)sstv_modes[found].lineMs * (double)SSTV_FS / 1000.0;
        st.lineStart = (double)st.visEnd + (double)SSTV_FS * (0.270 + sstv_modes[found].preMs / 1000.0);
        sstv_auto_reset();
        sstv_picture_start();
        st.state = 2;
    }
}

/* ---------------------------------------------------------------- audio input (ISR side) */
void SstvAudio_Push(const float* src12k, int n)
{
    if (!sstv_active || src12k == 0 || n <= 0) return;
    for (int i = 0; i < n; i++) {
        const float x = src12k[i];
        if (!sstv_dec_half) { sstv_dec_acc = x; sstv_dec_half = true; continue; }
        const float y = 0.5f * (sstv_dec_acc + x);       /* 12 kHz -> 6 kHz */
        sstv_dec_half = false;
        float v = y * 4096.0f;
        if (v > 32000.0f) v = 32000.0f;
        else if (v < -32000.0f) v = -32000.0f;
        const uint16_t nh = (uint16_t)((sstv_raw_head + 1u) % SSTV_RAW_N);
        if (nh != sstv_raw_tail) {
            sstv_raw[sstv_raw_head] = (int16_t)v;
            sstv_raw_head = nh;
        }
    }
    sstv_audio_seen = 1;
}

/* ---------------------------------------------------------------- lifecycle / task */
static void sstv_decoder_begin(void)
{
    st.ph = 0.0f;
    st.pRe = 1.0f;
    st.pIm = 0.0f;
    st.bPos = 0;
    /* Low-pass after mixing: Hamming-windowed sinc, 1000 Hz, SSTV_NT taps. It keeps the
       picture's 1100..2300 Hz (-800..+400 Hz after the mix) and removes the mirror at
       1800..3000 Hz that a short average lets through. */
    for (int i = 0; i < SSTV_NT; i++) {
        const float m = (float)i - (float)(SSTV_NT - 1) / 2.0f;
        const float xx = 2.0f * 1000.0f / SSTV_FS;
        const float sinc = (m == 0.0f) ? xx : sinf((float)M_PI * xx * m) / ((float)M_PI * m);
        st.tap[i] = sinc * (0.54f - 0.46f * cosf(2.0f * (float)M_PI * (float)i / (float)(SSTV_NT - 1)));
        st.bRe[i] = 0.0f;
        st.bIm[i] = 0.0f;
    }
    st.n = 0;
    st.mode = -1;
    st.line = 0;
    st.state = 0;
    st.winAcc = 0.0f;
    st.winN = 0;
    st.leaderWins = 0;
    st.lowWins = 0;
    st.misses = 0;
    st.inSync = false;
    st.syncStart = 0;
    st.lastLineDone = 0;
    st.lineStart = 0.0;
    st.lineLen = 0.0;
    st.visEnd = 0;
    sstv_auto_reset();
    for (int i = 0; i < SSTV_W; i++) {
        sstv_ry[i] = 0;
        sstv_by[i] = 0;
    }
}

void Sstv_RxStart(void)
{
    sstv_active = false;
    sstv_raw_head = 0;
    sstv_raw_tail = 0;
    sstv_dec_half = false;
    sstv_dec_acc = 0.0f;
    sstv_audio_seen = 0;
    sstv_audio_last_ms = UiModern_Ft8NowMs() - 5000u;
    st.manual = -1;
    uint32_t size = 0;
    uint8_t* base = Ft8_ScratchBuffer(&size);
    if (base == 0) return;
    const uint32_t off = (uint32_t)((4u - ((uint32_t)(uintptr_t)base & 3u)) & 3u);
    if (off + (uint32_t)SSTV_MEM_BYTES > size) return;
    uint8_t* m = base + off;
    sstv_freq_ring = (int16_t*)m;  m += SSTV_FR_N * 2;
    sstv_raw = (volatile int16_t*)m; m += SSTV_RAW_N * 2;
    sstv_rgb = m;                  m += 3 * SSTV_W;
    sstv_chroma = (int16_t*)m;     m += SSTV_W * 2;
    sstv_ry = (int16_t*)m;         m += SSTV_W * 2;
    sstv_by = (int16_t*)m;         m += SSTV_W * 2;
    sstv_row = (uint16_t*)m;       m += SSTV_W * 2;
    for (int i = 0; i < SSTV_FR_N; i++) sstv_freq_ring[i] = 1500;
    sstv_decoder_begin();
    st.manual = -1;
    st.mode = -1;
    sstv_active = true;
}

void Sstv_RxStop(void)
{
    sstv_active = false;
}

uint8_t Sstv_RxActive(void)
{
    return sstv_active ? 1u : 0u;
}

void Sstv_RxTask(void)
{
    if (!sstv_active) return;
    if (sstv_audio_seen) {
        sstv_audio_seen = 0;
        sstv_audio_last_ms = UiModern_Ft8NowMs();
    }
    while (sstv_raw_tail != sstv_raw_head) {
        const int16_t s = sstv_raw[sstv_raw_tail];
        sstv_raw_tail = (uint16_t)((sstv_raw_tail + 1u) % SSTV_RAW_N);
        sstv_sample((float)s);
    }
}

void Sstv_SetMode(int idx)
{
    if (idx < 0 || idx >= SSTV_MODE_COUNT) idx = -1;
    st.manual = (int8_t)idx;
    st.state = 0;
    st.inSync = false;
    sstv_auto_reset();
    if (idx < 0) st.mode = -1;
}

int Sstv_ModeCount(void)
{
    return SSTV_MODE_COUNT;
}

const char* Sstv_ModeName(int idx)
{
    return (idx >= 0 && idx < SSTV_MODE_COUNT) ? sstv_modes[idx].name : "";
}

void Sstv_RxStatus(sstv_status_t* s)
{
    if (s == 0) return;
    s->state = (uint8_t)st.state;
    s->manual = (int8_t)st.manual;
    s->mode = (st.mode >= 0 && st.mode < SSTV_MODE_COUNT) ? (uint8_t)st.mode : 0xFFu;
    s->audio_ok = ((uint32_t)(UiModern_Ft8NowMs() - sstv_audio_last_ms) < 2000u) ? 1u : 0u;
    s->line = (uint16_t)((st.line < 0) ? 0 : (st.line > 0xFFFF ? 0xFFFF : st.line));
    s->total = (st.mode >= 0 && st.mode < SSTV_MODE_COUNT) ? sstv_modes[st.mode].lines : 0;
    s->lines_done = st.lastLineDone;
}
