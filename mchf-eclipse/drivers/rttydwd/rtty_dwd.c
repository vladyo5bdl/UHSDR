/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* RTTY weather decoder for the mcHF - see rtty_dwd.h.
   Port of RadioPulse Mini (resonik-ats-mini) Digi::Rtty (DigiDecoders.h) to plain C:
   two narrow tone filters (mark / space) one bit long, start-bit framing on both
   polarities at once (the polarity with fewer framing errors is displayed, so USB, LSB
   and reversed stations all read), ITA2 with or without unshift-on-space. An automatic
   tone centre search scans the audio for the strongest mark/space pair `shift` apart
   (like the RadioPulse page finds the signal on its spectrum). */

#include <stdint.h>
#include <string.h>
#include <math.h>

#include "rtty_dwd.h"

/* scratch buffer shared with the other decoder pages (FT8 / SSTV / WSPR RX carve their
   working memory from the same 37.5 KB FT8 spectrum buffer: only one page is open at a time) */
extern uint8_t* Ft8_ScratchBuffer(uint32_t* size);

#define RD_FS           12000.0f
#define RD_RING_N       4096                 /* int16 ring between the audio ISR and the task */
#define RD_TF_MAX       300                  /* longest tone filter (264 samples at 45.45 Bd) */
#define RD_AN_N         512                  /* tone search analysis frame (6 kHz, every 2nd sample) */
#define RD_AN_NB        108
#define RD_CHUNK        128                  /* samples decoded per task call */
#define RD_MEM_BYTES    (RD_RING_N * 2 + 2 * 2 * RD_TF_MAX * 4 + RD_AN_N * 4 + RD_AN_NB * 4 + RD_TXT_MAX + 64)

/* ---------------------------------------------------------------- tone filter */
typedef struct {
    float c, s, dc, ds;
    float *re, *im;                          /* RD_TF_MAX entries each (scratch buffer) */
    int   n, pos;
    float sumRe, sumIm;
} rd_tone_t;

static void rd_tone_setfreq(rd_tone_t* t, float fs, float hz)
{
    t->dc = cosf(2.0f * 3.14159265358979f * hz / fs);
    t->ds = sinf(2.0f * 3.14159265358979f * hz / fs);
}

static void rd_tone_begin(rd_tone_t* t, float fs, float hz, int len)
{
    if (len > RD_TF_MAX) len = RD_TF_MAX;
    if (len < 2) len = 2;
    t->n = len;
    t->pos = 0;
    t->sumRe = 0.0f;
    t->sumIm = 0.0f;
    t->c = 1.0f;
    t->s = 0.0f;
    if (t->re != 0) memset(t->re, 0, (size_t)RD_TF_MAX * sizeof(float));
    if (t->im != 0) memset(t->im, 0, (size_t)RD_TF_MAX * sizeof(float));
    rd_tone_setfreq(t, fs, hz);
}

static float rd_tone_push(rd_tone_t* t, float x)
{
    const float r = x * t->c, i = -x * t->s;
    const float nc = t->c * t->dc - t->s * t->ds;
    const float ns = t->c * t->ds + t->s * t->dc;
    t->c = nc;
    t->s = ns;
    t->sumRe += r - t->re[t->pos];
    t->sumIm += i - t->im[t->pos];
    t->re[t->pos] = r;
    t->im[t->pos] = i;
    if (++t->pos >= t->n) {
        t->pos = 0;
        const float g = 1.5f - 0.5f * (t->c * t->c + t->s * t->s);
        t->c *= g;
        t->s *= g;
    }
    return sqrtf(t->sumRe * t->sumRe + t->sumIm * t->sumIm) / (float)t->n;
}

/* ---------------------------------------------------------------- bit framer */
typedef struct {
    float spb, prev, t;
    int   state, bits, k;
} rd_framer_t;

static void rd_framer_reset(rd_framer_t* f, float spb)
{
    f->spb = spb;
    f->prev = 1.0f;
    f->t = 0.0f;
    f->state = 0;
    f->bits = 0;
    f->k = 0;
}

/* returns a 5 bit code, -2 framing error, -1 nothing yet */
static int rd_framer_push(rd_framer_t* f, float d)
{
    int r = -1;
    if (f->state == 0) {
        if (f->prev > 0.0f && d <= 0.0f) { f->state = 1; f->t = 0.0f; }
    } else {
        f->t += 1.0f;
        const float at = (f->k + 0.5f) * f->spb;
        if (f->t >= at) {
            const int one = d > 0.0f;
            if (f->k == 0) {
                if (one) f->state = 0;
                else { f->bits = 0; f->k = 1; }
            } else if (f->k <= 5) {
                if (one) f->bits |= 1 << (f->k - 1);
                f->k++;
            } else {
                r = one ? f->bits : -2;
                f->state = 0;
                f->k = 0;
            }
            if (f->state == 0) f->k = 0;
        }
    }
    f->prev = d;
    return r;
}

/* ---------------------------------------------------------------- state */
#define RD_TXT_MAX RTTY_DWD_TEXT_MAX

static struct {
    uint8_t  active;
    uint8_t  mode;
    uint8_t  locked;
    uint8_t  pick;
    uint8_t  reversed;
    uint8_t  figs[2];
    float    fs, baud, shift, centre;
    float    spb;
    rd_tone_t mark, space;
    rd_framer_t fr[2];
    float    score[2];
    float    mPk, sPk;
    float    level;                  /* smoothed signal level (0..~1) */
    uint16_t centre_hz;
    uint32_t chars;
    char*    txt;                    /* RD_TXT_MAX chars (scratch buffer) */
    uint32_t txt_total;
    /* tone pair search: 512 samples at 6 kHz (every 2nd sample), bins 250..2900 Hz step 25 */
    float*   an;                     /* RD_AN_N samples (scratch buffer) */
    int      an_n;
    float*   pwr;                    /* RD_AN_NB bins (scratch buffer) */
    uint8_t  scan_good;
    float    cand_ref;               /* last re-lock candidate (needs several agreeing scans) */
    uint8_t  cand_run;
    /* scratch buffer: int16 ring between the audio ISR and RttyDwd_Task */
    int16_t* ring;
    volatile uint16_t head, tail;
} rd;

/* ---------------------------------------------------------------- text output */
static void rd_put_char(char c)
{
    if (rd.txt == 0) return;
    if (c == '\r' || c == 0) return;
    if ((unsigned char)c < 0x20u && c != '\n') return;
    if ((unsigned char)c > 0x7Eu) return;
    /* keep the text readable: collapse runs of spaces / line breaks */
    if (c == ' ' || c == '\n') {
        const char last = (rd.txt_total > 0) ? rd.txt[(rd.txt_total - 1u) % RD_TXT_MAX] : '\n';
        if (last == ' ' || last == '\n') return;
    }
    rd.txt[rd.txt_total % RD_TXT_MAX] = c;
    rd.txt_total++;
    rd.chars++;
}

static void rd_decode_out(int p, int code)
{
    static const char ltrs[32] = { 0, 'E', '\n', 'A', ' ', 'S', 'I', 'U', '\r', 'D', 'R', 'J', 'N', 'F', 'C', 'K',
        'T', 'Z', 'L', 'W', 'H', 'Y', 'P', 'Q', 'O', 'B', 'G', 0, 'M', 'X', 'V', 0 };
    static const char fig[32] = { 0, '3', '\n', '-', ' ', '\'', '8', '7', '\r', '$', '4', '\'', ',', '!', ':', '(',
        '5', '+', ')', '2', '#', '6', '0', '1', '9', '?', '&', 0, '.', '/', '=', 0 };
    const uint8_t usos = (rd.mode == RTTY_DWD_MODE_RTTY) ? 1u : 0u;
    if (code == 0x1B) { rd.figs[p] = 1; return; }
    if (code == 0x1F) { rd.figs[p] = 0; return; }
    const char c = rd.figs[p] ? fig[code] : ltrs[code];
    if (usos && code == 0x04) rd.figs[p] = 0;
    if (c) rd_put_char(c);
}

/* ---------------------------------------------------------------- decoder setup */
static void rd_begin(void)
{
    if (rd.mode == RTTY_DWD_MODE_RTTY) {
        rd.baud = 45.45f;
        rd.shift = 170.0f;
    } else {
        rd.baud = 50.0f;
        rd.shift = 450.0f;
    }
    rd.fs = RD_FS;
    rd.spb = rd.fs / rd.baud;
    const int len = (int)(rd.spb + 0.5f);
    rd_tone_begin(&rd.mark, rd.fs, rd.centre + rd.shift * 0.5f, len);
    rd_tone_begin(&rd.space, rd.fs, rd.centre - rd.shift * 0.5f, len);
    rd_framer_reset(&rd.fr[0], rd.spb);
    rd_framer_reset(&rd.fr[1], rd.spb);
    rd.score[0] = rd.score[1] = 0.0f;
    rd.pick = 0;
    rd.figs[0] = rd.figs[1] = 0;
    rd.mPk = rd.sPk = 0.0f;
}

static void rd_set_centre(float hz)
{
    rd.centre = hz;
    rd_tone_setfreq(&rd.mark, rd.fs, hz + rd.shift * 0.5f);
    rd_tone_setfreq(&rd.space, rd.fs, hz - rd.shift * 0.5f);
}

/* ---------------------------------------------------------------- tone pair search */
#define RD_AN_F0     250.0f
#define RD_AN_DF     25.0f

static void rd_scan_tone_pair(void)
{
    /* Goertzel energy of every 25 Hz bin on the 512 sample (6 kHz) analysis frame */
    const float fs_an = 6000.0f;
    float mean = 0.0f;
    for (int b = 0; b < RD_AN_NB; b++) {
        const float f = RD_AN_F0 + (float)b * RD_AN_DF;
        const float coeff = 2.0f * cosf(2.0f * 3.14159265358979f * f / fs_an);
        float s1 = 0.0f, s2 = 0.0f;
        for (int i = 0; i < RD_AN_N; i++) {
            const float s0 = rd.an[i] + coeff * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        float e = s1 * s1 + s2 * s2 - coeff * s1 * s2;
        if (e < 0.0f) e = 0.0f;
        rd.pwr[b] = e;
        mean += e;
    }
    mean /= (float)RD_AN_NB;
    const int sb = (int)(rd.shift / RD_AN_DF + 0.5f);
    /* a mark/space pair needs BOTH tones: score with the weaker tone (min) so a single loud
       tone cannot pick the wrong pair shifted by one tone spacing */
    float best = 0.0f;
    int best_b = -1;
    for (int b = 0; b + sb < RD_AN_NB; b++) {
        const float e1 = rd.pwr[b], e2 = rd.pwr[b + sb];
        const float s = (e1 < e2) ? e1 : e2;
        if (s > best) { best = s; best_b = b; }
    }
    if (best_b >= 0 && mean > 0.0f && best > mean * 5.0f) {
        const float cand = RD_AN_F0 + (float)best_b * RD_AN_DF + rd.shift * 0.5f;
        rd.scan_good++;
        if (!rd.locked) {
            rd.centre = cand;
            rd_set_centre(cand);
            rd.locked = 1;
            rd.mPk = rd.sPk = 0.0f;
            rd.cand_ref = cand;
            rd.cand_run = 1;
        } else if (fabsf(cand - rd.centre) > 60.0f) {
            /* a different pair: only follow it when several scans agree (a fading tone or a
               single strong tone can otherwise pull the centre away from a real signal) */
            if (fabsf(cand - rd.cand_ref) < 35.0f) rd.cand_run++;
            else { rd.cand_ref = cand; rd.cand_run = 1; }
            if (rd.cand_run >= 4) {
                rd.centre = cand;
                rd_set_centre(cand);
                rd_framer_reset(&rd.fr[0], rd.spb);
                rd_framer_reset(&rd.fr[1], rd.spb);
                rd.score[0] = rd.score[1] = 0.0f;
            }
        } else {
            rd.cand_run = 0;
            if (rd.scan_good >= 3) {
                /* fine follow: move slowly towards the measured centre */
                rd.centre += (cand - rd.centre) * 0.20f;
                rd_set_centre(rd.centre);
            }
        }
    } else if (rd.scan_good > 0) {
        rd.scan_good--;
    }
    if (rd.scan_good == 0 && rd.locked) rd.locked = 0;
    rd.centre_hz = (uint16_t)(rd.centre + 0.5f);
}

/* ---------------------------------------------------------------- main loop decode */
void RttyDwd_Task(void)
{
    if (!rd.active || rd.ring == 0) return;
    int n = 0;
    while (n < RD_CHUNK && rd.tail != rd.head) {
        const int16_t xi = rd.ring[rd.tail];
        rd.tail = (uint16_t)((rd.tail + 1u) % RD_RING_N);
        const float x = (float)xi;
        const float m = rd_tone_push(&rd.mark, x);
        const float s = rd_tone_push(&rd.space, x);
        rd.mPk = (m > rd.mPk) ? m : rd.mPk * 0.9995f;
        rd.sPk = (s > rd.sPk) ? s : rd.sPk * 0.9995f;
        const float d = m / (rd.mPk + 1e-3f) - s / (rd.sPk + 1e-3f);
        rd.level = (m + s) * 0.001f + rd.level * 0.999f;
        /* framers run all the time so they are already aligned when the tone pair locks;
           text is only shown while the pair is actually present in the audio */
        for (int p = 0; p < 2; p++) {
            const int code = rd_framer_push(&rd.fr[p], p ? -d : d);
            if (code != -1) rd.score[p] *= 0.97f;
            if (code == -2) rd.score[p] -= 1.0f;
            else if (code >= 0) {
                rd.score[p] += 1.0f;
                if (rd.score[p] > rd.score[1 - p] + 3.0f) rd.pick = (uint8_t)p;
                if (rd.locked && p == (int)rd.pick) rd_decode_out(p, code);
            }
        }
        /* analysis frame: every 2nd sample (6 kHz) */
        if ((n & 1) == 0) {
            rd.an[rd.an_n++] = x;
            if (rd.an_n >= RD_AN_N) {
                rd.an_n = 0;
                rd_scan_tone_pair();
            }
        }
        n++;
    }
}

/* ---------------------------------------------------------------- ISR tap */
void RttyDwd_AudioPush(const float* a, uint16_t n)
{
    if (!rd.active || a == 0 || rd.ring == 0) return;
    for (uint16_t i = 0; i < n; i++) {
        float v = a[i] * 8000.0f;
        if (v > 32767.0f) v = 32767.0f;
        else if (v < -32768.0f) v = -32768.0f;
        const uint16_t next = (uint16_t)((rd.head + 1u) % RD_RING_N);
        if (next == rd.tail) continue;              /* ring full: drop */
        rd.ring[rd.head] = (int16_t)v;
        rd.head = next;
    }
}

/* carve the working buffers out of the shared FT8 scratch buffer */
static uint8_t rd_alloc(void)
{
    uint32_t sz = 0;
    uint8_t* base = Ft8_ScratchBuffer(&sz);
    if (base == 0 || sz < (uint32_t)RD_MEM_BYTES) { rd.ring = 0; return 0; }
    uintptr_t p = ((uintptr_t)base + 3u) & ~(uintptr_t)3u;
    rd.ring = (int16_t*)p; p += RD_RING_N * 2u;
    rd.mark.re = (float*)p; p += RD_TF_MAX * 4u;
    rd.mark.im = (float*)p; p += RD_TF_MAX * 4u;
    rd.space.re = (float*)p; p += RD_TF_MAX * 4u;
    rd.space.im = (float*)p; p += RD_TF_MAX * 4u;
    rd.an = (float*)p; p += RD_AN_N * 4u;
    rd.pwr = (float*)p; p += RD_AN_NB * 4u;
    rd.txt = (char*)p; p += RD_TXT_MAX;
    return 1;
}

/* ---------------------------------------------------------------- lifecycle */
void RttyDwd_Start(uint8_t mode)
{
    rd.active = 0;
    rd.mode = (mode == RTTY_DWD_MODE_RTTY) ? RTTY_DWD_MODE_RTTY : RTTY_DWD_MODE_DWD;
    if (!rd_alloc()) {
        rd.active = 0;
        return;
    }
    rd.head = rd.tail = 0;
    rd.an_n = 0;
    rd.locked = 0;
    rd.scan_good = 0;
    rd.cand_run = 0;
    rd.cand_ref = 1500.0f;
    rd.centre = 1500.0f;
    rd.centre_hz = 1500;
    rd.level = 0.0f;
    rd.reversed = 0;
    rd.chars = 0;
    rd.txt_total = 0;
    rd.txt[0] = 0;
    memset(rd.pwr, 0, (size_t)RD_AN_NB * sizeof(float));
    memset(rd.an, 0, (size_t)RD_AN_N * sizeof(float));
    rd_begin();
    rd.active = 1;
}

void RttyDwd_Stop(void)
{
    rd.active = 0;
    rd.head = rd.tail = 0;
}

uint8_t RttyDwd_Active(void)
{
    return rd.active;
}

void RttyDwd_SetMode(uint8_t mode)
{
    const uint8_t m = (mode == RTTY_DWD_MODE_RTTY) ? RTTY_DWD_MODE_RTTY : RTTY_DWD_MODE_DWD;
    if (m == rd.mode && rd.active) return;
    rd.mode = m;
    rd.locked = 0;
    rd.scan_good = 0;
    rd.chars = 0;
    rd.txt_total = 0;
    if (rd.txt != 0) rd.txt[0] = 0;
    rd.reversed = 0;
    if (rd.active) rd_begin();
}

void RttyDwd_Clear(void)
{
    rd.chars = 0;
    rd.txt_total = 0;
    if (rd.txt != 0) rd.txt[0] = 0;
}

void RttyDwd_Status(rtty_dwd_status_t* st)
{
    if (st == 0) return;
    st->active = rd.active;
    st->locked = rd.locked;
    st->mode = rd.mode;
    st->reversed = (uint8_t)(rd.pick == 1 ? 1u : 0u);
    st->centre_hz = rd.centre_hz;
    float lv = rd.level * 100.0f;
    if (lv < 0.0f) lv = 0.0f;
    if (lv > 100.0f) lv = 100.0f;
    st->level = (uint8_t)lv;
    st->chars = rd.chars;
}

size_t RttyDwd_GetText(char* out, size_t n)
{
    if (out == 0 || n == 0) return 0;
    if (rd.txt == 0) { out[0] = 0; return 0; }
    size_t total = rd.txt_total;
    if (total > RD_TXT_MAX) total = RD_TXT_MAX;
    if (total > n - 1) total = n - 1;
    for (size_t i = 0; i < total; i++) {
        out[i] = rd.txt[(rd.txt_total - total + i) % RD_TXT_MAX];
    }
    out[total] = 0;
    return total;
}
