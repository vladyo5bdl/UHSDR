/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* NAVTEX (SITOR-B / FEC) decoder for the mcHF - see navtex.h.
   NAVTEX: 100 Bd FSK, 170 Hz shift (+-85 Hz), CCIR 476 7-bit constant-ratio code
   (4 marks / 3 spaces, LSB first), ITA2 letters/figures. SITOR-B time diversity: every
   character is sent twice - the RX copy in the even character slot 2k, the DX copy in
   the odd slot 2k+5 (5 slots = 35 bits later). The DX copy wins when it is a valid
   4-of-7 word, otherwise the RX copy is used (single error detection + diversity).
   ALPHA (0x0F) = DX idle / phasing, REP (0x66) = RX idle / phasing, BETA (0x33) and
   CHAR32 (0x6A) are also idle symbols. Phasing the receiver: the 7 bit clock is tracked by a
   PLL on the discriminator zero crossings; the 7-bit character boundary and the DX/RX
   slot parity are found by scoring the 14 possible phase hypotheses (byte offset 0..6 x
   slot parity) over the last ~4 s of bits: the right hypothesis yields valid 4-of-7 DX
   words repeated identically by the RX copy 5 slots earlier. */
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "navtex.h"

/* scratch buffer shared with the other decoder pages (only one page is open at a time) */
extern uint8_t* Ft8_ScratchBuffer(uint32_t* size);

#define NV_FS           12000.0f
#define NV_RING_N       4096                  /* int16 ring between the audio ISR and the task */
#define NV_TF_MAX       140                   /* tone filter length (1 bit = 120 samples at 12 kHz) */
#define NV_AN_N         512                   /* tone search analysis frame (6 kHz, every 2nd sample) */
#define NV_AN_F0        300.0f
#define NV_AN_F1        2800.0f
#define NV_AN_STEP      25.0f
#define NV_AN_NC        ((int)((NV_AN_F1 - NV_AN_F0) / NV_AN_STEP) + 1)
#define NV_BITS_N       2048                  /* bit history (20 s at 100 Bd) */
#define NV_WIN          420                   /* lock scoring window (60 character slots) */
#define NV_WIN_MIN      140                   /* minimum bit history before locking (20 slots) */
#define NV_SCAN_STEP    70                    /* re-try lock every 70 bits (0.7 s) */
#define NV_CHUNK        128                   /* samples decoded per task call */
#define NV_MEM_BYTES    (NV_RING_N * 2 + 4 * NV_TF_MAX * 4 + NV_AN_N * 4 + NV_BITS_N + NAVTEX_TEXT_MAX + 64)

#define NV_CODE_LTRS    0x5Au
#define NV_CODE_FIGS    0x36u
#define NV_CODE_ALPHA   0x0Fu
#define NV_CODE_BETA    0x33u
#define NV_CODE_REP     0x66u
#define NV_CODE_CHAR32  0x6Au

/* ---------------------------------------------------------------- tone filter */
typedef struct {
    float c, s, dc, ds;
    float *re, *im;                           /* NV_TF_MAX entries each (scratch buffer) */
    int   n, pos;
    float sumRe, sumIm;
} nv_tone_t;

static void nv_tone_setfreq(nv_tone_t* t, float fs, float hz)
{
    t->dc = cosf(2.0f * 3.14159265358979f * hz / fs);
    t->ds = sinf(2.0f * 3.14159265358979f * hz / fs);
}

static void nv_tone_begin(nv_tone_t* t, float fs, float hz, int len)
{
    if (len > NV_TF_MAX) len = NV_TF_MAX;
    if (len < 2) len = 2;
    t->n = len;
    t->pos = 0;
    t->sumRe = 0.0f;
    t->sumIm = 0.0f;
    t->c = 1.0f;
    t->s = 0.0f;
    if (t->re != 0) memset(t->re, 0, (size_t)NV_TF_MAX * sizeof(float));
    if (t->im != 0) memset(t->im, 0, (size_t)NV_TF_MAX * sizeof(float));
    nv_tone_setfreq(t, fs, hz);
}

static float nv_tone_push(nv_tone_t* t, float x)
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

/* ---------------------------------------------------------------- CCIR 476 tables */
static const char nv_ltrs[128] = {
    [0x17]='J', [0x1B]='F', [0x1D]='C', [0x1E]='K',
    [0x27]='W', [0x2B]='Y', [0x2D]='P', [0x2E]='Q',
    [0x35]='G', [0x39]='M', [0x3A]='X', [0x3C]='V',
    [0x47]='A', [0x4B]='S', [0x4D]='I', [0x4E]='U',
    [0x53]='D', [0x55]='R', [0x56]='E', [0x59]='N', [0x5C]=' ',
    [0x63]='Z', [0x65]='L', [0x69]='H', [0x6C]='\n',
    [0x71]='O', [0x72]='B', [0x74]='T', [0x78]='\r'
};
static const char nv_figs[128] = {
    [0x17]='\'', [0x1B]='!', [0x1D]=':', [0x1E]='(',
    [0x27]='2', [0x2B]='6', [0x2D]='0', [0x2E]='1',
    [0x35]='&', [0x39]='.', [0x3A]='/', [0x3C]=';',
    [0x47]='-', [0x4B]='\x07', [0x4D]='8', [0x4E]='7',
    [0x53]='$', [0x55]='4', [0x56]='3', [0x59]=',', [0x5C]=' ',
    [0x63]='"', [0x65]=')', [0x69]='#', [0x6C]='\n',
    [0x71]='9', [0x72]='?', [0x74]='5', [0x78]='\r'
};

static uint8_t nv_pop(uint8_t x)
{
    uint8_t c = 0;
    x &= 0x7Fu;
    while (x) { c += (uint8_t)(x & 1u); x >>= 1; }
    return c;
}

static uint8_t nv_is_idle(uint8_t code)
{
    return (uint8_t)(code == NV_CODE_ALPHA || code == NV_CODE_REP ||
                     code == NV_CODE_BETA || code == NV_CODE_CHAR32);
}

/* ---------------------------------------------------------------- state */
static struct {
    uint8_t  active;
    uint8_t  tone_lock;             /* tone pair found in the audio */
    uint8_t  sync;                  /* SITOR-B character/slot sync locked */
    uint8_t  pol;                   /* 1 = received bits inverted (mark = lower tone) */
    uint8_t  q;                     /* DX slot parity: slot j is DX when (j & 1) == q */
    uint8_t  cur_dx;                /* next slot to decode is a DX slot */
    uint8_t  figs;
    float    centre;
    float    spb;                   /* samples per bit (120 at 12 kHz) */
    nv_tone_t hi, lo;               /* centre+85 Hz / centre-85 Hz tone filters */
    float    mPk, lPk;
    float    level;
    float    ph;                    /* bit clock PLL phase, 0..spb */
    float    prev_d;
    uint8_t  have_prev_d;
    uint32_t nbits;
    uint32_t scan_last;             /* nbits at the last lock attempt */
    uint32_t next_bit;              /* absolute bit index of the next slot to decode */
    uint16_t q_valid, q_total;      /* quality counters over the DX slots while synced */
    /* tone pair search */
    float*   an;
    int      an_n;
    uint8_t  scan_good;
    float    cand_ref;
    uint8_t  cand_run;
    uint16_t centre_hz;
    uint32_t chars, txt_total;
    int16_t* ring;
    volatile uint16_t head, tail;
    uint8_t* bits;
    char*    txt;
} nv;

/* ---------------------------------------------------------------- text output */
static void nv_put_char(char c)
{
    if (nv.txt == 0) return;
    if (c == '\r' || c == 0) return;
    if ((unsigned char)c < 0x20u && c != '\n') return;
    if ((unsigned char)c > 0x7Eu) return;
    /* keep the text readable: collapse runs of spaces / line breaks */
    if (c == ' ' || c == '\n') {
        const char last = (nv.txt_total > 0) ? nv.txt[(nv.txt_total - 1u) % NAVTEX_TEXT_MAX] : '\n';
        if (last == ' ' || last == '\n') return;
    }
    nv.txt[nv.txt_total % NAVTEX_TEXT_MAX] = c;
    nv.txt_total++;
    nv.chars++;
}

static void nv_symbol(uint8_t code)
{
    if (nv_is_idle(code)) return;
    if (code == NV_CODE_LTRS) { nv.figs = 0; return; }
    if (code == NV_CODE_FIGS) { nv.figs = 1; return; }
    const char c = nv.figs ? nv_figs[code & 0x7Fu] : nv_ltrs[code & 0x7Fu];
    if (c) nv_put_char(c);
}

/* ---------------------------------------------------------------- bit history helpers */
static uint8_t nv_get_bits(uint32_t pos)
{
    uint8_t c = 0;
    for (int i = 0; i < 7; i++) {
        if (nv.bits[(pos + (uint32_t)i) % NV_BITS_N]) c |= (uint8_t)(1u << i);
    }
    return c;
}

static void nv_sync_lost(void)
{
    nv.sync = 0;
    nv.scan_last = nv.nbits;
    nv.q_total = 0;
    nv.q_valid = 0;
}

/* streaming: decode the character slots that are complete in the bit history */
static void nv_stream_slots(void)
{
    while (nv.sync && nv.nbits >= nv.next_bit + 7u) {
        const uint32_t pos = nv.next_bit;
        if (pos + 8u < nv.nbits && nv.nbits - pos > NV_BITS_N - 8u) { nv_sync_lost(); break; }
        const uint8_t dx = (uint8_t)(nv_get_bits(pos) ^ (nv.pol ? 0x7Fu : 0u));
        uint8_t code = 0, good = 0;
        if (nv_pop(dx) == 4) { code = dx; good = 1; }
        else if (pos >= 35u) {
            const uint8_t rx = (uint8_t)(nv_get_bits(pos - 35u) ^ (nv.pol ? 0x7Fu : 0u));
            if (nv_pop(rx) == 4) { code = rx; good = 1; }
        }
        if (nv.cur_dx) {
            nv.q_total++;
            if (good) { nv.q_valid++; nv_symbol(code); }
        }
        nv.cur_dx ^= 1u;
        nv.next_bit += 7u;
    }
}

/* try all 14 phase hypotheses (bit offset 0..6 inside the character, DX slot parity 0/1)
   over the last NV_WIN bits; lock on the best one when at least two non-idle characters
   are confirmed by their RX copy 5 slots earlier */
static void nv_try_lock(void)
{
    if (!nv.tone_lock) return;
    uint32_t W = nv.nbits;
    if (W > NV_WIN) W = NV_WIN;
    if (W < NV_WIN_MIN) return;
    const uint32_t start = nv.nbits - W;
    int nslots = (int)((W - 6u) / 7u);
    if (nslots > 64) nslots = 64;
    if (nslots < 16) return;
    int best_score = -1, best_h = -1, best_q = 0, best_pol = 0;
    for (int h = 0; h < 7; h++) {
        uint8_t raw[64];
        int nraw = 0, ninv = 0;
        for (int j = 0; j < nslots; j++) {
            const uint8_t c = nv_get_bits(start + (uint32_t)h + (uint32_t)(7 * j));
            raw[j] = c;
            if (nv_pop(c) == 4) nraw++;
            if (nv_pop((uint8_t)(c ^ 0x7Fu)) == 4) ninv++;
        }
        const int pol = (ninv > nraw) ? 1 : 0;
        uint8_t code[64], ok[64];
        for (int j = 0; j < nslots; j++) {
            const uint8_t c = pol ? (uint8_t)(raw[j] ^ 0x7Fu) : raw[j];
            code[j] = c;
            ok[j] = (nv_pop(c) == 4) ? 1u : 0u;
        }
        for (int q = 0; q < 2; q++) {
            int vdx = 0, match = 0;
            for (int j = 0; j < nslots; j++) {
                if ((j & 1) != q) continue;
                if (ok[j]) vdx++;
                if (j >= 5 && ok[j] && ok[j - 5] && code[j] == code[j - 5] && !nv_is_idle(code[j])) match++;
            }
            if (match >= 2) {
                const int score = match * 10 + vdx;
                if (score > best_score) { best_score = score; best_h = h; best_q = q; best_pol = pol; }
            }
        }
    }
    if (best_h < 0) return;
    /* lock and replay the whole window so the head of the message (ZCZC ...) is decoded too */
    nv.sync = 1;
    nv.pol = (uint8_t)best_pol;
    nv.q = (uint8_t)best_q;
    for (int j = 0; j < nslots; j++) {
        if ((j & 1) != best_q) continue;
        const uint32_t pos = start + (uint32_t)best_h + (uint32_t)(7 * j);
        const uint8_t dx = (uint8_t)(nv_get_bits(pos) ^ (best_pol ? 0x7Fu : 0u));
        uint8_t code = 0, good = 0;
        if (nv_pop(dx) == 4) { code = dx; good = 1; }
        else if (j >= 5) {
            const uint8_t rx = (uint8_t)(nv_get_bits(pos - 35u) ^ (best_pol ? 0x7Fu : 0u));
            if (nv_pop(rx) == 4) { code = rx; good = 1; }
        }
        if (good) nv_symbol(code);
    }
    nv.next_bit = start + (uint32_t)best_h + (uint32_t)(7 * nslots);
    nv.cur_dx = (uint8_t)(((nslots & 1) == best_q) ? 1u : 0u);
    nv.q_valid = 0;
    nv.q_total = 0;
}

static void nv_push_bit(uint8_t b)
{
    nv.bits[nv.nbits % NV_BITS_N] = (uint8_t)(b ? 1u : 0u);
    nv.nbits++;
    if (nv.sync) nv_stream_slots();
    if (!nv.tone_lock) {
        if (nv.sync) nv_sync_lost();
        return;
    }
    if (!nv.sync) {
        if ((nv.scan_last == 0u || nv.nbits - nv.scan_last >= NV_SCAN_STEP) && nv.nbits >= NV_WIN_MIN) {
            nv.scan_last = nv.nbits;
            nv_try_lock();
        }
    } else if (nv.q_total >= 24u) {
        if (nv.q_valid == 0u) nv_sync_lost();
        nv.q_total = 0;
        nv.q_valid = 0;
    }
}

/* ---------------------------------------------------------------- tone pair search */
static float nv_goertzel(const float* x, int n, float f)
{
    const float coeff = 2.0f * cosf(2.0f * 3.14159265358979f * f / 6000.0f);
    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < n; i++) {
        const float s0 = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    float e = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    return (e < 0.0f) ? 0.0f : e;
}

static void nv_set_centre(float hz)
{
    nv.centre = hz;
    nv_tone_setfreq(&nv.hi, NV_FS, hz + 85.0f);
    nv_tone_setfreq(&nv.lo, NV_FS, hz - 85.0f);
}

static void nv_scan_tone_pair(void)
{
    float mean = 0.0f, best = 0.0f, best_c = 0.0f;
    for (int b = 0; b < NV_AN_NC; b++) {
        const float c = NV_AN_F0 + (float)b * NV_AN_STEP;
        const float e1 = nv_goertzel(nv.an, NV_AN_N, c - 85.0f);
        const float e2 = nv_goertzel(nv.an, NV_AN_N, c + 85.0f);
        mean += e1 + e2;
        const float s = (e1 < e2) ? e1 : e2;
        if (s > best) { best = s; best_c = c; }
    }
    mean /= (float)(2 * NV_AN_NC);
    if (best > 0.0f && mean > 0.0f && best > mean * 5.0f) {
        nv.scan_good++;
        if (!nv.tone_lock) {
            nv_set_centre(best_c);
            nv.tone_lock = 1;
            nv.mPk = nv.lPk = 0.0f;
            nv.cand_ref = best_c;
            nv.cand_run = 1;
        } else if (fabsf(best_c - nv.centre) > 60.0f) {
            /* a different pair: only follow it when several scans agree */
            if (fabsf(best_c - nv.cand_ref) < 35.0f) nv.cand_run++;
            else { nv.cand_ref = best_c; nv.cand_run = 1; }
            if (nv.cand_run >= 4) {
                nv_set_centre(best_c);
                nv_sync_lost();
            }
        } else {
            nv.cand_run = 0;
            if (nv.scan_good >= 3) nv_set_centre(nv.centre + (best_c - nv.centre) * 0.20f);
        }
    } else if (nv.scan_good > 0) {
        nv.scan_good--;
    }
    if (nv.scan_good == 0 && nv.tone_lock) {
        nv.tone_lock = 0;
        if (nv.sync) nv_sync_lost();
    }
    nv.centre_hz = (uint16_t)(nv.centre + 0.5f);
}

/* ---------------------------------------------------------------- main loop decode */
void Navtex_Task(void)
{
    if (!nv.active || nv.ring == 0) return;
    const float T = nv.spb;
    int n = 0;
    while (n < NV_CHUNK && nv.tail != nv.head) {
        const int16_t xi = nv.ring[nv.tail];
        nv.tail = (uint16_t)((nv.tail + 1u) % NV_RING_N);
        const float x = (float)xi;
        const float m = nv_tone_push(&nv.hi, x);
        const float l = nv_tone_push(&nv.lo, x);
        nv.mPk = (m > nv.mPk) ? m : nv.mPk * 0.9995f;
        nv.lPk = (l > nv.lPk) ? l : nv.lPk * 0.9995f;
        const float d = m / (nv.mPk + 1e-3f) - l / (nv.lPk + 1e-3f);
        nv.level = (m + l) * 0.001f + nv.level * 0.999f;
        /* bit clock PLL: a transition of the discriminator belongs on a bit boundary */
        if (nv.have_prev_d && ((nv.prev_d <= 0.0f && d > 0.0f) || (nv.prev_d >= 0.0f && d < 0.0f))) {
            float err = nv.ph;
            if (err > T * 0.5f) err -= T;
            nv.ph -= 0.25f * err;
            if (nv.ph < 0.0f) nv.ph += T;
            else if (nv.ph >= T) nv.ph -= T;
        }
        nv.prev_d = d;
        nv.have_prev_d = 1;
        const float prev_ph = nv.ph;
        nv.ph += 1.0f;
        if (nv.ph >= T) nv.ph -= T;
        if (prev_ph < T * 0.5f && nv.ph >= T * 0.5f) {
            /* mid-bit sample: the 1-bit tone filter window now holds the whole bit cell */
            nv_push_bit((d > 0.0f) ? 1u : 0u);
        }
        if ((n & 1) == 0) {
            nv.an[nv.an_n++] = x;
            if (nv.an_n >= NV_AN_N) {
                nv.an_n = 0;
                nv_scan_tone_pair();
            }
        }
        n++;
    }
}

/* ---------------------------------------------------------------- ISR tap */
void Navtex_AudioPush(const float* a, uint16_t n)
{
    if (!nv.active || a == 0 || nv.ring == 0) return;
    for (uint16_t i = 0; i < n; i++) {
        float v = a[i] * 8000.0f;
        if (v > 32767.0f) v = 32767.0f;
        else if (v < -32768.0f) v = -32768.0f;
        const uint16_t next = (uint16_t)((nv.head + 1u) % NV_RING_N);
        if (next == nv.tail) continue;              /* ring full: drop */
        nv.ring[nv.head] = (int16_t)v;
        nv.head = next;
    }
}

/* carve the working buffers out of the shared FT8 scratch buffer */
static uint8_t nv_alloc(void)
{
    uint32_t sz = 0;
    uint8_t* base = Ft8_ScratchBuffer(&sz);
    if (base == 0 || sz < (uint32_t)NV_MEM_BYTES) { nv.ring = 0; return 0; }
    uintptr_t p = ((uintptr_t)base + 3u) & ~(uintptr_t)3u;
    nv.ring = (int16_t*)p; p += NV_RING_N * 2u;
    nv.hi.re = (float*)p; p += NV_TF_MAX * 4u;
    nv.hi.im = (float*)p; p += NV_TF_MAX * 4u;
    nv.lo.re = (float*)p; p += NV_TF_MAX * 4u;
    nv.lo.im = (float*)p; p += NV_TF_MAX * 4u;
    nv.an = (float*)p; p += NV_AN_N * 4u;
    nv.bits = (uint8_t*)p; p += NV_BITS_N;
    nv.txt = (char*)p;
    return 1;
}

/* ---------------------------------------------------------------- lifecycle */
void Navtex_Start(void)
{
    nv.active = 0;
    if (!nv_alloc()) {
        nv.active = 0;
        return;
    }
    nv.head = nv.tail = 0;
    nv.an_n = 0;
    nv.tone_lock = 0;
    nv.sync = 0;
    nv.pol = 0;
    nv.q = 0;
    nv.cur_dx = 0;
    nv.figs = 0;
    nv.scan_good = 0;
    nv.cand_run = 0;
    nv.cand_ref = 1500.0f;
    nv.centre = 1500.0f;
    nv.centre_hz = 1500;
    nv.level = 0.0f;
    nv.spb = NV_FS / 100.0f;                        /* 120 samples per bit */
    nv.ph = 0.0f;
    nv.prev_d = 0.0f;
    nv.have_prev_d = 0;
    nv.nbits = 0;
    nv.scan_last = 0;
    nv.next_bit = 0;
    nv.q_valid = nv.q_total = 0;
    nv.chars = 0;
    nv.txt_total = 0;
    nv.txt[0] = 0;
    memset(nv.an, 0, (size_t)NV_AN_N * sizeof(float));
    memset(nv.bits, 0, (size_t)NV_BITS_N);
    nv_tone_begin(&nv.hi, NV_FS, nv.centre + 85.0f, (int)(nv.spb + 0.5f));
    nv_tone_begin(&nv.lo, NV_FS, nv.centre - 85.0f, (int)(nv.spb + 0.5f));
    nv.active = 1;
}

void Navtex_Stop(void)
{
    nv.active = 0;
    nv.sync = 0;
    nv.tone_lock = 0;
    nv.head = nv.tail = 0;
}

uint8_t Navtex_Active(void)
{
    return nv.active;
}

void Navtex_Clear(void)
{
    nv.chars = 0;
    nv.txt_total = 0;
    if (nv.txt != 0) nv.txt[0] = 0;
}

void Navtex_Status(navtex_status_t* st)
{
    if (st == 0) return;
    st->active = nv.active;
    st->locked = (uint8_t)((nv.tone_lock && nv.sync) ? 1u : 0u);
    st->polarity = nv.pol;
    st->centre_hz = nv.centre_hz;
    float lv = nv.level * 100.0f;
    if (lv < 0.0f) lv = 0.0f;
    if (lv > 100.0f) lv = 100.0f;
    st->level = (uint8_t)lv;
    st->chars = nv.chars;
}

size_t Navtex_GetText(char* out, size_t n)
{
    if (out == 0 || n == 0) return 0;
    if (nv.txt == 0) { out[0] = 0; return 0; }
    size_t total = nv.txt_total;
    if (total > NAVTEX_TEXT_MAX) total = NAVTEX_TEXT_MAX;
    if (total > n - 1) total = n - 1;
    for (size_t i = 0; i < total; i++) {
        out[i] = nv.txt[(nv.txt_total - total + i) % NAVTEX_TEXT_MAX];
    }
    out[total] = 0;
    return total;
}
