/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   WSPR transmitter for the mcHF - see wspr_tx.h.                                 **
 **   Message encoding follows the published WSPR specification (K1JT) and the       **
 **   WSJT-X wsprsim.c / WSPRcode.f90 reference plus the F8CHK packing used by the   **
 **   widely deployed Raspberry Pi WSPR transmitter; the sync vector is the same     **
 **   162-bit vector used by wsprsim / RadioPulse Mini WsprRx.h.                     **
 ************************************************************************************/
#include <string.h>
#include <stdio.h>

#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_swclock.h"
#include "dds_table.h"
#include "wspr_tx.h"

/* ---------------------------------------------------------------- constants */
#define WSPR_NSYM            162u
#define WSPR_SYM_SAMPLES_48K 32768u        /* 8192 samples at 12 kHz = 0.682667 s; x4 at 48 kHz */
#define WSPR_TOTAL_SAMPLES   (WSPR_NSYM * WSPR_SYM_SAMPLES_48K)   /* 5308416 = 110.592 s at 48 kHz */
#define WSPR_TONE_SPACING    (12000.0 / 8192.0)                   /* 1.46484375 Hz */
#define WSPR_START_MS        1000u        /* tones start 1 s after the even UTC minute */
#define WSPR_ARM_WINDOW_MS   700u         /* request PTT up to this long before the slot start */
#define WSPR_TEST_LEAD_MS    500u         /* TX NOW: PTT lead before the first symbol */

/* WSPR sync vector, MSB first (21 bytes; the last six bits are padding) */
static const uint8_t wspr_sync_bytes[21] = {
    0xC0, 0x8E, 0x25, 0xE0, 0x25, 0x02, 0xCD, 0x1A,
    0x1A, 0xA9, 0x2C, 0x6A, 0x20, 0x93, 0xB3, 0x47,
    0x05, 0x30, 0x1A, 0xC6, 0x00
};

/* ---------------------------------------------------------------- encoder */

static uint32_t wspr_parity32(uint32_t v)
{
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1u;
}

static uint32_t wspr_bitrev8(uint32_t k)
{
    uint32_t j = 0;
    for (int i = 0; i < 8; i++) j = (j << 1) | ((k >> i) & 1u);
    return j;
}

static uint32_t wspr_call_char(char c)
{
    if (c >= '0' && c <= '9') return (uint32_t)(c - '0');
    if (c == ' ') return 36u;
    return (uint32_t)(c - 'A') + 10u;
}

static char wspr_upcase(char c)
{
    if (c >= 'a' && c <= 'z') return (char)(c - 'a' + 'A');
    return c;
}

/* normalise the call to the 6-character WSPR type 1 form; returns 0 when it cannot be
   represented (prefix > 2 chars, no digit in the 3rd position after the shift, ...) */
static uint8_t wspr_check_call(const char* in, char c6[6])
{
    char call[8];
    int len = 0;
    if (in == 0) return 0;
    for (; in[len] != 0; len++) {
        if (len >= 7) return 0;
        call[len] = wspr_upcase(in[len]);
    }
    if (len < 3 || len > 6) return 0;
    for (int i = 0; i < 6; i++) c6[i] = ' ';
    if (call[2] >= '0' && call[2] <= '9') {
        for (int i = 0; i < len; i++) c6[i] = call[i];
    } else if (len <= 5 && call[1] >= '0' && call[1] <= '9') {
        /* second character is the digit ("F8CHK"): the WSPR form has a leading space */
        for (int i = 0; i < len; i++) c6[i + 1] = call[i];
    } else {
        return 0;
    }
    /* prefix chars 0..1: digit/letter/space (not both space); 2: digit; 3..5: letter/space */
    if (c6[2] < '0' || c6[2] > '9') return 0;
    for (int i = 0; i < 2; i++) {
        const char c = c6[i];
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ')) return 0;
    }
    if (c6[0] == ' ' && c6[1] == ' ') return 0;
    if (c6[3] < 'A' || c6[3] > 'Z') return 0;
    for (int i = 3; i < 6; i++) {
        const char c = c6[i];
        if (!((c >= 'A' && c <= 'Z') || c == ' ')) return 0;
    }
    return 1;
}

static uint8_t wspr_check_grid(const char* in, char g4[4])
{
    if (in == 0) return 0;
    for (int i = 0; i < 4; i++) {
        const char c = wspr_upcase(in[i]);
        if (c == 0) return 0;
        g4[i] = c;
    }
    if (g4[0] < 'A' || g4[0] > 'R') return 0;
    if (g4[1] < 'A' || g4[1] > 'R') return 0;
    if (g4[2] < '0' || g4[2] > '9') return 0;
    if (g4[3] < '0' || g4[3] > '9') return 0;
    return 1;
}

uint8_t WsprTx_Encode(const char* call, const char* grid, uint8_t dBm, uint8_t* tones)
{
    char c6[6], g4[4];
    if (tones == 0) return 0;
    if (dBm > 60) return 0;
    if (!wspr_check_call(call, c6)) return 0;
    if (!wspr_check_grid(grid, g4)) return 0;

    /* 28-bit callsign */
    uint32_t n = wspr_call_char(c6[0]);
    n = n * 36u + wspr_call_char(c6[1]);
    n = n * 10u + (uint32_t)(c6[2] - '0');
    n = n * 27u + (uint32_t)(c6[3] == ' ' ? 26 : c6[3] - 'A');
    n = n * 27u + (uint32_t)(c6[4] == ' ' ? 26 : c6[4] - 'A');
    n = n * 27u + (uint32_t)(c6[5] == ' ' ? 26 : c6[5] - 'A');

    /* 22 bits: 15-bit locator + 7-bit power (+64 offset) */
    uint32_t m = (uint32_t)(179 - 10 * (g4[0] - 'A') - (g4[2] - '0')) * 180u
               + (uint32_t)(10 * (g4[1] - 'A') + (g4[3] - '0'));
    m = m * 128u + (uint32_t)dBm + 64u;

    /* 50 bits packed MSB first: n (28 bits) then m (22 bits); the remaining 31 bits are zero tail */
    uint8_t d[7];
    d[0] = (uint8_t)(n >> 20);
    d[1] = (uint8_t)(n >> 12);
    d[2] = (uint8_t)(n >> 4);
    d[3] = (uint8_t)(((n & 0x0Fu) << 4) | ((m >> 18) & 0x0Fu));
    d[4] = (uint8_t)(m >> 10);
    d[5] = (uint8_t)(m >> 2);
    d[6] = (uint8_t)((m & 0x03u) << 6);

    /* rate 1/2, K=32 convolutional code: 81 input bits (50 + 31 tail zeros) -> 162 coded bits */
    uint8_t sym[WSPR_NSYM];
    uint32_t reg = 0;
    int l = 0;
    for (int bit = 0; bit < 81; bit++) {
        const uint8_t b = (bit < 56) ? (uint8_t)((d[bit >> 3] >> (7 - (bit & 7))) & 1u) : 0u;
        reg = (reg << 1) | (uint32_t)b;
        sym[l++] = (uint8_t)wspr_parity32(reg & 0xF2D05351u);
        sym[l++] = (uint8_t)wspr_parity32(reg & 0xE4613C47u);
    }

    /* bit-reversal interleaver over the indices 0..161 */
    uint8_t inter[WSPR_NSYM];
    int p = 0;
    for (uint32_t k = 0; k < 256u && p < (int)WSPR_NSYM; k++) {
        const uint32_t j = wspr_bitrev8(k);
        if (j < WSPR_NSYM) inter[j] = sym[p++];
    }

    /* 4-FSK channel symbols: tone = 2 * coded bit + sync bit */
    for (int i = 0; i < (int)WSPR_NSYM; i++) {
        const uint8_t sb = (uint8_t)((wspr_sync_bytes[i >> 3] >> (7 - (i & 7))) & 1u);
        tones[i] = (uint8_t)(2u * inter[i] + sb);
    }
    return 1;
}

/* ---------------------------------------------------------------- radio state */

static volatile uint8_t  w_state = WSPR_TX_ST_IDLE;
static uint8_t           w_armed;
static uint8_t           w_tx_is_test;
static uint8_t           w_msg_ok;
static char              w_call[12];
static char              w_grid[8];
static uint8_t           w_dbm;
static volatile uint8_t  w_tones[WSPR_NSYM];
static uint32_t          w_steps[4];

/* ISR-owned / shared */
static volatile int32_t  w_pos;          /* sample position in the 48 kHz frame (negative = lead-in silence) */
static volatile uint8_t  w_finished;
static uint8_t           w_sym;
static uint32_t          w_step;
static uint32_t          w_acc;

/* main loop bookkeeping */
static uint32_t          w_last_tick;
static uint32_t          w_req_sys;      /* ts.sysclock when TX was requested */
static uint32_t          w_tx_start_sys; /* ts.sysclock when tones started */
static uint8_t           w_period_min = 10; /* minutes between transmissions (10 or 2) */

void WsprTx_SetPeriod(uint8_t minutes)
{
    if (minutes != 2u && minutes != 10u) minutes = 10u;
    w_period_min = minutes;
}

uint8_t WsprTx_GetPeriod(void)
{
    return w_period_min;
}

static uint32_t wspr_tone_step(double freq_hz)
{
    /* 32-bit phase accumulator, top 10 bits index the 1024-entry sine table */
    double s = freq_hz * (double)DDS_TBL_SIZE * 4194304.0 / 48000.0;
    if (s < 0.0) s = 0.0;
    return (uint32_t)(s + 0.5);
}

static void wspr_compute_steps(void)
{
    for (int k = 0; k < 4; k++) {
        const double f = WSPR_TX_CENTER_HZ + ((double)k - 1.5) * WSPR_TONE_SPACING;
        w_steps[k] = wspr_tone_step(f);
    }
}

static uint8_t wspr_prepare_frame(void)
{
    uint8_t tmp[WSPR_NSYM];
    if (!WsprTx_Encode(w_call, w_grid, w_dbm, tmp)) return 0;
    for (int i = 0; i < (int)WSPR_NSYM; i++) w_tones[i] = tmp[i];
    wspr_compute_steps();
    w_pos = 0;
    w_finished = 0;
    w_sym = 0xFF;
    w_acc = 0;
    return 1;
}

void WsprTx_SetMessage(const char* call, const char* grid, uint8_t dBm)
{
    snprintf(w_call, sizeof(w_call), "%s", (call != 0) ? call : "");
    snprintf(w_grid, sizeof(w_grid), "%s", (grid != 0) ? grid : "");
    w_dbm = dBm;
    uint8_t tmp[WSPR_NSYM];
    w_msg_ok = WsprTx_Encode(w_call, w_grid, w_dbm, tmp);
}

/* request TX release, keep the TX path silent until the radio is back in RX */
static void wspr_release_tx(void)
{
    w_state = WSPR_TX_ST_ENDING;
    RadioManagement_Request_TxOff();
}

void WsprTx_SetArmed(uint8_t on)
{
    if (on) {
        w_armed = 1;
        if (w_state == WSPR_TX_ST_IDLE) w_state = WSPR_TX_ST_WAIT;
        return;
    }
    w_armed = 0;
    if (w_state == WSPR_TX_ST_STARTING || w_state == WSPR_TX_ST_TX) {
        wspr_release_tx();
    } else if (w_state == WSPR_TX_ST_WAIT) {
        w_state = WSPR_TX_ST_IDLE;
    }
}

void WsprTx_Abort(void)
{
    WsprTx_SetArmed(0);
}

void WsprTx_StartNow(void)
{
    if (w_state != WSPR_TX_ST_IDLE && w_state != WSPR_TX_ST_WAIT) return;
    if (ts.txrx_mode != TRX_MODE_RX || ts.tune) return;
    if (RadioManagement_IsTxDisabled()) return;
    if (!wspr_prepare_frame()) return;
    w_tx_is_test = 1;
    w_req_sys = ts.sysclock;
    RadioManagement_Request_TxOn();
    w_state = WSPR_TX_ST_STARTING;
}

uint8_t WsprTx_AudioActive(void)
{
    const uint8_t s = w_state;
    return (uint8_t)(s == WSPR_TX_ST_STARTING || s == WSPR_TX_ST_TX || s == WSPR_TX_ST_ENDING);
}

uint8_t WsprTx_Holding(void)
{
    const uint8_t s = w_state;
    return (uint8_t)(s == WSPR_TX_ST_STARTING || s == WSPR_TX_ST_TX);
}

/* ISR context: fill n samples at 48 kHz */
void WsprTx_FillAudio(float* buf, uint16_t n)
{
    if (w_state != WSPR_TX_ST_TX) {
        for (uint16_t i = 0; i < n; i++) buf[i] = 0.0f;
        return;
    }
    for (uint16_t i = 0; i < n; i++) {
        if (w_finished) { buf[i] = 0.0f; continue; }
        const int32_t p = w_pos;
        if (p < 0) {
            w_pos = p + 1;
            buf[i] = 0.0f;
            continue;
        }
        if (p >= (int32_t)WSPR_TOTAL_SAMPLES) {
            w_finished = 1;
            buf[i] = 0.0f;
            continue;
        }
        const uint32_t s = (uint32_t)p >> 15;
        if (s != (uint32_t)w_sym) {
            w_sym = (uint8_t)s;
            w_step = w_steps[w_tones[s] & 3u];
        }
        w_acc += w_step;
        const uint32_t idx = (w_acc >> 22) & (DDS_TBL_SIZE - 1u);
        const uint32_t frac = (w_acc >> 14) & 0xFFu;
        const int32_t a = DDS_TABLE[idx];
        const int32_t b = DDS_TABLE[(idx + 1u) & (DDS_TBL_SIZE - 1u)];
        buf[i] = (float)(a + (((b - a) * (int32_t)frac) >> 8));
        w_pos = p + 1;
    }
}

/* ---------------------------------------------------------------- scheduler (main loop) */

void WsprTx_Tick(void)
{
    if ((uint32_t)(ts.sysclock - w_last_tick) < 1u) return;   /* 10 ms steps */
    w_last_tick = ts.sysclock;

    if (w_state == WSPR_TX_ST_IDLE || w_state == WSPR_TX_ST_WAIT) {
        if (!w_armed) { w_state = WSPR_TX_ST_IDLE; return; }
        w_state = WSPR_TX_ST_WAIT;
        uint8_t hour = 0, minute = 0, second = 0;
        UiSwClock_GetUtc(0, 0, 0, &hour, &minute, &second);
        (void)hour;
        const uint32_t ms = (uint32_t)second * 1000u + UiSwClock_GetMsFrac();
        if ((minute % w_period_min) != 0u) return;             /* slot minutes: 0,10,.. or every even minute */
        if (ms + WSPR_ARM_WINDOW_MS < WSPR_START_MS) return;   /* not yet (slot window ~0.3..1.0 s) */
        if (ms >= WSPR_START_MS) return;                       /* too late for this slot */
        if (ts.txrx_mode != TRX_MODE_RX || ts.tune) return;
        if (ts.dmod_mode != DEMOD_USB) return;                 /* WSPR is transmitted in USB */
        if (RadioManagement_IsTxDisabled()) return;
        if (!wspr_prepare_frame()) return;
        w_tx_is_test = 0;
        w_req_sys = ts.sysclock;
        RadioManagement_Request_TxOn();
        w_state = WSPR_TX_ST_STARTING;
        return;
    }

    if (w_state == WSPR_TX_ST_STARTING) {
        if (!w_tx_is_test && !w_armed) { wspr_release_tx(); return; }
        if (ts.txrx_mode == TRX_MODE_TX) {
            int32_t rem_ms;
            if (w_tx_is_test) {
                const uint32_t el = (uint32_t)(ts.sysclock - w_req_sys) * 10u;
                rem_ms = (int32_t)WSPR_TEST_LEAD_MS - (int32_t)el;
            } else {
                uint8_t hour = 0, minute = 0, second = 0;
                UiSwClock_GetUtc(0, 0, 0, &hour, &minute, &second);
                (void)hour;
                const uint32_t ms = (uint32_t)second * 1000u + UiSwClock_GetMsFrac();
                if ((minute % w_period_min) != 0u || ms > 3000u) {   /* slot missed: release and wait */
                    wspr_release_tx();
                    return;
                }
                rem_ms = (int32_t)WSPR_START_MS - (int32_t)ms;
            }
            if (rem_ms < 0) rem_ms = 0;
            if (rem_ms > 1500) rem_ms = 1500;
            w_pos = -(rem_ms * 48);                            /* lead-in silence at 48 kHz */
            w_finished = 0;
            w_sym = 0xFF;
            w_acc = 0;
            w_tx_start_sys = ts.sysclock;
            w_state = WSPR_TX_ST_TX;
            return;
        }
        if ((uint32_t)(ts.sysclock - w_req_sys) > 300u) {      /* PTT never came up */
            w_tx_is_test = 0;
            w_state = w_armed ? WSPR_TX_ST_WAIT : WSPR_TX_ST_IDLE;
        }
        return;
    }

    if (w_state == WSPR_TX_ST_TX) {
        if (!w_tx_is_test && !w_armed) { wspr_release_tx(); return; }
        if (ts.txrx_mode != TRX_MODE_TX) {                     /* radio dropped out of TX (SWR trip, ...) */
            w_tx_is_test = 0;
            w_state = w_armed ? WSPR_TX_ST_WAIT : WSPR_TX_ST_IDLE;
            return;
        }
        if (w_finished || (uint32_t)(ts.sysclock - w_tx_start_sys) > 12200u) {
            w_tx_is_test = 0;
            wspr_release_tx();
        }
        return;
    }

    if (w_state == WSPR_TX_ST_ENDING) {
        if (ts.txrx_mode != TRX_MODE_TX) {
            w_state = w_armed ? WSPR_TX_ST_WAIT : WSPR_TX_ST_IDLE;
        } else if ((uint32_t)(ts.sysclock - w_tx_start_sys) > 13000u) {
            /* safety: never leave the radio hanging in TX */
            RadioManagement_Request_TxOff();
        }
        return;
    }
}

void WsprTx_Status(wspr_tx_status_t* st)
{
    if (st == 0) return;
    st->armed = w_armed;
    st->state = w_state;
    st->valid = w_msg_ok;
    st->test = w_tx_is_test;
    st->tone_idx = 0;
    st->tx_ms = 0;
    const int32_t p = w_pos;
    if (p > 0) {
        const uint32_t up = (uint32_t)p;
        uint32_t tone = up >> 15;
        if (tone >= WSPR_NSYM) tone = WSPR_NSYM - 1u;
        st->tone_idx = (uint16_t)tone;
        uint32_t t = up / 48u;
        if (t > WSPR_TX_TOTAL_MS) t = WSPR_TX_TOTAL_MS;
        st->tx_ms = t;
    }
    st->to_next_ms = 0;
    if (w_state == WSPR_TX_ST_WAIT && w_armed) {
        uint8_t hour = 0, minute = 0, second = 0;
        UiSwClock_GetUtc(0, 0, 0, &hour, &minute, &second);
        (void)hour;
        const uint32_t in_hour = (uint32_t)minute * 60000u + (uint32_t)second * 1000u + UiSwClock_GetMsFrac();
        const uint32_t period_ms = (uint32_t)w_period_min * 60000u;
        const uint32_t k = in_hour / period_ms;
        const uint32_t slot = k * period_ms + WSPR_START_MS;
        st->to_next_ms = (in_hour < slot) ? (slot - in_hour)
                                          : ((k + 1u) * period_ms + WSPR_START_MS - in_hour);
    }
}
