/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   WSPR transmitter for the mcHF (modern landscape UI "WSPR TX" page).           **
 **   Encoder: callsign + 4-char locator + dBm -> 50 bits -> rate 1/2 K=32          **
 **   convolutional code (polys 0xF2D05351 / 0xE4613C47) -> bit-reversal            **
 **   interleaver -> 162 four-tone symbols combined with the WSPR sync vector       **
 **   (the same definitions WSJT-X wsprsim and RadioPulse Mini use).                **
 **   Modulator: 162 symbols x 8192 samples at 12 kHz = 110.592 s, tone spacing     **
 **   12000/8192 Hz, 1500 Hz audio centre, generated at the 48 kHz TX audio rate    **
 **   (phase continuous DDS with table interpolation) into the normal USB SSB TX    **
 **   chain. Slots start at even UTC minute + 1 s (software UTC clock).             **
 ************************************************************************************/
#ifndef WSPR_TX_H_
#define WSPR_TX_H_

#include <stdint.h>
/* NOTE: no <stdbool.h> here (UHSDR defines its own bool) */

#define WSPR_TX_TOTAL_MS      110592u     /* 162 * 8192 / 12 kHz */
#define WSPR_TX_CENTER_HZ     1500.0

/* TX state (wspr_tx_status_t.state) */
#define WSPR_TX_ST_IDLE       0u   /* disarmed */
#define WSPR_TX_ST_WAIT       1u   /* armed, waiting for the next even-minute slot */
#define WSPR_TX_ST_STARTING   2u   /* PTT requested, waiting for TX mode (silence) */
#define WSPR_TX_ST_TX         3u   /* transmitting the tones */
#define WSPR_TX_ST_ENDING     4u   /* last symbol sent, PTT release (silence) */

typedef struct {
    uint8_t  armed;        /* operator switched TX ON */
    uint8_t  state;        /* WSPR_TX_ST_* */
    uint8_t  valid;        /* current call/grid/dBm encodes */
    uint8_t  test;         /* current transmission is a one-off TX NOW frame */
    uint16_t tone_idx;     /* symbol being sent (0..161) while transmitting */
    uint32_t tx_ms;        /* elapsed ms of the current frame (0..110592; does not fit 16 bits) */
    uint32_t to_next_ms;   /* ms until the next slot start (0 when not waiting) */
} wspr_tx_status_t;

/* Encode a message into 162 channel symbols (0..3). call = standard type 1 callsign
   (prefix 1-2 chars + digit + 1-3 letter suffix), grid = 4-char Maidenhead (FN42...),
   dBm = 0..60. Returns 1 on success, 0 when the message is not encodable. */
uint8_t WsprTx_Encode(const char* call, const char* grid, uint8_t dBm, uint8_t* tones);

/* message used for the next transmission; validated/encoded when the slot starts */
void WsprTx_SetMessage(const char* call, const char* grid, uint8_t dBm);

/* arm / disarm the automatic transmission */
void WsprTx_SetArmed(uint8_t on);
/* transmission period in minutes: 10 (minutes 0,10,20,.. UTC - default) or 2 (every even minute);
   every slot still starts at +1 s after the minute and lasts 110.6 s */
void WsprTx_SetPeriod(uint8_t minutes);
uint8_t WsprTx_GetPeriod(void);
/* send one frame right now (test), independent of the slot timing (keeps armed state) */
void WsprTx_StartNow(void);
/* stop everything (disarm, release PTT) - page closed / operator abort */
void WsprTx_Abort(void);

/* main loop: slot scheduler (call every ~10 ms; throttled internally) */
void WsprTx_Tick(void);

/* audio TX path (called from TxProcessor_AudioBufferFill / radio management) */
uint8_t WsprTx_AudioActive(void);                 /* WSPR drives the TX audio buffer (tones or silence) */
uint8_t WsprTx_Holding(void);                     /* WSPR keeps the radio in TX mode */
void    WsprTx_FillAudio(float* buf, uint16_t n); /* ISR: fill n samples at 48 kHz */

void WsprTx_Status(wspr_tx_status_t* st);

#endif /* WSPR_TX_H_ */
