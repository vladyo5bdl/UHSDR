/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   WSPR receiver for the mcHF (modern landscape UI "WSPR RX" page).               **
 **   Port of the RadioPulse Mini (resonik-ats-mini) WsprRx core to the mcHF:        **
 **   12 kHz audio is mixed to a 1500 Hz complex baseband, decimated in three FIR    **
 **   stages to 187.5 Hz (128 samples = one 0.6827 s symbol; 0.7324 Hz FFT bins),    **
 **   stored as packed 6-bit I/Q for 113 s (fits in the shared FT8 scratch buffer)   **
 **   and searched for the 4 WSPR tones with the 162-bit sync vector, demodulated    **
 **   and decoded with the Fano sequential decoder (K=32, rate 1/2). The result is   **
 **   call, grid, dBm, SNR, audio frequency and time offset of each station heard.   **
 **   The transmission starts 1 s after an even UTC minute and lasts 110.6 s; the    **
 **   software UTC clock (UiSwClock) starts the capture 1.065 s BEFORE the even      **
 **   minute and stores 115.3 s, so the timing search covers a clock that is about   **
 **   +-2.4 s off real UTC. Decoding runs after the slot (time-sliced in the main    **
 **   loop, no UI/clock freeze).                                                     **
 ************************************************************************************/
#ifndef WSPR_RX_H_
#define WSPR_RX_H_

#include <stdint.h>
/* NOTE: no <stdbool.h> here (UHSDR defines its own bool; see ui_handheld.h) */

typedef struct {
    char     call[12];
    char     grid[6];
    uint8_t  power_dbm;     /* reported power (dBm) */
    int8_t   snr;           /* dB in 2500 Hz (estimated) */
    int16_t  dt_ms;         /* signal start relative to the nominal UTC start (even min + 1.0 s) */
    uint16_t audio_hz;      /* centre of the four tones (Hz) */
    uint8_t  hits;          /* sync bits matched (of 162) */
    uint8_t  slot_hour;     /* UTC hour of the slot in which the station was heard */
    uint8_t  slot_min;      /* UTC even minute of that slot */
} wspr_rx_msg_t;

typedef struct {
    uint8_t  state;         /* 0 waiting next slot, 1 capturing, 2 decoding */
    uint8_t  capture_pct;   /* 0..100 while capturing */
    uint8_t  audio_ok;      /* 12 kHz audio received in the last 2 s */
    uint8_t  have_result;   /* the last slot has been decoded */
    uint8_t  count;         /* messages decoded in the last slot */
    uint8_t  last_cand;     /* frequency candidates tried in the last slot */
    uint16_t last_score;    /* top sync score (0..1000, diagnostic) */
    uint32_t slot_min;      /* UTC minute (0..59) of the last capture start */
} wspr_rx_status_t;

/* Audio ISR path: 12 kHz float RX audio (same tap as FT8 / SSTV) */
void WsprRxAudio_Push(const float* src12k, int n);

/* page lifecycle / main loop */
void WsprRxStart(void);
void WsprRxStop(void);
uint8_t WsprRxActive(void);
void WsprRxTask(void);              /* call from the UI tick: slot trigger, capture watch, decode */

int  WsprRxHistory(wspr_rx_msg_t* out, int max);   /* messages of the last decoded slot */
/* cumulative log of all decoded stations since start / clear, newest first */
#define WSPR_RX_LOG_MAX 32
int  WsprRxLog(wspr_rx_msg_t* out, int max);
int  WsprRxLogGet(int idx, wspr_rx_msg_t* msg);     /* idx 0 = newest; 1 on success */
int  WsprRxLogCount(void);
void WsprRxClearLog(void);
void WsprRxStatus(wspr_rx_status_t* st);
/* ms by which the software UTC clock should be shifted (from the DT of the decoded stations,
   same idea as the FT8 clock fine-sync); 0 when nothing is pending, clears the value */
int32_t WsprRxTakeClockFixMs(void);

#endif /* WSPR_RX_H_ */
