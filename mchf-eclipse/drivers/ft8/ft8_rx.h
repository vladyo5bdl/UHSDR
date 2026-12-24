/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   FT8 receive decoder for the mcHF (modern landscape UI "FT8 DECODER" page).    **
 **   Decoder core ported from the RadioPulse Mini (resonik-ats-mini) Ft8Rx:        **
 **   ft8_lib (Karlis Goba, MIT) + a custom 1024 point real FFT at 6400 Hz.          **
 **   Slot timing needs NO synchronised clock: the slots run on the radio's own     **
 **   timer + an offset, empty slots move the window by 3 s (search) and decoded    **
 **   signals lock it and fine tune it from the stations' DT (see RadioPulse Mini   **
 **   Ft8Sync), so only the radio's internal 100 Hz clock is used.                   **
 **   Audio: 12 kHz float audio from the RX audio path -> linear resample to 6400   **
 **   Hz -> int8 ring (audio ISR) -> main loop pumps blocks, runs the FFT and the   **
 **   decode at the slot edge (time boxed so the next slot audio is not lost).       **
 ************************************************************************************/
#ifndef FT8_RX_H_
#define FT8_RX_H_

#include <stdint.h>
/* NOTE: no <stdbool.h> here (UHSDR defines its own bool; see ui_handheld.h) */

#define FT8_HIST_MAX        10      /* decoded messages kept for the list (newest first) */
#define FT8_MAX_BLOCKS_VAL  90      /* symbol blocks (0.16 s) collected per 15 s slot (14.4 s; FT8 msg is 12.64 s) */
#define FT4_MAX_BLOCKS_VAL  124     /* symbol blocks (0.048 s) needed: time_offset 19 + 105 msg symbols (5.95 s) */

typedef struct {
    char     text[36];
    char     call[12];
    char     grid[6];
    int8_t   snr;
    uint16_t freq;                  /* audio frequency of the lowest tone, Hz */
    float    dt;                    /* signal start relative to the window start, s */
    uint16_t slot;                  /* radio slot index (15 s units) */
} ft8_msg_t;

typedef struct {
    uint32_t slot;
    uint16_t ms_in_slot;            /* 0..14999 */
    int32_t  offset_ms;             /* slot clock correction (no-clock sync) */
    uint8_t  sync_state;            /* 0 = SEARCH, 1 = LOCKED */
    uint8_t  blocks;                /* waterfall blocks collected in this slot */
    uint8_t  max_blocks;
    uint16_t last_cand;             /* candidates found in the last decoded slot */
    uint8_t  last_decoded;          /* messages decoded in the last slot */
    uint16_t last_decode_ms;        /* time spent decoding the last slot */
    uint8_t  have_result;           /* a slot has been decoded since start */
    uint8_t  synced_audio;          /* 1 if 12 kHz audio has been received recently */
    int16_t  level;                 /* audio level (mean deviation, arbitrary units) */
    uint32_t audio_samples;         /* 6400 Hz samples produced by the resampler since start (diagnostic) */
} ft8_status_t;

/* Audio ISR path: 12 kHz float RX audio (tap in audio_driver.c, after the 12 kHz decimation
   filters/AGC). Resamples to 6400 Hz into the int8 ring. */
void Ft8Audio_Push(const float* src12k, int n);

/* decoder protocol (FT8 / FT4): 0 = FT8, 1 = FT4. Changing it while active restarts the
   receiver (clears the list and the slot sync). Ft8_RxSlotMs() = 15000 or 7500. */
void Ft8_RxSetProtocol(uint8_t ft4);
uint8_t Ft8_RxIsFt4(void);
uint16_t Ft8_RxSlotMs(void);

/* FT8/FT4 page lifecycle (main loop) */
void Ft8_RxStart(void);
void Ft8_RxStop(void);
/* restart slot capture/sync after a TX frame (RX audio was missing) keeping the decode list */
void Ft8_RxResync(void);
/* ms by which the software UTC clock should be shifted (fine sync learned from decoded
   signals); returns 0 when nothing is pending and clears the value */
int32_t Ft8_RxTakeClockFixMs(void);
uint8_t Ft8_RxActive(void);
void Ft8_RxTask(uint32_t now_ms);       /* call every main loop tick while active */
void Ft8_RxClear(void);                 /* clear decoded message list */
int  Ft8_RxHistory(ft8_msg_t* out, int max);   /* newest first; returns count */
int  Ft8_RxHistoryCount(void);
int  Ft8_RxHistoryAt(int idx, ft8_msg_t* out); /* idx 0 = newest; 1 on success */

void Ft8_RxStatus(ft8_status_t* st);
int  Ft8_RxBlocks(void);
uint32_t Ft8_RxWfSig(void);
/* shared scratch memory (the FT8/FT4 waterfall buffer, 37.5 KB) usable by other decoders
   (e.g. SSTV) while the FT8 decoder is not active; returns NULL/size 0 when FT8 is running */
uint8_t* Ft8_ScratchBuffer(uint32_t* size);
/* auxiliary shared scratch (FT4 work buffers, 4.6 KB) usable while FT8 is not active */
uint8_t* Ft8_AuxScratchBuffer(uint32_t* size);
/* One display row of the FT8 band waterfall (200..2800 Hz) from the current slot's blocks:
   dst[w] pixels, row 0 = top, rows-1 = bottom (newest). pal = 64 colour waterfall palette. */
void Ft8_RxRenderWfRow(uint16_t* dst, int w, int row, int rows, const uint16_t* pal);
/* v142: same row but colours relative to the slot noise floor (noise -> dark blue, signals
   bright); noise = Ft8_RxWfNoise() (-1 = no blocks yet -> black). Main-screen FT8 view. */
int  Ft8_RxWfNoise(void);
void Ft8_RxRenderWfRowRel(uint16_t* dst, int w, int row, int rows, const uint16_t* pal, int noise);
/* Mini spectrum trace of the current slot: dst[w] amplitude 0..255 per column (max over the
   last blocks_back blocks, 0 when nothing has been captured yet). */
void Ft8_RxSpectrum(uint8_t* dst, int w, int blocks_back);

#endif /* FT8_RX_H_ */
