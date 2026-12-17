/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   SSTV receive decoder for the mcHF (modern landscape UI "SSTV DECODER" page).  **
 **   Port of the RadioPulse Mini (resonik-ats-mini) Digi::Sstv decoder to plain C:  **
 **   Martin M1/M2, Scottie S1/S2/DX, Robot 36, PD120.                               **
 **   Audio: 12 kHz floats from the RX audio path decimated to 6 kHz (like the       **
 **   original) into a small ring; the main loop task converts the tone frequency    **
 **   sample by sample (1900 Hz mix + 15-tap low-pass + phase difference) into a     **
 **   1.36 s frequency ring, finds the VIS header (or follows a manually selected     **
 **   mode's 1200 Hz line sync) and decodes each line into RGB565 pixels. Lines are  **
 **   handed to the UI immediately (no image buffer in RAM): the UI draws them into  **
 **   the LCD picture area. The working buffers (28 KB) live in the shared FT8       **
 **   scratch buffer (ft8_mag, 37.5 KB) while the FT8 decoder is not running.        **
 **   No synchronised clock is needed: SSTV syncs itself on the 1200 Hz pulse of     **
 **   every line.                                                                    **
 ************************************************************************************/
#ifndef SSTV_RX_H_
#define SSTV_RX_H_

#include <stdint.h>
/* NOTE: no <stdbool.h> here (UHSDR defines its own bool; see ui_handheld.h) */

typedef struct {
    uint8_t  state;        /* 0 hunting (leader/VIS or manual line sync), 2 receiving, 3 reading VIS bits */
    int8_t   manual;       /* -1 = AUTO (VIS), else mode index */
    uint8_t  mode;         /* current/last picture mode index, 0xFF = none */
    uint8_t  audio_ok;     /* 12 kHz audio received in the last 2 s */
    uint16_t line;         /* lines decoded so far in the current picture */
    uint16_t total;        /* lines of the current picture (0 = unknown) */
    uint32_t lines_done;   /* increments with every decoded line (for change detection) */
} sstv_status_t;

/* Audio ISR path: 12 kHz float RX audio, decimated /2 into the ring */
void SstvAudio_Push(const float* src12k, int n);

void Sstv_RxStart(void);
void Sstv_RxStop(void);
uint8_t Sstv_RxActive(void);
void Sstv_RxTask(void);            /* main loop: pump the audio ring through the decoder */
void Sstv_SetMode(int idx);        /* -1 = AUTO (VIS), 0..Sstv_ModeCount()-1 = manual */
int  Sstv_ModeCount(void);
const char* Sstv_ModeName(int idx);
void Sstv_RxStatus(sstv_status_t* st);

/* UI hooks implemented in ui_handheld.c */
void Sstv_UiPictureStart(void);                                   /* clear the picture area */
void Sstv_UiLine(int line, int total, const uint16_t* px, int w); /* one decoded RGB565 row */

#endif /* SSTV_RX_H_ */
