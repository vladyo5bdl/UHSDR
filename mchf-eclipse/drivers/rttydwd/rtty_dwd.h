/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   RTTY weather decoder for the mcHF modern UI ("RTTY DWD" page): decodes the    **
 **   DWD weather broadcasts (50 Bd, 450 Hz shift, ITA2 without unshift-on-space)   **
 **   and ordinary amateur RTTY (45.45 Bd, 170 Hz shift, USOS). Ported from the     **
 **   RadioPulse Mini Digi::Rtty decoder (dual polarity tone filters, start bit     **
 **   framing, automatic tone centre search).                                       **
 ************************************************************************************/
#ifndef RTTY_DWD_H_
#define RTTY_DWD_H_

#include <stdint.h>
/* NOTE: no <stdbool.h> here (UHSDR defines its own bool) */

#define RTTY_DWD_TEXT_MAX   480  /* size of the decoded text ring (last characters kept for the screen) */
#define RTTY_DWD_MODE_DWD   0u   /* 50 Bd / 450 Hz shift, no unshift-on-space */
#define RTTY_DWD_MODE_RTTY  1u   /* 45.45 Bd / 170 Hz shift, USOS */

typedef struct {
    uint8_t  active;
    uint8_t  locked;        /* tone pair found in the audio */
    uint8_t  mode;          /* RTTY_DWD_MODE_* */
    uint8_t  reversed;      /* decoding the inverted polarity (LSB / reversed) */
    uint16_t centre_hz;     /* detected tone centre (audio Hz) */
    uint8_t  level;         /* 0..100 relative signal level */
    uint32_t chars;         /* characters decoded since start / clear */
} rtty_dwd_status_t;

void RttyDwd_Start(uint8_t mode);
void RttyDwd_Stop(void);
uint8_t RttyDwd_Active(void);
void RttyDwd_SetMode(uint8_t mode);
void RttyDwd_Clear(void);

/* 12 kHz audio tap (audio ISR): converts the float buffer to the internal ring */
void RttyDwd_AudioPush(const float* a, uint16_t n);
/* main loop: decode the buffered audio and run the tone centre search */
void RttyDwd_Task(void);
void RttyDwd_Status(rtty_dwd_status_t* st);
/* last max-1 characters of decoded text, printable ASCII + '\n' */
size_t RttyDwd_GetText(char* out, size_t n);

#endif /* RTTY_DWD_H_ */
