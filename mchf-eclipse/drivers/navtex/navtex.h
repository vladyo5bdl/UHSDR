/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   NAVTEX decoder for the mcHF modern UI ("NAVTEX" page): SITOR-B (FEC,          **
 **   CCIR 476 7-bit 4-of-7 code, 100 Bd, 170 Hz FSK shift), 12 kHz audio tap,      **
 **   automatic tone pair search, FEC with the two copies of every character.       **
 ************************************************************************************/
#ifndef NAVTEX_H_
#define NAVTEX_H_

#include <stdint.h>
/* NOTE: no <stdbool.h> here (UHSDR defines its own bool) */

#define NAVTEX_TEXT_MAX     480  /* size of the decoded text ring (last characters kept for the screen) */

typedef struct {
    uint8_t  active;
    uint8_t  locked;        /* tone pair found AND SITOR-B sync acquired */
    uint8_t  polarity;      /* 1 = mark is the lower audio tone (bits inverted) */
    uint16_t centre_hz;     /* detected tone centre (audio Hz) */
    uint8_t  level;         /* 0..100 relative signal level */
    uint32_t chars;         /* characters decoded since start / clear */
} navtex_status_t;

void Navtex_Start(void);
void Navtex_Stop(void);
uint8_t Navtex_Active(void);
void Navtex_Clear(void);

/* 12 kHz audio tap (audio ISR): converts the float buffer to the internal ring */
void Navtex_AudioPush(const float* a, uint16_t n);
/* main loop: decode the buffered audio and run the tone centre search */
void Navtex_Task(void);
void Navtex_Status(navtex_status_t* st);
/* last max-1 characters of decoded text, printable ASCII + '\n' */
size_t Navtex_GetText(char* out, size_t n);

#endif /* NAVTEX_H_ */
