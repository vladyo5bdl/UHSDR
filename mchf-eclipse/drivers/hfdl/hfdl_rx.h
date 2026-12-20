/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **   HFDL (High Frequency Data Link, ARINC 753) receiver for the mcHF modern UI.   **
 **   Receives aviation HFDL bursts on the 12 kHz USB audio tap (signal centred at **
 **   ~1440 Hz audio): 1800 Bd DPSK (BPSK/QPSK/8PSK), 300..1800 bps, convolutional **
 **   code K=7 rate 1/2 or 1/4, deinterleaver, Viterbi, CRC-16 FCS. Decodes the     **
 **   ground station squitter (SPDU: station id, UTC sync, frame index, frequency   **
 **   usage) and downlink MPDUs -> LPDUs -> HFNPDUs (performance/frequency data with **
 **   flight id, lat/lon, UTC time). DSP and protocol ported from dumphfdl          **
 **   (GPL-3.0) with liquid-dsp conventions; see hfdl_rx.c for details.             **
 ************************************************************************************/
#ifndef HFDL_RX_H_
#define HFDL_RX_H_

#include <stdint.h>
/* NOTE: no <stdbool.h> here (UHSDR defines its own bool) */

#define HFDL_AC_MAX 32           /* distinct aircraft kept (newest first); the page scrolls */

typedef struct {
    char     flight[8];         /* 6-char flight id + NUL */
    int32_t  lat_mdeg;          /* latitude  in 1/1000 deg (signed) */
    int32_t  lon_mdeg;          /* longitude in 1/1000 deg (signed) */
    uint8_t  hour, min, sec;    /* UTC time reported by the aircraft */
    uint8_t  ac_id;             /* HFDL aircraft id (per frequency) */
    uint8_t  gs_id;             /* ground station the frame was addressed to */
    uint8_t  icao_valid;
    uint32_t icao;              /* from a logon confirm, when seen */
    uint32_t seq;               /* recency counter */
} hfdl_ac_t;

typedef struct {
    uint8_t  valid;             /* at least one squitter decoded */
    uint8_t  gs_id;             /* source ground station id of the last squitter */
    uint8_t  utc_sync;
    uint8_t  change_note;
    uint8_t  version;
    uint8_t  rls;
    uint8_t  iso;
    uint8_t  min_priority;
    uint8_t  frame_offset;
    uint16_t frame_index;
    uint16_t systable_version;
    uint8_t  gs2_id, gs2_utc, gs3_id, gs3_utc;
    uint32_t gs1_freqs, gs2_freqs, gs3_freqs;
} hfdl_squitter_t;

typedef struct {
    uint8_t  active;
    uint8_t  state;             /* framer state (0 idle / 1 search / >=2 in frame) */
    uint8_t  last_m1;           /* M1 index of the last good frame (rate/slot info) */
    uint8_t  frames_ok;
    uint8_t  frames_bad;
    uint16_t lpdus_ok;
    uint16_t ac_updates;
    uint32_t last_ms;           /* ts.sysclock of the last decoded PDU (0 = none) */
    uint8_t  last_kind;         /* 1 = squitter, 2 = aircraft position */
    int16_t  level;             /* signal level estimate 0..100 */
} hfdl_status_t;

void Hfdl_Start(void);
void Hfdl_Stop(void);
void Hfdl_Clear(void);
uint8_t Hfdl_Active(void);
/* 12 kHz audio tap (audio ISR context) */
void Hfdl_AudioPush(const float* a, uint16_t n);
/* main loop: process buffered audio and decoded frames */
void Hfdl_Task(void);
void Hfdl_Status(hfdl_status_t* st);
void Hfdl_Squitter(hfdl_squitter_t* sq);
int  Hfdl_AircraftList(hfdl_ac_t* out, int max);   /* newest first */
int  Hfdl_AircraftPage(hfdl_ac_t* out, int max, int first); /* newest first, from rank `first` */
int  Hfdl_AircraftCount(void);

#endif /* HFDL_RX_H_ */
