/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* HFDL ground station / channel table (default system table, v52) - see hfdl_systable.c */
#ifndef HFDL_SYSTABLE_H_
#define HFDL_SYSTABLE_H_
#include <stdint.h>

typedef struct {
    uint8_t     id;
    const char* name;
    uint16_t    freq_off;       /* offset in the station frequency array */
    uint8_t     freq_cnt;
} hfdl_station_t;

const char* Hfdl_StationName(uint8_t id);
const char* Hfdl_StationNameByIndex(int idx);
uint8_t     Hfdl_StationIdByIndex(int idx);
int         Hfdl_StationIndex(uint8_t id);
uint32_t    Hfdl_StationFreq(uint8_t id, int freq_id);
int         Hfdl_StationCount(void);
int         Hfdl_ChannelCount(void);
uint32_t    Hfdl_ChannelFreq(int idx);
const char* Hfdl_ChannelStationName(int idx);   /* first ground station using this channel, 0 if none */
int         Hfdl_ChannelStationCount(int idx);  /* how many ground stations share this channel */
/* approximate ground station coordinates (degrees, 0 if unknown) for the map view */
int         Hfdl_StationLatLon(uint8_t id, float* lat, float* lon);

#endif /* HFDL_SYSTABLE_H_ */
