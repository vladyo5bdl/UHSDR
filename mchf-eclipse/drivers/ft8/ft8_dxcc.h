/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* Country (DXCC -> ISO) lookup, 16x11 RGB565 flags and Maidenhead locator distance helpers for
   the FT8 decoder page. Data and tables adapted from the RadioPulse Mini (resonik-ats-mini):
   Country.h, Flags.h (flags generated from flagcdn.com), Locator.h. */
#ifndef FT8_DXCC_H_
#define FT8_DXCC_H_

#include <stdint.h>

/* ISO 3166-1 alpha-2 country code of a callsign (e.g. "YO5BDL" -> "RO"), 0 if unknown */
const char* Ft8_CountryIso(const char* call);
/* English country name for an ISO code, 0 if unknown */
const char* Ft8_CountryName(const char* iso);
/* 16x11 RGB565 flag bitmap for an ISO code (row major, 16 pixels per row), 0 if no flag */
const uint16_t* Ft8_FlagForIso(const char* iso);
#define FT8_FLAG_W 16
#define FT8_FLAG_H 11

/* Maidenhead locator helpers (4 or 6 characters, any letter case) */
uint8_t Ft8_LocValid(const char* s);
void    Ft8_LocNormalize(char* s);          /* AA00aa form (first two upper, last two lower) */
uint8_t Ft8_LocDistKm(const char* loc1, const char* loc2, uint16_t* km);
uint8_t Ft8_LocLatLon(const char* s, float* lat, float* lon);
uint8_t Ft8_LocDistBearing(const char* loc1, const char* loc2, uint16_t* km, uint16_t* deg);

#endif /* FT8_DXCC_H_ */
