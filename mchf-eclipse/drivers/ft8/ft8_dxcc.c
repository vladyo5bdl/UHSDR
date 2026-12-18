/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* Country/flags/grid-distance helpers for the FT8 decoder page (see ft8_dxcc.h). */

#include <stdint.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#include "ft8_dxcc.h"
#include "Country.h"
#include "Flags.h"

const char* Ft8_CountryIso(const char* call)
{
    return countryIsoForCall(call);
}

const char* Ft8_CountryName(const char* iso)
{
    return (iso != 0) ? countryNameForIso(iso) : 0;
}

const uint16_t* Ft8_FlagForIso(const char* iso)
{
    return flagForIso(iso);
}

uint8_t Ft8_LocValid(const char* s)
{
    if (s == 0) return 0;
    size_t n = strlen(s);
    if (n != 4 && n != 6) return 0;
    for (int i = 0; i < 2; i++) {
        char c = (char)toupper((unsigned char)s[i]);
        if (c < 'A' || c > 'R') return 0;
    }
    for (int i = 2; i < 4; i++) {
        if (!isdigit((unsigned char)s[i])) return 0;
    }
    for (int i = 4; i < (int)n; i++) {
        char c = (char)tolower((unsigned char)s[i]);
        if (c < 'a' || c > 'x') return 0;
    }
    return 1;
}

void Ft8_LocNormalize(char* s)
{
    if (s == 0) return;
    for (int i = 0; s[i]; i++) {
        if (i < 2) s[i] = (char)toupper((unsigned char)s[i]);
        else if (i >= 4) s[i] = (char)tolower((unsigned char)s[i]);
    }
}

static uint8_t loc_to_latlon(const char* s, float* lat, float* lon)
{
    if (!Ft8_LocValid(s)) return 0;
    float lo = (float)(toupper((unsigned char)s[0]) - 'A') * 20.0f - 180.0f + (float)(s[2] - '0') * 2.0f;
    float la = (float)(toupper((unsigned char)s[1]) - 'A') * 10.0f - 90.0f + (float)(s[3] - '0') * 1.0f;
    if (strlen(s) == 6) {
        lo += (float)(tolower((unsigned char)s[4]) - 'a') * (5.0f / 60.0f) + 2.5f / 60.0f;
        la += (float)(tolower((unsigned char)s[5]) - 'a') * (2.5f / 60.0f) + 1.25f / 60.0f;
    } else {
        lo += 1.0f;
        la += 0.5f;
    }
    *lat = la;
    *lon = lo;
    return 1;
}

uint8_t Ft8_LocLatLon(const char* s, float* lat, float* lon)
{
    float la = 0.0f, lo = 0.0f;
    if (!loc_to_latlon(s, &la, &lo)) return 0;
    if (lat != 0) *lat = la;
    if (lon != 0) *lon = lo;
    return 1;
}

uint8_t Ft8_LocDistKm(const char* loc1, const char* loc2, uint16_t* km)
{
    float lat1, lon1, lat2, lon2;
    if (!loc_to_latlon(loc1, &lat1, &lon1)) return 0;
    if (!loc_to_latlon(loc2, &lat2, &lon2)) return 0;
    const float r = 0.017453293f;
    const float p1 = lat1 * r, p2 = lat2 * r, dl = (lon2 - lon1) * r;
    const float a = sinf((p2 - p1) / 2) * sinf((p2 - p1) / 2) +
                    cosf(p1) * cosf(p2) * sinf(dl / 2) * sinf(dl / 2);
    float d = 6371.0f * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
    if (d > 65535.0f) d = 65535.0f;
    if (km != 0) *km = (uint16_t)(d + 0.5f);
    return 1;
}

uint8_t Ft8_LocDistBearing(const char* loc1, const char* loc2, uint16_t* km, uint16_t* deg)
{
    float lat1, lon1, lat2, lon2;
    if (!loc_to_latlon(loc1, &lat1, &lon1)) return 0;
    if (!loc_to_latlon(loc2, &lat2, &lon2)) return 0;
    const float r = 0.017453293f;
    const float p1 = lat1 * r, p2 = lat2 * r, dl = (lon2 - lon1) * r;
    const float a = sinf((p2 - p1) / 2) * sinf((p2 - p1) / 2) +
                    cosf(p1) * cosf(p2) * sinf(dl / 2) * sinf(dl / 2);
    float d = 6371.0f * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
    if (d > 65535.0f) d = 65535.0f;
    if (km != 0) *km = (uint16_t)(d + 0.5f);
    if (deg != 0) {
        const float y = sinf(dl) * cosf(p2);
        const float x = cosf(p1) * sinf(p2) - sinf(p1) * cosf(p2) * cosf(dl);
        float b = atan2f(y, x) * 57.2957795f;
        if (b < 0.0f) b += 360.0f;
        *deg = (uint16_t)(b + 0.5f) % 360u;
    }
    return 1;
}
