/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/* Software UTC clock for the handheld mode / QSO logger - see ui_swclock.h */

#include "uhsdr_board.h"
#include "ui_swclock.h"
#include "uhsdr_rtc.h"

static bool     swclock_inited;
static uint32_t swclock_base_sys;       /* ts.sysclock at the moment the clock was (re)based */
static uint32_t swclock_base_secs;      /* seconds since 2000-01-01 00:00 UTC at that moment */

static bool swclock_leap(uint16_t year)
{
    /* 2000..2099: every 4th year is a leap year */
    return (year % 4u) == 0u;
}

static uint8_t swclock_dim(uint16_t year, uint8_t month)
{
    static const uint8_t dm[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    uint8_t d = dm[(month - 1u) % 12u];
    if (month == 2u && swclock_leap(year)) d = 29;
    return d;
}

static void swclock_set_full(uint16_t year, uint8_t month, uint8_t day,
                             uint8_t hour, uint8_t minute, uint8_t second)
{
    if (year < 2000u) year = 2000u;
    if (year > 2099u) year = 2099u;
    if (month < 1u) month = 1u;
    if (month > 12u) month = 12u;
    if (day < 1u) day = 1u;
    {
        uint8_t dm = swclock_dim(year, month);
        if (day > dm) day = dm;
    }
    if (hour > 23u) hour = 23u;
    if (minute > 59u) minute = 59u;
    if (second > 59u) second = 59u;

    ts.sw_year  = (uint8_t)(year - 2000u);
    ts.sw_month = month;
    ts.sw_day   = day;
    ts.sw_hour  = hour;
    ts.sw_min   = minute;

    uint32_t days = 0;
    for (uint16_t y = 2000u; y < year; y++) {
        days += swclock_leap(y) ? 366u : 365u;
    }
    for (uint8_t m = 1u; m < month; m++) {
        days += swclock_dim(year, m);
    }
    days += (uint32_t)(day - 1u);

    swclock_base_secs = days * 86400u + (uint32_t)hour * 3600u + (uint32_t)minute * 60u + (uint32_t)second;
    swclock_base_sys  = ts.sysclock;
    swclock_inited = true;
}

/* first use: if the radio has a hardware RTC (LSE crystal + backup battery, started once) the
   calendar runs from VBAT while the radio is powered off - continue from it; otherwise start
   from the last time saved in the configuration (power-off time, seconds = 0) */
static void swclock_init(void)
{
    uint16_t y;
    uint8_t mo, d, h, mi, s;
    if (Rtc_GetDateTime(&y, &mo, &d, &h, &mi, &s)) {
        swclock_set_full(y, mo, d, h, mi, s);
        return;
    }
    swclock_set_full((uint16_t)(2000u + ts.sw_year), ts.sw_month, ts.sw_day, ts.sw_hour, ts.sw_min, 0u);
}

void UiSwClock_SetUtcFull(uint16_t year, uint8_t month, uint8_t day,
                          uint8_t hour, uint8_t minute, uint8_t second)
{
    if (second > 59u) second = 59u;
    swclock_set_full(year, month, day, hour, minute, second);
    /* keep the hardware RTC (the clock that survives power off) on the same UTC time/date */
    Rtc_SetDateTime((uint16_t)(2000u + ts.sw_year), ts.sw_month, ts.sw_day, ts.sw_hour, ts.sw_min, second);
}

/* copy the running software clock into the hardware RTC (called when the configuration is
   saved, i.e. at power off, so the RTC carries the accurate/FT8-corrected time across off time) */
void UiSwClock_SyncRtc(void)
{
    uint16_t y;
    uint8_t mo, d, h, mi, s;
    UiSwClock_GetUtc(&y, &mo, &d, &h, &mi, &s);
    Rtc_SetDateTime(y, mo, d, h, mi, s);
}

void UiSwClock_SetUtc(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute)
{
    UiSwClock_SetUtcFull(year, month, day, hour, minute, 0);
}

void UiSwClock_AdjustMs(int32_t delta_ms)
{
    if (!swclock_inited) {
        swclock_init();
    }
    /* move the time base by whole 10 ms ticks (ts.sysclock runs at 100 Hz) */
    const int32_t ticks = (delta_ms >= 0) ? (delta_ms + 5) / 10 : (delta_ms - 5) / 10;
    if (ticks != 0) swclock_base_sys -= (uint32_t)ticks;
}

/* 10 ms ticks since the clock base, signed: after a negative adjustment (clock moved back)
   swclock_base_sys may sit slightly ahead of ts.sysclock - the old unsigned subtraction
   wrapped to ~497 days in that case and threw the clock (and FT8/IBP slot phase) off */
static int32_t swclock_dtick(void)
{
    return (int32_t)(ts.sysclock - swclock_base_sys);
}

uint16_t UiSwClock_GetMsFrac(void)
{
    if (!swclock_inited) {
        swclock_init();
    }
    int32_t rem = swclock_dtick() % 100;
    if (rem < 0) rem += 100;
    return (uint16_t)(rem * 10);
}

uint32_t UiSwClock_GetUtcMs(void)
{
    if (!swclock_inited) {
        swclock_init();
    }
    int64_t full_ms = (int64_t)swclock_base_secs * 1000LL + (int64_t)swclock_dtick() * 10LL;
    /* 4294950000 is the largest multiple of 15000 below 2^32: keeps the 15 s / 7.5 s slot
       alignment across the 32 bit wrap (the value advances like a normal ms counter) */
    full_ms %= 4294950000LL;
    if (full_ms < 0) full_ms += 4294950000LL;
    return (uint32_t)full_ms;
}

void UiSwClock_GetUtc(uint16_t* year, uint8_t* month, uint8_t* day,
                      uint8_t* hour, uint8_t* minute, uint8_t* second)
{
    if (!swclock_inited) {
        swclock_init();
    }

    const int32_t dt = swclock_dtick();
    int32_t elapsed = dt / 100;                 /* 10 ms ticks -> seconds (floor for negatives) */
    if ((dt % 100) < 0) elapsed--;
    int64_t secs64 = (int64_t)swclock_base_secs + elapsed;
    if (secs64 < 0) secs64 = 0;
    uint32_t secs = (uint32_t)secs64;
    uint32_t days = secs / 86400u;
    uint32_t rem  = secs % 86400u;

    uint16_t y = 2000u;
    while (y < 2099u) {
        uint32_t yl = swclock_leap(y) ? 366u : 365u;
        if (days < yl) break;
        days -= yl;
        y++;
    }
    if (days >= 366u) {             /* past 2099: keep it inside the representable range */
        days = 365u;
    }
    uint8_t m = 1u;
    while (m < 12u) {
        uint8_t dm = swclock_dim(y, m);
        if (days < dm) break;
        days -= dm;
        m++;
    }
    uint8_t d = (uint8_t)(days + 1u);
    uint8_t hh = (uint8_t)(rem / 3600u);
    uint8_t mm = (uint8_t)((rem % 3600u) / 60u);
    uint8_t ss = (uint8_t)(rem % 60u);

    if (year != 0)   *year = y;
    if (month != 0)  *month = m;
    if (day != 0)    *day = d;
    if (hour != 0)   *hour = hh;
    if (minute != 0) *minute = mm;
    if (second != 0) *second = ss;

    /* keep the configuration variables up to date so the last saved time is the time of power off */
    ts.sw_year  = (uint8_t)(y - 2000u);
    ts.sw_month = m;
    ts.sw_day   = d;
    ts.sw_hour  = hh;
    ts.sw_min   = mm;
}
