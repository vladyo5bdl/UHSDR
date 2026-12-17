/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **                                                                                **
 **   Software UTC clock for the handheld mode / QSO logger / FT8/FT4/WSPR slots. **
 **   Set by hand from the Display menu (Clock Hour/Minute/Second/Day/Month/Year).**
 **   If the radio has the hardware RTC (LSE 32.768 kHz crystal + VBAT backup      **
 **   battery, started once with "RTC Start") the clock continues from the RTC    **
 **   at power-on (the RTC keeps counting while the radio is off) and every set   **
 **   time is written to it; otherwise it resumes from the last time saved in the **
 **   configuration (power-off time, seconds = 0).                                **
 **                                                                                **
 ************************************************************************************/
#ifndef UI_SWCLOCK_H_
#define UI_SWCLOCK_H_

/* current UTC date/time (year 2000..2099). Also refreshes ts.sw_* with the running values. */
void UiSwClock_GetUtc(uint16_t* year, uint8_t* month, uint8_t* day,
                      uint8_t* hour, uint8_t* minute, uint8_t* second);
/* set the UTC date/time (seconds -> 0), stores it in ts.sw_* and restarts the running clock */
void UiSwClock_SetUtc(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute);
/* set the UTC date/time including the seconds (for synchronising FT8/FT4/WSPR slots) */
void UiSwClock_SetUtcFull(uint16_t year, uint8_t month, uint8_t day,
                          uint8_t hour, uint8_t minute, uint8_t second);
/* shift the running UTC clock by delta_ms (rounded to the 10 ms tick; used to fine-synchronise
   the clock from decoded FT8 signals) */
void UiSwClock_AdjustMs(int32_t delta_ms);
/* copy the running software clock into the hardware RTC (no-op without a hardware RTC);
   called when the configuration is saved (power off) so the RTC carries the accurate time */
void UiSwClock_SyncRtc(void);
/* milliseconds (0..990, 10 ms steps) into the current second (call after GetUtc / SetUtc) */
uint16_t UiSwClock_GetMsFrac(void);
/* UTC time as a monotonic millisecond counter whose value modulo 15000 is the UTC slot
   phase (FT8 15 s / FT4 7.5 s slots fall on multiples of 15000 / 7500); wraps every
   ~49.7 days on a multiple of 15000 so the slot alignment survives the wrap. */
uint32_t UiSwClock_GetUtcMs(void);

#endif /* UI_SWCLOCK_H_ */
