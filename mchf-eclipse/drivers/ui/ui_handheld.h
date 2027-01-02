/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **                                                                                **
 **   RadioPulse handheld screen for the mcHF (portrait 240x320 on an ILI932x     **
 **   320x240 landscape panel). Simple touch UI: battery, PWR/SWR bars, and       **
 **   on-screen controls for volume, RF gain, CW speed and the CW filter.         **
 **   Enabled from Display menu -> "Handheld mode" (EEPROM flag), flipped with     **
 **   "Handheld rotated 180".                                                     **
 **                                                                                **
 ************************************************************************************/
#ifndef UI_HANDHELD_H_
#define UI_HANDHELD_H_

/* NOTE: no <stdbool.h> here! UHSDR defines its own "bool" in uhsdr_types.h and including
   the C library header later in a file changes bool to _Bool -> conflicting prototypes. */

/* middle area of the portrait screen (y 98..231): scope + frequency ruler + waterfall, laid out
   like the classic main screen (scope above, frequency scale bar, waterfall below). The view mode
   is the classic one (BAND+ and BAND- held together cycles DUAL -> waterfall -> scope -> 3D
   waterfall): in dual view the scope is HH_SPEC_SCOPE_H high with the ruler between scope and
   waterfall; in a single view (scope only, waterfall only or 3D waterfall) the scope/waterfall
   uses the whole area and the ruler sits at the bottom ("casuta" with the frequency scale).
   UiSpectrum_InitHandheld() (ui_spectrum.c) sets the spectrum engine up with the matching sizes
   so its scope heights (sd.Old_PosData), the waterfall ring buffer (sd.waterfall) and the grid
   arrays can be drawn in portrait by ui_handheld.c. */
#define HH_SPEC_W           240
#define HH_SPEC_Y           85      /* top of the spectrum area */
#define HH_SPEC_BOTTOM      251     /* end (exclusive) of the spectrum area (decoder card starts at 253) - the old
                                       bottom button row (MENU/SPLIT/VFO/TUNE, useless in portable) was removed and
                                       its 24 px went to the scope/waterfall area */
#define HH_SPEC_RULER_H     14      /* frequency scale bar height (8x12 labels) */
#define HH_SPEC_SCOPE_H     88      /* dual view: scope height (y 85..172) */
#define HH_SPEC_WFALL_H     64      /* dual view: waterfall height (y 187..250); <= 80 (waterfall_frequencies[]
                                       holds WATERFALL_HEIGHT+10 = 80 ring lines) */
#define HH_SPEC_DUAL_RULER_Y (HH_SPEC_Y + HH_SPEC_SCOPE_H)                      /* 173..186 */
#define HH_SPEC_DUAL_WFALL_Y (HH_SPEC_DUAL_RULER_Y + HH_SPEC_RULER_H)           /* 187..250 */
#define HH_SPEC_SINGLE_RULER_Y (HH_SPEC_BOTTOM - HH_SPEC_RULER_H)               /* 237..250 */
#define HH_SPEC_BIG_H       (HH_SPEC_SINGLE_RULER_Y - HH_SPEC_Y)                /* 152: single view display height */
#define HH_SPEC_WFALL_ENGINE_H 80   /* engine ring size in handheld waterfall-only view: <= (WATERFALL_HEIGHT+10) = 80 entries of waterfall_frequencies[] and 80*240 = 19200 <= 20480 bytes */
#define HH_DEC_Y            253     /* decoder text card (CW decoder / RTTY / PSK): 253 .. 272 */
#define HH_DEC_H            20

/* Config flag set = handheld screen enabled (stored in ts.expflags2, EEPROM). */
bool UiHandheld_ConfigEnabled(void);
/* True when the detected display controller is one the portrait renderer supports. */
bool UiHandheld_DisplaySupported(void);
/* True while the handheld screen owns the display (enabled, supported, not in a classic mode). */
bool UiHandheld_IsActive(void);
/* Called by the LCD driver before every classic drawing primitive: blocks the classic UI drawing
   while the handheld screen is up (the handheld renderer switches the block off for its own draws). */
bool UiHandheld_ClassicDrawBlocked(void);

/* Called from UiDriver_TaskHandler_MainTasks on every pass. */
void UiHandheld_Tick(void);
/* Called from UiDriver_HandleTouchScreen with the calibrated display coordinates. */
void UiHandheld_HandleTouch(int16_t hr_x, int16_t hr_y, bool long_press);
/* Called from UiDriver_RotateEncoder() (ENC1/ENC2/ENC3): while a handheld control is selected on
   screen the encoder turns it. Returns true when the turn was consumed. */
bool UiHandheld_EncoderStep(int8_t pot_diff);
/* Called when the classic menu mode is left: re-takes the screen if handheld mode is on. */
void UiHandheld_OnMenuExit(void);
/* Immediately stops the handheld renderer (F1 leaves handheld mode for the landscape screen). */
void UiHandheld_Deactivate(void);

/* 3D waterfall (EXPFLAGS2_WFALL3D): active when the view is waterfall-only + the 3D flag. */
bool UiHandheld_3DModeActive(void);
/* Classic (landscape) screen: draw the 3D waterfall into the classic waterfall area
   (sd.Slayout->wfall). Called from UiSpectrum_DrawWaterfall() instead of the 2D drawing;
   returns true when it drew (false = not possible now, caller falls back to the 2D drawing). */
bool UiHandheld_Draw3DClassic(void);
/* Handheld screen: the view mode was changed from the keys (BAND+/BAND- together): re-init and redraw. */
void UiHandheld_OnSpecModeChanged(void);

/* ---------------------------------------------------------------------------------------------
   Modern (photo-style) landscape main screen, 320x240, enabled by ts.modern_main_ui (Display
   menu "Modern main screen", EEPROM id 317). Drawn by the same file (ui_handheld.c) on the
   classic landscape layout while the classic UI logic keeps running underneath; its drawing is
   swallowed through UiHandheld_ClassicDrawBlocked() as well. The portrait handheld mode has
   priority when both are enabled. Classic main screen stays available (turn this flag off). */
bool UiModern_ConfigEnabled(void);
bool UiModern_IsActive(void);
/* Called from UiDriver_TaskHandler_MainTasks (after UiHandheld_Tick). */
void UiModern_Tick(void);
/* Called from UiDriver_HandleTouchScreen with the calibrated landscape display coordinates. */
void UiModern_HandleTouch(int16_t hr_x, int16_t hr_y, bool long_press);
/* Called when the classic menu is left while the modern screen is still enabled. */
void UiModern_OnMenuExit(void);
/* Called when the view mode was changed from the keys (BAND+/BAND- together). */
void UiModern_OnSpecModeChanged(void);

/* Tile menu (IC-7300 / FT-710 style) of the modern screen: opened with the MENU touch button or
   the physical F1 key; walks the classic menu tree (UiMenu_Tile* API in ui_menu.c). */
bool UiModern_TileMenuActive(void);
void UiModern_ToggleTileMenu(void);
/* Screen 4 (main landscape, 320x240) overlays - v131: the chip rows are gone; physical keys
   and encoders open popups over the spectrum area (drawn by ui_handheld.c). */
bool UiModern_KeyBW(void);          /* physical BW key (G4): open/toggle the BW (+SIDETONE in CW) window */
bool UiModern_KeyDSP(void);         /* physical DSP key (G2): open/toggle the DSP window (NR/A-NOTCH/NOTCH/PEAK) */
bool UiModern_PowerKey(void);       /* v156: physical power key (G3, short press): open/toggle the TX power popup on the modern main screen */
bool UiModern_Menu2Key(void);       /* v176: physical F1 long press (and on-screen MENU pill long press): open/toggle the MENU 2 popup on the modern main screen */
bool UiModern_KeyMode(bool alternative);  /* v176: physical MODE key (G1) on the modern main screen: short = next applicable mode, long (alternative=true) = alternative sideband/mode (same as classic) */
bool UiModern_ConfirmTune(void);    /* v176: TUNE start confirmation hook (called from UiAction_ToggleTuneMode when !ts.tune): true = intercepted (START/CANCEL popup shown or key swallowed) */
bool UiModern_KeySpan(bool long_press);   /* v180: physical F2 in SSB/AM/SAM/RTTY/PSK on the modern main screen = SPAN pill (short = cycle span, long = reset 48k); false = let the classic snap action run (CW, FM, classic UI, handheld) */
/* v159: modern boot/splash screen (drawn at power-up, ui_driver.c UiDriver_StartUpScreen*);
   v161: HUD "neon target" look shared with the power-off screen - radial blue gradient with
   grid / rings / hexagon, top bar with antenna + battery icons, "mcHF QRP", "TRANSCEIVER",
   the operator callsign from MY INFO, percentage + glowing pill progress bar, message area,
   footer "UHSDR 3.3.0 <dot> MODERN vNNN <dot> GNU GPLv3" + repo.
   UiModern_BootInit() paints the static screen and returns the first y of the message area;
   UiModern_BootCallsign() adds the operator callsign from MY INFO (v162: just the call, no
   "DE " prefix; call it once the config is loaded, start of UiDriver_StartUpScreenFinish);
   UiModern_BootLog() writes one (possibly multi-line) message
   and returns the next y; UiModern_BootProgress() draws the bar + percentage (0..100);
   UiModern_BootBanner() replaces the bar area with the red "boot delay" banner. */
uint16_t UiModern_BootInit(void);
void UiModern_BootCallsign(void);
uint16_t UiModern_BootLog(uint16_t y, const char* txt, bool error);
void UiModern_BootProgress(int pct);
void UiModern_BootBanner(const char* txt);
/* v160/v161: modern POWER-OFF screen (shown while the settings are saved at power down):
   same HUD look as the boot screen, "Powering off" title, "73 DE <CALL>" (or "73 <dot> SEE
   YOU SOON"), a status line ("SAVING TO FLASH..." / "SETTINGS SAVED" / "SAVE FAILED" /
   "NOT SAVING SETTINGS") and the footer. UiModern_PowerOffScreen(saving) paints the screen;
   UiModern_PowerOffStatus() updates just the status line. Kinds: */
#define UI_PWROFF_BUSY  0       /* amber  */
#define UI_PWROFF_OK    1       /* green  */
#define UI_PWROFF_ERR   2       /* red    */
#define UI_PWROFF_INFO  3       /* cyan   */
void UiModern_PowerOffScreen(bool saving);
void UiModern_PowerOffStatus(int kind, const char* txt);
void UiModern_PowerOffProgress(int pct);        /* save progress 0..100 (bar + percentage) */
/* a small encoder (0..2) was rotated: show the "VOL 12" / "RFG 15" / "WPM 22" popup */
void UiModern_EncoderTurned(uint8_t enc);
/* VFO encoder while a window is open (called from the audio ISR): collects the detents, true = consumed */
bool UiModern_VfoEncoderStep(int8_t dir);
/* true while the SWR sweep overlay is up and the radio must not be tuned/retuned by keys */
bool UiModern_SweepBusy(void);

/* Encoder rotation hook (called from UiDriver_RotateEncoder): adjusts the value in the open
   tile menu detail card; returns true when the turn was consumed. */
bool UiModern_EncoderStep(int8_t pot_diff);
bool UiModern_EncoderPress(bool long_press);
/* frequency (VFO) encoder rotation while a frequency chooser list is open: moves the cursor */
bool UiModern_FselEncoderStep(int8_t dir);
/* frequency (VFO) encoder rotation while the manual frequency entry keypad is open: moves the
   amber cursor across the digit keys that are otherwise tapped on the touchscreen */
bool UiModern_FreqEncoderStep(int8_t dir);
/* frequency (VFO) encoder rotation while the COLOURS page is open: moves the colour cursor */
bool UiModern_ColorsEncoderStep(int8_t dir);

/* FT8 decoder page (LM_SCREEN_FT8, opened from the tile menu): active flag used by the audio
   path tap (audio_driver.c, 12 kHz audio -> Ft8Audio_Push) and by UiSpectrum_Redraw() to skip
   the spectrum work while the FT8 page owns the screen. */
bool UiModern_Ft8Active(void);
/* SSTV decoder page (LM_SCREEN_SSTV): active flag used by the 12 kHz audio tap (SstvAudio_Push)
   and by UiSpectrum_Redraw() to skip the spectrum work while the SSTV page owns the screen. */
bool UiModern_SstvActive(void);
/* WSPR receiver page (LM_SCREEN_WSPRRX): active flag used by the 12 kHz audio tap (WsprRxAudio_Push) */
bool UiModern_WsprRxActive(void);
/* RTTY DWD weather page (LM_SCREEN_RTTY): active flag used by the 12 kHz audio tap (RttyDwd_AudioPush) */
bool UiModern_RttyActive(void);
/* RTTY DWD page (weather mode): the frequency encoder steps through the DWD weather frequencies */
bool UiModern_RttyDwdEncoderStep(int8_t dir);
/* NAVTEX page: active flag used by the 12 kHz audio tap; frequency encoder steps the NAVTEX frequencies */
bool UiModern_NavtexActive(void);
bool UiModern_NavtexEncoderStep(int8_t dir);
/* HFDL (aviation datalink) page: active flag for the 12 kHz audio tap; frequency encoder
   steps through the HFDL channel list */
bool UiModern_HfdlActive(void);
bool UiModern_HfdlEncoderStep(int8_t dir);
/* broadcast bands: confine df.tune_new to the allocated band (BROADCAST page and AM/SAM listening) */
void UiModern_ClampBroadcastFreq(void);

#endif /* UI_HANDHELD_H_ */
