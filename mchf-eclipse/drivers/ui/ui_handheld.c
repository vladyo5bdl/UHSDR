/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*- */
/************************************************************************************
 **                                                                                **
 **   RadioPulse handheld screen for the mcHF (R1CBU / strijar UHSDR base)         **
 **                                                                                **
 **   A simple portrait (240x320) touch screen drawn on the 320x240 ILI932x panel  **
 **   by software rotation. The BNC antenna socket of the mcHF is on the LEFT side **
 **   of the radio: the operator turns the radio 90 degrees clockwise to use it as **
 **   a handheld (BNC / antenna up). The portrait image is therefore pre-rotated   **
 **   so it reads upright in that pose:                                            **
 **                                                                                **
 **      classic landscape (X = 0..319 right, Y = 0..239 down)                     **
 **      portrait (px = 0..239 right, py = 0..319 down, as seen when holding)      **
 **      base:  X = py,          Y = 239 - px                                      **
 **      flip:  X = 319 - py,    Y = px            ("Handheld rotated 180")        **
 **                                                                                **
 **   Contents: battery + band/mode (top), big frequency, S-meter (RX) or          **
 **   PWR/SWR bars (TX), and 4 touch buttons: VOL, RFG, WPM, FLT (CW filter).      **
 **   Tapping a button opens a -/value/+ panel with an OK button.                  **
 **                                                                                **
 **   The classic UHSDR UI keeps running underneath; its drawing is swallowed by   **
 **   UiHandheld_ClassicDrawBlocked() in ui_lcd_hy28.c while this screen is up.    **
 **                                                                                **
 ************************************************************************************/

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "uhsdr_board.h"
#include "hardware/uhsdr_board_config.h"
#include "src/uhsdr_version.h"     /* v159: MODERN UI version tag / licence / repo on the boot screen */
#include "ui_lcd_hy28.h"
#include "ui_lcd_hy28_fonts.h"
#include "ui_driver.h"
#include "ui_configuration.h"
#include "ui_handheld.h"
#include "ui_hudfont.h"            /* v161: anti-aliased HUD fonts (boot / power-off screens) */
#include "radio_management.h"
#include "audio_filter.h"
#include "audio_driver.h"
#include "audio_management.h"
#include "codec.h"
#include "audio_agc.h"
#include "audio_nr.h"
#include "cw_gen.h"
#include "cw_decoder.h"
#include "uhsdr_digi_buffer.h"
#include "oscillator/soft_tcxo.h"
#include "ui_spectrum.h"
#include "ui_vkeybrd.h"
#include "ui_menu.h"
#include "ui_menu_internal.h"
#include "serial_eeprom.h"
#include "config_storage.h"
#include "ui_swclock.h"
#include "ft8_rx.h"
#include "ft8_dxcc.h"
#include "ft8_map.h"
#include "sstv_rx.h"
#include "wspr_rx.h"
#include "wspr_tx.h"
#include "rtty_dwd.h"
#include "navtex.h"
#include "hfdl_rx.h"
#include "hfdl_systable.h"
#include "uhsdr_flash.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "ui_modern_freqfont.h"

/* font table accessor of the LCD driver (ui_lcd_hy28.c) */
extern const sFONT *UiLcdHy28_Font(uint8_t font);

/* ------------------------------------------------------------------ geometry */
#define HH_W                240
#define HH_H                320

#define HH_RGB565(r,g,b)    ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

#define HH_COL_BG           HH_RGB565(16, 26, 42)
#define HH_COL_TEXT         HH_RGB565(245, 248, 255)
#define HH_COL_LABEL        HH_RGB565(160, 205, 240)
#define HH_COL_BTN          HH_RGB565(44, 62, 90)
#define HH_COL_BTN_BRD      HH_RGB565(100, 128, 162)
#define HH_COL_OK           HH_RGB565(30, 110, 70)
#define HH_COL_GREEN        HH_RGB565(60, 220, 110)
#define HH_COL_YELLOW       HH_RGB565(250, 210, 40)
#define HH_COL_ORANGE       HH_RGB565(255, 140, 20)
#define HH_COL_RED          HH_RGB565(240, 50, 40)
#define HH_COL_DIM          HH_RGB565(56, 68, 88)
#define HH_COL_DIMTXT       HH_RGB565(150, 160, 175)
#define HH_COL_DEC          HH_RGB565(245, 248, 255)
#define HH_COL_VALUE        HH_RGB565(250, 205, 45)
#define HH_COL_HINT         HH_RGB565(250, 210, 40)
#define HH_COL_TRACK        HH_RGB565(48, 62, 84)
#define HH_COL_CYAN         HH_RGB565(80, 205, 255)
#define HH_COL_PANEL        HH_RGB565(26, 38, 58)
#define HH_COL_PANEL_BRD    HH_RGB565(60, 84, 112)
#define HH_COL_PILL         HH_RGB565(30, 44, 68)     /* top-bar pills / control pills fill */
#define HH_COL_PILL_BRD     HH_RGB565(84, 108, 142)   /* outlined buttons (MENU / SPLIT / ...) */
#define HH_COL_GRID         HH_RGB565(26, 46, 66)     /* scope grid (fixed, visible on black) */
#define HH_COL_SPEC_BG      0x0000u     /* spectrum area background: black, like the classic screen */
#define HH_COL_SPEC_DIS     0x8410u     /* Grey1: "DISABLED" text of the classic spectrum */

/* ---- layout (portrait 240x320, handheld / portable look) ----
   y 0..14    top bar: battery icon + voltage, pills PWR / band / mode / RX-TX / VFO
   y 15..54   frequency card (18x24 anti-aliased digits, "MHz", amber step underline)
   y 55..84   meters: text line (S-METER / PWR reading + STEP, SWR label + value) 56..67,
              segmented bars 68..75, scale labels 77..84 (no overlap)
   y 85..250  scope / frequency ruler / waterfall (same engine as before; the bottom button row
              MENU/SPLIT/VFO/TUNE was removed - not useful in portable - and its space went to
              the scope/waterfall: dual scope 88 + ruler 14 + waterfall 64, single view 152)
   y 253..272 decoder text card (CW decoder / RTTY / PSK)
   y 274..314 two rows of touch pills: VOL RFG WPM / BW DSP LOG
   (no bottom buttons any more; the three physical encoders default to VOL / RFG / WPM) */
#define HH_TOP_H            15
#define HH_BAT_X            2       /* battery icon frame (outline + nub), 20x9 total */
#define HH_BAT_Y            3
#define HH_BAT_W            20
#define HH_BAT_H            9
#define HH_TOP_PILL_Y       1
#define HH_TOP_PILL_H       12
/* frequency digits: 18x24 anti-aliased cells (ui_modern_freqfont.h), rows 20..43 */
#define HH_FREQ_Y           20
#define HH_FREQ_DIGW        18
#define HH_FREQ_GAPW        8       /* gap between the 3-digit groups (holds the dot) */
#define HH_STEP_LINE_Y      45      /* amber underline under the step digit (rows 45..46) */
#define HH_FC_X             2       /* frequency card */
#define HH_FC_Y             15
#define HH_FC_W             (HH_W - 4)
#define HH_FC_H             39
/* meters block: 55..84 (30 px). Text line (labels tiny 58..65, readings 8x12 56..67), bars
   68..75 (13 px below the block top - clear of the 8x12 reading, which is 12 px high), scale
   labels 77..84. The old layout drew the bars at 64..71 and the readings at 56..67 on top of
   each other. */
#define HH_METER_Y          55
#define HH_METER_H          30
#define HH_METER_SEP_X      145
#define HH_METER_BAR_Y      (HH_METER_Y + 13)   /* 68..75 */
#define HH_METER_BAR_H      8
#define HH_METER_LAB_Y      (HH_METER_Y + 22)   /* 77: scale labels (8x8) */
#define HH_SM_X0            5
#define HH_SM_NSEG          20
#define HH_SM_SEGW          6
#define HH_SM_SEGG          1
#define HH_SM_BW            (HH_SM_NSEG * (HH_SM_SEGW + HH_SM_SEGG) - HH_SM_SEGG)  /* 139 px: x 5..143 */
#define HH_SWR_X0           149
#define HH_SWR_NSEG         12
#define HH_SWR_BW           (HH_SWR_NSEG * (HH_SM_SEGW + HH_SM_SEGG) - HH_SM_SEGG) /* 83 px: x 149..231 */
/* bottom touch pills: row 0 at y 274, row 1 at y 295 (20 px high) */
#define HH_CTL_Y            274
#define HH_PILL_H           20
#define HH_PILL_GAP         1
#define HH_ROW1_Y           HH_CTL_Y
#define HH_ROW2_Y           (HH_CTL_Y + HH_PILL_H + HH_PILL_GAP)   /* 295 */
#define HH_PILL_X0          4
#define HH_PILL_X1          76
#define HH_PILL_RIGHT       236     /* right edge of the pill rows */
#define HH_VOL_W            69
#define HH_RFG_W            (HH_PILL_RIGHT - HH_PILL_X1)           /* 160 */

/* parameter ids, also the grid order: row 0 = VOL RFG, row 1 = WPM FLT, row 2 = DSP DSPP */
enum {
    HH_PARAM_VOL = 0,
    HH_PARAM_RFG,
    HH_PARAM_WPM,
    HH_PARAM_FLT,
    HH_PARAM_DSP,
    HH_PARAM_DSPP,
    HH_PARAM_LOG,               /* action pill (opens the QSO logger), not an adjustable parameter */
    HH_PARAM_NUM
};
#define HH_PARAM_NONE       0xFF

/* the 6th pill: the parameter of the active DSP mode (NR strength, manual notch / peak frequency) */
enum {
    HH_DSPP_NONE = 0,
    HH_DSPP_NR,
    HH_DSPP_NOTCH,
    HH_DSPP_PEAK
};

/* fonts (see fontList in ui_lcd_hy28.c) */
#define HH_F_SMALL          0   /* 8x12 bold */
#define HH_F_BIG            1   /* 16x24 */
#define HH_F_MID            2   /* 12x12 */
#define HH_F_TINY           4   /* 8x8 (advance 7 px) */

/* helpers defined further down in the modern renderer section (same translation unit) */
static uint16_t lm_blend565(uint16_t fg, uint16_t bg, uint8_t a);
static const uint8_t lm_cf_font[96][8];     /* condensed 4x8 font (defined below) */

/* screens: main handheld screen, the QSO logger pages or the band chooser */
#define HH_SCREEN_MAIN      0
#define HH_SCREEN_LOG       1
#define HH_SCREEN_NEW       2
#define HH_SCREEN_BAND      3

typedef struct {
    bool     active;            /* handheld session owns the display */
    uint8_t  screen;            /* HH_SCREEN_MAIN / HH_SCREEN_LOG / HH_SCREEN_NEW / HH_SCREEN_BAND */
    uint8_t  param;             /* HH_PARAM_NONE or the open adjust panel */
    uint8_t  draw_depth;        /* > 0 while the handheld renderer itself is drawing */
    uint32_t last_tick;         /* ts.sysclock of the last periodic refresh (10 ms ticks) */
    uint32_t freq_val_seen;     /* displayed frequency last drawn */
    char     top_sig[80];
    char     meter_sig[64];
    char     meter_static_sig[32]; /* static meter labels/scale (TX/RX + step text) */
    uint8_t  sm_lit_seen;       /* lit segments of the S-meter / power bar last drawn */
    uint8_t  sm_bar_valid;      /* the bar must be painted in full (after a static redraw) */
    uint16_t swr_mark_seen;     /* SWR marker x last drawn (0xFFFF = none) */
    char     ctl_sig[200];
    uint32_t scope_sig;         /* checksum of sd.Old_PosData last drawn */
    uint32_t wf_line_seen;      /* sd.wfall_line last drawn */
    uint32_t step_seen;         /* df.tuning_step last drawn (step marker line + step text) */
    char     dec_shown[32];     /* decoder text last drawn (visible tail) */
    uint8_t  dec_show_seen;     /* decoder text shown last time */
    uint32_t last_spec_tick;    /* ts.sysclock of the last scope/waterfall check (40 ms) */
    bool     cflt;              /* custom filter mode: FLT pill selected, encoder cycles ALL filter paths */
    uint8_t  freq_n_seen;       /* number of digits the frequency card was laid out for */
    uint8_t  freq_full_seen;    /* 1 = the frequency card is currently drawn in short (few digits) layout */
    bool     split_seen;        /* split frequency view was drawn */
    uint32_t tx_freq_seen;      /* TX VFO frequency drawn in split view */
    uint8_t  vfo_b_seen;        /* active VFO (B flag) drawn in split view */
    uint8_t  meter_tx_seen;     /* 1 = meters showing TX power, 0 = S-meter */
    uint16_t step_tap_x0;       /* left edge of the step text box (touch zone) */
    char     pill_lay_sig[160]; /* pill geometry last drawn (residue clear when widths change) */
    char     pill_sig[HH_PARAM_NUM][28]; /* last drawn content signature of each bottom pill */
    char     ruler_sig[96];     /* frequency ruler last drawn (labels + position + colour) */
    uint8_t  view_seen;         /* spectrum view last seen (scope/waterfall flags + 3D) */
} hh_state_t;

/* scratch buffers for the bulk scope / waterfall / 3D drawing (kept off the stack) */
#define HH_SCOPE_MAX_H      160         /* >= HH_SPEC_BIG_H (152) and all other boxes */
#define HH3D_DEPTH          44          /* number of history lines in the 3D waterfall surface */
#define HH3D_MAXWALL        16          /* vertical grid lines of the two perspective side walls */
#define HH3D_STRIP          2           /* columns per LCD window in 3D mode (classic + modern):
                                           the strip buffer is HH3D_STRIP * HH3D_CLASSIC_MAXH pixels;
                                           4 instead of 8 frees 896 bytes of BSS for stack headroom
                                           (v118: stack vs newlib heap collision when the USB
                                           interrupt nests on the audio ISR); v145: 4 -> 2 = another
                                           480 B for the stack (the FT8 decode stack overflow came
                                           back at v144: tcount right under _ebss was overwritten,
                                           ts.sysclock ticked every audio ISR -> clock race + flicker) */
#define HH3D_CLASSIC_MAXH   120         /* classic waterfall-only area is up to 104 px high (SPECTRUM_BIG); modern single view 116 px since v131 */

static uint16_t hh_scope_hgt[HH_SPEC_W];
static uint16_t hh_scope_tcol[HH_SPEC_W];
static const uint8_t* hh_wf_lines[HH_SCOPE_MAX_H];
static int16_t  hh_wf_off[HH_SCOPE_MAX_H];
static uint16_t hh_rowbuf[HH_SCOPE_MAX_H];
static uint16_t hh_fillbuf[256];
static uint16_t hh3d_col[HH_SCOPE_MAX_H];
static uint16_t hh3d_strip[HH3D_STRIP * HH3D_CLASSIC_MAXH];

static hh_state_t hh;

static uint8_t hh_view_code(void);

/* ------------------------------------------------------------------ QSO logger */
/* QSO log storage:
   - serial (I2C) EEPROM in a free area behind the config variables (config vars occupy
     0..~0x41C, encoder/keyer/mems/xvtr memories start at 0x3C20): up to 256 QSOs, 32 B each;
   - if the radio has no supported serial EEPROM (config in the internal flash emulation),
     a compact 16-byte record (30 QSOs) is kept in the unused flash config variables
     526..766 (config uses 0..525; NB_OF_VAR is 767);
   - if neither works: a small volatile RAM ring (32 QSOs). */
#define HH_LOG_EEPROM_BASE   0x0800UL
#define HH_LOG_EEPROM_CAP    256
#define HH_LOG_RAM_CAP       16   /* v145: 32 -> 16 (512 B back to stack headroom; the 32-record RAM ring is only the last-resort QSO log) */
#define HH_LOG_REC_SIZE      32
#define HH_LOG_MAGIC         0x474C4F51UL        /* "QLOG" */

#define HH_LOG_MODE_RAM      0
#define HH_LOG_MODE_EEPROM   1
#define HH_LOG_MODE_FLASH    2

#define HH_LOG_FLASH_CAP     30
#define HH_LOG_FLASH_BASE_ID 526
#define HH_LOG_FLASH_REC_VARS 8                 /* 8 x 16 bit = 16 bytes per QSO */
#define HH_LOG_FLASH_HDR_ID  (HH_LOG_FLASH_BASE_ID + HH_LOG_FLASH_CAP * HH_LOG_FLASH_REC_VARS)  /* 766 */

static const uint16_t hh_log_rst_cw[11] = { 599, 579, 559, 549, 539, 519, 449, 339, 229, 219, 119 };
static const uint16_t hh_log_rst_ph[14] = { 59, 58, 57, 56, 55, 54, 53, 52, 51, 49, 47, 45, 44, 33 };
static const char hh_log_charset[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/";

typedef struct {
    char     call[10];          /* 0..9   callsign, uppercase, NUL padded */
    uint8_t  day;               /* 10     UTC day 1..31 */
    uint8_t  month;             /* 11     UTC month 1..12 */
    uint8_t  hour;              /* 12     UTC hour 0..23 */
    uint8_t  minute;            /* 13     UTC minute 0..59 */
    uint16_t year;              /* 14..15 full year (2000..2099) */
    uint32_t freq;              /* 16..19 Hz (displayed frequency) */
    uint16_t rst_sent;          /* 20..21 RST sent (599 / 59) */
    uint16_t rst_rcvd;          /* 22..23 RST received */
    uint8_t  mode;              /* 24     ts.dmod_mode */
    uint8_t  digi_mode;         /* 25     ts.digital_mode when mode == DEMOD_DIGI */
    uint8_t  pad[6];            /* 26..31 */
} hh_qso_t;

typedef struct {
    uint32_t magic;             /* HH_LOG_MAGIC */
    uint16_t count;             /* stored QSOs 0..256 */
    uint16_t head;              /* next ring slot to write */
    uint32_t pad[2];
} hh_log_hdr_t;

typedef char hh_qso_size_check[(sizeof(hh_qso_t) == HH_LOG_REC_SIZE) ? 1 : -1];
typedef char hh_log_hdr_size_check[(sizeof(hh_log_hdr_t) == 16) ? 1 : -1];

static struct {
    uint8_t  mode;              /* HH_LOG_MODE_* */
    bool     loaded;            /* header loaded once this session (reopening keeps the state) */
    bool     save_err;          /* last save failed (shown in the list header) */
    uint16_t count;
    uint16_t head;
    uint8_t  page;              /* list page, 0 = newest 8 QSOs */
    bool     del_armed;         /* DEL button: first tap arms, second tap deletes */
    char     call[10];          /* entry screen callsign buffer */
    uint8_t  call_len;
    uint16_t rst;               /* entry screen RST (sent == received) */
    uint32_t last_freq;
    uint8_t  last_mode;
    uint8_t  last_digi;
    char     clock_txt[16];     /* clock string last drawn in the header */
    char     note[14];          /* short status note shown in the list header ("SENT 12", "NO USB") */
} lg;
static hh_qso_t hh_ram_log[HH_LOG_RAM_CAP];

/* --------------------------------------------------------------- config */
bool UiHandheld_ConfigEnabled(void)
{
    return (ts.expflags2 & EXPFLAGS2_HANDHELD_MODE) != 0;
}

static bool hh_flip(void)
{
    return (ts.expflags2 & EXPFLAGS2_HANDHELD_FLIP) != 0;
}

bool UiHandheld_DisplaySupported(void)
{
    /* only the ILI932x family (HY28A/B 320x240) - the build for the mcHF uses it */
    uint16_t code = mchf_display.DeviceCode;
    return code == 0x9325 || code == 0x9328 || code == 0x9320 || code == 0x5408;
}

static bool hh_special_mode(void)
{
    return ts.menu_mode != 0
        || ts.mem_disp
        || ts.VirtualKeysShown_flag
        || ts.keyer_mode.active
        || ts.ExtFMenuActive
        || ts.XvtrFMenuActive
        || ts.MenuOfFMenusActive
        || ts.powering_down;
}

bool UiHandheld_IsActive(void)
{
    return hh.active && !hh_special_mode();
}

bool UiHandheld_ClassicDrawBlocked(void)
{
    /* both the portrait handheld screen and the modern landscape main screen swallow the classic drawing;
       v161: also during power-down (ts.powering_down): the HUD power-off screen owns the display and the
       classic UI (AGC meter, voltage, ...) must not draw over it before the supply is cut */
    return hh.draw_depth == 0 && (UiHandheld_IsActive() || UiModern_IsActive() || ts.powering_down);
}

/* ------------------------------------------------- portrait low-level draw */

static inline void hh_begin(void)
{
    hh.draw_depth++;
}

static inline void hh_end(void)
{
    if (hh.draw_depth) hh.draw_depth--;
}

/* portrait rectangle -> classic driver rectangle (X start/width, Y start/height) */
static void hh_classic_rect(uint16_t px, uint16_t py, uint16_t w, uint16_t h,
                            uint16_t* cx0, uint16_t* cw, uint16_t* cy0, uint16_t* ch)
{
    if (!hh_flip()) {
        /* X = py, Y = 239 - px */
        *cx0 = py;
        *cw  = h;
        *cy0 = (uint16_t)(HH_W - px - w);
        *ch  = w;
    } else {
        /* X = 319 - py, Y = px */
        *cx0 = (uint16_t)(320 - py - h);
        *cw  = h;
        *cy0 = px;
        *ch  = w;
    }
}

/* solid fill in ONE classic window with a bulk pixel stream (instead of a separate LCD
   window + color loop per rectangle - the many tiny DrawFullRect calls made the small
   widgets of the new look visibly slow) */
static void hh_fill_rect(uint16_t px, uint16_t py, uint16_t w, uint16_t h, uint16_t color)
{
    if (px >= HH_W || py >= HH_H || w == 0 || h == 0) return;
    if ((uint32_t)px + w > HH_W) w = (uint16_t)(HH_W - px);
    if ((uint32_t)py + h > HH_H) h = (uint16_t)(HH_H - py);
    uint16_t cx0, cw, cy0, ch;
    hh_classic_rect(px, py, w, h, &cx0, &cw, &cy0, &ch);
    uint32_t total = (uint32_t)cw * (uint32_t)ch;
    if (total == 0) return;
    const uint32_t maxbuf = (uint32_t)(sizeof(hh_fillbuf) / sizeof(hh_fillbuf[0]));
    uint32_t chunk = (total < maxbuf) ? total : maxbuf;
    for (uint32_t i = 0; i < chunk; i++) hh_fillbuf[i] = color;
    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
    while (total) {
        uint32_t c = (total < chunk) ? total : chunk;
        UiLcdHy28_BulkPixel_PutBuffer(hh_fillbuf, c);
        total -= c;
    }
    UiLcdHy28_BulkPixel_CloseWrite();
}

static const sFONT* hh_font(uint8_t font)
{
    const sFONT* cf = UiLcdHy28_Font(font);
    if (cf == NULL || cf->BitCount != 1 || cf->Width > 16 || cf->Height > 24) {
        cf = UiLcdHy28_Font(HH_F_SMALL);
    }
    return cf;
}

static uint8_t hh_font_advance(const sFONT* cf)
{
    return (cf->Width == 8 && cf->Height == 8) ? 7 : cf->Width;
}

static uint16_t hh_text_width(const char* str, uint8_t font)
{
    const sFONT* cf = hh_font(font);
    return (uint16_t)(strlen(str) * hh_font_advance(cf));
}

/* One 1-bit glyph, rotated into the portrait frame (see the mapping above). */
static void hh_draw_glyph(uint16_t px, uint16_t py, char symb, uint16_t fg, uint16_t bg, const sFONT* cf)
{
    if ((unsigned char)symb < 0x20U || (unsigned char)symb >= (unsigned)cf->maxCode) {
        symb = ' ';
    }
    const uint8_t* ch = (const uint8_t*)cf->table;
    const uint8_t bpr = (cf->Width > 8) ? 2 : 1;
    ch += (uint32_t)((unsigned char)symb - 32U) * (uint32_t)cf->Height * (uint32_t)bpr;

    uint16_t cx0, cw, cy0, chh;
    hh_classic_rect(px, py, cf->Width, cf->Height, &cx0, &cw, &cy0, &chh);
    const bool flip = hh_flip();

    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, chh);
    for (uint16_t r = 0; r < cf->Width; r++) {
        /* classic row r (mapped to the portrait glyph column j) */
        const uint16_t j = flip ? r : (uint16_t)(cf->Width - 1 - r);
        for (uint16_t k = 0; k < cf->Height; k++) {
            /* classic column k (mapped to the portrait glyph row i) */
            const uint16_t i = flip ? (uint16_t)(cf->Height - 1 - k) : k;
            const uint8_t* row = ch + (uint32_t)i * bpr;
            bool on;
            if (cf->Width > 12) {
                /* same as DrawChar_1bit: RBIT of the 16 bit little endian row */
                uint32_t interim = ((uint32_t)row[1] << 8) | row[0];
                on = ((interim >> j) & 1U) != 0;
            } else if (cf->Width > 8) {
                uint32_t line_data = ((uint32_t)row[1] << 24) | ((uint32_t)row[0] << 16);
                on = (line_data & (0x80000000U >> j)) != 0;
            } else {
                uint32_t line_data = (uint32_t)row[0] << 24;
                on = (line_data & (0x80000000U >> j)) != 0;
            }
            UiLcdHy28_BulkPixel_Put(on ? fg : bg);
        }
    }
    UiLcdHy28_BulkPixel_CloseWrite();
}

static uint16_t hh_text(uint16_t px, uint16_t py, const char* str, uint16_t fg, uint16_t bg, uint8_t font)
{
    if (str == NULL) return px;
    const sFONT* cf = hh_font(font);
    const uint8_t adv = hh_font_advance(cf);
    while (*str) {
        if ((uint32_t)px + cf->Width > HH_W || (uint32_t)py + cf->Height > HH_H) break;
        hh_draw_glyph(px, py, *str, fg, bg, cf);
        px = (uint16_t)(px + adv);
        str++;
    }
    return px;
}

static void hh_text_centered(uint16_t x, uint16_t y, uint16_t w, const char* str, uint16_t fg, uint16_t bg, uint8_t font)
{
    uint16_t tw = hh_text_width(str, font);
    uint16_t sx = x + ((w > tw) ? (uint16_t)((w - tw) / 2) : 0);
    hh_text(sx, y, str, fg, bg, font);
}

/* pill geometry shared by drawing and touch: row 0 = VOL | RFG (| DSP parameter pill when the
   active DSP mode has one), row 1 = WPM | BW | DSP with adaptive widths so all texts fit the
   232 px row (long names fall back to compact forms) */
typedef struct {
    uint16_t x[HH_PARAM_NUM], y[HH_PARAM_NUM], w[HH_PARAM_NUM];
    uint8_t  vol_icon, rfg_icon, wpm_icon;
    char     wpm[12], bw[20], dsp[20], dspp[16], dspp_name[8], dspp_val[12];
} hh_pills_t;
static hh_pills_t hh_pl;
static void hh_pills_layout(void);      /* defined after the value text helpers */

/* rounded rectangle: per-row insets from a quarter-circle of radius r */
static uint16_t hh_isqrt(uint32_t v)
{
    uint32_t s = 0;
    while ((s + 1) * (s + 1) <= v) s++;
    return (uint16_t)s;
}

static uint8_t hh_round_inset(int rr, int j)
{
    int dy2 = 2 * rr - 2 * j - 1;               /* 2 * distance from row centre to circle centre */
    uint32_t v = (uint32_t)(4 * rr * rr - dy2 * dy2);
    int s = (int)hh_isqrt(v);
    int inset = rr - (s + 1) / 2;
    return (uint8_t)(inset > 0 ? inset : 0);
}

static void hh_round_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r, uint16_t color)
{
    if (w < 5 || h < 5 || r == 0) {
        hh_fill_rect(x, y, w, h, color);
        return;
    }
    if ((uint16_t)(2 * r) > w) r = (uint8_t)(w / 2);
    if ((uint16_t)(2 * r) > h) r = (uint8_t)(h / 2);
    int rr = (int)r;
    /* rows with the same inset are filled as one rectangle (middle rows inset 0) */
    for (int j = 0; j < rr && j < (int)h; j++) {
        uint8_t inset = hh_round_inset(rr, j);
        if ((uint16_t)(2 * inset) < w) {
            hh_fill_rect((uint16_t)(x + inset), (uint16_t)(y + j), (uint16_t)(w - 2 * inset), 1, color);
        }
    }
    int mid_h = (int)h - 2 * rr;
    if (mid_h > 0) {
        hh_fill_rect(x, (uint16_t)(y + rr), w, (uint16_t)mid_h, color);
    }
    for (int j = rr - 1; j >= 0; j--) {
        uint8_t inset = hh_round_inset(rr, j);
        if ((uint16_t)(2 * inset) < w) {
            hh_fill_rect((uint16_t)(x + inset), (uint16_t)(y + h - 1 - j), (uint16_t)(w - 2 * inset), 1, color);
        }
    }
}

/* pill outline + fill */
static void hh_round_pill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t brd, uint16_t bg)
{
    hh_round_rect(x, y, w, h, 4, brd);
    hh_round_rect((uint16_t)(x + 1), (uint16_t)(y + 1), (uint16_t)(w - 2), (uint16_t)(h - 2), 3, bg);
}

/* small 12 x 12 px icons for the pills */
enum { HH_ICON_NONE = 0, HH_ICON_VOL, HH_ICON_RFG, HH_ICON_WPM, HH_ICON_FLT };

/* 12 x 12 icons as bitmaps (bit 11 = leftmost pixel), drawn in ONE classic window */
static const uint16_t hh_icon_bits[5][12] = {
    { 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000 },  /* NONE */
    { 0x000, 0x030, 0x0F0, 0x0F2, 0x7F6, 0x7F6, 0x7F6, 0x7F6, 0x0F2, 0x0F0, 0x030, 0x000 },  /* VOL */
    { 0x180, 0xFFE, 0x180, 0x000, 0x018, 0xFFE, 0x018, 0x000, 0x300, 0xFFE, 0x300, 0x000 },  /* RFG */
    { 0x000, 0x1F8, 0x204, 0x412, 0x422, 0x442, 0x442, 0x040, 0x606, 0x000, 0x3FC, 0x000 },  /* WPM */
    { 0x000, 0x000, 0x0F0, 0x108, 0x108, 0x204, 0x204, 0x402, 0x402, 0x7FE, 0x000, 0x000 },  /* FLT */
};

static void hh_icon(uint8_t kind, uint16_t ix, uint16_t iy, uint16_t fg, uint16_t bg)
{
    if (kind == 0 || kind > 4) return;
    const uint16_t* bits = hh_icon_bits[kind];
    uint16_t cx0, cw, cy0, ch;
    hh_classic_rect(ix, iy, 12, 12, &cx0, &cw, &cy0, &ch);
    const bool flip = hh_flip();
    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
    for (uint16_t r = 0; r < 12; r++) {
        const uint16_t j = flip ? r : (uint16_t)(11 - r);   /* portrait icon column */
        for (uint16_t k = 0; k < 12; k++) {
            const uint16_t i = flip ? (uint16_t)(11 - k) : k; /* portrait icon row */
            bool on = ((bits[i] >> (11 - j)) & 1u) != 0;
            hh_rowbuf[k] = on ? fg : bg;
        }
        UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, 12);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
}

/* ------------------------------------------------------------ value texts */

static const char* hh_mode_str(uint8_t mode, uint8_t digi)
{
    switch (mode) {
    case DEMOD_LSB: return "LSB";
    case DEMOD_USB: return "USB";
    case DEMOD_AM:  return "AM";
    case DEMOD_FM:  return "FM";
    case DEMOD_CW:  return "CW";
    case DEMOD_SAM: return "SAM";
    case DEMOD_DIGI:
        switch (digi) {
#ifdef USE_FREEDV
        case DigitalMode_FreeDV: return "DV";
#endif
        case DigitalMode_RTTY:   return "RTTY";
        case DigitalMode_BPSK:   return "PSK";
        default:                 return "DIGI";
        }
    default: return "?";
    }
}

static bool hh_phone_mode(uint8_t mode)
{
    return mode == DEMOD_LSB || mode == DEMOD_USB || mode == DEMOD_AM || mode == DEMOD_FM || mode == DEMOD_SAM;
}

static void hh_band_mode_text(char* right, size_t nr)
{
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    const char* band = (b != NULL && b->name != NULL) ? b->name : "";
    snprintf(right, nr, "%s %s", band, hh_mode_str(ts.dmod_mode, ts.digital_mode));
}

/* CW RX-offset modes show the received signal frequency on screen: VFO plus/minus the sidetone
   (the same rule as UiDriver_UpdateLcdFreq in the classic display, v164's UiDriver_CWDisplayOffset).
   v171: applied to BOTH VFOs of the split line - the TX VFO used to be drawn raw. */
static uint32_t hh_cw_corrected_freq(uint32_t f)
{
    if (ts.dmod_mode == DEMOD_CW) {
        switch (ts.cw_offset_mode) {
        case CW_OFFSET_LSB_RX:
        case CW_OFFSET_USB_RX:
        case CW_OFFSET_AUTO_RX:
            if (ts.cw_lsb) {
                f -= ts.cw_sidetone_freq;
            } else {
                f += ts.cw_sidetone_freq;
            }
            break;
        default:
            break;
        }
    }
    return f;
}

static uint32_t hh_display_freq(void)
{
    return hh_cw_corrected_freq(df.tune_new);
}

/* true when the current mode shows the signal frequency on screen (VFO +/- sidetone):
   CW in one of the RX-offset display modes (the same three hh_cw_corrected_freq offsets) */
static bool hh_cw_disp_mode(void)
{
    if (ts.dmod_mode != DEMOD_CW) return false;
    return ts.cw_offset_mode == CW_OFFSET_LSB_RX || ts.cw_offset_mode == CW_OFFSET_USB_RX ||
           ts.cw_offset_mode == CW_OFFSET_AUTO_RX;
}

/* inverse of the above: the VFO dial value that makes the screen read `disp` in the current
   mode (v172; the FREQ keypad and the band-plan jump target frequencies shown on screen) */
static uint32_t hh_cw_dial_for_display(uint32_t disp)
{
    if (ts.dmod_mode == DEMOD_CW) {
        switch (ts.cw_offset_mode) {
        case CW_OFFSET_LSB_RX:
        case CW_OFFSET_USB_RX:
        case CW_OFFSET_AUTO_RX:
            if (ts.cw_lsb) return disp + ts.cw_sidetone_freq;
            return disp - ts.cw_sidetone_freq;
        default:
            break;
        }
    }
    return disp;
}

/* frequency the band chooser shows for a band memory: the stored VFO dial in the memory's
   stored mode, with the CW RX-offset display correction applied (v172: a 20m CW memory
   stored at 14059.400 reads 14.060, not 14.059) */
static uint32_t hh_band_mem_freq(uint32_t dial, uint8_t decod_mode, uint16_t band_mode)
{
    uint32_t f = dial;
    if (decod_mode != DEMOD_CW) return f;
    switch (ts.cw_offset_mode) {
    case CW_OFFSET_LSB_RX:
    case CW_OFFSET_USB_RX:
    case CW_OFFSET_AUTO_RX: {
        bool lsb = false;
        const cw_sb_t sb = RadioManagement_CWConfigValueToModeEntry(ts.cw_offset_mode)->sideband_mode;
        if (sb == CW_SB_LSB) lsb = true;
        else if (sb == CW_SB_AUTO) lsb = (f <= USB_FREQ_THRESHOLD && band_mode != BAND_MODE_60);
        f = lsb ? (f - ts.cw_sidetone_freq) : (f + ts.cw_sidetone_freq);
        break;
    }
    default:
        break;
    }
    return f;
}

/* modern frequency layout: 18x24 anti-aliased digit cells (ui_modern_freqfont.h), 3-digit
   groups separated by an 8 px gap that holds the dot, "MHz" (8x12) right after the digits */
static uint8_t  hh_freq_n;                  /* digits shown */
static uint16_t hh_freq_x[12];              /* x of each digit, most significant first */
static uint8_t  hh_freq_k[12];              /* power of ten of each digit */
static uint16_t hh_mhz_x;                   /* x of the "MHz" suffix */

static void hh_freq_layout(void)
{
    uint32_t f = hh_display_freq();
    int top = 0;
    uint32_t t = f;
    for (int k = 0; k < 10; k++) {
        if (t) top = k;
        t /= 10u;
    }
    int n = top + 1;
    int gaps = (n - 1) / 3;
    int total = n * HH_FREQ_DIGW + gaps * HH_FREQ_GAPW;
    int group = total + 4 + 24;                 /* digits + gap + "MHz" (3 chars x 8 px) */
    int x = (HH_W - group) / 2;
    if (x < 4) x = 4;
    const int x0 = x;
    for (int i = 0; i < n; i++) {
        int k = top - i;
        hh_freq_x[i] = (uint16_t)x;
        hh_freq_k[i] = (uint8_t)k;
        x += HH_FREQ_DIGW;
        if (k > 0 && (k % 3) == 0) x += HH_FREQ_GAPW;
    }
    hh_freq_n = (uint8_t)n;
    hh_mhz_x = (uint16_t)(x0 + total + 4);
}

/* power of ten of the digit matching the tuning step (0 = Hz digit, 1 = tens ...) */
static int hh_step_digit_pow(void)
{
    uint32_t step = (uint32_t)df.tuning_step;
    if (step == 0) step = 1;
    int k = 0;
    while (step >= 10u) {
        step /= 10u;
        k++;
    }
    return k;
}

/* tuning step as text like the classic step box: 1Hz, 5Hz, 10Hz, 50Hz, 100Hz, 500Hz, 1k, 5k, 9k, 10k ... */
static void hh_step_text(char* out, size_t n)
{
    uint32_t step = (uint32_t)df.tuning_step;
    if (step == 0) step = 1;
    int grp = 0;
    while (step >= 1000u) {
        step /= 1000u;
        grp++;
    }
    const char* unit = "Hz";
    if (grp == 1) unit = "k";
    else if (grp == 2) unit = "M";
    else if (grp >= 3) unit = "G";
    snprintf(out, n, "%lu%s", (unsigned long)step, unit);
}

/* frequency with dot separators for the split view: 14.030.000 */
static void hh_fmt_freq_dots(uint32_t f, char* out, size_t n)
{
    unsigned long mhz = (unsigned long)(f / 1000000u);
    unsigned long khz = (unsigned long)((f / 1000u) % 1000u);
    unsigned long hz  = (unsigned long)(f % 1000u);
    snprintf(out, n, "%lu.%03lu.%03lu", mhz, khz, hz);
}

/* frequency of the other VFO (the TX VFO in split mode): shown with the same CW sidetone
   correction as the RX VFO (v171; the classic UiDriver_UpdateLcdFreq offsets the TX frequency
   too - "verifica te rog al vfo a si b. cred ca acolo nu se aplica corectia de sidetone") */
static uint32_t hh_split_tx_freq(void)
{
    uint8_t other = is_vfo_b() ? VFO_A : VFO_B;
    return hh_cw_corrected_freq(vfo[other].band[ts.band->band_mode].dial_value);
}

/* one modern anti-aliased frequency digit (18x24 cell, lm_fm_font) drawn rotated in portrait */
static void hh_draw_freq_digit(uint16_t px, uint16_t py, uint8_t d, uint16_t fg, uint16_t bg)
{
    if (d > 9u || px + HH_FREQ_DIGW > HH_W || py + 24 > HH_H) return;
    uint16_t cx0, cw, cy0, ch;
    hh_classic_rect(px, py, HH_FREQ_DIGW, 24, &cx0, &cw, &cy0, &ch);
    const bool flip = hh_flip();
    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
    for (uint16_t r = 0; r < ch; r++) {                     /* classic row -> portrait column j */
        const uint16_t j = flip ? r : (uint16_t)(ch - 1 - r);
        for (uint16_t k = 0; k < cw; k++) {                 /* classic col -> portrait row i */
            const uint16_t i = flip ? (uint16_t)(cw - 1 - k) : k;
            const uint8_t byte = lm_fm_font[d][i][j >> 1];
            const uint8_t a = (j & 1) ? (uint8_t)(byte & 0x0Fu) : (uint8_t)(byte >> 4);
            hh_rowbuf[k] = lm_blend565(fg, bg, a);
        }
        UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, cw);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
}

/* frequency card content: optional full repaint (background + rounded card panel), then the
   digits, the group dots, "MHz" (on full repaints) and the amber step underline */
static void hh_freq_paint(bool full)
{
    uint32_t f = hh_display_freq();
    hh_freq_layout();
    const int sk = hh_step_digit_pow();
    if (full) {
        hh_begin();
        hh_fill_rect(0, HH_TOP_H, HH_W, (uint16_t)(HH_METER_Y - HH_TOP_H), HH_COL_BG);
        hh_round_rect(HH_FC_X, HH_FC_Y, HH_FC_W, HH_FC_H, 5, HH_COL_PANEL);
        hh_end();
    }
    int ux = -1;
    /* digits / dots / "MHz" / underline must be drawn inside a hh_begin()..hh_end() block,
       otherwise the classic draw block swallows every pixel (draw_depth == 0) */
    hh_begin();
    for (int i = 0; i < hh_freq_n; i++) {
        uint32_t div = 1;
        for (int j = 0; j < hh_freq_k[i]; j++) div *= 10u;
        const char ch = (char)('0' + (int)((f / div) % 10u));
        hh_draw_freq_digit(hh_freq_x[i], HH_FREQ_Y, (uint8_t)(ch - '0'), HH_COL_TEXT, HH_COL_PANEL);
        if ((int)hh_freq_k[i] == sk) ux = (int)hh_freq_x[i];
        if (i > 0 && ((int)hh_freq_k[i] % 3) == 0) {
            /* dot in the gap between the 3-digit groups, on the digit baseline */
            hh_fill_rect((uint16_t)(hh_freq_x[i] - HH_FREQ_GAPW / 2 - 1), (uint16_t)(HH_FREQ_Y + 18), 3, 3, HH_COL_TEXT);
        }
    }
    if (full) hh_text(hh_mhz_x, (uint16_t)(HH_FREQ_Y + 10), "MHz", HH_COL_LABEL, HH_COL_PANEL, HH_F_SMALL);
    if (ux >= 0) hh_fill_rect((uint16_t)ux, HH_STEP_LINE_Y, HH_FREQ_DIGW, 2, HH_COL_VALUE);
    hh_end();
    hh.freq_val_seen = f;
    hh.freq_n_seen = hh_freq_n;
    hh.step_seen = (uint32_t)df.tuning_step;
}

/* full frequency card (background, rounded card, digits, dots, "MHz", underline): on full
   screen redraws and whenever the layout changes */
static void hh_draw_freq_full(void)
{
    hh_freq_paint(true);
    hh.freq_full_seen = 1;
}

/* frequent update (tuning, step change): the card stays, the digits, dots and the step
   underline are redrawn over it - no card raster, no background fill */
static void hh_draw_freq(void)
{
    if (is_splitmode()) {
        /* split: both VFOs in the frequency card, "RX A / TX B" (or RX B / TX A after swapping) */
        uint32_t sf = hh_display_freq();
        uint32_t txf = hh_split_tx_freq();
        uint8_t vb = is_vfo_b() ? 1u : 0u;
        if (!hh.split_seen) {
            hh_begin();
            hh_round_rect(HH_FC_X, HH_FC_Y, HH_FC_W, HH_FC_H, 5, HH_COL_PANEL);
            hh_end();
        }
        char lab1[8], lab2[8], f1[16], f2[16];
        snprintf(lab1, sizeof(lab1), "RX %s", vb ? "B" : "A");
        snprintf(lab2, sizeof(lab2), "TX %s", vb ? "A" : "B");
        hh_fmt_freq_dots(sf, f1, sizeof(f1));
        hh_fmt_freq_dots(txf, f2, sizeof(f2));
        hh_begin();
        hh_fill_rect(8, 21, 224, 12, HH_COL_PANEL);     /* clear both rows (no stale digits) */
        hh_fill_rect(8, 34, 224, 12, HH_COL_PANEL);
        hh_text(10, 21, lab1, HH_COL_VALUE, HH_COL_PANEL, HH_F_MID);
        {
            uint16_t w1 = hh_text_width(f1, HH_F_MID);
            hh_text((uint16_t)(230 - w1), 21, f1, HH_COL_TEXT, HH_COL_PANEL, HH_F_MID);
        }
        hh_text(10, 34, lab2, HH_COL_CYAN, HH_COL_PANEL, HH_F_MID);
        {
            uint16_t w2 = hh_text_width(f2, HH_F_MID);
            hh_text((uint16_t)(230 - w2), 34, f2, HH_COL_TEXT, HH_COL_PANEL, HH_F_MID);
        }
        hh_end();
        hh.freq_val_seen = sf;
        hh.tx_freq_seen = txf;
        hh.vfo_b_seen = vb;
        hh.freq_n_seen = 0;
        hh.split_seen = true;
        hh.freq_full_seen = 0;
        hh.step_seen = (uint32_t)df.tuning_step;
        return;
    }
    if (hh.split_seen || !hh.freq_full_seen) {
        /* back from split view: rebuild the normal card */
        hh.split_seen = false;
        hh_draw_freq_full();
        return;
    }

    hh_freq_layout();
    if (hh.freq_n_seen != hh_freq_n) {
        hh_draw_freq_full();
        return;
    }
    hh_freq_paint(false);
}

static uint16_t hh_battery_color(uint32_t voltage)
{
    uint32_t low_power_threshold = (((ts.low_power_config & LOW_POWER_THRESHOLD_MASK) + LOW_POWER_THRESHOLD_OFFSET) * 10);
    if (voltage < low_power_threshold + 50)  return HH_COL_RED;
    if (voltage < low_power_threshold + 100) return HH_COL_ORANGE;
    if (voltage < low_power_threshold + 150) return HH_COL_YELLOW;
    return HH_COL_GREEN;
}

/* same text as the classic menu entries "CW Filter 1..4": "<filter>/<path>" e.g. "100Hz/750Hz" */
static void hh_filter_name(char* out, size_t n)
{
    const char* names[2] = { NULL, NULL };
    AudioFilter_GetNamesOfFilterPath(ts.filter_path, names);
    const char* a = (names[0] != NULL) ? names[0] : "";
    const char* b = (names[1] != NULL) ? names[1] : "";
    if (a[0] && b[0]) {
        snprintf(out, n, "%s/%s", a, b);
    } else if (b[0]) {
        snprintf(out, n, "%s", b);
    } else {
        snprintf(out, n, "%s", a);
    }
    if (n > 11 && strlen(out) > 11) out[11] = 0;    /* 11 chars x 8 px is what fits the pill */
}

/* classic DSP mode names as shown in the classic DSP box */
static void hh_dsp_mode_name(char* out, size_t n)
{
    const char* s;
    switch (ts.dsp.mode) {
    case DSP_SWITCH_OFF:           s = "OFF";      break;
    case DSP_SWITCH_NR:            s = "NR";       break;
    case DSP_SWITCH_ANR:           s = "A-NR";     break;
    case DSP_SWITCH_NOTCH:         s = "A-NOTCH";  break;
    case DSP_SWITCH_NR_AND_NOTCH:  s = "NR+NOTCH"; break;
    case DSP_SWITCH_NOTCH_MANUAL:  s = "NOTCH";    break;
    case DSP_SWITCH_PEAK_FILTER:   s = "PEAK";     break;
    default:                       s = "?";        break;
    }
    snprintf(out, n, "%s", s);
}

/* which parameter the active DSP mode has: NR strength, manual notch or peak frequency */
static uint8_t hh_dspp_kind(void)
{
    switch (ts.dsp.mode) {
    case DSP_SWITCH_NR:
    case DSP_SWITCH_NR_AND_NOTCH:
        return HH_DSPP_NR;
    case DSP_SWITCH_NOTCH_MANUAL:
        return HH_DSPP_NOTCH;
    case DSP_SWITCH_PEAK_FILTER:
        return HH_DSPP_PEAK;
    default:
        return HH_DSPP_NONE;
    }
}

static void hh_param_text(uint8_t p, char* out, size_t n)
{
    switch (p) {
    case HH_PARAM_VOL:
        snprintf(out, n, "%u", (unsigned)ts.rx_gain[RX_AUDIO_SPKR].value);
        break;
    case HH_PARAM_RFG:
        snprintf(out, n, "%d", (int)agc_wdsp_conf.thresh);
        break;
    case HH_PARAM_WPM:
        snprintf(out, n, "%u", (unsigned)ts.cw_keyer_speed);
        break;
    case HH_PARAM_FLT:
        hh_filter_name(out, n);
        break;
    case HH_PARAM_DSP:
        hh_dsp_mode_name(out, n);
        break;
    case HH_PARAM_DSPP:
        switch (hh_dspp_kind()) {
        case HH_DSPP_NR:
            snprintf(out, n, "%u", (unsigned)ts.dsp.nr_strength);
            break;
        case HH_DSPP_NOTCH:
            snprintf(out, n, "%lu", (unsigned long)ts.dsp.notch_frequency);
            break;
        case HH_DSPP_PEAK:
            snprintf(out, n, "%lu", (unsigned long)ts.dsp.peak_frequency);
            break;
        default:
            snprintf(out, n, "---");
            break;
        }
        break;
    default:
        out[0] = 0;
        break;
    }
}

static const char* hh_param_short(uint8_t p)
{
    switch (p) {
    case HH_PARAM_VOL: return "VOL";
    case HH_PARAM_RFG: return "RFG";
    case HH_PARAM_WPM: return "WPM";
    case HH_PARAM_FLT: return "FLT";
    case HH_PARAM_DSP: return "DSP";
    case HH_PARAM_DSPP:
        switch (hh_dspp_kind()) {
        case HH_DSPP_NR:    return "NR";
        case HH_DSPP_NOTCH: return "NTCH";
        case HH_DSPP_PEAK:  return "PEAK";
        default:            return "";
        }
    case HH_PARAM_LOG: return "LOG";
    default: return "?";
    }
}

/* ---------------------------------------------------------------- drawing */

/* TX power setting as shown in the classic PW box: FULL, 5W, 4W, 3W, 2W, 1W, 0.5W, 0.2W, 0.1W
   (v154: the modern screen opens the TX power chooser popup on a tap of the PWR pill; the
   handheld portrait screen keeps cycling through the same table) */
static void hh_power_text(char* out, size_t n, uint16_t* col)
{
    char pstr[8];
    UiDriver_Power2String(pstr, sizeof(pstr), ts.power);
    snprintf(out, n, "PWR: %s", pstr);
    uint16_t c = HH_COL_TEXT;
    if (RadioManagement_IsTxDisabled()) {
        c = HH_COL_DIMTXT;
    } else if (ts.tx_power_factor == 0) {
        c = HH_COL_RED;
    } else if (ts.power_modified) {
        c = HH_COL_ORANGE;
    }
    *col = c;
}

static void hh_cycle_power(void)
{
    uint8_t pl = (uint8_t)ts.power_level;
    pl++;
    if (pl >= mchf_power_levelsInfo.count) pl = 0;      /* FULL -> 5W -> 4W -> 3W -> 2W -> 1W -> 0.5W -> 0.2W -> 0.1W -> FULL */
    RadioManagement_SetPowerLevel(ts.band_effective, (power_level_t)pl);
}

/* top bar pills: battery icon + voltage at the left, then pills PWR / band / mode / RX-TX /
   VFO; boxes shared with the touch handler */
enum { HH_TP_NONE = 0, HH_TP_PWR, HH_TP_BAND, HH_TP_MODE, HH_TP_RXTX, HH_TP_VFO };
typedef struct { uint16_t x, w; uint8_t id; } hh_topbox_t;
static struct {
    hh_topbox_t b[5];
    uint8_t  n;
    uint8_t  pad, gap;
    char     volt[10], pwr[16], band[8], mode[8], rxtx[4], vfo[8];
    uint16_t vcol, pcol;
    uint8_t  tx;
    int      vx;                    /* x of the voltage text */
} hh_tb;

static void hh_top_layout(void)
{
    uint32_t v = pwmt.voltage;
    uint16_t vc = hh_battery_color(v);
    /* battery healthy = white like the reference photo; low levels keep the warning colours */
    hh_tb.vcol = (vc == HH_COL_GREEN) ? HH_COL_TEXT : vc;
    snprintf(hh_tb.volt, sizeof(hh_tb.volt), "%2lu.%02luV", (unsigned long)(v / 100u), (unsigned long)(v % 100u));
    hh_power_text(hh_tb.pwr, sizeof(hh_tb.pwr), &hh_tb.pcol);
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    snprintf(hh_tb.band, sizeof(hh_tb.band), "%s", (b != NULL && b->name != NULL) ? b->name : "");
    snprintf(hh_tb.mode, sizeof(hh_tb.mode), "%s", hh_mode_str(ts.dmod_mode, ts.digital_mode));
    hh_tb.tx = (ts.txrx_mode == TRX_MODE_TX) ? 1u : 0u;
    snprintf(hh_tb.rxtx, sizeof(hh_tb.rxtx), "%s", hh_tb.tx ? "TX" : "RX");
    snprintf(hh_tb.vfo, sizeof(hh_tb.vfo), "VFO %c", is_vfo_b() ? 'B' : 'A');
    const char* txt[5] = { hh_tb.pwr, hh_tb.band, hh_tb.mode, hh_tb.rxtx, hh_tb.vfo };
    const uint8_t ids[5] = { HH_TP_PWR, HH_TP_BAND, HH_TP_MODE, HH_TP_RXTX, HH_TP_VFO };
    hh_tb.vx = HH_BAT_X + HH_BAT_W + 2;
    const int start = hh_tb.vx + (int)strlen(hh_tb.volt) * 7 + 1 + 3;
    hh_tb.n = 5;
    for (uint8_t pad = 3; pad >= 2; pad--) {
        for (uint8_t gap = 2; gap >= 1; gap--) {
            int x = start;
            for (int i = 0; i < 5; i++) {
                int w = (int)strlen(txt[i]) * 7 + 1 + 2 * (int)pad;     /* 8x8 font: advance 7, last glyph 8 */
                hh_tb.b[i].x = (uint16_t)x;
                hh_tb.b[i].w = (uint16_t)w;
                hh_tb.b[i].id = ids[i];
                x += w + (int)gap;
            }
            if (x - (int)gap <= HH_W - 1) {
                hh_tb.pad = pad;
                hh_tb.gap = gap;
                return;
            }
        }
    }
    /* still too wide (very long PWR text): tighter layout */
    {
        int x = start;
        for (int i = 0; i < 5; i++) {
            int w = (int)strlen(txt[i]) * 7 + 5;
            hh_tb.b[i].x = (uint16_t)x;
            hh_tb.b[i].w = (uint16_t)w;
            hh_tb.b[i].id = ids[i];
            x += w + 1;
        }
        hh_tb.pad = 2;
        hh_tb.gap = 1;
    }
}

/* battery icon: outline frame 18x9 with a nub and a proportional fill inside (white when healthy) */
static void hh_draw_battery(uint16_t col)
{
    const uint16_t x = HH_BAT_X, y = HH_BAT_Y;
    hh_fill_rect((uint16_t)(x + 1), y, 16, 1, col);                    /* top */
    hh_fill_rect((uint16_t)(x + 1), (uint16_t)(y + 8), 16, 1, col);    /* bottom */
    hh_fill_rect(x, (uint16_t)(y + 1), 1, 7, col);                     /* left */
    hh_fill_rect((uint16_t)(x + 17), (uint16_t)(y + 1), 1, 7, col);    /* right */
    hh_fill_rect((uint16_t)(x + 18), (uint16_t)(y + 3), 2, 3, col);    /* nub */
    {
        uint32_t v = pwmt.voltage;
        int frac = 0;
        if (v > 960) frac = (int)((v - 960) * 100 / (1260 - 960));    /* 3S Li-ion: 9.6 V .. 12.6 V */
        if (frac < 0) frac = 0;
        if (frac > 100) frac = 100;
        int fw = (14 * frac) / 100;
        if (frac > 0 && fw == 0) fw = 1;
        if (fw > 0) hh_fill_rect((uint16_t)(x + 2), (uint16_t)(y + 2), (uint16_t)fw, 5, col);
    }
}

static void hh_draw_top(void)
{
    hh_top_layout();
    char sig[80];
    snprintf(sig, sizeof(sig), "%s|%s|%s|%s|%s|%u|%u", hh_tb.volt, hh_tb.pwr, hh_tb.band, hh_tb.mode,
             hh_tb.vfo, (unsigned)hh_tb.vcol, (unsigned)hh_tb.pcol);
    if (strcmp(sig, hh.top_sig) == 0) return;

    const char* txt[5] = { hh_tb.pwr, hh_tb.band, hh_tb.mode, hh_tb.rxtx, hh_tb.vfo };
    hh_begin();
    hh_fill_rect(0, 0, HH_W, HH_TOP_H, HH_COL_BG);
    hh_draw_battery(hh_tb.vcol);
    hh_text((uint16_t)hh_tb.vx, 3, hh_tb.volt, hh_tb.vcol, HH_COL_BG, HH_F_TINY);
    for (int i = 0; i < (int)hh_tb.n; i++) {
        const uint16_t x = hh_tb.b[i].x, w = hh_tb.b[i].w;
        hh_round_rect(x, HH_TOP_PILL_Y, w, HH_TOP_PILL_H, 3, HH_COL_PILL);
        uint16_t tc = HH_COL_TEXT;
        if (hh_tb.b[i].id == HH_TP_PWR) tc = hh_tb.pcol;
        else if (hh_tb.b[i].id == HH_TP_RXTX && hh_tb.tx) tc = HH_COL_RED;
        hh_text((uint16_t)(x + hh_tb.pad), 3, txt[i], tc, HH_COL_PILL, HH_F_TINY);
    }
    hh_end();
    snprintf(hh.top_sig, sizeof(hh.top_sig), "%s", sig);
}

static void hh_draw_freq(void);   /* see above */

/* smooth colour blend a -> b, t = 0..256 */
static uint16_t hh_lerp565(uint16_t a, uint16_t b, int t)
{
    int ar = (a >> 11) & 0x1F, ag = (a >> 5) & 0x3F, ab = a & 0x1F;
    int br = (b >> 11) & 0x1F, bg = (b >> 5) & 0x3F, bb = b & 0x1F;
    int r = ar + (((br - ar) * t) >> 8);
    int g = ag + (((bg - ag) * t) >> 8);
    int bl = ab + (((bb - ab) * t) >> 8);
    return (uint16_t)((r << 11) | (g << 5) | bl);
}

/* handheld waterfall palette (fixed, Xiegu X6100/X6200 style blue): deep navy -> blue -> azure ->
   cyan -> near white. Index 64 is the centre/tuning marker line colour. The handheld screen no
   longer follows the classic "Wfall Colours" setting; the scope next to it is fixed green. */
static uint16_t hh_wf_pal_blue[NUMBER_WATERFALL_COLOURS + 1];
static bool hh_wf_pal_blue_ready;
static const uint16_t* hh_waterfall_palette(void)
{
    if (!hh_wf_pal_blue_ready) {
        const uint16_t c0 = HH_RGB565(0, 0, 8);
        const uint16_t c1 = HH_RGB565(0, 40, 160);
        const uint16_t c2 = HH_RGB565(0, 112, 236);
        const uint16_t c3 = HH_RGB565(72, 198, 255);
        const uint16_t c4 = HH_RGB565(234, 250, 255);
        for (int i = 0; i < NUMBER_WATERFALL_COLOURS; i++) {
            const int t = i * 256 / (NUMBER_WATERFALL_COLOURS - 1);
            uint16_t col;
            if (t < 80) col = hh_lerp565(c0, c1, t * 256 / 80);
            else if (t < 140) col = hh_lerp565(c1, c2, (t - 80) * 256 / 60);
            else if (t < 200) col = hh_lerp565(c2, c3, (t - 140) * 256 / 60);
            else col = hh_lerp565(c3, c4, (t - 200) * 256 / 56);
            hh_wf_pal_blue[i] = col;
        }
        hh_wf_pal_blue[NUMBER_WATERFALL_COLOURS] = HH_RGB565(255, 176, 56);   /* marker line */
        hh_wf_pal_blue_ready = true;
    }
    return hh_wf_pal_blue;
}

/* S-meter / power segment gradient: cyan -> green -> yellow -> orange -> red (f = 0..100) */
static uint16_t hh_smeter_color(int f)
{
    const uint16_t c0 = HH_RGB565(70, 205, 235);
    const uint16_t c1 = HH_RGB565(95, 225, 160);
    const uint16_t c2 = HH_RGB565(110, 220, 115);
    const uint16_t c3 = HH_RGB565(240, 220, 75);
    const uint16_t c4 = HH_RGB565(250, 150, 55);
    const uint16_t c5 = HH_RGB565(240, 80, 70);
    if (f <= 20) return hh_lerp565(c0, c1, (f * 256) / 20);
    if (f <= 40) return hh_lerp565(c1, c2, ((f - 20) * 256) / 20);
    if (f <= 60) return hh_lerp565(c2, c3, ((f - 40) * 256) / 20);
    if (f <= 80) return hh_lerp565(c3, c4, ((f - 60) * 256) / 20);
    return hh_lerp565(c4, c5, ((f - 80) * 256) / 20);
}

/* per-mille position along the S-meter bar for the S-count (same scale as the classic S-meter) */
static uint16_t hh_sm_pos(uint32_t cnt)
{
    static const uint16_t acnt[8] = { 2, 6, 10, 14, 18, 22, 26, 30 };
    static const uint16_t apos[8] = { 30, 180, 270, 355, 430, 570, 770, 915 };
    if (cnt <= 1) return 0;
    if (cnt <= acnt[0]) return apos[0];
    if (cnt >= acnt[7]) {
        if (cnt == acnt[7]) return apos[7];
        uint32_t p = apos[7] + (cnt - 30u) * (1000u - apos[7]) / 3u;
        return (uint16_t)(p > 1000u ? 1000u : p);
    }
    for (int i = 0; i < 7; i++) {
        if (cnt >= acnt[i] && cnt <= acnt[i + 1]) {
            uint32_t p = apos[i] + (cnt - acnt[i]) * (uint32_t)(apos[i + 1] - apos[i]) / (uint32_t)(acnt[i + 1] - acnt[i]);
            return (uint16_t)p;
        }
    }
    return apos[7];
}

/* segmented horizontal bar in ONE classic window (portrait columns = classic rows): nseg segments
   of HH_SM_SEGW px with HH_SM_SEGG px gaps, 1 px rounded corners, fill colours from segcol[] */
static void hh_segbar(uint16_t x0, uint16_t y, int nseg, const uint16_t* segcol)
{
    const int W = nseg * (HH_SM_SEGW + HH_SM_SEGG) - HH_SM_SEGG;
    uint16_t cx0, cw, cy0, ch;
    hh_classic_rect(x0, y, (uint16_t)W, HH_METER_BAR_H, &cx0, &cw, &cy0, &ch);
    const bool flip = hh_flip();
    hh_begin();     /* the bar is also called outside a draw block (classic draw block would swallow it) */
    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
    for (uint16_t r = 0; r < ch; r++) {
        const uint16_t dx = flip ? r : (uint16_t)(ch - 1 - r);
        const int seg = (int)dx / (HH_SM_SEGW + HH_SM_SEGG);
        const int off = (int)dx % (HH_SM_SEGW + HH_SM_SEGG);
        const bool in_seg = (seg < nseg && off < HH_SM_SEGW);
        const uint16_t col = in_seg ? segcol[seg] : HH_COL_BG;
        for (uint16_t k = 0; k < cw; k++) {
            const uint16_t j = flip ? (uint16_t)(cw - 1 - k) : k;     /* local portrait row, 0 = top */
            uint16_t c = col;
            if (in_seg && (off == 0 || off == HH_SM_SEGW - 1) && (j == 0 || j == HH_METER_BAR_H - 1)) c = HH_COL_BG;
            hh_rowbuf[k] = c;
        }
        UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, cw);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* partial redraw of a segmented bar: only the segments sa..sb (inclusive) of the full bar
   (nseg segments, colours segcol[]) are painted - used to update just the segments whose lit
   state changed instead of flashing the whole bar on every S-meter update */
static void hh_segbar_span(uint16_t x0, uint16_t y, uint8_t sa, uint8_t sb, const uint16_t* segcol)
{
    if (sb < sa) return;
    const int pitch = HH_SM_SEGW + HH_SM_SEGG;
    const uint16_t px0 = (uint16_t)(x0 + (uint16_t)sa * pitch);
    const uint16_t subw = (uint16_t)((int)(sb - sa) * pitch + HH_SM_SEGW);
    uint16_t cx0, cw, cy0, ch;
    hh_classic_rect(px0, y, subw, HH_METER_BAR_H, &cx0, &cw, &cy0, &ch);
    const bool flip = hh_flip();
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
    for (uint16_t r = 0; r < ch; r++) {
        const uint16_t dx = flip ? r : (uint16_t)(ch - 1 - r);
        const int seg = (int)sa + (int)dx / pitch;
        const int off = (int)dx % pitch;
        const bool in_seg = (off < HH_SM_SEGW);
        const uint16_t col = in_seg ? segcol[seg] : HH_COL_BG;
        for (uint16_t k = 0; k < cw; k++) {
            const uint16_t j = flip ? (uint16_t)(cw - 1 - k) : k;
            uint16_t c = col;
            if (in_seg && (off == 0 || off == HH_SM_SEGW - 1) && (j == 0 || j == HH_METER_BAR_H - 1)) c = HH_COL_BG;
            hh_rowbuf[k] = c;
        }
        UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, cw);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* condensed 4x8 text (lm_cf_font) in portrait: n chars x 5 px, 8 px high, ONE classic window */
static void hh_text_cf(uint16_t px, uint16_t py, const char* s, uint16_t fg, uint16_t bg)
{
    if (s == NULL || s[0] == 0 || px >= HH_W || (uint32_t)py + 8u > HH_H) return;
    uint16_t n = (uint16_t)strlen(s);
    if ((uint32_t)px + (uint32_t)n * 5u > HH_W) n = (uint16_t)((HH_W - px) / 5u);
    if (n == 0) return;
    const uint16_t w = (uint16_t)(n * 5u);
    uint16_t cx0, cw, cy0, ch;
    hh_classic_rect(px, py, w, 8, &cx0, &cw, &cy0, &ch);     /* cw = 8, ch = w */
    const bool flip = hh_flip();
    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
    for (uint16_t r = 0; r < ch; r++) {
        const uint16_t dx = flip ? r : (uint16_t)(ch - 1 - r);
        const uint16_t ci = dx / 5u, cc = dx % 5u;
        unsigned char c = ' ';
        if (ci < n) {
            c = (unsigned char)s[ci];
            if (c < 32u || c > 127u) c = ' ';
        }
        for (uint16_t k = 0; k < cw; k++) {
            const uint16_t i = flip ? (uint16_t)(cw - 1 - k) : k;    /* portrait row 0..7 */
            bool on = false;
            if (cc < 4u) {
                const uint8_t bits = lm_cf_font[c - 32u][i];
                on = ((bits >> (7 - cc)) & 1u) != 0;
            }
            hh_rowbuf[k] = on ? fg : bg;
        }
        UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, cw);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
}

/* static parts of the meter block: background, separator, labels, STEP text (right-aligned to
   the separator), scale labels + SWR zones bar. No numeric S-meter / SWR readings any more:
   the scales under the bars show the values and the text line stays static (no flicker). */
static void hh_meters_static(bool tx, const char* stepbuf)
{
    hh_begin();
    hh_fill_rect(0, HH_METER_Y, HH_W, HH_METER_H, HH_COL_BG);
    hh_fill_rect(HH_METER_SEP_X, (uint16_t)(HH_METER_Y + 1), 1, (uint16_t)(HH_METER_H - 2), HH_COL_PANEL_BRD);
    hh_text(2, (uint16_t)(HH_METER_Y + 3), tx ? "PWR" : "S-METER", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    hh_text(149, (uint16_t)(HH_METER_Y + 3), "SWR:", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    /* STEP text (condensed) right-aligned to the separator: "STEP 100Hz" */
    const int fstw = (5 + (int)strlen(stepbuf)) * 5;
    int stepx = HH_METER_SEP_X - 1 - fstw;
    if (stepx < 56) stepx = 56;
    hh_text_cf((uint16_t)stepx, (uint16_t)(HH_METER_Y + 3), "STEP ", HH_COL_LABEL, HH_COL_BG);
    hh_text_cf((uint16_t)(stepx + 25), (uint16_t)(HH_METER_Y + 3), stepbuf, HH_COL_TEXT, HH_COL_BG);
    hh.step_tap_x0 = (uint16_t)stepx;
    /* scale labels under the S-meter / power bar */
    if (!tx) {
        static const char* const lab[7] = { "S1", "3", "5", "7", "9", "+20", "+40" };
        static const uint16_t pos[7] = { 30, 180, 270, 355, 430, 570, 770 };
        for (int i = 0; i < 7; i++) {
            const int w = (int)strlen(lab[i]) * 7 + 1;
            const int cx = HH_SM_X0 + (int)(((uint32_t)pos[i] * (HH_SM_BW - 1u)) / 1000u);
            int x = cx - w / 2;
            if (x < 1) x = 1;
            if (x + w > HH_SM_X0 + HH_SM_BW) x = HH_SM_X0 + HH_SM_BW - w;
            hh_text((uint16_t)x, HH_METER_LAB_Y, lab[i], HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
        }
        hh_text((uint16_t)(HH_SM_X0 + HH_SM_BW - 15), HH_METER_LAB_Y, "dB", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    } else {
        static const char* const lab[5] = { "0", "1", "2", "3", "4" };
        for (int i = 0; i < 5; i++) {
            const int cx = HH_SM_X0 + (int)(((uint32_t)i * (HH_SM_BW - 1u)) / 5u);
            int x = cx - 3;
            if (x < 1) x = 1;
            hh_text((uint16_t)x, HH_METER_LAB_Y, lab[i], HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
        }
        hh_text((uint16_t)(HH_SM_X0 + HH_SM_BW - 15), HH_METER_LAB_Y, "5W", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    }
    /* SWR scale labels 1.0 / 1.5 / 2.0 / 3.0 under the SWR bar */
    hh_text(147, HH_METER_LAB_Y, "1.0", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    hh_text(170, HH_METER_LAB_Y, "1.5", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    hh_text(193, HH_METER_LAB_Y, "2.0", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    hh_text(216, HH_METER_LAB_Y, "3.0", HH_COL_LABEL, HH_COL_BG, HH_F_TINY);
    hh_end();
    /* SWR zones bar (green 1.0..1.5, yellow 1.5..2.0, red 2.0..3.0) */
    uint16_t sc[HH_SWR_NSEG];
    for (int i = 0; i < HH_SWR_NSEG; i++) sc[i] = (i < 3) ? HH_COL_GREEN : ((i < 6) ? HH_COL_YELLOW : HH_COL_RED);
    hh_segbar(HH_SWR_X0, HH_METER_BAR_Y, HH_SWR_NSEG, sc);
    hh.sm_bar_valid = 0;                    /* the bars repaint in full after a static redraw */
    hh.swr_mark_seen = 0xFFFF;
}

static void hh_draw_meters(bool force)
{
    const bool tx = (ts.txrx_mode == TRX_MODE_TX);
    char stepbuf[12];
    hh_step_text(stepbuf, sizeof(stepbuf));

    int cnt = (int)sm.s_count;
    if (cnt < 1) cnt = 1;
    if (cnt > 33) cnt = 33;
    float pwr = swrm.fwd_pwr;
    if (!(pwr >= 0.0f)) pwr = 0.0f;
    int pfrac = (int)(pwr * 20.0f);                  /* 5 W full scale */
    if (pfrac < 0) pfrac = 0;
    if (pfrac > 100) pfrac = 100;

    /* lit segments of the S-meter (RX) or TX power bar */
    int lit;
    if (!tx) {
        lit = ((int)hh_sm_pos((uint32_t)cnt) * HH_SM_NSEG + 500) / 1000;
    } else {
        lit = (pfrac * HH_SM_NSEG + 50) / 100;
    }
    if (lit < 1) lit = 1;
    if (lit > HH_SM_NSEG) lit = HH_SM_NSEG;

    /* SWR marker: live in TX when power is present, the last measured value stays in RX */
    float swr = swrm.vswr;
    bool swr_valid = (swr >= 1.0f) && (tx ? (pwr > 0.05f) : (swr <= 20.0f));
    uint16_t swr_mx = 0xFFFF;
    if (swr_valid) {
        float f = (swr - 1.0f) / 2.0f;               /* 1.0 .. 3.0 full scale */
        if (f < 0.0f) f = 0.0f;
        if (f > 1.0f) f = 1.0f;
        swr_mx = (uint16_t)(HH_SWR_X0 + (int)(f * (float)(HH_SWR_BW - 2)));
    }

    char sig[32];
    snprintf(sig, sizeof(sig), "%d|%d|%u", tx ? 1 : 0, lit, (unsigned)swr_mx);
    if (!force && strcmp(sig, hh.meter_sig) == 0) return;

    char ssig[20];
    snprintf(ssig, sizeof(ssig), "%d|%s", tx ? 1 : 0, stepbuf);
    if (force || strcmp(ssig, hh.meter_static_sig) != 0 || hh.meter_tx_seen != (tx ? 1u : 0u)) {
        hh.meter_static_sig[0] = 0;          /* hh_meters_static updates step_tap_x0 and bar flags */
        hh_meters_static(tx, stepbuf);
        snprintf(hh.meter_static_sig, sizeof(hh.meter_static_sig), "%s", ssig);
        hh.meter_tx_seen = tx ? 1u : 0u;
    }
    snprintf(hh.meter_sig, sizeof(hh.meter_sig), "%s", sig);

    /* S-meter / TX power bar: full paint the first time or after a static redraw; afterwards
       only the segments whose lit state changed (no whole-bar flashing on S-meter updates) */
    {
        uint16_t sc[HH_SM_NSEG];
        for (int i = 0; i < HH_SM_NSEG; i++) {
            sc[i] = (i < lit) ? hh_smeter_color((i * 100) / (HH_SM_NSEG - 1)) : HH_COL_TRACK;
        }
        if (!hh.sm_bar_valid) {
            hh_segbar(HH_SM_X0, HH_METER_BAR_Y, HH_SM_NSEG, sc);
            hh.sm_bar_valid = 1;
            hh.sm_lit_seen = (uint8_t)lit;
        } else if ((int)hh.sm_lit_seen != lit) {
            const uint8_t a = (hh.sm_lit_seen < lit) ? hh.sm_lit_seen : (uint8_t)lit;
            const uint8_t b = (hh.sm_lit_seen > lit) ? hh.sm_lit_seen : (uint8_t)lit;
            hh_segbar_span(HH_SM_X0, HH_METER_BAR_Y, a, (uint8_t)(b - 1u), sc);
            hh.sm_lit_seen = (uint8_t)lit;
        }
    }
    /* SWR bar: the zones are static (drawn by hh_meters_static); repaint them + the white marker
       only when the marker position changed (TX only, slow) */
    if (swr_mx != hh.swr_mark_seen || force) {
        uint16_t sz[HH_SWR_NSEG];
        for (int i = 0; i < HH_SWR_NSEG; i++) sz[i] = (i < 3) ? HH_COL_GREEN : ((i < 6) ? HH_COL_YELLOW : HH_COL_RED);
        hh_segbar(HH_SWR_X0, HH_METER_BAR_Y, HH_SWR_NSEG, sz);
        if (swr_mx != 0xFFFF) {
            hh_begin();
            hh_fill_rect(swr_mx, HH_METER_BAR_Y, 2, HH_METER_BAR_H, HH_COL_TEXT);
            hh_end();
        }
        hh.swr_mark_seen = swr_mx;
    }
}

/* compact filter text for the BW pill: "500/750", "2.7k/2.8k", "2.9k/AM/SAM"; with_hz appends
   "Hz" only when the filter names themselves end in Hz (500/750Hz, 2.7k/2.8kHz) */
static void hh_filter_compact(char* out, size_t n, bool with_hz)
{
    const char* names[2] = { NULL, NULL };
    AudioFilter_GetNamesOfFilterPath(ts.filter_path, names);
    const char* a = (names[0] != NULL) ? names[0] : "";
    const char* b = (names[1] != NULL) ? names[1] : "";
    char base[20];
    size_t o = 0;
    base[0] = 0;
    for (int part = 0; part < 2; part++) {
        const char* s = (part == 0) ? a : b;
        if (part == 1 && a[0] && b[0] && o + 1 < sizeof(base)) base[o++] = '/';
        for (size_t i = 0; s[i] != 0 && o + 1 < sizeof(base); ) {
            if (s[i] == 'H' && s[i + 1] == 'z') { i += 2; continue; }
            base[o++] = s[i++];
        }
    }
    base[o] = 0;
    const char* last = (b[0] != 0) ? b : a;
    const size_t ll = strlen(last);
    const bool ends_hz = (ll >= 2 && last[ll - 2] == 'H' && last[ll - 1] == 'z');
    if (with_hz && ends_hz) snprintf(out, n, "%sHz", base);
    else snprintf(out, n, "%s", base);
}

/* DSP mode name for the DSP pill: full names ("NR+NOTCH", "A-NOTCH") or compact ones for the
   tight cases ("NR+NT", "A-NTCH") */
static void hh_dsp_pill_name(char* out, size_t n, bool shortf)
{
    const char* s;
    switch (ts.dsp.mode) {
    case DSP_SWITCH_OFF:          s = "OFF";      break;
    case DSP_SWITCH_NR:           s = "NR";       break;
    case DSP_SWITCH_ANR:          s = "A-NR";     break;
    case DSP_SWITCH_NOTCH:        s = shortf ? "A-NTCH" : "A-NOTCH"; break;
    case DSP_SWITCH_NR_AND_NOTCH: s = shortf ? "NR+NT" : "NR+NOTCH"; break;
    case DSP_SWITCH_NOTCH_MANUAL: s = "NOTCH";    break;
    case DSP_SWITCH_PEAK_FILTER:  s = "PEAK";     break;
    default:                      s = "?";        break;
    }
    snprintf(out, n, "%s", s);
}

/* pill geometry:
   row 0: VOL | RFG | WPM (equal widths; when the active DSP mode has a parameter a 4th pill
          NR/NT/PK + value joins the row and the icons are dropped so everything still fits)
   row 1: BW | DSP | LOG   (LOG has a fixed slot at the right; BW + DSP share the rest with the
          compact text fallbacks) */
static void hh_pills_layout(void)
{
    memset(&hh_pl, 0, sizeof(hh_pl));
    const int x0 = HH_PILL_X0, xr = HH_PILL_RIGHT, avail = xr - x0;   /* 4..236 = 232 px */
    const int gap = 2;

    /* row 0 */
    const bool has_dspp = (hh_dspp_kind() != HH_DSPP_NONE);
    const int n1 = has_dspp ? 4 : 3;
    const int base_w = (avail - (n1 - 1) * gap) / n1;         /* 76 (3 pills) / 56 (4 pills) */
    const int rem = (avail - (n1 - 1) * gap) - base_w * n1;
    {
        uint8_t ids[4];
        int nid = 0;
        ids[nid++] = HH_PARAM_VOL;
        ids[nid++] = HH_PARAM_RFG;
        if (has_dspp) ids[nid++] = HH_PARAM_DSPP;
        ids[nid++] = HH_PARAM_WPM;
        int x = x0;
        for (int i = 0; i < nid; i++) {
            const int ww = base_w + ((i < rem) ? 1 : 0);
            hh_pl.x[ids[i]] = (uint16_t)x;
            hh_pl.y[ids[i]] = HH_ROW1_Y;
            hh_pl.w[ids[i]] = (uint16_t)ww;
            x += ww + gap;
        }
        const uint8_t icons = (n1 == 3) ? 1u : 0u;
        hh_pl.vol_icon = icons;
        hh_pl.rfg_icon = icons;
        hh_pl.wpm_icon = icons;
    }
    if (has_dspp) {
        const char* nm = "NR";
        switch (hh_dspp_kind()) {
        case HH_DSPP_NOTCH: nm = "NT"; break;
        case HH_DSPP_PEAK:  nm = "PK"; break;
        default: break;
        }
        snprintf(hh_pl.dspp_name, sizeof(hh_pl.dspp_name), "%s", nm);
        hh_param_text(HH_PARAM_DSPP, hh_pl.dspp_val, sizeof(hh_pl.dspp_val));
        snprintf(hh_pl.dspp, sizeof(hh_pl.dspp), "%s %s", hh_pl.dspp_name, hh_pl.dspp_val);
    }

    /* row 1 */
    char bw_hz[20], bw_no[20], dsp_long[20], dsp_short[20];
    char f1[14], f2[14], dn[16];
    hh_filter_compact(f1, sizeof(f1), true);
    hh_filter_compact(f2, sizeof(f2), false);
    snprintf(bw_hz, sizeof(bw_hz), "BW: %s", f1);
    snprintf(bw_no, sizeof(bw_no), "BW: %s", f2);
    hh_dsp_pill_name(dn, sizeof(dn), false);
    snprintf(dsp_long, sizeof(dsp_long), "DSP: %s", dn);
    hh_dsp_pill_name(dn, sizeof(dn), true);
    snprintf(dsp_short, sizeof(dsp_short), "DSP: %s", dn);

    const int log_w = 46;
    const int avail2 = avail - log_w - 2 * gap;               /* BW + DSP = 182 px */
    const char* bw = bw_no;
    const char* dsp = dsp_short;
    int pad = 2;
    int wb = 0, wd = 0;
    for (int lvl = 0; lvl < 5; lvl++) {
        bw = (lvl <= 1) ? bw_hz : bw_no;
        dsp = (lvl <= 2) ? dsp_long : dsp_short;
        pad = (lvl >= 4) ? 1 : ((lvl >= 3) ? 2 : 3);
        wd = pad + (int)strlen(dsp) * 7 + pad;
        wb = avail2 - wd;
        if (wb >= pad + (int)strlen(bw) * 7 + pad) break;
    }
    snprintf(hh_pl.bw, sizeof(hh_pl.bw), "%s", bw);
    snprintf(hh_pl.dsp, sizeof(hh_pl.dsp), "%s", dsp);
    /* extreme case: shorten the DSP text from the right so BW keeps its room */
    while (wb < pad + (int)strlen(hh_pl.bw) * 7 + pad && strlen(hh_pl.dsp) > 4) {
        const size_t l = strlen(hh_pl.dsp);
        hh_pl.dsp[l - 1] = 0;
        wd = pad + (int)strlen(hh_pl.dsp) * 7 + pad;
        wb = avail2 - wd;
    }
    if (wb < 40) wb = 40;
    hh_pl.x[HH_PARAM_FLT] = (uint16_t)x0;
    hh_pl.y[HH_PARAM_FLT] = HH_ROW2_Y;
    hh_pl.w[HH_PARAM_FLT] = (uint16_t)wb;
    hh_pl.x[HH_PARAM_DSP] = (uint16_t)(x0 + wb + gap);
    hh_pl.y[HH_PARAM_DSP] = HH_ROW2_Y;
    hh_pl.w[HH_PARAM_DSP] = (uint16_t)wd;
    hh_pl.x[HH_PARAM_LOG] = (uint16_t)(xr - log_w);
    hh_pl.y[HH_PARAM_LOG] = HH_ROW2_Y;
    hh_pl.w[HH_PARAM_LOG] = (uint16_t)log_w;
}

static void hh_draw_controls(void)
{
    char vals[192];
    vals[0] = 0;
    hh_pills_layout();
    {
        /* pill widths are adaptive: when the geometry changes, clear both pill rows first so
           no part of an older, wider pill stays on screen */
        char lsig[160];
        int lp = 0;
        for (uint8_t p = 0; p < HH_PARAM_NUM; p++) {
            lp += snprintf(lsig + lp, sizeof(lsig) - (size_t)lp, "%u,%u,%u;", (unsigned)hh_pl.x[p],
                           (unsigned)hh_pl.y[p], (unsigned)hh_pl.w[p]);
        }
        if (strcmp(lsig, hh.pill_lay_sig) != 0) {
            snprintf(hh.pill_lay_sig, sizeof(hh.pill_lay_sig), "%s", lsig);
            hh_begin();
            hh_fill_rect(0, HH_ROW1_Y, HH_W, (uint16_t)(HH_ROW2_Y + HH_PILL_H - HH_ROW1_Y), HH_COL_BG);
            hh_end();
            memset(hh.pill_sig, 0, sizeof(hh.pill_sig));
        }
    }

    for (uint8_t p = 0; p < HH_PARAM_NUM; p++) {
        const uint16_t bx = hh_pl.x[p], by = hh_pl.y[p], bw = hh_pl.w[p];
        if (bw == 0) continue;
        char val[20];
        char sig[28];
        const bool sel = (hh.param == p);
        hh_param_text(p, val, sizeof(val));

        switch (p) {
        case HH_PARAM_FLT: snprintf(sig, sizeof(sig), "%u|%s|%u", sel ? 1u : 0u, hh_pl.bw, (unsigned)bw); break;
        case HH_PARAM_DSP: snprintf(sig, sizeof(sig), "%u|%s|%u", sel ? 1u : 0u, hh_pl.dsp, (unsigned)bw); break;
        case HH_PARAM_WPM: snprintf(sig, sizeof(sig), "%u|%s|%u", sel ? 1u : 0u, hh_pl.wpm, (unsigned)hh_pl.wpm_icon); break;
        case HH_PARAM_DSPP: snprintf(sig, sizeof(sig), "%u|%s", sel ? 1u : 0u, hh_pl.dspp); break;
        default: snprintf(sig, sizeof(sig), "%u|%s|%u", sel ? 1u : 0u, val, (unsigned)bw); break;
        }
        {
            size_t l = strlen(vals);
            snprintf(vals + l, sizeof(vals) - l, "%u:%s;", (unsigned)p, sig);
        }
        if (strcmp(sig, hh.pill_sig[p]) == 0) continue;
        snprintf(hh.pill_sig[p], sizeof(hh.pill_sig[p]), "%s", sig);

        const uint16_t bg  = sel ? HH_COL_VALUE : HH_COL_PILL;
        const uint16_t tcol = sel ? HH_COL_BG : HH_COL_TEXT;
        const uint16_t lcol = sel ? HH_COL_BG : HH_COL_LABEL;
        const uint16_t ty = (uint16_t)(by + 6);        /* 8x8 text vertically centred in the 20 px pill */

        hh_begin();
        hh_round_rect(bx, by, bw, HH_PILL_H, 5, bg);
        switch (p) {
        case HH_PARAM_VOL:
            if (hh_pl.vol_icon) {
                hh_icon(HH_ICON_VOL, (uint16_t)(bx + 4), (uint16_t)(by + 4), lcol, bg);
                hh_text((uint16_t)(bx + 19), ty, "VOL", lcol, bg, HH_F_TINY);
                hh_text((uint16_t)(bx + 19 + 4 * 7), ty, val, tcol, bg, HH_F_TINY);
            } else {
                hh_text((uint16_t)(bx + 3), ty, "VOL", lcol, bg, HH_F_TINY);
                hh_text((uint16_t)(bx + 3 + 4 * 7), ty, val, tcol, bg, HH_F_TINY);
            }
            break;
        case HH_PARAM_RFG:
            if (hh_pl.rfg_icon) {
                hh_icon(HH_ICON_RFG, (uint16_t)(bx + 4), (uint16_t)(by + 4), lcol, bg);
                hh_text((uint16_t)(bx + 19), ty, "RFG", lcol, bg, HH_F_TINY);
                hh_text((uint16_t)(bx + 19 + 4 * 7), ty, val, tcol, bg, HH_F_TINY);
            } else {
                hh_text((uint16_t)(bx + 3), ty, "RFG", lcol, bg, HH_F_TINY);
                hh_text((uint16_t)(bx + 3 + 4 * 7), ty, val, tcol, bg, HH_F_TINY);
            }
            break;
        case HH_PARAM_DSPP:
            hh_text((uint16_t)(bx + 3), ty, hh_pl.dspp_name, lcol, bg, HH_F_TINY);
            hh_text((uint16_t)(bx + 3 + (int)strlen(hh_pl.dspp_name) * 7 + 3), ty, hh_pl.dspp_val, tcol, bg, HH_F_TINY);
            break;
        case HH_PARAM_WPM:
            if (hh_pl.wpm_icon) {
                hh_icon(HH_ICON_WPM, (uint16_t)(bx + 4), (uint16_t)(by + 4), lcol, bg);
                hh_text((uint16_t)(bx + 19), ty, "WPM", lcol, bg, HH_F_TINY);
                hh_text((uint16_t)(bx + 19 + 4 * 7), ty, val, tcol, bg, HH_F_TINY);
            } else {
                hh_text((uint16_t)(bx + 3), ty, "WPM", lcol, bg, HH_F_TINY);
                hh_text((uint16_t)(bx + 3 + 4 * 7), ty, val, tcol, bg, HH_F_TINY);
            }
            break;
        case HH_PARAM_FLT:
            hh_text((uint16_t)(bx + 4), ty, hh_pl.bw, tcol, bg, HH_F_TINY);
            break;
        case HH_PARAM_DSP:
            hh_text((uint16_t)(bx + 4), ty, hh_pl.dsp, tcol, bg, HH_F_TINY);
            break;
        case HH_PARAM_LOG:
            hh_text_centered(bx, ty, bw, "LOG", HH_COL_VALUE, bg, HH_F_TINY);
            break;
        default:
            break;
        }
        hh_end();
    }
    snprintf(hh.ctl_sig, sizeof(hh.ctl_sig), "%u|%s", (unsigned)hh.param, vals);
}

/* (the old bottom button row MENU / SPLIT / VFO A/B / TUNE was removed: not useful in portable
   handheld operation. Its space went to the scope/waterfall area; the physical encoders
   default to VOL / RFG / WPM, see UiDriver_HandheldEncoderDefaults().) */

static bool hh_touch_calibrated(void)
{
    if (ts.tp == NULL || !ts.tp->present) return false;
    for (int i = 0; i < 6; i++) {
        if (ts.tp->cal[i] != 0xffffffff) return true;
    }
    return false;
}

static void hh_draw_hint(void)
{
    /* touch not usable yet: the middle area shows the calibration hint instead of scope/waterfall */
    hh_begin();
    hh_fill_rect(0, HH_SPEC_Y, HH_W, HH_SPEC_BOTTOM - HH_SPEC_Y, HH_COL_BG);
    if (ts.tp == NULL || !ts.tp->present) {
        hh_text_centered(0, 140, HH_W, "No touch panel", HH_COL_HINT, HH_COL_BG, HH_F_SMALL);
        hh_text_centered(0, 156, HH_W, "detected", HH_COL_HINT, HH_COL_BG, HH_F_SMALL);
    } else {
        hh_text_centered(0, 128, HH_W, "Touch not calibrated", HH_COL_HINT, HH_COL_BG, HH_F_SMALL);
        hh_text_centered(0, 144, HH_W, "Touch the screen at", HH_COL_HINT, HH_COL_BG, HH_F_SMALL);
        hh_text_centered(0, 160, HH_W, "power-on to calibrate", HH_COL_HINT, HH_COL_BG, HH_F_SMALL);
    }
    hh_end();
}

/* ------------------------------------------------------ scope & waterfall */
/* The spectrum engine (ui_spectrum.c) runs unchanged: UiSpectrum_InitHandheld() gives it a
   240 wide geometry (scope height HH_SPEC_SCOPE_H, waterfall buffer HH_SPEC_WFALL_H lines).
   Its own LCD drawing is swallowed; here the results are drawn rotated into the portrait frame:
   - scope trace heights: sd.Old_PosData[0..239] = sd.scope_ystart + sd.scope_size - column height
   - waterfall rows: sd.waterfall ring buffer (stride slayout.wfall.w) coloured by sd.waterfall_colours[]
 */

static bool hh_middle_has_scope(void)
{
    return hh_touch_calibrated();
}

/* geometry of the spectrum area (same layout rules as UiSpectrum_InitHandheld() in ui_spectrum.c):
   dual view = scope / frequency ruler / waterfall, single view = display fills the area with the
   frequency ruler at the bottom */
typedef struct {
    bool     scope_on;
    bool     wf_on;
    uint16_t scope_y, scope_h;
    uint16_t ruler_y;
    uint16_t wfall_y, wfall_h;
} hh_specgeom_t;

static void hh_spec_geom(hh_specgeom_t* g)
{
    const bool sc = is_scopemode() != 0;
    const bool wf = is_waterfallmode() != 0;
    g->scope_on = sc;
    g->wf_on = wf;
    if (sc && wf) {
        g->scope_y = HH_SPEC_Y;
        g->scope_h = HH_SPEC_SCOPE_H;
        g->ruler_y = HH_SPEC_DUAL_RULER_Y;
        g->wfall_y = HH_SPEC_DUAL_WFALL_Y;
        g->wfall_h = HH_SPEC_WFALL_H;
    } else if (sc) {
        g->scope_y = HH_SPEC_Y;
        g->scope_h = HH_SPEC_BIG_H;
        g->ruler_y = HH_SPEC_SINGLE_RULER_Y;
        g->wfall_y = 0;
        g->wfall_h = 0;
    } else {
        g->scope_y = 0;
        g->scope_h = 0;
        g->ruler_y = HH_SPEC_SINGLE_RULER_Y;
        g->wfall_y = HH_SPEC_Y;
        g->wfall_h = HH_SPEC_BIG_H;
    }
}

/* Tuning line fixed in the middle: the handheld spectrum views are centred on the tuning line
   (sd.marker_pos[0] = the RX/TX carrier line of the current mode). The engine centres the
   spectrum on the LO, so in CW the line sits off-centre by the sidetone/hz_per_pixel (e.g.
   +750 Hz = +3.75 px of 240). Returns the shift in portrait columns: engine column (x + shift)
   is shown at screen column x, so the marker lands exactly on the middle column (119.5).
   0 when the marker already is in the middle (SSB/AM/FM) or when several tone markers exist
   (DIGI: RTTY/PSK/FreeDV), and in the classic (non-handheld) screen. */
static float32_t hh_center_shift(void)
{
    if (!UiHandheld_IsActive()) return 0.0f;
    if (sd.marker_num != 1 || sd.hz_per_pixel <= 0.0f) return 0.0f;
    const float32_t c0 = (float32_t)HH_SPEC_W / 2.0f - 0.5f;     /* engine centre column */
    const float32_t d = sd.marker_pos[0] - c0;
    if (d > 48.0f || d < -48.0f) return 0.0f;                    /* marker far off-screen: leave as is */
    return d;
}

static int hh_shift_i(float32_t s)
{
    return (int)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}

static uint32_t hh_scope_sig(void)
{
    uint32_t s = 0x1234567u;
    for (uint16_t i = 0; i < HH_SPEC_W; i++) {
        s = (s * 33u) ^ (uint32_t)sd.Old_PosData[i];
    }
    /* appearance: marker lines (move with mode/split/RIT/CW offset), passband highlight,
       colours and zoom - so the scope is redrawn when any of them changes */
    s = (s * 33u) ^ ((uint32_t)(is_scopemode() ? 1u : 0u) << 1) ^ ((uint32_t)(is_waterfallmode() ? 1u : 0u) << 2);
    s = (s * 33u) ^ ((uint32_t)sd.magnify << 3);
    uint16_t nmk = sd.marker_num;
    if (nmk > SPECTRUM_MAX_MARKER) nmk = SPECTRUM_MAX_MARKER;
    s = (s * 33u) ^ (uint32_t)nmk;
    for (uint16_t i = 0; i < nmk; i++) {
        s = (s * 33u) ^ (uint32_t)(uint16_t)(int16_t)(sd.marker_pos[i] * 4.0f);
    }
    float32_t fw = 0.0f, left = 0.0f;
    UiSpectrum_CalculateDisplayFilterBW(&fw, &left);
    s = (s * 29u) ^ (uint32_t)(int16_t)left ^ ((uint32_t)(int16_t)(left + fw) << 16);
    /* fixed handheld palette: the classic colour settings no longer change the scope look */
    return s;
}

/* Scope, drawn like the classic main screen (UiSpectrum_DrawScope / UiSpectrum_CreateDrawArea):
   fixed handheld palette: green filled trace, the passband of the active filter in a brighter
   yellow-green over a dark green background, dark green grid (horizontal lines from
   sd.horz_grid_id[], 8 vertical divisions from sd.vert_grid_id[]), marker lines (CW tone /
   TX VFO / digital markers from sd.marker_pos[]) in white. */
static void hh_draw_scope(void)
{
    hh_specgeom_t g;
    hh_spec_geom(&g);
    if (!g.scope_on) return;
    const uint16_t sy = g.scope_y;
    const uint16_t H = g.scope_h;
    const float32_t cshift = hh_center_shift();
    const int cs = hh_shift_i(cshift);

    hh_begin();
    if (ts.scope_speed == 0) {
        hh_fill_rect(0, sy, HH_SPEC_W, H, HH_COL_SPEC_BG);
        hh_text_centered(0, (uint16_t)(sy + (H - 12) / 2), HH_SPEC_W, "DISABLED",
                         HH_COL_SPEC_DIS, HH_COL_SPEC_BG, HH_F_SMALL);
        hh_end();
        return;
    }

    /* fixed handheld scope palette (Xiegu X6100/X6200 style): green trace on black, the current
       filter passband as a brighter yellow-green trace on a dark green background, dark green
       grid, white tuning/carrier line. Independent of the classic colour settings. */
    const uint16_t trace_clr = HH_RGB565(64, 220, 96);
    const uint16_t flt_clr = HH_RGB565(156, 245, 118);
    const uint16_t grid_clr = HH_RGB565(18, 54, 34);
    const uint16_t centre_clr = HH_RGB565(240, 244, 250);
    const uint16_t flt_bg = HH_RGB565(2, 46, 22);

    /* passband highlight of the current filter (moved with the dial-centred display shift) */
    float32_t fw = 0.0f, left = 0.0f;
    UiSpectrum_CalculateDisplayFilterBW(&fw, &left);
    int il = (int)(left - cshift);
    int ir = (int)(left + fw - cshift);
    if (il < 0) il = 0;
    if (ir > HH_SPEC_W - 1) ir = HH_SPEC_W - 1;

    /* horizontal grid rows (classic horz_grid_id[] relative to the scope top) */
    uint8_t hrow[HH_SCOPE_MAX_H];
    memset(hrow, 0, sizeof(hrow));
    {
        uint8_t nh = sd.upper_horiz_gridline;
        if (nh > 16) nh = 16;
        for (uint8_t i = 0; i < nh; i++) {
            int gy = (int)sd.horz_grid_id[i] - (int)sd.scope_ystart;
            if (gy >= 0 && gy < (int)H && gy < (int)sizeof(hrow)) hrow[gy] = 1;
        }
    }

    /* marker lines (classic sd.marker_pos[]: CW sidetone / TX VFO in split / RTTY-PSK markers) */
    int mk[SPECTRUM_MAX_MARKER];
    int nmk = (int)sd.marker_num;
    if (nmk > SPECTRUM_MAX_MARKER) nmk = SPECTRUM_MAX_MARKER;
    for (int i = 0; i < nmk; i++) mk[i] = (int)(sd.marker_pos[i] - cshift);

    /* per-column trace height and colour (screen column x shows engine column x + cs) */
    {
        int base_y = (int)sd.scope_ystart + (int)sd.scope_size;
        for (uint16_t x = 0; x < HH_SPEC_W; x++) {
            int sx = (int)x + cs;
            if (sx < 0) sx = -sx - 1;                               /* mirror beyond the band edge */
            if (sx >= HH_SPEC_W) sx = 2 * HH_SPEC_W - 1 - sx;
            int hgt = base_y - (int)sd.Old_PosData[sx];
            if (hgt < 0) hgt = 0;
            if (hgt > (int)H) hgt = (int)H;
            hh_scope_hgt[x] = (uint16_t)hgt;
            hh_scope_tcol[x] = (x >= (uint16_t)il && x <= (uint16_t)ir) ? flt_clr : trace_clr;
        }
    }

    /* Whole scope in ONE classic window: a portrait column is one classic Y row of H pixels
       (portrait row = classic X), so one OpenWrite + 240 small PutBuffers does it all. */
    {
        uint16_t cx0, cw, cy0, ch;
        hh_classic_rect(0, sy, HH_SPEC_W, H, &cx0, &cw, &cy0, &ch);
        const bool flip = hh_flip();
        UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
        for (uint16_t r = 0; r < HH_SPEC_W; r++) {
            uint16_t px = flip ? r : (uint16_t)(HH_SPEC_W - 1 - r);
            const uint16_t hgt = hh_scope_hgt[px];
            const uint16_t tcl = hh_scope_tcol[px];
            const bool inbw = (px >= (uint16_t)il && px <= (uint16_t)ir);
            bool is_marker = false;
            for (int i = 0; i < nmk; i++) {
                if (mk[i] == (int)px) { is_marker = true; break; }
            }
            bool is_vgrid = false;
            for (uint16_t i = 0; i < (SPECTRUM_SCOPE_GRID_VERT_COUNT - 1); i++) {
                if (sd.vert_grid_id[i] == px) { is_vgrid = true; break; }
            }
            const uint16_t top = (uint16_t)(H - hgt);
            for (uint16_t k = 0; k < H; k++) {
                uint16_t j = flip ? (uint16_t)(H - 1 - k) : k;    /* local portrait row, 0 = top */
                uint16_t color;
                if (j >= top) {
                    color = tcl;                    /* filled trace */
                } else if (is_marker) {
                    color = centre_clr;             /* carrier / TX marker line */
                } else if (is_vgrid) {
                    color = grid_clr;               /* vertical grid */
                } else if (hrow[j]) {
                    color = grid_clr;               /* horizontal grid */
                } else if (inbw) {
                    color = flt_bg;                 /* highlighted passband background */
                } else {
                    color = HH_COL_SPEC_BG;
                }
                hh_rowbuf[k] = color;
            }
            UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, H);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
    }
    hh_end();
}

/* Waterfall, drawn like the classic main screen (UiSpectrum_DrawWaterfall): rows aligned by their
   recorded centre frequency (sd.waterfall_frequencies[] vs sd.FFT_frequency, black padding),
   palette sd.waterfall_colours[], marker lines in the centre line colour (palette entry 64).
   R display rows (top = newest) mapped from the stored ring lines (size = sd.wfall_size); in a
   single (big) view the ring lines are stretched over the taller box. */
static void hh_draw_waterfall(uint16_t wy, uint16_t R)
{
    hh_begin();
    const uint16_t row_w = (sd.Slayout != NULL) ? sd.Slayout->wfall.w : 0;   /* ring row stride (240) */
    const uint32_t size = sd.wfall_size;            /* stored lines */
    if (ts.waterfall.speed == 0 || row_w == 0 || size == 0 || row_w > HH_SPEC_W || R == 0 || R > HH_SCOPE_MAX_H) {
        hh_fill_rect(0, wy, HH_SPEC_W, R, HH_COL_SPEC_BG);
        if (ts.waterfall.speed == 0) {
            hh_text_centered(0, (uint16_t)(wy + (R - 12) / 2), HH_SPEC_W, "DISABLED",
                             HH_COL_SPEC_DIS, HH_COL_SPEC_BG, HH_F_SMALL);
        }
        hh_end();
        return;
    }

    const float32_t cshift = hh_center_shift();
    const int cs = hh_shift_i(cshift);
    const uint32_t base = (sd.wfall_line + size - 1u) % size;     /* newest stored line */
    int16_t prev_off = 0;
    uint32_t prev_li = 0xFFFFFFFFu;
    for (uint16_t j = 0; j < R; j++) {
        uint32_t li = ((uint32_t)j * size) / (uint32_t)R;         /* 0 = newest (top) .. oldest (bottom) */
        if (li >= size) li = size - 1u;
        uint32_t idx = (base + size - li) % size;
        hh_wf_lines[j] = &sd.waterfall[idx * row_w];
        if (li != prev_li) {
            /* horizontal alignment: lines recorded at another centre frequency are shifted by
               the frequency difference (truncated offset and +/-w clamp like the classic code) */
            int32_t off = 0;
            if (sd.hz_per_pixel > 0.0f) {
                int32_t diff = (int32_t)sd.waterfall_frequencies[idx] - (int32_t)sd.FFT_frequency;
                off = (int32_t)((float32_t)diff / sd.hz_per_pixel);
            }
            if (off >= (int32_t)row_w || off <= -(int32_t)row_w) off = (int32_t)row_w - 1;
            prev_off = (int16_t)off;
            prev_li = li;
        }
        hh_wf_off[j] = prev_off;
    }

    const uint16_t* pal = hh_waterfall_palette();     /* fixed blue (Xiegu style) palette */
    int mkn[SPECTRUM_MAX_MARKER];
    int nmk = (int)sd.marker_num;
    if (nmk > SPECTRUM_MAX_MARKER) nmk = SPECTRUM_MAX_MARKER;
    for (int i = 0; i < nmk; i++) mkn[i] = (int)(sd.marker_pos[i] - cshift);

    /* whole waterfall in ONE classic window (portrait column = classic Y row) */
    {
        uint16_t cx0, cw, cy0, ch;
        hh_classic_rect(0, wy, HH_SPEC_W, R, &cx0, &cw, &cy0, &ch);
        const bool flip = hh_flip();
        UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
        for (uint16_t r = 0; r < HH_SPEC_W; r++) {
            uint16_t px = flip ? r : (uint16_t)(HH_SPEC_W - 1 - r);
            bool is_marker = false;
            for (int i = 0; i < nmk; i++) {
                if (mkn[i] == (int)px) { is_marker = true; break; }
            }
            if (is_marker) {
                const uint16_t mc = pal[NUMBER_WATERFALL_COLOURS];
                for (uint16_t k = 0; k < R; k++) hh_rowbuf[k] = mc;
            } else {
                for (uint16_t k = 0; k < R; k++) {
                    uint16_t j = flip ? (uint16_t)(R - 1 - k) : k;
                    int ecol = (int)px + cs;                        /* dial-centred display column */
                    if (ecol < 0) ecol = -ecol - 1;                 /* mirror beyond the band edge */
                    if (ecol >= (int)row_w) ecol = 2 * (int)row_w - 1 - ecol;
                    int sidx = ecol - (int)hh_wf_off[j];
                    uint16_t color;
                    if (sidx >= 0 && sidx < (int)row_w) {
                        uint8_t cidx = hh_wf_lines[j][sidx];
                        if (cidx > NUMBER_WATERFALL_COLOURS) cidx = NUMBER_WATERFALL_COLOURS;
                        color = pal[cidx];
                    } else {
                        color = 0x0000;         /* Black padding like the classic waterfall */
                    }
                    hh_rowbuf[k] = color;
                }
            }
            UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, R);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
    }
    hh_end();
}

/* ---------------------------------------------- 3D waterfall ("mountain" look, v22) */
/* Look modelled on the FT-710 / FTdx 3D scope reference photo (Desktop "ecran mchf"):
   - light grey wireframe grid box: left/right side walls (vertical depth lines shrinking towards
     the centre, horizontal amplitude lines converging to the horizon line), back horizontal
     lines and the front baseline;
   - the waterfall history drawn as a SOLID mountain range: every history row is a filled area
     from its floor line up to the amplitude (back rows first, the newest row is painted last in
     the foreground), perspective 1/(1+a*r) with milder depth, front rows slightly taller and
     brighter, older rows shorter and faded towards the background (v21 request); colours =
     sd.waterfall_colours[] by signal level (same palette as the 2D waterfall), the lowest one
     or two levels are left open so the noise floor shows gaps like in the reference;
   - bright red centre frequency line drawn ON TOP of the mountain, with a small "T" cap at the
     top (like the red marker of the reference).
   Everything is rendered column by column into a stack buffer (no frame buffer). */

bool UiHandheld_3DModeActive(void)
{
    return ((ts.expflags2 & EXPFLAGS2_WFALL3D) != 0) && is_waterfallmode() && !is_scopemode();
}

/* 3D depth look: the newest (front) strokes are slightly taller than the plain amplitude scale,
   and the older rows get shorter/"flatter" and dimmer toward the back ("less 3D", more faded) */
#define HH3D_FRONT_BOOST_Q8  286    /* 286/256 = 1.12: front strokes a bit taller */
#define HH3D_FADE_AMP_Q8     118    /* extra height reduction toward the back: 256 -> 138 (54 %) */
#define HH3D_FADE_COL_Q8     172    /* colour dimming toward the back: 256 (front) -> 84 (back, ~33 %) */

typedef struct {
    const uint8_t* line;        /* ring buffer row (stride sd.Slayout->wfall.w) */
    int16_t  off;               /* frequency alignment: sample index = fx - off */
    int16_t  inv_q8;            /* column scale: fx_q8 = (cx<<8) + (sx-cx) * inv_q8 */
    int16_t  y_floor;           /* screen y of this depth row's floor line */
    uint16_t amp_q8;            /* stroke height px = (level * amp_q8) >> 8 */
    uint16_t fade_q8;           /* colour fade toward the background, 256 = full palette colour */
} hh3d_row_t;

typedef struct {
    int16_t  x, ytop, yfloor;   /* one vertical grid line of a side wall */
} hh3d_wall_t;

static hh3d_row_t   hh3d_rows[HH3D_DEPTH];
static hh3d_wall_t  hh3d_walls[HH3D_MAXWALL];
static int          hh3d_nwall;
static int          hh3d_nrows;
static int16_t      hh3d_cx, hh3d_yf, hh3d_y_tri, hh3d_marker_x;
static int16_t      hh3d_W, hh3d_H;
static int          hh3d_shift;             /* dial-centred display shift (hh_center_shift) in columns */
static int16_t      hh3d_aline_den;         /* x extent of the amplitude grid lines from each side */
static int16_t      hh3d_aline_yf[5], hh3d_aline_yb[5];
static int16_t      hh3d_bline_x0, hh3d_bline_x1;  /* back wall span: horizontal grid lines */
static uint16_t     hh3d_grid_clr, hh3d_mark_clr;
static const uint16_t* hh3d_pal;

static int hh3d_prepare(uint16_t W, uint16_t H)
{
    const uint32_t size = sd.wfall_size;
    const uint16_t row_w = (sd.Slayout != NULL) ? sd.Slayout->wfall.w : 0;
    if (size == 0 || row_w == 0 || W != row_w || H < 12 || W > 336 || sd.hz_per_pixel <= 0.0f) return 0;
    int N = HH3D_DEPTH;
    if ((uint32_t)N > size) N = (int)size;
    if (N < 2) return 0;

    const uint32_t base = (sd.wfall_line + size - 1u) % size;
    const int32_t cur = (int32_t)sd.FFT_frequency;
    const int cx = (int)W / 2;
    const int yh = 1;                       /* horizon / top line of the box */
    const int yf = (int)H - 2;              /* front baseline (frequency axis) */
    const int R = yf - yh;
    const int Vmax = R;                     /* front amplitude reaching the top line (boosted per row below) */
    const int D = ((N - 1) * 17) / 12;      /* depth spread: scale 256 -> ~150 (milder perspective, like the reference) */
    if (D < 1 || Vmax < 4) return 0;

    hh3d_cx = (int16_t)cx;
    hh3d_yf = (int16_t)yf;
    hh3d_y_tri = (int16_t)(yh + 1);
    hh3d_marker_x = (int16_t)(cx - 1);
    hh3d_W = (int16_t)W;
    hh3d_H = (int16_t)H;
    hh3d_shift = hh_shift_i(hh_center_shift());
    /* light grey wireframe (fixed, independent of the radio's "scope grid" colour setting which
       can be black) and the bright red centre marker of the reference photo */
    hh3d_grid_clr = HH_RGB565(196, 206, 222);
    hh3d_mark_clr = HH_RGB565(255, 60, 40);
    hh3d_pal = sd.waterfall_colours;

    /* depth rows of the waterfall surface: r=0 newest (front), r=N-1 oldest (back) */
    for (int r = 0; r < N; r++) {
        const int s = (256 * D) / (D + r);                              /* Q8 perspective scale */
        uint32_t li = ((uint32_t)r * (size - 1u)) / (uint32_t)(N - 1);
        uint32_t idx = (base + size - li) % size;
        int32_t diff = (int32_t)sd.waterfall_frequencies[idx] - cur;
        int32_t off = (int32_t)((float32_t)diff / sd.hz_per_pixel);
        if (off >= (int32_t)row_w || off <= -(int32_t)row_w) off = (int32_t)row_w - 1;
        hh3d_rows[r].line = &sd.waterfall[idx * row_w];
        hh3d_rows[r].off = (int16_t)off;
        hh3d_rows[r].inv_q8 = (int16_t)((256 * 256) / s);
        hh3d_rows[r].y_floor = (int16_t)(yh + ((R * s) >> 8));
        /* stroke height (Q8 px per level): front boosted (taller), shrinking with the perspective
           scale and flattened further toward the back rows (less relief = "less 3D") */
        uint32_t amp = (uint32_t)Vmax * (uint32_t)s;
        amp = (amp * HH3D_FRONT_BOOST_Q8) >> 8;
        amp = (amp * (uint32_t)(256 - (HH3D_FADE_AMP_Q8 * r) / (N - 1))) >> 8;
        hh3d_rows[r].amp_q8 = (uint16_t)(amp / (NUMBER_WATERFALL_COLOURS - 1));
        /* colour fade toward the black background for the deeper rows */
        hh3d_rows[r].fade_q8 = (uint16_t)(256 - (HH3D_FADE_COL_Q8 * r) / (N - 1));
    }
    hh3d_nrows = N;

    /* side wall grids: vertical depth lines, geometric spacing q = 0.82, front scale -> >= 80 */
    int nw = 0;
    int s_last = 256;
    int s = 256;
    while (s >= 80 && nw + 2 <= HH3D_MAXWALL) {
        const int q = (cx * s) >> 8;
        const int xl = cx - q;
        const int xr = cx + q - 1;
        const int ytop = yh + (((R - Vmax) * s) >> 8);
        const int yfl = yh + ((R * s) >> 8);
        if (xl >= 0 && xl < (int)W) { hh3d_walls[nw].x = (int16_t)xl; hh3d_walls[nw].ytop = (int16_t)ytop; hh3d_walls[nw].yfloor = (int16_t)yfl; nw++; }
        if (xr >= 0 && xr < (int)W && xr != xl) { hh3d_walls[nw].x = (int16_t)xr; hh3d_walls[nw].ytop = (int16_t)ytop; hh3d_walls[nw].yfloor = (int16_t)yfl; nw++; }
        s_last = s;
        s = (s * 82) / 100;
    }
    hh3d_nwall = nw;

    /* amplitude grid lines (0, 1/4, 1/2, 3/4, 1 of Vmax): straight lines from the front corners
       (x = 0 / W-1) to the back end of the walls; symmetric, so one extent den is enough */
    const int qb = (cx * s_last) >> 8;
    hh3d_bline_x0 = (int16_t)(cx - qb);
    hh3d_bline_x1 = (int16_t)(cx + qb - 1);
    int den = cx - qb;
    if (den < 1) den = 1;
    hh3d_aline_den = (int16_t)den;
    for (int k = 0; k < 5; k++) {
        const int V = (Vmax * k) / 4;
        hh3d_aline_yf[k] = (int16_t)(yh + (R - V));
        hh3d_aline_yb[k] = (int16_t)(yh + (((R - V) * s_last) >> 8));
    }
    return N;
}

/* scale a RGB565 colour toward black by fade_q8/256 (256 = unchanged) */
static uint16_t hh3d_fade_col(uint16_t col, uint16_t fade_q8)
{
    if (fade_q8 >= 256) return col;
    uint32_t r = (((uint32_t)(col >> 11) & 0x1Fu) * fade_q8) >> 8;
    uint32_t g = (((uint32_t)(col >> 5) & 0x3Fu) * fade_q8) >> 8;
    uint32_t b = (((uint32_t)col & 0x1Fu) * fade_q8) >> 8;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

/* render one screen column of the 3D mountain into hh3d_col[0..H-1] */
static void hh3d_render_col(int sx)
{
    const int W = (int)hh3d_W;
    const int H = (int)hh3d_H;
    uint16_t* out = hh3d_col;

    for (int y = 0; y < H; y++) out[y] = HH_COL_SPEC_BG;

    /* front baseline (frequency axis) */
    if (hh3d_yf >= 0 && hh3d_yf < (int16_t)H) out[hh3d_yf] = hh3d_grid_clr;

    /* back wall horizontal grid lines (between the two wall ends) */
    if (sx >= (int)hh3d_bline_x0 && sx <= (int)hh3d_bline_x1) {
        for (int k = 0; k < 5; k++) {
            int y = (int)hh3d_aline_yb[k];
            if (y >= 0 && y < H) out[y] = hh3d_grid_clr;
        }
    }

    /* side wall vertical depth lines */
    for (int i = 0; i < hh3d_nwall; i++) {
        if (hh3d_walls[i].x == sx) {
            int y0 = hh3d_walls[i].ytop;
            int y1 = hh3d_walls[i].yfloor;
            if (y0 < 0) y0 = 0;
            if (y1 >= H) y1 = H - 1;
            for (int y = y0; y <= y1; y++) out[y] = hh3d_grid_clr;
        }
    }

    /* amplitude grid lines (converging depth lines on the left / right sides) */
    if (hh3d_aline_den > 0) {
        int t = -1;
        if (sx <= (int)hh3d_aline_den) t = sx;
        else if (sx >= W - 1 - (int)hh3d_aline_den) t = W - 1 - sx;
        if (t >= 0) {
            for (int k = 0; k < 5; k++) {
                int y = (int)hh3d_aline_yf[k]
                      + (((int)hh3d_aline_yb[k] - (int)hh3d_aline_yf[k]) * t) / (int)hh3d_aline_den;
                if (y >= 0 && y < H) out[y] = hh3d_grid_clr;
            }
        }
    }

    /* mountain range: older rows first (back), newest row last (front) so the foreground row
       paints over the lower part of the rows behind it - a solid filled surface from each row's
       floor line up to its amplitude */
    const uint16_t* pal = hh3d_pal;
    const int cx = (int)hh3d_cx;
    for (int r = hh3d_nrows - 1; r >= 0; r--) {
        int32_t fxq = ((int32_t)cx << 8) + (int32_t)(sx - cx) * (int32_t)hh3d_rows[r].inv_q8;
        int fx = fxq >> 8;
        int idx = fx - (int)hh3d_rows[r].off;
        if (idx < 0 || idx >= W) continue;
        /* dial-centred display: read the line hh3d_shift columns further; beyond the band edge
           mirror back (same cosmetic fill as the scope / 2D waterfall) */
        idx += hh3d_shift;
        if (idx < 0) idx = -idx - 1;
        if (idx >= W) idx = 2 * W - 1 - idx;
        uint8_t c = hh3d_rows[r].line[idx];
        if (c > NUMBER_WATERFALL_COLOURS - 1) c = NUMBER_WATERFALL_COLOURS - 1;
        if (c <= 1) continue;               /* lowest levels stay open (gaps in the noise floor) */
        int h = ((int)c * (int)hh3d_rows[r].amp_q8) >> 8;
        if (h <= 0) continue;
        int yt = (int)hh3d_rows[r].y_floor - h;
        if (yt < 0) yt = 0;
        int yb = hh3d_rows[r].y_floor;
        if (yb >= H) yb = H - 1;
        if (yb < 0) continue;
        const uint16_t col = hh3d_fade_col(pal[c], hh3d_rows[r].fade_q8);
        for (int y = yt; y <= yb; y++) out[y] = col;
    }

    /* bright red centre frequency line ON TOP of the mountain, with a small "T" cap at the top */
    if (H >= 6) {
        const int mx = cx - 1;              /* 2 px wide stem: columns mx and mx+1 */
        if (sx >= mx - 2 && sx <= mx + 3) {
            out[2] = hh3d_mark_clr;
            out[3] = hh3d_mark_clr;
        }
        if (sx == mx - 1 || sx == mx + 2) out[4] = hh3d_mark_clr;
        if (sx == mx || sx == mx + 1) {
            for (int y = 2; y <= (int)hh3d_yf && y < H; y++) out[y] = hh3d_mark_clr;
        }
    }
}

/* handheld screen: 3D panorama in the portrait box (0, wy, 240, R) */
static void hh_draw_waterfall3d(uint16_t wy, uint16_t R)
{
    hh_begin();
    int N = (ts.waterfall.speed != 0) ? hh3d_prepare(HH_SPEC_W, R) : 0;
    if (N > 0) hh3d_pal = hh_waterfall_palette();     /* handheld 3D view: same fixed blue palette */
    if (N <= 0) {
        hh_fill_rect(0, wy, HH_SPEC_W, R, HH_COL_SPEC_BG);
        if (ts.waterfall.speed == 0) {
            hh_text_centered(0, (uint16_t)(wy + (R - 12) / 2), HH_SPEC_W, "DISABLED",
                             HH_COL_SPEC_DIS, HH_COL_SPEC_BG, HH_F_SMALL);
        }
        hh_end();
        return;
    }
    uint16_t cx0, cw, cy0, ch;
    hh_classic_rect(0, wy, HH_SPEC_W, R, &cx0, &cw, &cy0, &ch);
    const bool flip = hh_flip();
    UiLcdHy28_BulkPixel_OpenWrite(cx0, cw, cy0, ch);
    for (uint16_t r = 0; r < HH_SPEC_W; r++) {
        uint16_t px = flip ? r : (uint16_t)(HH_SPEC_W - 1 - r);
        hh3d_render_col((int)px);
        for (uint16_t k = 0; k < R; k++) {
            uint16_t j = flip ? (uint16_t)(R - 1 - k) : k;
            hh_rowbuf[k] = hh3d_col[j];
        }
        UiLcdHy28_BulkPixel_PutBuffer(hh_rowbuf, R);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* classic screen (called from UiSpectrum_DrawWaterfall()): 3D panorama in the classic waterfall
   area sd.Slayout->wfall (x, y, w, h), written in strips of HH3D_STRIP columns (row-major) */
bool UiHandheld_Draw3DClassic(void)
{
    if (!UiHandheld_3DModeActive() || sd.Slayout == NULL) return false;
    const uint16_t wx = (uint16_t)sd.Slayout->wfall.x;
    const uint16_t wy = (uint16_t)sd.Slayout->wfall.y;
    const uint16_t W = (uint16_t)sd.Slayout->wfall.w;
    const uint16_t H = (uint16_t)sd.Slayout->wfall.h;
    if (W == 0 || H == 0 || H > HH3D_CLASSIC_MAXH || ts.waterfall.speed == 0) return false;
    const int N = hh3d_prepare(W, H);
    if (N <= 0) return false;
    for (uint16_t x0 = 0; x0 < W; x0 += HH3D_STRIP) {
        uint16_t sw = (uint16_t)((W - x0 < HH3D_STRIP) ? (W - x0) : HH3D_STRIP);
        for (uint16_t i = 0; i < sw; i++) {
            hh3d_render_col((int)(x0 + i));
            for (uint16_t row = 0; row < H; row++) {
                hh3d_strip[(uint32_t)row * sw + i] = hh3d_col[row];
            }
        }
        UiLcdHy28_BulkPixel_OpenWrite((uint16_t)(wx + x0), sw, wy, H);
        UiLcdHy28_BulkPixel_PutBuffer(hh3d_strip, (uint32_t)sw * H);
        UiLcdHy28_BulkPixel_CloseWrite();
    }
    return true;
}

/* ------------------------------------------------------------ frequency ruler */
/* Frequency scale strip under the scope (reference photo: light 8x12 kHz labels on the black
   spectrum background, no box/frame). Same frequency/rounding arithmetic as the classic ruler:
   every 2nd grid division = 12 kHz at 1x zoom, 6 kHz at 2x, 3 kHz at 4x; the middle label is the
   frequency at the tuning line (the display is centred on it, see hh_center_shift). Labels:
   5 when the text is short (e.g. "7025"), else 3; edge labels are kept fully on screen. */
typedef struct {
    uint16_t x;
    char     txt[10];
} hh_rlabel_t;

/* v181: do the n ruler labels fit without overlapping? Labels are built in increasing x order
   by both ruler layouts; require at least a 2 px gap between neighbours (8 px per char, 8x12
   font; the portrait 5-label layout puts its edge labels 2 px from the inner ones).
   At the small spans (6k / 3k / 1.5k) the labels are longer ("14060.0") and the old fixed
   5-label layout made the edge labels run into their neighbours ("frecventele, scrisul ii
   incalecat") - the caller steps down 5 -> 3 -> 1 labels until this check passes. */
static bool hh_rlabels_fit(const hh_rlabel_t* lab, int n)
{
    for (int i = 1; i < n; i++) {
        const int wprev = (int)strlen(lab[i - 1].txt) * 8;
        if ((int)lab[i].x < (int)lab[i - 1].x + wprev + 2) return false;
    }
    return true;
}

static int hh_ruler_labels(hh_rlabel_t* lab, uint16_t* out_clr)
{
    *out_clr = HH_COL_TEXT;         /* fixed bright labels (always readable on the black strip) */
    float32_t freq = (float32_t)RadioManagement_GetRXDialFrequency();
    if (ts.dmod_mode == DEMOD_CW) freq += (float32_t)RadioManagement_GetCWDialOffset();
    /* v158: 48k dial-centred FFT on the touch screens (see lm_ruler_labels) + marker centring */
    if ((sd.magnify == 0 || ts.iq_freq_mode == FREQ_IQ_CONV_SLIDE) && !UiSpectrum_DialCentredSpectrum()) {
        freq += (float32_t)AudioDriver_GetTranslateFreq();
    }
    freq += (float32_t)UiSpectrum_MarkerCentreOffset();
    freq += hh_center_shift() * sd.hz_per_pixel;
    if (sd.magnify < 3) freq = roundf(freq / 1000.0f);
    else if (sd.magnify < 5) freq = roundf(freq / 100.0f) / 10.0f;
    else freq = roundf(freq / 50.0f) / 20.0f;
    const float32_t grat = 6.0f / (float32_t)(1 << sd.magnify);   /* kHz per grid division */

    /* label positions: edges kept inside, inner labels on the ±2 division points (x 60 / 180) */
    static const uint16_t slot5[5] = { 2, 64, 120, 176, 238 };     /* first = left edge, last = right edge */
    static const uint16_t slot3[3] = { 60, 120, 180 };
    static const uint16_t slot1[1] = { 120 };
    static const int idx5[5] = { -4, -2, 0, 2, 4 };
    static const int idx3[3] = { -2, 0, 2 };
    static const int idx1[1] = { 0 };

    int n = 5;
    const int* iset = idx5;
    const uint16_t* sset = slot5;
    for (int pass = 0; pass < 3; pass++) {
        n = (pass == 0) ? 5 : ((pass == 1) ? 3 : 1);
        iset = (pass == 0) ? idx5 : ((pass == 1) ? idx3 : idx1);
        sset = (pass == 0) ? slot5 : ((pass == 1) ? slot3 : slot1);
        for (int k = 0; k < n; k++) {
            const int idx = iset[k];
            char txt[12];
            if (sd.magnify < 3) {
                long khz = lroundf(freq + (float32_t)idx * grat);
                snprintf(txt, sizeof(txt), "%ld", khz);
            } else {
                float32_t v = freq + (float32_t)idx * grat;     /* kHz, fractional */
                long cents = lroundf(v * 100.0f);
                long whole = cents / 100;
                long frac = cents % 100;
                if (frac < 0) frac += 100;
                if ((frac % 10) == 0) snprintf(txt, sizeof(txt), "%ld.%ld", whole, frac / 10);
                else snprintf(txt, sizeof(txt), "%ld.%02ld", whole, frac);
            }
            snprintf(lab[k].txt, sizeof(lab[k].txt), "%s", txt);
            const int w = (int)strlen(txt) * 8;     /* 8x12 bold: 8 px advance, 8 px glyphs */
            if (n == 5 && k == 0) {
                lab[k].x = (uint16_t)sset[k];
            } else if (n == 5 && k == 4) {
                lab[k].x = (w < HH_SPEC_W) ? (uint16_t)(sset[k] - w) : 0;
            } else {
                int x = (int)sset[k] - w / 2;
                if (x < 0) x = 0;
                if (x + w > HH_SPEC_W) x = HH_SPEC_W - w;
                lab[k].x = (uint16_t)x;
            }
        }
        if (hh_rlabels_fit(lab, n)) break;     /* v181: 5 labels, else 3, else just the centre one */
    }
    return n;
}

static void hh_draw_ruler(bool force)
{
    hh_specgeom_t g;
    hh_spec_geom(&g);
    const uint16_t ry = g.ruler_y;
    hh_rlabel_t lab[5];
    uint16_t clr = 0;
    const int n = hh_ruler_labels(lab, &clr);

    char sig[96];
    int p = snprintf(sig, sizeof(sig), "%u|%u", (unsigned)ry, (unsigned)clr);
    for (int i = 0; i < n && p < (int)sizeof(sig) - 12; i++) {
        p += snprintf(sig + p, sizeof(sig) - (size_t)p, "|%u:%s", (unsigned)lab[i].x, lab[i].txt);
    }
    if (!force && strcmp(sig, hh.ruler_sig) == 0) return;
    snprintf(hh.ruler_sig, sizeof(hh.ruler_sig), "%s", sig);

    hh_begin();
    hh_fill_rect(0, ry, HH_SPEC_W, HH_SPEC_RULER_H, HH_COL_SPEC_BG);
    for (int i = 0; i < n; i++) {
        hh_text(lab[i].x, (uint16_t)(ry + 1), lab[i].txt, clr, HH_COL_SPEC_BG, HH_F_SMALL);
    }
    hh_end();
}

static void hh_draw_middle_force(void)
{
    hh_specgeom_t g;
    hh_spec_geom(&g);
    if (!hh_middle_has_scope()) {
        hh_draw_hint();
        return;
    }
    /* clear the whole spectrum area: the layout changes between the views */
    hh_begin();
    hh_fill_rect(0, HH_SPEC_Y, HH_W, HH_SPEC_BOTTOM - HH_SPEC_Y, HH_COL_BG);
    hh_end();
    if (!g.scope_on && !g.wf_on) {
        hh_begin();
        hh_fill_rect(0, HH_SPEC_Y, HH_W, HH_SPEC_BOTTOM - HH_SPEC_Y, HH_COL_SPEC_BG);
        hh_text_centered(0, (uint16_t)(HH_SPEC_Y + (HH_SPEC_BOTTOM - HH_SPEC_Y - 12) / 2), HH_SPEC_W,
                         "DISABLED", HH_COL_SPEC_DIS, HH_COL_SPEC_BG, HH_F_SMALL);
        hh_end();
        hh.scope_sig = hh_scope_sig();
        hh.wf_line_seen = sd.wfall_line;
        hh_draw_ruler(true);
        return;
    }
    if (g.scope_on) {
        hh_draw_scope();
        hh.scope_sig = hh_scope_sig();
    }
    if (g.wf_on) {
        if (UiHandheld_3DModeActive()) hh_draw_waterfall3d(g.wfall_y, g.wfall_h);
        else hh_draw_waterfall(g.wfall_y, g.wfall_h);
        hh.wf_line_seen = sd.wfall_line;
    }
    hh_draw_ruler(true);
}

/* decoder text line (CW decoder in CW, RTTY/PSK/FreeDV in DIGI): newest characters kept visible on the right */
static bool hh_decoder_active(void)
{
    return (ts.dmod_mode == DEMOD_CW && ts.cw_decoder_enable) || (ts.dmod_mode == DEMOD_DIGI);
}

/* build the visible decoder text (last 29 characters of the classic text buffer) */
static void hh_decoder_text(char* out, size_t n, bool* show)
{
    out[0] = 0;
    *show = hh_decoder_active();
    if (!*show) return;
    const char* txt = UiDriver_TextMsgGet();
    if (txt == NULL) return;
    /* snapshot: the audio path may append/shift the line while we copy, so copy with interrupts
       masked and stop at the first NUL in our range (avoids torn characters = decoder glitches) */
    char snap[MSG_BUFFER_SIZE];
    size_t i;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (i = 0; i < sizeof(snap) - 1; i++) {
        char c = txt[i];
        if (c == 0) break;
        snap[i] = c;
    }
    snap[i] = 0;
    __set_PRIMASK(primask);
    int len = (int)strlen(snap);
    const int maxch = 27;       /* 27 chars x 8 px = 216 px inside the 232 px decoder card */
    const char* start = snap;
    if (len > maxch) start += (len - maxch);
    snprintf(out, n, "%s", start);
}

/* decoder text card (rounded panel; the QSO logger is opened from the LOG pill in the bottom
   pill row) */
static void hh_draw_decoder_card(void)
{
    hh_begin();
    hh_round_rect(4, HH_DEC_Y, HH_W - 8, HH_DEC_H, 4, HH_COL_PANEL);
    hh_end();
}

static void hh_draw_decoder(void)
{
    char txt[32];
    bool show;
    hh_decoder_text(txt, sizeof(txt), &show);
    snprintf(hh.dec_shown, sizeof(hh.dec_shown), "%s", txt);
    hh.dec_show_seen = show ? 1 : 0;

    hh_begin();
    hh_fill_rect(8, (uint16_t)(HH_DEC_Y + 3), 224, 14, HH_COL_PANEL);   /* full width inside the card */
    if (show && txt[0]) {
        hh_text(8, (uint16_t)(HH_DEC_Y + 4), txt, HH_COL_DEC, HH_COL_PANEL, HH_F_SMALL);
    }
    hh_end();
}

static void hh_draw_all(void)
{
    hh_begin();
    hh_fill_rect(0, 0, HH_W, HH_H, HH_COL_BG);
    hh_end();
    hh.top_sig[0] = 0;
    hh_draw_top();
    hh.split_seen = false;
    hh.freq_n_seen = 0;
    hh.freq_full_seen = 0;
    hh_draw_freq();
    hh.step_seen = (uint32_t)df.tuning_step;
    hh.meter_sig[0] = 0;
    hh.meter_static_sig[0] = 0;
    hh.meter_tx_seen = 0xFF;
    hh_draw_meters(true);
    hh_draw_middle_force();
    hh_draw_decoder_card();
    hh_draw_decoder();
    memset(hh.pill_sig, 0, sizeof(hh.pill_sig));
    hh_draw_controls();
}

/* ------------------------------------------------------------- QSO logger (storage) */

static uint8_t hh_log_detect_mode(void)
{
    if (ts.ser_eeprom_type < SERIAL_EEPROM_DESC_NUM
        && SerialEEPROM_eepromTypeDescs[ts.ser_eeprom_type].supported
        && ts.configstore_in_use != CONFIGSTORE_IN_USE_ERROR) {
        return HH_LOG_MODE_EEPROM;
    }
    if (ts.configstore_in_use == CONFIGSTORE_IN_USE_FLASH) {
        return HH_LOG_MODE_FLASH;
    }
    return HH_LOG_MODE_RAM;
}

static bool hh_ser_read(uint32_t addr, void* buf, uint16_t len)
{
    for (int i = 0; i < 3; i++) {
        if (SerialEEPROM_24Cxx_ReadBulk(addr, (uint8_t*)buf, len, ts.ser_eeprom_type) == HAL_OK) return true;
        HAL_Delay(2);
    }
    return false;
}

static bool hh_ser_write(uint32_t addr, const void* buf, uint16_t len)
{
    for (int i = 0; i < 3; i++) {
        if (SerialEEPROM_24Cxx_WriteBulk(addr, (const uint8_t*)buf, len, ts.ser_eeprom_type) == HAL_OK) return true;
        HAL_Delay(2);
    }
    return false;
}

/* compact 16-byte record for the flash emulation fallback (8 x 16-bit config variables) */
static uint8_t hh_log_char_code(char c)
{
    if (c >= 'A' && c <= 'Z') return (uint8_t)(c - 'A' + 1);
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0' + 27);
    if (c == '/') return 37;
    return 0;
}

static char hh_log_code_char(uint8_t code)
{
    if (code < sizeof(hh_log_charset) - 1) return hh_log_charset[code];
    return ' ';
}

static uint8_t hh_log_rst_enc(uint16_t rst)
{
    if (rst < 100) {
        for (uint8_t i = 0; i < sizeof(hh_log_rst_ph) / sizeof(hh_log_rst_ph[0]); i++) {
            if (hh_log_rst_ph[i] == rst) return (uint8_t)(0x80u | i);
        }
    } else {
        for (uint8_t i = 0; i < sizeof(hh_log_rst_cw) / sizeof(hh_log_rst_cw[0]); i++) {
            if (hh_log_rst_cw[i] == rst) return i;
        }
    }
    return 0;
}

static uint16_t hh_log_rst_dec(uint8_t v)
{
    if (v & 0x80u) {
        uint8_t i = v & 0x7Fu;
        if (i < sizeof(hh_log_rst_ph) / sizeof(hh_log_rst_ph[0])) return hh_log_rst_ph[i];
        return 59;
    }
    if (v < sizeof(hh_log_rst_cw) / sizeof(hh_log_rst_cw[0])) return hh_log_rst_cw[v];
    return 599;
}

static void hh_log_pack_flash(const hh_qso_t* rec, uint8_t b[16])
{
    memset(b, 0, 16);
    uint64_t bits = 0;
    for (int i = 0; i < 9; i++) {
        uint8_t code = (i < 10 && rec->call[i] != 0) ? hh_log_char_code(rec->call[i]) : 0;
        bits = (bits << 6) | code;
    }
    for (int i = 0; i < 7; i++) {
        b[i] = (uint8_t)((bits >> (8 * i)) & 0xFFu);
    }
    uint32_t fk = (rec->freq + 500u) / 1000u;
    if (fk > 65535u) fk = 65535u;
    b[7] = (uint8_t)(fk & 0xFFu);
    b[8] = (uint8_t)((fk >> 8) & 0xFFu);

    uint16_t y = (rec->year >= 2000u && rec->year <= 2099u) ? (uint16_t)(rec->year - 2000u) : 0;
    uint16_t mo = (rec->month >= 1 && rec->month <= 12) ? rec->month : 1;
    uint16_t dy = (rec->day >= 1 && rec->day <= 31) ? rec->day : 1;
    uint16_t d = (uint16_t)((y << 9) | (mo << 5) | dy);
    b[9] = (uint8_t)(d & 0xFFu);
    b[10] = (uint8_t)((d >> 8) & 0xFFu);

    uint16_t t = (uint16_t)(((rec->hour & 31u) << 11) | ((rec->minute & 63u) << 5));
    b[11] = (uint8_t)(t & 0xFFu);
    b[12] = (uint8_t)((t >> 8) & 0xFFu);

    b[13] = (uint8_t)((rec->mode & 0x0Fu) | ((rec->digi_mode & 0x0Fu) << 4));
    b[14] = hh_log_rst_enc(rec->rst_sent);
    b[15] = 0;
}

static void hh_log_unpack_flash(const uint8_t b[16], hh_qso_t* rec)
{
    memset(rec, 0, sizeof(*rec));
    uint64_t bits = 0;
    for (int i = 0; i < 7; i++) {
        bits |= ((uint64_t)b[i]) << (8 * i);
    }
    for (int i = 0; i < 9; i++) {
        uint8_t code = (uint8_t)((bits >> (6 * (8 - i))) & 0x3Fu);
        rec->call[i] = hh_log_code_char(code);
    }
    rec->call[9] = 0;
    for (int i = 8; i >= 0; i--) {
        if (rec->call[i] == ' ' || rec->call[i] == 0) rec->call[i] = 0;
        else break;
    }
    rec->freq = (uint32_t)(b[7] | ((uint32_t)b[8] << 8)) * 1000u;

    uint16_t d = (uint16_t)(b[9] | ((uint16_t)b[10] << 8));
    rec->year = (uint16_t)(2000u + ((d >> 9) & 0x7Fu));
    rec->month = (uint8_t)((d >> 5) & 0x0Fu);
    rec->day = (uint8_t)(d & 0x1Fu);
    uint16_t t = (uint16_t)(b[11] | ((uint16_t)b[12] << 8));
    rec->hour = (uint8_t)((t >> 11) & 0x1Fu);
    rec->minute = (uint8_t)((t >> 5) & 0x3Fu);
    rec->mode = (uint8_t)(b[13] & 0x0Fu);
    rec->digi_mode = (uint8_t)((b[13] >> 4) & 0x0Fu);
    rec->rst_sent = hh_log_rst_dec(b[14]);
    rec->rst_rcvd = rec->rst_sent;
}

static uint16_t hh_log_cap(void)
{
    switch (lg.mode) {
    case HH_LOG_MODE_EEPROM: return HH_LOG_EEPROM_CAP;
    case HH_LOG_MODE_FLASH:  return HH_LOG_FLASH_CAP;
    default:                 return HH_LOG_RAM_CAP;
    }
}

static void hh_log_write_header(void)
{
    if (lg.mode == HH_LOG_MODE_EEPROM) {
        hh_log_hdr_t h;
        h.magic = HH_LOG_MAGIC;
        h.count = lg.count;
        h.head = lg.head;
        h.pad[0] = 0;
        h.pad[1] = 0;
        hh_ser_write(HH_LOG_EEPROM_BASE, &h, (uint16_t)sizeof(h));
    } else if (lg.mode == HH_LOG_MODE_FLASH) {
        uint16_t v = (uint16_t)((lg.count & 0xFFu) | ((lg.head & 0xFFu) << 8));
        Flash_UpdateVariable(HH_LOG_FLASH_HDR_ID, v);
    }
}

static void hh_log_load_header(void)
{
    lg.mode = hh_log_detect_mode();
    lg.save_err = false;
    if (lg.mode == HH_LOG_MODE_EEPROM) {
        hh_log_hdr_t h, h2;
        bool ok1 = hh_ser_read(HH_LOG_EEPROM_BASE, &h, (uint16_t)sizeof(h));
        bool ok2 = hh_ser_read(HH_LOG_EEPROM_BASE, &h2, (uint16_t)sizeof(h2));
        if (ok1 && ok2) {
            if (h.magic == HH_LOG_MAGIC && h.count <= HH_LOG_EEPROM_CAP && h.head < HH_LOG_EEPROM_CAP) {
                lg.count = h.count;
                lg.head = h.head;
            } else if (memcmp(&h, &h2, sizeof(h)) == 0) {
                lg.count = 0;
                lg.head = 0;
                hh_log_write_header();          /* stable but unformatted data: start a fresh log */
            } else {
                lg.count = 0;                   /* unstable read (bus glitch): keep RAM defaults, do not wipe */
                lg.head = 0;
            }
        } else {
            /* serial EEPROM does not answer: use the flash fallback if the config lives there, else RAM */
            lg.mode = (ts.configstore_in_use == CONFIGSTORE_IN_USE_FLASH) ? HH_LOG_MODE_FLASH : HH_LOG_MODE_RAM;
            lg.count = 0;
            lg.head = 0;
        }
    }
    if (lg.mode == HH_LOG_MODE_FLASH) {
        uint16_t v = 0xFFFF;
        if (Flash_ReadVariable(HH_LOG_FLASH_HDR_ID, &v) == 0) {
            uint16_t cnt = v & 0xFFu;
            uint16_t hd = (v >> 8) & 0xFFu;
            if (cnt <= HH_LOG_FLASH_CAP && hd < HH_LOG_FLASH_CAP) {
                lg.count = cnt;
                lg.head = hd;
                return;
            }
        }
        lg.count = 0;
        lg.head = 0;
        Flash_UpdateVariable(HH_LOG_FLASH_HDR_ID, 0);
    }
}

static bool hh_log_read_phys(uint16_t phys, hh_qso_t* rec)
{
    switch (lg.mode) {
    case HH_LOG_MODE_EEPROM:
        if (phys >= HH_LOG_EEPROM_CAP) return false;
        return hh_ser_read(HH_LOG_EEPROM_BASE + (uint32_t)sizeof(hh_log_hdr_t) + (uint32_t)phys * HH_LOG_REC_SIZE,
                           rec, HH_LOG_REC_SIZE);
    case HH_LOG_MODE_FLASH: {
        if (phys >= HH_LOG_FLASH_CAP) return false;
        uint8_t b[16];
        uint16_t base = (uint16_t)(HH_LOG_FLASH_BASE_ID + phys * HH_LOG_FLASH_REC_VARS);
        for (int i = 0; i < HH_LOG_FLASH_REC_VARS; i++) {
            uint16_t v = 0xFFFF;
            if (Flash_ReadVariable((uint16_t)(base + i), &v) != 0) v = 0xFFFF;
            b[i * 2] = (uint8_t)(v & 0xFFu);
            b[i * 2 + 1] = (uint8_t)((v >> 8) & 0xFFu);
        }
        hh_log_unpack_flash(b, rec);
        return true;
    }
    default:
        if (phys >= HH_LOG_RAM_CAP) return false;
        memcpy(rec, &hh_ram_log[phys], sizeof(*rec));
        return true;
    }
}

static bool hh_log_write_phys(uint16_t phys, const hh_qso_t* rec)
{
    switch (lg.mode) {
    case HH_LOG_MODE_EEPROM:
        if (phys >= HH_LOG_EEPROM_CAP) return false;
        return hh_ser_write(HH_LOG_EEPROM_BASE + (uint32_t)sizeof(hh_log_hdr_t) + (uint32_t)phys * HH_LOG_REC_SIZE,
                            rec, HH_LOG_REC_SIZE);
    case HH_LOG_MODE_FLASH: {
        if (phys >= HH_LOG_FLASH_CAP) return false;
        uint8_t b[16];
        hh_log_pack_flash(rec, b);
        uint16_t base = (uint16_t)(HH_LOG_FLASH_BASE_ID + phys * HH_LOG_FLASH_REC_VARS);
        for (int i = 0; i < HH_LOG_FLASH_REC_VARS; i++) {
            uint16_t v = (uint16_t)(b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
            if (Flash_UpdateVariable((uint16_t)(base + i), v) != HAL_OK) return false;
        }
        return true;
    }
    default:
        if (phys >= HH_LOG_RAM_CAP) return false;
        memcpy(&hh_ram_log[phys], rec, sizeof(*rec));
        return true;
    }
}

static bool hh_log_add(const char* call, uint16_t rst)
{
    hh_qso_t rec;
    memset(&rec, 0, sizeof(rec));
    size_t n = strlen(call);
    if (n > 9u) n = 9u;
    memcpy(rec.call, call, n);
    rec.call[n] = 0;

    uint16_t year; uint8_t month, day, hour, minute, second;
    UiSwClock_GetUtc(&year, &month, &day, &hour, &minute, &second);
    rec.year = year;
    rec.month = month;
    rec.day = day;
    rec.hour = hour;
    rec.minute = minute;
    rec.freq = hh_display_freq();
    rec.mode = ts.dmod_mode;
    rec.digi_mode = (ts.dmod_mode == DEMOD_DIGI) ? (uint8_t)ts.digital_mode : 0;
    rec.rst_sent = rst;
    rec.rst_rcvd = rst;

    uint16_t cap = hh_log_cap();
    if (lg.head >= cap) lg.head = 0;
    bool ok = hh_log_write_phys(lg.head, &rec);
    if (!ok) {
        lg.save_err = true;
        return false;
    }
    lg.head = (uint16_t)((lg.head + 1u) % cap);
    if (lg.count < cap) lg.count++;
    hh_log_write_header();
    lg.save_err = false;
    return true;
}

static void hh_log_del_last(void)
{
    uint16_t cap = hh_log_cap();
    if (lg.count == 0) return;
    lg.head = (uint16_t)((lg.head + cap - 1u) % cap);
    lg.count--;
    hh_log_write_header();
}

/* ------------------------------------------------------------- QSO logger (drawing + touch) */

static void hh_fmt_mhz(uint32_t hz, char* out, size_t n)
{
    unsigned long mhz = (unsigned long)(hz / 1000000u);
    unsigned long frac = (unsigned long)((hz / 1000u) % 1000u);
    snprintf(out, n, "%lu.%03lu", mhz, frac);
}

static void hh_log_clock_str(char* out, size_t n)
{
    uint16_t year; uint8_t month, day, hour, minute, second;
    UiSwClock_GetUtc(&year, &month, &day, &hour, &minute, &second);
    snprintf(out, n, "%02u:%02uZ %02u.%02u", (unsigned)hour, (unsigned)minute, (unsigned)day, (unsigned)month);
}

static void hh_draw_btn(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const char* label,
                        uint16_t bg, uint16_t brd, uint16_t fg)
{
    hh_round_pill(x, y, w, h, brd, bg);
    uint16_t tw = hh_text_width(label, HH_F_MID);
    int tx = (int)x + ((int)w - (int)tw) / 2;
    int ty = (int)y + ((int)h - 12) / 2;
    hh_text((uint16_t)tx, (uint16_t)ty, label, fg, bg, HH_F_MID);
}

static void hh_draw_key(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const char* label)
{
    hh_round_pill(x, y, w, h, HH_COL_BTN_BRD, HH_COL_BTN);
    uint16_t tw = hh_text_width(label, HH_F_MID);
    int tx = (int)x + ((int)w - (int)tw) / 2;
    int ty = (int)y + ((int)h - 12) / 2;
    hh_text((uint16_t)tx, (uint16_t)ty, label, HH_COL_TEXT, HH_COL_BTN, HH_F_MID);
}

static void hh_log_draw_header(void)
{
    char clk[16];
    hh_log_clock_str(clk, sizeof(clk));
    snprintf(lg.clock_txt, sizeof(lg.clock_txt), "%s", clk);

    hh_begin();
    hh_fill_rect(0, 0, HH_W, HH_TOP_H, HH_COL_BG);
    if (hh.screen == HH_SCREEN_LOG) {
        char cnt[16];
        hh_text(6, 2, "QSO LOG", HH_COL_LABEL, HH_COL_BG, HH_F_SMALL);
        if (lg.note[0]) {
            hh_text(64, 2, lg.note, HH_COL_VALUE, HH_COL_BG, HH_F_SMALL);
        } else {
            snprintf(cnt, sizeof(cnt), "%u QSO", (unsigned)lg.count);
            hh_text(64, 2, cnt, HH_COL_VALUE, HH_COL_BG, HH_F_SMALL);
        }
    } else {
        if (lg.save_err) {
            hh_text(6, 2, "SAVE ERR", HH_COL_RED, HH_COL_BG, HH_F_SMALL);
        } else {
            hh_text(6, 2, "NEW QSO", HH_COL_LABEL, HH_COL_BG, HH_F_SMALL);
        }
    }
    uint16_t cw = hh_text_width(clk, HH_F_SMALL);
    hh_text((uint16_t)(HH_W - 6 - cw), 2, clk, HH_COL_TEXT, HH_COL_BG, HH_F_SMALL);
    hh_end();
}

static void hh_log_draw_list_rows(void)
{
    hh_begin();
    for (int i = 0; i < 8; i++) {
        uint32_t from_newest = (uint32_t)lg.page * 8u + (uint32_t)i;
        if (from_newest >= lg.count) break;
        uint16_t cap = hh_log_cap();
        uint16_t phys = (uint16_t)((lg.head + cap - 1u - from_newest) % cap);
        hh_qso_t rec;
        if (!hh_log_read_phys(phys, &rec)) continue;
        uint16_t y = (uint16_t)(19 + i * 27);
        hh_round_rect(4, y, 232, 25, 4, HH_COL_PANEL_BRD);
        hh_round_rect(5, (uint16_t)(y + 1), 230, 23, 3, HH_COL_PANEL);

        char call[11];
        snprintf(call, sizeof(call), "%.9s", rec.call);
        hh_text(10, (uint16_t)(y + 1), call, HH_COL_TEXT, HH_COL_PANEL, HH_F_SMALL);

        char fbuf[12];
        hh_fmt_mhz(rec.freq, fbuf, sizeof(fbuf));
        uint16_t fw = hh_text_width(fbuf, HH_F_SMALL);
        hh_text((uint16_t)(228 - fw), (uint16_t)(y + 1), fbuf, HH_COL_VALUE, HH_COL_PANEL, HH_F_SMALL);

        char dts[16];
        snprintf(dts, sizeof(dts), "%02u.%02u %02u:%02uZ", (unsigned)rec.day, (unsigned)rec.month,
                 (unsigned)rec.hour, (unsigned)rec.minute);
        hh_text(10, (uint16_t)(y + 13), dts, HH_COL_LABEL, HH_COL_PANEL, HH_F_SMALL);

        const BandInfo* bi = RadioManagement_GetBand(rec.freq);
        const char* bname = (bi != NULL && bi->name != NULL) ? bi->name : "";
        const char* mstr = hh_mode_str(rec.mode, rec.digi_mode);
        char info[24];
        if (bname[0]) {
            snprintf(info, sizeof(info), "%s %s %u", bname, mstr, (unsigned)rec.rst_rcvd);
        } else {
            snprintf(info, sizeof(info), "%s %u", mstr, (unsigned)rec.rst_rcvd);
        }
        int ix = 228 - (int)hh_text_width(info, HH_F_SMALL);
        if (ix < 112) ix = 112;
        hh_text((uint16_t)ix, (uint16_t)(y + 13), info, HH_COL_TEXT, HH_COL_PANEL, HH_F_SMALL);
    }
    hh_end();
}

static void hh_log_draw_list_buttons(void)
{
    hh_begin();
    hh_fill_rect(0, 238, HH_W, (uint16_t)(HH_H - 238), HH_COL_BG);
    uint16_t maxp = (lg.count > 0) ? (uint16_t)((lg.count - 1u) / 8u) : 0;

    hh_draw_btn(5, 240, 74, 30, "NEWER",
                HH_COL_BTN, HH_COL_BTN_BRD, (lg.page > 0) ? HH_COL_TEXT : HH_COL_DIMTXT);
    hh_draw_btn(83, 240, 74, 30, "OLDER",
                HH_COL_BTN, HH_COL_BTN_BRD, (lg.page < maxp) ? HH_COL_TEXT : HH_COL_DIMTXT);
    if (lg.del_armed) {
        hh_draw_btn(161, 240, 74, 30, "SURE?", HH_RGB565(120, 30, 30), HH_COL_RED, HH_COL_TEXT);
    } else {
        hh_draw_btn(161, 240, 74, 30, "DEL",
                    HH_COL_BTN, HH_COL_BTN_BRD, (lg.count > 0) ? HH_COL_TEXT : HH_COL_DIMTXT);
    }
    hh_draw_btn(4, 276, 112, 38, "NEW QSO", HH_COL_OK, HH_COL_GREEN, HH_COL_TEXT);
    hh_draw_btn(120, 276, 44, 38, "USB", HH_COL_BTN, HH_COL_BTN_BRD, HH_COL_TEXT);
    hh_draw_btn(168, 276, 68, 38, "BACK", HH_COL_BTN, HH_COL_BTN_BRD, HH_COL_TEXT);
    hh_end();
}

static void hh_log_draw_list(void)
{
    hh_begin();
    hh_fill_rect(0, 0, HH_W, HH_H, HH_COL_BG);
    hh_end();
    hh_log_draw_header();
    hh_log_draw_list_rows();
    hh_log_draw_list_buttons();
    if (lg.count == 0) {
        hh_begin();
        hh_text_centered(0, 78, HH_W, "No QSOs yet", HH_COL_TEXT, HH_COL_BG, HH_F_MID);
        hh_text_centered(0, 98, HH_W, "Tap NEW QSO to log one", HH_COL_DIMTXT, HH_COL_BG, HH_F_SMALL);
        hh_end();
    }
}

static void hh_log_draw_call(void)
{
    hh_begin();
    hh_fill_rect(0, 17, HH_W, 33, HH_COL_BG);
    hh_round_rect(4, 18, 232, 30, 6, HH_COL_PANEL_BRD);
    hh_round_rect(5, 19, 230, 28, 5, HH_COL_PANEL);
    const int ty = 18 + (30 - 12) / 2;
    if (lg.call_len == 0) {
        hh_text_centered(5, (uint16_t)ty, 230, "CALLSIGN", HH_COL_DIMTXT, HH_COL_PANEL, HH_F_MID);
    } else {
        uint16_t len = lg.call_len;
        uint16_t curs = (len < 9u) ? 1u : 0u;
        uint16_t tw = (uint16_t)((len + curs) * 12u);
        int x = (int)((HH_W - tw) / 2);
        char cbuf[11];
        snprintf(cbuf, sizeof(cbuf), "%.9s", lg.call);
        hh_text((uint16_t)x, (uint16_t)ty, cbuf, HH_COL_TEXT, HH_COL_PANEL, HH_F_MID);
        if (curs) {
            hh_draw_glyph((uint16_t)(x + (int)len * 12), (uint16_t)ty, '_', HH_COL_VALUE, HH_COL_PANEL, hh_font(HH_F_MID));
        }
    }
    hh_end();
}

static void hh_log_draw_info(void)
{
    uint32_t f = hh_display_freq();
    const BandInfo* bi = RadioManagement_GetBand(f);
    const char* bname = (bi != NULL && bi->name != NULL) ? bi->name : "";
    const char* mstr = hh_mode_str(ts.dmod_mode, ts.digital_mode);
    char left[24];
    if (bname[0]) {
        snprintf(left, sizeof(left), "%s %s", bname, mstr);
    } else {
        snprintf(left, sizeof(left), "%s", mstr);
    }
    char fbuf[12];
    hh_fmt_mhz(f, fbuf, sizeof(fbuf));
    char rst[16];
    snprintf(rst, sizeof(rst), "RST %u", (unsigned)lg.rst);

    hh_begin();
    hh_fill_rect(0, 50, HH_W, 29, HH_COL_BG);
    hh_round_rect(4, 52, 232, 24, 5, HH_COL_PANEL_BRD);
    hh_round_rect(5, 53, 230, 22, 4, HH_COL_PANEL);
    hh_text(10, 58, left, HH_COL_LABEL, HH_COL_PANEL, HH_F_SMALL);
    hh_text(122, 58, fbuf, HH_COL_TEXT, HH_COL_PANEL, HH_F_SMALL);
    uint16_t rw = hh_text_width(rst, HH_F_SMALL);
    hh_text((uint16_t)(230 - rw), 58, rst, HH_COL_VALUE, HH_COL_PANEL, HH_F_SMALL);
    hh_end();

    lg.last_freq = f;
    lg.last_mode = ts.dmod_mode;
    lg.last_digi = (uint8_t)ts.digital_mode;
}

static void hh_log_draw_keys(void)
{
    static const char digits[] = "1234567890";
    static const char* const rows[3] = { "QWERTYUI", "OPASDFGH", "JKLZXCVB" };
    static const char row3[] = "NM/";

    hh_begin();
    hh_fill_rect(0, 80, HH_W, 174, HH_COL_BG);

    for (int i = 0; i < 10; i++) {
        char k[2] = { digits[i], 0 };
        hh_draw_key((uint16_t)(1 + i * 24), 84, 22, 28, k);
    }
    for (int r = 0; r < 3; r++) {
        uint16_t y = (uint16_t)(115 + r * 35);
        for (int i = 0; i < 8; i++) {
            char k[2] = { rows[r][i], 0 };
            hh_draw_key((uint16_t)(1 + i * 30), y, 28, 32, k);
        }
    }
    {
        uint16_t y = (uint16_t)(115 + 3 * 35);
        for (int i = 0; i < 3; i++) {
            char k[2] = { row3[i], 0 };
            hh_draw_key((uint16_t)(1 + i * 30), y, 28, 32, k);
        }
        hh_draw_key(91, y, 148, 32, "DEL");
    }
    hh_end();
}

static void hh_log_draw_entry_buttons(void)
{
    hh_begin();
    hh_fill_rect(0, 254, HH_W, (uint16_t)(HH_H - 254), HH_COL_BG);
    if (lg.call_len > 0) {
        hh_draw_btn(4, 258, 148, 40, "SAVE", HH_COL_OK, HH_COL_GREEN, HH_COL_TEXT);
    } else {
        hh_draw_btn(4, 258, 148, 40, "SAVE", HH_COL_BTN, HH_COL_BTN_BRD, HH_COL_DIMTXT);
    }
    hh_draw_btn(156, 258, 80, 40, "BACK", HH_COL_BTN, HH_COL_BTN_BRD, HH_COL_TEXT);
    hh_end();
}

static void hh_log_draw_entry(void)
{
    hh_begin();
    hh_fill_rect(0, 0, HH_W, HH_H, HH_COL_BG);
    hh_end();
    hh_log_draw_header();
    hh_log_draw_call();
    hh_log_draw_info();
    hh_log_draw_keys();
    hh_log_draw_entry_buttons();
}

static void hh_log_rst_next(void)
{
    const uint16_t* tab;
    size_t n;
    if (hh_phone_mode(ts.dmod_mode)) {
        tab = hh_log_rst_ph; n = sizeof(hh_log_rst_ph) / sizeof(hh_log_rst_ph[0]);
    } else {
        tab = hh_log_rst_cw; n = sizeof(hh_log_rst_cw) / sizeof(hh_log_rst_cw[0]);
    }
    for (size_t i = 0; i < n; i++) {
        if (tab[i] == lg.rst) {
            lg.rst = tab[(i + 1u) % n];
            return;
        }
    }
    lg.rst = tab[0];
}

static void hh_log_open(void)
{
    if (!lg.loaded) {
        hh_log_load_header();
        lg.loaded = true;
    }
    lg.page = 0;
    lg.del_armed = false;
    lg.save_err = false;
    lg.note[0] = 0;
    hh.screen = HH_SCREEN_LOG;
    hh.last_tick = ts.sysclock;
    hh_log_draw_list();
}

static void hh_log_open_new(void)
{
    lg.call[0] = 0;
    lg.call_len = 0;
    lg.del_armed = false;
    lg.save_err = false;
    lg.note[0] = 0;
    lg.rst = hh_phone_mode(ts.dmod_mode) ? 59u : 599u;
    hh.screen = HH_SCREEN_NEW;
    hh.last_tick = ts.sysclock;
    hh_log_draw_entry();
}

static void hh_log_close(void)
{
    hh.screen = HH_SCREEN_MAIN;
    hh.last_tick = ts.sysclock;
    hh.last_spec_tick = ts.sysclock;
    hh_draw_all();
}

static void hh_log_append_char(char c)
{
    if (lg.save_err) {
        lg.save_err = false;
        hh_log_draw_header();
    }
    if (lg.call_len >= 9u) return;
    lg.call[lg.call_len++] = c;
    lg.call[lg.call_len] = 0;
    hh_log_draw_call();
    if (lg.call_len == 1u) hh_log_draw_entry_buttons();
}

static void hh_log_backspace(void)
{
    if (lg.call_len == 0) return;
    lg.call[--lg.call_len] = 0;
    hh_log_draw_call();
    if (lg.call_len == 0u) hh_log_draw_entry_buttons();
}

static void hh_log_entry_save(void)
{
    if (lg.call_len == 0) return;
    if (!hh_log_add(lg.call, lg.rst)) {
        hh_log_draw_header();           /* shows "SAVE ERR", stays on the entry screen */
        return;
    }
    lg.call[0] = 0;
    lg.call_len = 0;
    lg.page = 0;
    lg.del_armed = false;
    lg.note[0] = 0;
    hh.screen = HH_SCREEN_LOG;
    hh.last_tick = ts.sysclock;
    hh_log_draw_list();
}

/* ADIF export over the USB virtual serial port (same CDC port as CAT): close the CAT program,
   open a serial terminal / capture on the mcHF COM port, then tap USB in the log list */
static const char* hh_adif_mode(uint8_t mode, uint8_t digi)
{
    switch (mode) {
    case DEMOD_LSB:
    case DEMOD_USB: return "SSB";
    case DEMOD_CW:  return "CW";
    case DEMOD_AM:
    case DEMOD_SAM: return "AM";
    case DEMOD_FM:  return "FM";
    case DEMOD_DIGI:
        switch (digi) {
#ifdef USE_FREEDV
        case DigitalMode_FreeDV: return "DV";
#endif
        case DigitalMode_RTTY:   return "RTTY";
        case DigitalMode_BPSK:   return "PSK31";
        default:                 return "DATA";
        }
    default: return "DATA";
    }
}

static bool hh_usb_connected(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED;
}

static bool hh_usb_send_str(const char* s)
{
    uint16_t len = (uint16_t)strlen(s);
    if (len == 0) return true;
    for (int tries = 0; tries < 200; tries++) {
        if (CDC_Transmit_FS((uint8_t*)s, len) == USBD_OK) return true;
        HAL_Delay(1);
    }
    return false;
}

static void hh_log_export_adif(void)
{
    if (!hh_usb_connected()) {
        snprintf(lg.note, sizeof(lg.note), "NO USB");
        hh_log_draw_header();
        return;
    }
    if (lg.count == 0) {
        snprintf(lg.note, sizeof(lg.note), "EMPTY");
        hh_log_draw_header();
        return;
    }
    snprintf(lg.note, sizeof(lg.note), "SENDING");
    hh_log_draw_header();
    HAL_Delay(50);
    if (!hh_usb_send_str("<adif_ver:5>3.1.0 <programid:6>mcHFHH <eoh>\r\n")) {
        snprintf(lg.note, sizeof(lg.note), "USB ERR");
        hh_log_draw_header();
        return;
    }
    uint16_t sent = 0;
    uint16_t cap = hh_log_cap();
    for (uint16_t i = 0; i < lg.count; i++) {
        uint16_t phys = (uint16_t)((lg.head + cap - lg.count + i) % cap);
        hh_qso_t rec;
        if (!hh_log_read_phys(phys, &rec)) continue;
        char call[11];
        snprintf(call, sizeof(call), "%.9s", rec.call);
        char fbuf[16];
        unsigned long mhz = (unsigned long)(rec.freq / 1000000u);
        unsigned long frac = (unsigned long)((rec.freq % 1000000u) / 10u);   /* 5 decimals of MHz = 10 Hz */
        snprintf(fbuf, sizeof(fbuf), "%lu.%05lu", mhz, frac);
        const BandInfo* bi = RadioManagement_GetBand(rec.freq);
        const char* bname = (bi != NULL && bi->name != NULL) ? bi->name : "";
        const char* mstr = hh_adif_mode(rec.mode, rec.digi_mode);
        char rst_s[8], rst_r[8];
        snprintf(rst_s, sizeof(rst_s), "%u", (unsigned)rec.rst_sent);
        snprintf(rst_r, sizeof(rst_r), "%u", (unsigned)rec.rst_rcvd);
        char line[160];
        int pos = 0;
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<call:%u>%s ", (unsigned)strlen(call), call);
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<qso_date:8>%04u%02u%02u ",
                        (unsigned)rec.year, (unsigned)rec.month, (unsigned)rec.day);
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<time_on:4>%02u%02u ",
                        (unsigned)rec.hour, (unsigned)rec.minute);
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<freq:%u>%s ", (unsigned)strlen(fbuf), fbuf);
        if (bname[0]) {
            pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<band:%u>%s ", (unsigned)strlen(bname), bname);
        }
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<mode:%u>%s ", (unsigned)strlen(mstr), mstr);
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<rst_sent:%u>%s ", (unsigned)strlen(rst_s), rst_s);
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "<rst_rcvd:%u>%s <eor>\r\n", (unsigned)strlen(rst_r), rst_r);
        if (!hh_usb_send_str(line)) break;
        sent++;
        HAL_Delay(5);
    }
    snprintf(lg.note, sizeof(lg.note), "SENT %u", (unsigned)sent);
    hh_log_draw_header();
}

static void hh_log_list_touch(int px, int py)
{
    if (py >= 240 && py < 270) {
        uint16_t maxp = (lg.count > 0) ? (uint16_t)((lg.count - 1u) / 8u) : 0;
        if (px >= 5 && px < 79) {
            if (lg.page > 0) lg.page--;
            lg.del_armed = false;
            hh_log_draw_list();
        } else if (px >= 83 && px < 157) {
            if (lg.page < maxp) lg.page++;
            lg.del_armed = false;
            hh_log_draw_list();
        } else if (px >= 161 && px < 235) {
            if (lg.count > 0) {
                if (!lg.del_armed) {
                    lg.del_armed = true;
                    hh_log_draw_list_buttons();
                } else {
                    lg.del_armed = false;
                    hh_log_del_last();
                    if (lg.count == 0) {
                        lg.page = 0;
                    } else {
                        maxp = (uint16_t)((lg.count - 1u) / 8u);
                        if (lg.page > maxp) lg.page = maxp;
                    }
                    hh_log_draw_list();
                }
            }
        }
        return;
    }
    if (py >= 276 && py < 314) {
        if (px >= 4 && px < 116) {
            hh_log_open_new();
        } else if (px >= 120 && px < 164) {
            hh_log_export_adif();
        } else if (px >= 168 && px < 236) {
            hh_log_close();
        }
        return;
    }
    if (lg.del_armed) {
        lg.del_armed = false;
        hh_log_draw_list_buttons();
    }
}

static void hh_log_entry_touch(int px, int py)
{
    if (py >= 50 && py < 79) {          /* info card: tap cycles the RST (599/579/... or 59/58/...) */
        hh_log_rst_next();
        hh_log_draw_info();
        return;
    }
    if (py >= 84 && py < 112) {         /* digits row */
        if (px >= 1) {
            int i = (px - 1) / 24;
            int off = (px - 1) % 24;
            if (i < 10 && off < 22) {
                static const char dg[] = "1234567890";
                hh_log_append_char(dg[i]);
            }
        }
        return;
    }
    for (int r = 0; r < 4; r++) {
        int ry = 115 + r * 35;
        if (py >= ry && py < ry + 32) {
            if (r < 3) {
                static const char* const rows[3] = { "QWERTYUI", "OPASDFGH", "JKLZXCVB" };
                if (px >= 1) {
                    int i = (px - 1) / 30;
                    int off = (px - 1) % 30;
                    if (i < 8 && off < 28) hh_log_append_char(rows[r][i]);
                }
            } else {
                static const char row3[] = "NM/";
                if (px >= 1 && px < 91) {
                    int i = (px - 1) / 30;
                    int off = (px - 1) % 30;
                    if (i < 3 && off < 28) hh_log_append_char(row3[i]);
                } else if (px >= 91 && px < 239) {
                    hh_log_backspace();
                }
            }
            return;
        }
    }
    if (py >= 258 && py < 298) {
        if (px >= 4 && px < 152) {
            hh_log_entry_save();
        } else if (px >= 156 && px < 236) {
            hh.screen = HH_SCREEN_LOG;
            lg.page = 0;
            lg.del_armed = false;
            hh.last_tick = ts.sysclock;
            hh_log_draw_list();
        }
    }
}

static void hh_log_tick(void)
{
    char clk[16];
    hh_log_clock_str(clk, sizeof(clk));
    if (strcmp(clk, lg.clock_txt) != 0) {
        hh_log_draw_header();
    }
    if (hh.screen == HH_SCREEN_NEW) {
        if (lg.last_freq != hh_display_freq() || lg.last_mode != ts.dmod_mode || lg.last_digi != (uint8_t)ts.digital_mode) {
            hh_log_draw_info();
        }
    }
}

/* ------------------------------------------------------------- band chooser (portrait) */
/* Opened by touching the band/mode chip in the top bar, the MHz digits of the frequency
   (the leading digits - like the classic "first digits = select band" touch area) or the empty
   part of the frequency card. Lists the enabled ham bands of the current band set, sorted by
   frequency, with the frequency stored in each band memory; tapping a band switches to it
   (same save-and-switch as the BAND +/- buttons). "BACK" closes without changing. */

#define HH_BAND_COLS     3
#define HH_BAND_X0       4
#define HH_BAND_Y0       24
#define HH_BAND_Y1       316
#define HH_BAND_GAP      4
#define HH_BAND_CELL_W   74
#define HH_BAND_CELL_H   54

static const BandInfo* hh_band_items[MAX_BANDS];
static uint8_t hh_band_n;

static void hh_band_build(void)
{
    uint8_t n = 0;
    /* first pass: only the enabled band memories; fallback pass: all ham bands of the band set */
    for (int pass = 0; pass < 2 && n == 0; pass++) {
        n = 0;
        for (int i = 0; i < MAX_BANDS; i++) {
            const BandInfo* bi = bandInfo[i];
            if (bi == NULL || bi->name == NULL || RadioManagement_IsGenericBand(bi)) continue;
            uint8_t bm = (uint8_t)bi->band_mode;
            if (bm >= MAX_BAND_NUM) continue;
#ifndef USE_MEMORY_MODE
            if (pass == 0 && !band_enabled[bm]) continue;
#endif
            if (n < MAX_BANDS) hh_band_items[n++] = bi;
        }
    }
    /* sort ascending by the lower band edge (selection sort, n <= 17) */
    for (int a = 0; a < n; a++) {
        for (int b = a + 1; b < n; b++) {
            if (hh_band_items[b]->tune < hh_band_items[a]->tune) {
                const BandInfo* t = hh_band_items[a];
                hh_band_items[a] = hh_band_items[b];
                hh_band_items[b] = t;
            }
        }
    }
    hh_band_n = n;
}

/* cell height and top y of the button grid: centered vertically in HH_BAND_Y0..HH_BAND_Y1 */
static uint16_t hh_band_grid_h(uint8_t rows, uint16_t* y0)
{
    const uint16_t avail = (uint16_t)(HH_BAND_Y1 - HH_BAND_Y0);
    uint16_t h = (uint16_t)((avail - (uint16_t)(rows - 1u) * HH_BAND_GAP) / rows);
    if (h > HH_BAND_CELL_H) h = HH_BAND_CELL_H;
    const uint16_t total = (uint16_t)(rows * h + (rows - 1u) * HH_BAND_GAP);
    *y0 = (uint16_t)(HH_BAND_Y0 + (avail - total) / 2);
    return h;
}

static void hh_band_draw(void)
{
    hh_band_build();
    const uint8_t total = (uint8_t)(hh_band_n + 1u);        /* bands + BACK */
    const uint8_t rows = (uint8_t)((total + HH_BAND_COLS - 1u) / HH_BAND_COLS);
    uint16_t gy0;
    const uint16_t ch = hh_band_grid_h(rows, &gy0);

    hh_begin();
    hh_fill_rect(0, 0, HH_W, HH_H, HH_COL_BG);
    /* header: title + current band/mode */
    hh_text(6, 2, "BAND", HH_COL_LABEL, HH_COL_BG, HH_F_SMALL);
    {
        char cur[24];
        hh_band_mode_text(cur, sizeof(cur));
        uint16_t cw = hh_text_width(cur, HH_F_SMALL);
        if (cw > 180) cw = 180;
        hh_text((uint16_t)(HH_W - 6 - cw), 2, cur, HH_COL_VALUE, HH_COL_BG, HH_F_SMALL);
    }
    hh_end();

    for (uint8_t i = 0; i < total; i++) {
        const uint8_t col = (uint8_t)(i % HH_BAND_COLS);
        const uint8_t row = (uint8_t)(i / HH_BAND_COLS);
        const uint16_t x = (uint16_t)(HH_BAND_X0 + col * (HH_BAND_CELL_W + HH_BAND_GAP));
        const uint16_t y = (uint16_t)(gy0 + row * (ch + HH_BAND_GAP));
        hh_begin();
        if (i < hh_band_n) {
            const BandInfo* bi = hh_band_items[i];
            const bool cur = (bi->band_mode == ts.band->band_mode);
            const uint16_t bg  = cur ? HH_COL_VALUE : HH_COL_BTN;
            const uint16_t brd = cur ? HH_COL_TEXT  : HH_COL_BTN_BRD;
            const uint16_t fg  = cur ? HH_COL_BG    : HH_COL_TEXT;
            hh_round_pill(x, y, HH_BAND_CELL_W, ch, brd, bg);
            const uint16_t tw = hh_text_width(bi->name, HH_F_MID);
            const uint16_t ty = (uint16_t)(y + (ch - 22) / 2);
            hh_text((uint16_t)(x + (HH_BAND_CELL_W - tw) / 2), ty, bi->name, fg, bg, HH_F_MID);
            /* frequency stored in this band memory (what selecting the band will tune to),
               shown as it will read on screen (CW RX-offset: VFO +/- sidetone, v172) */
            const VfoReg* vr = &vfo[get_active_vfo()].band[bi->band_mode];
            uint32_t f = vr->dial_value;
            if (f == 0 || f == 0xFFFFFFFFu) f = bi->tune;
            f = hh_band_mem_freq(f, vr->decod_mode, bi->band_mode);
            char fb[12];
            hh_fmt_mhz(f, fb, sizeof(fb));
            const uint16_t fw = hh_text_width(fb, HH_F_TINY);
            hh_text((uint16_t)(x + (HH_BAND_CELL_W - fw) / 2), (uint16_t)(ty + 14), fb,
                    cur ? HH_COL_BG : HH_COL_LABEL, bg, HH_F_TINY);
        } else {
            hh_round_pill(x, y, HH_BAND_CELL_W, ch, HH_COL_BTN_BRD, HH_COL_BTN);
            const char* lab = "BACK";
            const uint16_t tw = hh_text_width(lab, HH_F_MID);
            hh_text((uint16_t)(x + (HH_BAND_CELL_W - tw) / 2), (uint16_t)(y + (ch - 12) / 2),
                    lab, HH_COL_TEXT, HH_COL_BTN, HH_F_MID);
        }
        hh_end();
    }
}

static void hh_band_close(void)
{
    hh.screen = HH_SCREEN_MAIN;
    hh.last_tick = ts.sysclock;
    hh.last_spec_tick = ts.sysclock;
    hh_draw_all();
}

static void hh_band_open(void)
{
    if (hh.screen != HH_SCREEN_MAIN) return;
    hh_band_build();
    hh.screen = HH_SCREEN_BAND;
    hh.last_tick = ts.sysclock;
    hh_band_draw();
}

static void hh_band_touch(int px, int py)
{
    const uint8_t total = (uint8_t)(hh_band_n + 1u);
    const uint8_t rows = (uint8_t)((total + HH_BAND_COLS - 1u) / HH_BAND_COLS);
    uint16_t gy0;
    const uint16_t ch = hh_band_grid_h(rows, &gy0);
    for (uint8_t i = 0; i < total; i++) {
        const uint8_t col = (uint8_t)(i % HH_BAND_COLS);
        const uint8_t row = (uint8_t)(i / HH_BAND_COLS);
        const int x = HH_BAND_X0 + (int)col * (HH_BAND_CELL_W + HH_BAND_GAP);
        const int y = (int)gy0 + (int)row * ((int)ch + HH_BAND_GAP);
        if (px >= x && px < x + HH_BAND_CELL_W && py >= y && py < y + (int)ch) {
            if (i < hh_band_n) {
                const uint8_t bm = (uint8_t)hh_band_items[i]->band_mode;
                if (bm != ts.band->band_mode) {
                    UiDriver_SelectBand(bm);
                }
            }
            hh_band_close();
            return;
        }
    }
}

/* ------------------------------------------------------------- interaction */

static void hh_adjust(uint8_t p, int dir)
{
    switch (p) {
    case HH_PARAM_VOL: {
        uint8_t v = ts.rx_gain[RX_AUDIO_SPKR].value;
        uint8_t mx = ts.rx_gain[RX_AUDIO_SPKR].max;
        if (dir > 0) {
            if (v < mx) v++;
        } else {
            if (v > 0) v--;
        }
        ts.rx_gain[RX_AUDIO_SPKR].value = v;
        break;
    }
    case HH_PARAM_RFG: {
        int v = (int)agc_wdsp_conf.thresh + dir;
        if (v < -20) v = -20;
        if (v > 120) v = 120;
        agc_wdsp_conf.thresh = v;
        AudioDriver_AgcWdsp_Set();
        break;
    }
    case HH_PARAM_WPM: {
        int v = (int)ts.cw_keyer_speed + dir;
        if (v < CW_KEYER_SPEED_MIN) v = CW_KEYER_SPEED_MIN;
        if (v > CW_KEYER_SPEED_MAX) v = CW_KEYER_SPEED_MAX;
        ts.cw_keyer_speed = (uint8_t)v;
        CwGen_SetSpeed();
        ts.cw_keyer_speed_bak = ts.cw_keyer_speed;
        break;
    }
    case HH_PARAM_FLT: {
        /* custom filter mode (long press on DSP): all applicable filter paths of the mode, e.g. in CW
           every filter down to 100 Hz; otherwise only the menu presets (CW Filter 1..4 / SSB Filter 1..4) */
        uint16_t path = hh.cflt ? PATH_ALL_APPLICABLE : PATH_USE_RULES;
        AudioFilter_NextApplicableFilterPath(path | (dir < 0 ? PATH_DOWN : PATH_UP),
                                             AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode),
                                             ts.filter_path);
        AudioDriver_SetProcessingChain(ts.dmod_mode, false);
        hh.scope_sig ^= 1u;         /* force the scope redraw (passband highlight) */
        break;
    }
    case HH_PARAM_DSPP: {
        /* parameter of the active DSP mode: NR strength, manual notch frequency or peak frequency */
        switch (hh_dspp_kind()) {
        case HH_DSPP_NR: {
            int step = (ts.dsp.nr_strength >= 190 || ts.dsp.nr_strength <= 10) ? 1 : DSP_NR_STRENGTH_STEP;
            int v = (int)ts.dsp.nr_strength + dir * step;
            if (v < DSP_NR_STRENGTH_MIN) v = DSP_NR_STRENGTH_MIN;
            if (v > DSP_NR_STRENGTH_MAX) v = DSP_NR_STRENGTH_MAX;
            if (v == 189) v = 185;
            if (v == 11) v = 15;
            ts.dsp.nr_strength = (uint8_t)v;
            nr_params.alpha = 0.799f + ((float32_t)ts.dsp.nr_strength / 1000.0f);
            break;
        }
        case HH_DSPP_NOTCH: {
            ulong maxf = (ts.filters_p->sample_rate_dec == RX_DECIMATION_RATE_24KHZ) ? 10000UL : 5000UL;
            long v = (long)ts.dsp.notch_frequency + 5L * dir;
            if (v > (long)maxf) v = (long)maxf;
            if (v < (long)MIN_PEAK_NOTCH_FREQ) v = (long)MIN_PEAK_NOTCH_FREQ;
            ts.dsp.notch_frequency = (ulong)v;
            AudioDriver_SetProcessingChain(ts.dmod_mode, false);
            break;
        }
        case HH_DSPP_PEAK: {
            ulong maxf = (ts.filters_p->sample_rate_dec == RX_DECIMATION_RATE_24KHZ) ? 10000UL : 5000UL;
            long v = (long)ts.dsp.peak_frequency + 5L * dir;
            if (v > (long)maxf) v = (long)maxf;
            if (v < (long)MIN_PEAK_NOTCH_FREQ) v = (long)MIN_PEAK_NOTCH_FREQ;
            ts.dsp.peak_frequency = (ulong)v;
            AudioDriver_SetProcessingChain(ts.dmod_mode, false);
            break;
        }
        default:
            break;
        }
        break;
    }
    default:
        break;
    }
}

static bool hh_in_rect(int px, int py, int x, int y, int w, int h)
{
    return px >= x && px < x + w && py >= y && py < y + h;
}

/* after the tuning step changed (tap): move the highlight/underline, redraw the step text */
static void hh_after_step_change(void)
{
    hh.step_seen = (uint32_t)df.tuning_step;
    hh_draw_freq();
    hh_draw_meters(true);
}

/* tap on FLT: select the next predefined filter (CW Filter 1..4 in CW, SSB Filter 1..4 in LSB/USB, ...) */
static void hh_next_filter(void)
{
    AudioFilter_NextApplicableFilterPath(PATH_USE_RULES | PATH_UP,
                                         AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode),
                                         ts.filter_path);
    AudioDriver_SetProcessingChain(ts.dmod_mode, false);
    hh.scope_sig ^= 1u;             /* force the scope redraw (passband highlight) */
    hh_draw_controls();
}

/* long press on the BW / FLT pill: custom filter mode - the FLT pill becomes selected (amber) and
   the encoders cycle through ALL applicable filters of the current mode (like classic G4 hold +
   ENC3 on the main screen), e.g. in CW all band widths down to 100 Hz, not only the CW Filter 1..4
   shortcuts; a short tap on FLT (or another pill) leaves the mode */
static void hh_toggle_custom_filter(void)
{
    if (hh.cflt && hh.param == HH_PARAM_FLT) {
        hh.cflt = false;
        hh.param = HH_PARAM_NONE;
        filter_path_change = false;
    } else {
        hh.cflt = true;
        hh.param = HH_PARAM_FLT;
        filter_path_change = true;      /* also lights the classic filter-change state (BW/G4 hold) */
    }
    hh_draw_controls();
}

/* tap on DSP: next DSP mode like the classic G2 key (OFF, NR, A-NR, A-NOTCH, NR+NOTCH, NOTCH, PEAK) */
static void hh_cycle_dsp(void)
{
    if (ts.dmod_mode != DEMOD_FM) {
        UiDriver_UpdateDSPmode((uint8_t)(ts.dsp.mode + 1));
    }
    if (hh.param == HH_PARAM_DSPP && hh_dspp_kind() == HH_DSPP_NONE) {
        hh.param = HH_PARAM_NONE;
    }
    hh_draw_controls();
}

/* tap on a kHz/Hz frequency digit sets the step to that digit (1 Hz, 10 Hz, ... 100 kHz);
   the leading MHz digits (power of ten >= 6) and the rest of the card open the band chooser */
static void hh_freq_card_touch(int px, int py)
{
    hh_freq_layout();
    for (int i = 0; i < hh_freq_n; i++) {
        int x = (int)hh_freq_x[i];
        if (px >= x && px < x + HH_FREQ_DIGW && py >= HH_FREQ_Y && py < HH_FREQ_Y + 24) {
            if (hh_freq_k[i] >= 6) {
                hh_band_open();             /* MHz digits = band part -> select band */
            } else {
                uint32_t want = 1;
                for (int j = 0; j < hh_freq_k[i]; j++) want *= 10u;
                UiDriver_SetTuningStepValue(want);
                hh_after_step_change();
            }
            return;
        }
    }
    hh_band_open();                         /* margins / "MHz" suffix: band chooser too */
}

void UiHandheld_HandleTouch(int16_t hr_x, int16_t hr_y, bool long_press)
{
    if (!UiHandheld_IsActive()) return;

    /* calibrated classic display coords -> portrait (px, py) */
    int px, py;
    if (!hh_flip()) {
        px = HH_W - 1 - (int)hr_y;
        py = (int)hr_x;
    } else {
        px = (int)hr_y;
        py = HH_H - 1 - (int)hr_x;
    }
    if (px < 0 || py < 0 || px >= HH_W || py >= HH_H) return;

    /* band chooser page */
    if (hh.screen == HH_SCREEN_BAND) {
        hh_band_touch(px, py);
        return;
    }
    /* QSO logger pages have their own touch layout */
    if (hh.screen == HH_SCREEN_LOG) {
        hh_log_list_touch(px, py);
        return;
    }
    if (hh.screen == HH_SCREEN_NEW) {
        hh_log_entry_touch(px, py);
        return;
    }

    /* top bar pills: PWR = cycle TX power, band/mode = band chooser, VFO = swap VFO A/B
       (long press on VFO = open the classic menu, the touch-only way out of handheld mode) */
    if (py < HH_TOP_H) {
        hh_top_layout();
        for (int i = 0; i < (int)hh_tb.n; i++) {
            if (px >= (int)hh_tb.b[i].x && px < (int)hh_tb.b[i].x + (int)hh_tb.b[i].w) {
                switch (hh_tb.b[i].id) {
                case HH_TP_PWR:
                    hh_cycle_power();
                    hh_draw_top();
                    break;
                case HH_TP_BAND:
                case HH_TP_MODE:
                    hh_band_open();
                    break;
                case HH_TP_VFO:
                    if (long_press) {
                        /* classic menu (drawn in landscape, like F1): Display -> "Handheld mode"
                           OFF, leave the menu -> back to the landscape main screen */
                        UiDriver_ToggleMenuMode();
                    } else {
                        UiAction_ToggleVfoAB();
                        hh_draw_freq();
                    }
                    break;
                default:
                    break;
                }
                return;
            }
        }
        return;
    }
    /* step text box (left of the separator in the meter block): tap = next tuning step */
    if (py >= HH_METER_Y && py < HH_METER_Y + 14 && hh.step_tap_x0 != 0 &&
        px >= (int)hh.step_tap_x0 && px < HH_METER_SEP_X) {
        UiDriver_ChangeTuningStep(1);
        hh_after_step_change();
        return;
    }
    /* frequency card: long press = split on/off; short tap on the MHz digits / "MHz" / margins =
       band chooser; in split tap on the TX line swaps VFO A/B (F4), on the RX line = band chooser;
       tap on a kHz/Hz digit -> the marker line moves under it, step becomes that digit */
    if (py >= HH_TOP_H && py < HH_METER_Y) {
        if (long_press) {
            UiDriver_SetSplitMode(!is_splitmode());
            hh_draw_freq();
            return;
        }
        if (is_splitmode()) {
            if (py >= 33) {
                UiAction_ToggleVfoAB();
                hh_draw_freq();
            } else {
                hh_band_open();
            }
            return;
        }
        hh_freq_card_touch(px, py);
        return;
    }
    /* pills: VOL / RFG / WPM / DSP-param tap = select (pill changes colour, encoder knobs turn it),
       tap again = release; BW tap = next predefined filter (hold = custom filter mode);
       DSP tap = next DSP mode */
    hh_pills_layout();
    for (uint8_t p = 0; p < HH_PARAM_NUM; p++) {
        if (hh_pl.w[p] == 0) continue;
        if (hh_in_rect(px, py, hh_pl.x[p], hh_pl.y[p], hh_pl.w[p], HH_PILL_H)) {
            if (p == HH_PARAM_LOG) {
                hh_log_open();          /* LOG pill (bottom row, right): open the QSO logger */
                return;
            }
            if (p == HH_PARAM_FLT) {
                if (long_press) {
                    /* hold on the bandwidth (BW) pill: enter/leave the custom filter selection */
                    hh_toggle_custom_filter();
                } else if (hh.cflt) {
                    /* leave custom filter mode; a normal tap selects the next preset */
                    hh.cflt = false;
                    hh.param = HH_PARAM_NONE;
                    filter_path_change = false;
                    hh_draw_controls();
                } else {
                    hh_next_filter();
                }
                return;
            }
            if (p == HH_PARAM_DSP) {
                hh_cycle_dsp();         /* short or long: next DSP mode (custom filter is on BW/FLT only) */
                return;
            }
            if (p == HH_PARAM_DSPP && hh_dspp_kind() == HH_DSPP_NONE) {
                return;     /* the active DSP mode has no adjustable parameter */
            }
            hh.cflt = false;
            filter_path_change = false;
            hh.param = (hh.param == p) ? HH_PARAM_NONE : p;
            hh_draw_controls();
            return;
        }
    }
    /* (no bottom button row any more: MENU / SPLIT / VFO A/B / TUNE were removed for handheld) */
}

/* Called from UiDriver_RotateEncoder() for the three function encoders (ENC1/ENC2/ENC3):
   when a handheld control is selected on screen, the encoder turns it instead of its classic job. */
bool UiHandheld_EncoderStep(int8_t pot_diff)
{
    if (!UiHandheld_IsActive()) return false;
    if (hh.screen == HH_SCREEN_BAND) return true;   /* band chooser is modal: swallow encoder turns */
    if (hh.screen != HH_SCREEN_MAIN) return false;
    if (hh.param == HH_PARAM_NONE) return false;
    if (hh.param >= HH_PARAM_NUM) return false;
    int8_t step = (pot_diff < 0) ? -1 : 1;
    hh_adjust(hh.param, step);
    hh_draw_controls();
    return true;
}

/* ---------------------------------------------------------------- ticking */

static void hh_refresh_periodic(void)
{
    /* physical BW (G4) button: holding it sets the classic filter_path_change mode; mirror it
       on the handheld screen - the FLT pill turns amber and the encoders select the filters */
    {
        bool cflt_on = (hh.cflt && hh.param == HH_PARAM_FLT);
        if (filter_path_change && !cflt_on) {
            hh.cflt = true;
            hh.param = HH_PARAM_FLT;
            hh_draw_controls();
        } else if (!filter_path_change && cflt_on) {
            hh.cflt = false;
            hh.param = HH_PARAM_NONE;
            hh_draw_controls();
        }
    }

    /* spectrum view changed outside the BAND+/- cycle (e.g. Spectrum Mode in the menu):
       the engine geometry must follow (UiSpectrum_Init -> InitHandheld) and the area is redrawn */
    {
        uint8_t view = hh_view_code();
        if (view != hh.view_seen) {
            hh.view_seen = view;
            UiSpectrum_Init();
            hh.scope_sig = 0;
            hh.wf_line_seen = 0xFFFFFFFFu;
            hh_draw_middle_force();
        }
    }

    /* frequency ruler ("casuta"): redraws when the dial crosses a kHz (new numbers), zoom or colour change */
    if (hh_middle_has_scope()) {
        hh_draw_ruler(false);
    }

    /* frequency area: value / step changes, split on/off, active VFO swap, TX VFO frequency */
    {
        bool sp = is_splitmode();
        uint32_t f = hh_display_freq();
        bool need = false;
        if (sp != hh.split_seen) need = true;
        else if (f != hh.freq_val_seen || (uint32_t)df.tuning_step != hh.step_seen) need = true;
        else if (sp && (hh_split_tx_freq() != hh.tx_freq_seen || (is_vfo_b() ? 1u : 0u) != hh.vfo_b_seen)) need = true;
        if (need) {
            hh_draw_freq();
        }
    }

    /* top bar: battery, TX power setting, band, mode, RX/TX, VFO (hh_draw_top caches its sig) */
    hh_draw_top();

    /* bottom pills (values may also change from the physical encoders or classic keys/encoders) */
    {
        char sig[64];
        char vals[64];
        char v[20];
        vals[0] = 0;
        for (uint8_t p = 0; p < HH_PARAM_NUM; p++) {
            hh_param_text(p, v, sizeof(v));
            size_t l = strlen(vals);
            snprintf(vals + l, sizeof(vals) - l, "%s:%s,", hh_param_short(p), v);
        }
        snprintf(sig, sizeof(sig), "%u|%s", (unsigned)hh.param, vals);
        if (strcmp(sig, hh.ctl_sig) != 0) {
            hh_draw_controls();
        }
    }

    /* meters */
    hh_draw_meters(false);

    /* decoder text line (CW decoder / RTTY / PSK): compare the visible text itself, not a counter */
    {
        char txt[32];
        bool show;
        hh_decoder_text(txt, sizeof(txt), &show);
        if (strcmp(txt, hh.dec_shown) != 0 || (show ? 1 : 0) != hh.dec_show_seen) {
            hh_draw_decoder();
        }
    }
}

/* scope + waterfall whenever the engine produced new data (called every ~40 ms) */
static void hh_refresh_spectrum(void)
{
    if (!hh_middle_has_scope()) return;
    hh_specgeom_t g;
    hh_spec_geom(&g);
    if (g.scope_on) {
        uint32_t ss = hh_scope_sig();
        if (ss != hh.scope_sig) {
            hh_draw_scope();
            hh.scope_sig = ss;
        }
    }
    if (g.wf_on && sd.wfall_line != hh.wf_line_seen) {
        if (UiHandheld_3DModeActive()) hh_draw_waterfall3d(g.wfall_y, g.wfall_h);
        else hh_draw_waterfall(g.wfall_y, g.wfall_h);
        hh.wf_line_seen = sd.wfall_line;
    }
}

static uint8_t hh_view_code(void)
{
    return (uint8_t)((is_scopemode() ? 1u : 0u) | (is_waterfallmode() ? 2u : 0u)
                     | (UiHandheld_3DModeActive() ? 4u : 0u));
}

/* called when the view mode was changed with the keys (BAND+ and BAND- together) */
void UiHandheld_OnSpecModeChanged(void)
{
    if (!hh.active) return;
    hh.view_seen = hh_view_code();
    hh.scope_sig = 0;
    hh.wf_line_seen = 0xFFFFFFFFu;
    hh.ruler_sig[0] = 0;
    if (hh.screen != HH_SCREEN_MAIN) return;
    hh_draw_middle_force();
}

void UiHandheld_Tick(void)
{
    if (!UiHandheld_ConfigEnabled() || !UiHandheld_DisplaySupported() || hh_special_mode()) {
        if (hh.active) {
            hh.active = false;
        }
        return;
    }
    if (!hh.active) {
        /* (re)enter the handheld screen */
        hh.active = true;
        hh.screen = HH_SCREEN_MAIN;
        hh.param = HH_PARAM_NONE;
        hh.cflt = false;
        hh.last_tick = ts.sysclock;
        hh.last_spec_tick = ts.sysclock;
        hh.meter_sig[0] = 0;
        UiDriver_HandheldEncoderDefaults();     /* AF = volume, RF = RF gain, RIT = WPM (once per boot) */
        UiSpectrum_InitHandheld();      /* spectrum engine on the portrait geometry (240 wide) */
        hh.view_seen = hh_view_code();
        hh.ruler_sig[0] = 0;
        hh.scope_sig = hh_scope_sig();
        hh.wf_line_seen = sd.wfall_line;
        hh_draw_all();
        return;
    }
    uint32_t now = ts.sysclock;
    {
        /* keep the software UTC clock state (ts.sw_*) up to date about once per second, so the
           time saved to EEPROM at power off is the current time (the clock never stops) */
        static uint32_t hh_clk_keep;
        if ((uint32_t)(now - hh_clk_keep) >= 100U) {
            hh_clk_keep = now;
            UiSwClock_GetUtc(NULL, NULL, NULL, NULL, NULL, NULL);
        }
    }
    if (hh.screen != HH_SCREEN_MAIN) {
        /* QSO logger pages: no scope/waterfall/controls redraw, only header clock + info card;
           the band chooser page is static (no periodic redraw) */
        if ((uint32_t)(now - hh.last_tick) < 8U) {
            return;
        }
        hh.last_tick = now;
        if (hh.screen == HH_SCREEN_LOG || hh.screen == HH_SCREEN_NEW) {
            hh_log_tick();
        }
        return;
    }
    if ((uint32_t)(now - hh.last_spec_tick) >= 4U) {
        hh.last_spec_tick = now;
        hh_refresh_spectrum();          /* ~40 ms cadence for scope/waterfall */
    }
    if ((uint32_t)(now - hh.last_tick) < 8U) {
        return;     /* ~80 ms */
    }
    hh.last_tick = now;
    hh_refresh_periodic();
}

/* stop the handheld screen right away (F1 leaves handheld mode, see UiAction_ExitHandheldMode) */
void UiHandheld_Deactivate(void)
{
    hh.active = false;
}

void UiHandheld_OnMenuExit(void)
{
    hh.active = false;
    if (UiHandheld_ConfigEnabled() && UiHandheld_DisplaySupported() && !hh_special_mode()) {
        hh.active = true;
        hh.screen = HH_SCREEN_MAIN;
        hh.param = HH_PARAM_NONE;
        hh.cflt = false;
        hh.last_tick = ts.sysclock;
        hh.last_spec_tick = ts.sysclock;
        hh.meter_sig[0] = 0;
        UiDriver_HandheldEncoderDefaults();     /* AF = volume, RF = RF gain, RIT = WPM (once per boot) */
        UiSpectrum_InitHandheld();      /* also picks up scope/waterfall settings changed in the menu */
        hh.view_seen = hh_view_code();
        hh.ruler_sig[0] = 0;
        hh.scope_sig = hh_scope_sig();
        hh.wf_line_seen = sd.wfall_line;
        hh_draw_all();
    }
}

/* =====================================================================================
 **   MODERN LANDSCAPE MAIN SCREEN ("photo style", 320x240, touch) - v12 / v22 restyle   **
 **                                                                                     **
 **   Enabled from Display menu -> "Modern main screen" (ts.modern_main_ui, EEPROM id    **
 **   317). Drawn on the classic landscape layout; the classic UHSDR UI logic keeps       **
 **   running underneath and its drawing is swallowed by the same block as the handheld   **
 **   screen (UiHandheld_ClassicDrawBlocked). Layout (reference photo: Desktop          **
 **   "ecran mchf", deep blue theme):                                                   **
 **     y 0..11    top bar: battery+V, temp, RX/TX, PWR, antenna+band, dBm/Hz, UTC clock  **
 **     y 13..41   S/Po panel: segmented S-meter (S1..+60dB) + SWR / PWR mini bars       **
 **     y 42..67   VFO A / big frequency digits / MHz / mode pill (CW-U) / FILn + amber   **
 **                dynamic-tune underline under the step digit                           **
 **     y 68..76   chips row 1: BW:300/750  STEP:100Hz                                   **
 **     y 77..84   chips row 2: AGC:FAST DSP:OFF ... AFG:17 RFG:15 WPM:15               **
 **     y 85..96   title band "SPECTRUM SCOPE"                                           **
 **     y 97..190  scope (48 px) / frequency ruler (16 px) / waterfall (30 px) - dual;    **
 **                scope-only or waterfall-only / 3D use 78 px + ruler at the bottom     **
 **     y 193..232 five touch buttons: MENU, CW TUNE/SNAP, SPLIT, VFO A/B, TUNE          **
 **   The spectrum engine runs on the classic 320-wide geometry; the renderer draws its   **
 **   own modern palette (blue filled trace, -/+k span labels, orange centre line) and    **
 **   uses the waterfall palette/alignments of sd. The display is centred on the tuning   **
 **   line.                                                                               **
 **   Touch: buttons, PWR (cycle TX power), antenna/band + frequency (band/mode chooser), **
 **   BW/STEP/AGC/DSP chips, encoder text groups (short = next function, long = assign),  **
 **   long press on the frequency = split.                                                **
 ** ===================================================================================== */

#define LM_W                320
#define LM_H                240
#define LM_TOP_H            12

/* dark slate-navy theme (calm, low-glare colours - NOT the old saturated bright blue): the
   surfaces are tinted blue-slate instead of neutral grey and the accents (cyan labels, amber
   values, green/red status) are more present, so the screen no longer looks monochrome grey */
#define LM_COL_BG           HH_RGB565(14, 20, 34)
#define LM_COL_CARD         HH_RGB565(26, 36, 56)
#define LM_COL_CARDBRD      HH_RGB565(80, 102, 138)
#define LM_COL_SEP          HH_RGB565(52, 68, 98)
#define LM_COL_TRACK        HH_RGB565(42, 56, 84)
#define LM_COL_TICK         HH_RGB565(140, 160, 190)
#define LM_COL_BTN          HH_RGB565(34, 48, 76)
#define LM_COL_BTNBRD       HH_RGB565(92, 118, 160)
#define LM_COL_BTNTXT       HH_RGB565(240, 244, 252)
#define LM_COL_TITLE        HH_RGB565(24, 40, 74)
#define LM_COL_SPECBG       HH_RGB565(6, 10, 20)
#define LM_COL_GRID         HH_RGB565(34, 50, 80)
#define LM_COL_PASSBG       HH_RGB565(16, 30, 56)
#define LM_COL_PASSEDGE     HH_RGB565(74, 108, 156)
#define LM_COL_RULBG        HH_RGB565(12, 18, 34)
#define LM_COL_RULBRD       HH_RGB565(50, 70, 104)
#define LM_COL_MARK         HH_RGB565(255, 120, 60)
#define LM_COL_RXBG         HH_RGB565(12, 46, 34)
#define LM_COL_TXBG         HH_RGB565(60, 20, 18)
#define LM_COL_DEC          HH_RGB565(150, 226, 170)
#define LM_COL_TRC0A        HH_RGB565(18, 56, 104)
#define LM_COL_TRC0B        HH_RGB565(36, 116, 196)
#define LM_COL_TRC1B        HH_RGB565(96, 190, 238)
#define LM_COL_TRCBR        HH_RGB565(200, 235, 248)
#define LM_COL_SMFILL       HH_RGB565(228, 234, 246)
#define LM_COL_SMRED        HH_RGB565(240, 110, 84)
#define LM_COL_OK           HH_RGB565(32, 108, 68)
#define LM_COL_TEXT         HH_RGB565(238, 242, 250)
#define LM_COL_LABEL        HH_RGB565(152, 180, 212)
#define LM_COL_VALUE        HH_RGB565(255, 180, 70)
#define LM_COL_CYAN         HH_RGB565(96, 198, 244)
#define LM_COL_GREEN        HH_RGB565(110, 214, 130)
#define LM_COL_RED          HH_RGB565(242, 92, 82)
#define LM_COL_ORANGE       HH_RGB565(255, 152, 52)
#define LM_COL_YELLOW       HH_RGB565(248, 200, 96)
#define LM_COL_HINT         HH_RGB565(255, 180, 70)
#define LM_COL_DIMTXT       HH_RGB565(126, 140, 164)

/* geometry */
#define LM_PANEL_X          2
#define LM_PANEL_Y          13
#define LM_PANEL_W          316
#define LM_PANEL_H          29
#define LM_FREQ_Y           42
#define LM_FREQ_X0          46
#define LM_FREQ_CW          18      /* modern frequency digit cell width (ui_modern_freqfont.h) */
#define LM_FREQ_GAP         8       /* gap between thousands groups */
#define LM_FREQ_PILL_RIGHT  314     /* right edge of the mode pill (old FILn text removed) */
#define LM_PILL_HIT_X0      (LM_FREQ_PILL_RIGHT - 48)   /* touch zone of the mode pill (widest pill = 44 px) */
#define LM_STEP_LINE_Y      66
/* v152: single-line split view metrics (split = "RX A 14060.250   TX B 14061.000" on one row):
   RX/TX labels in the 8x12 bold font (4 chars = 32 px), frequencies in the 16x24 font with a
   tightened 13 px advance (the 16x24 glyph ink ends at column 12 of the 16 px cell, so 9-char
   kHz frequencies like 14060.250 are 8*13+13 = 117 px wide - two fit with their labels) */
#define LM_SPLIT_MARGIN     3       /* left/right margin of the split line */
#define LM_SPLIT_LBL_W      32      /* "RX A" / "TX B" width in the 8x12 bold font */
#define LM_SPLIT_LBL_GAP    3       /* label -> frequency gap */
/* frequency underline: rows 66..67.
   Grey style (modern_ui_style = 0): chip row 1: pill/clear 68..77, text 69..76; chip row 2:
   pill/clear 78..87, text 79..86; title band ("SPECTRUM SCOPE" delimiter) 88..99; spectrum:
   dual scope/waterfall: scope 100..151 (52), ruler 152..165 (14), waterfall 166..199 (34);
   single view: 86 px + ruler 186..199 (14); buttons 201..236 (36).
   Default slate-navy style (modern_ui_style = 1): two rows of bigger chips (22.12: "ce sanse is
   sa putem mari pillurile BW/STEP/AGC DSP AFG RFG WPM?"): row 1 (BW, STEP, AGC) 69..83 and
   row 2 (DSP, AFG, RFG, WPM) 85..99, both 15 px tall in the 8x8 font and spanning the full
   320 px width; title band 102..113; spectrum 114..210 (97 px: dual scope 114..156 (43),
   ruler 157..170 (14), waterfall 171..210 (40); single view 83 px + ruler 197..210), buttons
   212..235 (24). The geometry helpers lm_title_y()/lm_spec_y()/lm_spec_bottom()/
   lm_scope_dual_h()/lm_chips_bottom() below return the active style's values (the old spectrum
   bottom was tied to the grey-style button row and left rows 200..209 empty above the 210
   buttons). */
#define LM_CHIP1_Y          69
#define LM_CHIP2_Y          79
/* classic-blue style: two rows of framed chip cells (see lm_bchips_layout) */
#define LM_BC_R1_Y          69       /* row 1: BW, STEP, AGC */
#define LM_BC_R2_Y          85       /* row 2: DSP, AFG, RFG, WPM */
#define LM_BC_H             15
#define LM_BC_GAP           4
#define LM_BC_X0            4
#define LM_BC_X1            316      /* exclusive right edge */
#define LM_BC_R             4        /* corner radius */
#define LM_BC_TY            3        /* text row inside the pill: (15 - 8) / 2 */
#define LM_TITLE_Y          88
#define LM_TITLE_H          12
#define LM_SPEC_Y           100
#define LM_DEC_H            12
#define LM_BTN_Y            201
#define LM_BTN_H            36
#define LM_BTN_NUM          6
#define LM_SCOPE_H          52
#define LM_RULER_H          14
#define LM_WF_LINES_MAX     120      /* >= single-view waterfall height (116 px since v131) */

/* screens of the modern renderer */
#define LM_SCREEN_MAIN      0
#define LM_SCREEN_BAND      1
#define LM_SCREEN_MENU      2
#define LM_SCREEN_FT8       3
#define LM_SCREEN_MYINFO    4
#define LM_SCREEN_COLORS    5
#define LM_SCREEN_SSTV      6
#define LM_SCREEN_WSPR      7
/* 8 unused (was the FT8/FT4 TX page - removed: FT8/FT4 is RX only now) */
#define LM_SCREEN_WSPRRX    9
#define LM_SCREEN_CWMSG     10
#define LM_SCREEN_BCAST     11
#define LM_SCREEN_RTTY      12
#define LM_SCREEN_NAVTEX    13
#define LM_SCREEN_CWBEACON  14          /* CW beacon (VVV DE <call> <grid> ...) page */
#define LM_SCREEN_IBP       15          /* International Beacon Project monitor / tuning page */
#define LM_SCREEN_HFDL      16          /* HFDL (aviation high frequency data link) page */
#define LM_SCREEN_FREQ      17          /* manual frequency entry keypad */
#define LM_SCREEN_MODE      18          /* quick mode chooser (tap the mode pill) */

typedef struct {
    bool     active;
    uint8_t  screen;
    uint32_t last_tick;
    uint32_t last_spec_tick;
    char     top_sig[64];
    char     top_v5[8], top_t5[8], top_p4[8];
    uint16_t top_vcol_seen, top_pcol_seen;
    uint8_t  top_tx_seen, top_bcn_seen;
    char     dbm_sig[16];
    char     clock_sig[12];
    char     freq_sig[64];
    char     mode_sig[24];
    /* per-chip signatures / previous rectangles: only the changed chip is redrawn (no flicker) */
    char     bw_sig[24], st_sig[20], agc_sig[24], dsp_sig[24];
    char     encsig[3][20];
    char     enc_grp_sig[128];
    uint16_t bw_rx0, bw_rx1, st_rx0, st_rx1, agc_rx0, agc_rx1, dsp_rx0, dsp_rx1, enc_rx0;
    uint16_t enc_last_x[3];
    uint8_t  enc_last_style[3], enc_last_len[3], enc_has_last;
    uint8_t  chip_rects_valid;
    uint32_t bchip_sig[7];          /* classic-blue chip rows: per-chip content hash (only changed chips redraw) */
    uint8_t  bchip_valid;           /* bit i = bchip_sig[i] holds a drawn chip */
    char     meter_bar_sig[24];
    char     meter_txt_sig[48];
    uint8_t  meter_lab_seen;
    uint8_t  meter_fill_seen;       /* number of lit S-meter/PWR segments last drawn */
    uint8_t  meter_bar_valid;
    char     ruler_sig[80];
    uint8_t  btn_seen[LM_BTN_NUM];  /* per-button lit/label state last drawn */
    uint16_t underline_x;           /* amber dynamic-tune underline x last drawn (0xFFFF = none) */
    char     freq_chars[12];        /* frequency digits last drawn (only changed digits redrawn) */
    char     band_seen[8];          /* band name last drawn next to the VFO label (0 = none yet) */
    char     dec_shown[160];        /* v131: also the CW DECODE panel signature */
    uint8_t  dec_show_seen;
    uint8_t  freq_n_seen;
    uint8_t  freq_sp_seen;
    uint8_t  freq_vfo_seen;
    uint8_t  freq_tx_seen;          /* v155: TX state the frequency digits were drawn with (TX = red, RX = white) */
    int16_t  rit_seen;              /* v167: ts.rit_value the frequency block labels were drawn with */
    uint16_t pill_w_seen;           /* mode pill width when the frequency row was last laid out */
    uint8_t  chip_lit;              /* chip shown as a solid amber pill (just tapped): 0 none, 1 BW, 2 AGC, 3 DSP */
    uint32_t chip_lit_tick;         /* ts.sysclock when it was lit (auto-off after ~2.5 s) */
    uint8_t  meter_tx_seen;         /* meter panel currently showing TX power instead of the S-meter */
    uint8_t  meter_view;            /* S/P panel view: 0 S-meter, 1 ALC, 2 AUD (tap the panel to toggle) */
    float    aud_peak;              /* AUD meter peak hold (ads.peak_audio, decays between panel refreshes) */
    uint32_t scope_sig;
    uint32_t wf_line_seen;
    uint8_t  view_seen;
    uint8_t  aux_seen;              /* 1 = STOP LISTEN pill shown (broadcast listening on the main screen) */
} lm_state_t;

/* chips that light up as a solid amber pill when selected/tapped */
enum { LM_CHIP_NONE = 0, LM_CHIP_BW, LM_CHIP_AGC, LM_CHIP_DSP, LM_CHIP_STEP,
       LM_CHIP_ENC0, LM_CHIP_ENC1, LM_CHIP_ENC2 };

static lm_state_t lm;

/* v137: FT8/FT4 decoder on the MAIN screen. Enabled with the "FT8" pill of the non-CW bottom
   row (SSB etc.); while on, the spectrum area (81..210) shows the FT8 view like the reference
   photo: audio spectrum 0..2.5 kHz + scale + waterfall, the decode table (flag, UTC, dB, DT,
   Freq, Message; 7 rows) and the row becomes FT8/FT4 | HOLD/CLR | MAP | MY INFO | LOG. */
static struct {
    uint8_t  on;            /* decoder + main-screen FT8 view active */
    uint8_t  hold;          /* HOLD: freeze the decode table (the decoder keeps running) */
    uint32_t wf_sig;        /* Ft8_RxWfSig last drawn */
    char     tab_sig[40];   /* table content signature last drawn */
} lmfm;

/* CW beacon state (LM_SCREEN_CWBEACON). Lives next to the modern UI state because the status
   bar shows a BCN indicator on every screen while a beacon is armed/transmitting; the page
   and the scheduler are further down (CW BEACON page section). armed is never persisted: at
   power-on the beacon is always idle. */
typedef struct {
    uint8_t  armed;             /* 1 = scheduled beacon armed (UTC-aligned slots) */
    uint8_t  tx_active;         /* 1 = our CW message is in the keyer TX buffer */
    uint32_t last_fire_period;  /* period index (UTC day ms / period) of the last handled slot */
    uint32_t tx_start_ms;       /* UTC day ms when the current transmission started */
    uint32_t svc_tick;          /* ts.sysclock of the last scheduler pass */
    uint32_t rx_since;          /* ts.sysclock when RX was seen while tx_active (stuck-TX guard) */
    uint32_t last_tick;         /* last page refresh */
    char     st1_sig[64], st2_sig[32], st3_sig[80], st4_sig[80];
    char     hdr_sig[32];
    char     msg_sig[64];
    char     int_sig[32];
    char     btn_sig[3][24];
} lm_cwb_t;
static lm_cwb_t cwb;

/* scratch buffers of the modern renderer (kept off the stack) */
static uint16_t lm_rowbuf[LM_W];                    /* one 320 px display row */
static uint8_t  lm_col_h[LM_W];                     /* scope: column height in px (max 86) */
static uint16_t lm_col_c[LM_W];                     /* scope: column trace colour */
static uint16_t lm_col_b[LM_W];                     /* scope: column body colour */
static uint8_t  lm_scope_hold[LM_W];                /* scope: smoothed display height per column (anti-flicker) */
static uint16_t lm_scope_hold_h;
static uint8_t  lm_scope_hold_valid;
static const uint8_t* lm_wf_lines[LM_WF_LINES_MAX];
static int16_t  lm_wf_off[LM_WF_LINES_MAX];
static uint16_t lm_freq_x[12];
static uint8_t  lm_freq_k[12];
static uint8_t  lm_freq_n;
static uint16_t lm_mhz_x, lm_pill_x, lm_pill_w;
static uint16_t lm_btn_x[LM_BTN_NUM];
static uint8_t  lm_btn_wd_arr[LM_BTN_NUM];
#define LM_BTN_Y_CL         212      /* classic style: smaller buttons, IC-7300-like (4 px bottom margin) */
#define LM_BTN_H_CL         24

/* mode-dependent bottom pills. v176: operator's decision - the CW row is the original F1-F5
   mirror again, like the physical keys: MENU> | CW TN | SPLIT | VFO A/B | TUNE.
     MENU>     = tile menu (tap, same as F1 short); long press = the MENU 2 popup (same as F1
                 long); the ">" (v178) shows that there is a second menu behind it
     CW TN     = zero-beat snap (F2; lit while armed; "CW TUNE" shortened in v178)
     SPLIT     = split on/off (F3)
     VFO A/B   = swap VFO A/B (F4)
     TUNE      = tune carrier on/off (F5; v176: START/CANCEL confirmation before the carrier starts)
   The CW decoder ("CW DEC" pill, v132) and the SPAN setting ("SPAN" pill, v151) moved into the
   MENU 2 popup (the CW DECODE panel replaces the waterfall box; SPAN cycles 48k .. 1.5k as
   before); CW MESSAGES stay reachable from the CW MSG tile / MENU 2. v178: every non-CW mode
   that is not the FT8 main view uses the same mirror row with SPAN instead of CW TN:
   MENU> | SPAN | SPLIT | VFO A/B | TUNE - SSB, AM, SAM, FM, RTTY and PSK alike. Widths follow
   the labels (8x12 font, 8 px advance, 6 px padding); the spare width is shared evenly. */
enum { LM_BA_MENU = 0, LM_BA_CWTUNE, LM_BA_CWDEC, LM_BA_SPLIT, LM_BA_VFO, LM_BA_CWMSG, LM_BA_TUNE,
       LM_BA_FT8, LM_BA_FT8PROTO, LM_BA_HOLDCLR, LM_BA_FT8MAP, LM_BA_FT8MI, LM_BA_FT8LOG,
       LM_BA_FT8EXIT, LM_BA_BW, LM_BA_NB, LM_BA_NR, LM_BA_MICOMP, LM_BA_SPAN };
/* v178: the MENU pill is labelled "MENU>" - the arrow tells that there is a second menu behind
   it (long press = MENU 2); the CW row and the SSB row share the same label.
   v178: "CW TUNE" shortened to "CW TN" (operator: "cw tune putem sa il prescurtam cu CW TN") */
static const char* const lm_btn_lab_cw[]  = { "MENU>", "CW TN", "SPLIT", "VFO A/B", "TUNE" };
static const uint8_t       lm_btn_act_cw[] = { LM_BA_MENU, LM_BA_CWTUNE, LM_BA_SPLIT, LM_BA_VFO, LM_BA_TUNE };
/* v137: while the main-screen FT8 view is on (USB only) the row becomes the FT8 button set
   like the FT8 page (protocol toggle, HOLD/CLEAR, MAP, MY INFO, LOG) + v139: EXIT = leave the
   FT8 view (same as the FT8 pill toggle: decoder stopped, normal spectrum/waterfall back and
   the row returns to the normal set). FT8/FT4 decoding stays available from the FT8/FT4 tile
   of the tile menu. v178: the single-SPAN "other" row of v149 (AM/FM) is gone - AM, SAM, FM,
   RTTY and PSK use the same mirror row as SSB (lm_btn_lab_ssb below). */
#define LM_BTN_N_FT8 6
static const char* const lm_btn_lab_ft8[]  = { "FT8/FT4", "HOLD/CLR", "MAP", "MY INFO", "LOG", "EXIT" };
static const uint8_t       lm_btn_act_ft8[] = { LM_BA_FT8PROTO, LM_BA_HOLDCLR, LM_BA_FT8MAP, LM_BA_FT8MI, LM_BA_FT8LOG, LM_BA_FT8EXIT };
/* v141: SSB (USB/LSB) bottom row, decided by the operator: FT8 | BW | NB | NR | MIC-COMP
   (encoder-style popup card over the spectrum area: BW / NB / NR steps the filter, toggles
   the blanker / noise reduction with level, MIC-COMP = mic gain + compressor level).
   v149: SPAN = the Touch menu "Spectrum Magnify" setting sd.magnify (renamed SPAN there
   too): tap cycles the span 48k | 24k | 12k | 6k | 3k | 1.5k, long press = back to the full
   48 kHz span; lit while zoomed in (span < 48 kHz). The IQ stream of the mcHF is 48 kHz, so
   48k stays the widest span.
   v157: operator order in USB/LSB was MIC-COMP | BW | NB | NR | SPAN.
   v178: operator's decision - the non-CW row mirrors F1-F5 like the CW row, with SPAN instead
   of CW TN: MENU> | SPAN | SPLIT | VFO A/B | TUNE. Same row in SSB, AM, SAM, FM, RTTY and PSK
   (operator: "aplica te rog si la AM SAM RTTY ... si PSK tot asa"). MENU>: tap = tile menu,
   long press = MENU 2 (as F1); SPAN as above; SPLIT = F3; VFO A/B = F4; TUNE = F5 (START/
   CANCEL confirmation before the carrier starts). The old MIC-COMP / BW / NB / NR pills are
   gone: BW stays on the physical BW key, NR in the DSP window (DSP key), NB on the encoder 2
   long press (classic), mic gain / compressor remain in the tile menu groups. */
#define LM_BTN_N_SSB 5
static const char* const lm_btn_lab_ssb[]  = { "MENU>", "SPAN", "SPLIT", "VFO A/B", "TUNE" };
static const uint8_t       lm_btn_act_ssb[] = { LM_BA_MENU, LM_BA_SPAN, LM_BA_SPLIT, LM_BA_VFO, LM_BA_TUNE };
static uint8_t lm_btn_cur_n;
static uint8_t lm_btn_cur_act[LM_BTN_NUM];
static char    lm_btn_cur_lab[LM_BTN_NUM][14];
static char    lm_btn_row_sig[96];

static uint16_t lm_btn_y(void) { return (ts.modern_ui_style != 0) ? LM_BTN_Y_CL : LM_BTN_Y; }
static uint16_t lm_btn_h(void) { return (ts.modern_ui_style != 0) ? LM_BTN_H_CL : LM_BTN_H; }
static uint8_t  lm_btn_wd(int i) { return lm_btn_wd_arr[(i >= 0 && i < LM_BTN_NUM) ? i : 0]; }

/* ---- main-screen style palettes ----
   ts.modern_ui_style: 1 = dark slate-navy look (default: tinted surfaces, cyan labels, amber
   accents), 0 = the neutral grey/amber look. The main screen, the band/mode chooser popup and
   the tile menu follow the style; the decoder pages use the same LM_COL_* slate-navy palette. */
typedef struct {
    uint16_t bg, card, cardbrd, sep, track, tick, btn, btnbrd, btntxt, title;
    uint16_t specbg, grid, passbg, passedge, rulbg, rulbrd, mark;
    uint16_t rxbg, txbg, dec;
    uint16_t trc0a, trc0b, trc1b, trcbr, bodybase;
    uint16_t smfill, smred, ok, text, label, value, cyan, green, red, orange, yellow, dimtxt, hint;
} lm_cols_t;

/* style OFF (ts.modern_ui_style = 0): the previous neutral grey/amber look */
static const lm_cols_t lm_cols_dark = {
    HH_RGB565(8, 8, 10), HH_RGB565(28, 28, 32), HH_RGB565(96, 98, 106), HH_RGB565(62, 63, 70),
    HH_RGB565(46, 47, 53), HH_RGB565(140, 142, 148), HH_RGB565(32, 32, 37), HH_RGB565(112, 114, 122),
    HH_RGB565(240, 241, 244), HH_RGB565(38, 38, 44), HH_RGB565(4, 4, 6), HH_RGB565(38, 40, 46),
    HH_RGB565(22, 26, 32), HH_RGB565(88, 100, 112), HH_RGB565(16, 16, 20), HH_RGB565(60, 62, 68),
    HH_RGB565(255, 120, 60), HH_RGB565(12, 42, 26), HH_RGB565(54, 18, 16), HH_RGB565(150, 225, 160),
    HH_RGB565(16, 54, 100), HH_RGB565(34, 112, 190), HH_RGB565(96, 190, 238), HH_RGB565(200, 235, 248),
    HH_RGB565(14, 30, 50), HH_RGB565(228, 232, 238), HH_RGB565(240, 110, 84), HH_RGB565(32, 104, 62),
    HH_RGB565(240, 241, 244), HH_RGB565(158, 162, 170), HH_RGB565(255, 176, 62), HH_RGB565(132, 186, 220),
    HH_RGB565(110, 214, 126), HH_RGB565(242, 92, 82), HH_RGB565(255, 152, 52), HH_RGB565(248, 198, 92),
    HH_RGB565(146, 148, 154), HH_RGB565(255, 176, 62)
};

/* main-screen style ON (ts.modern_ui_style = 1, default): dark slate-navy surfaces with cyan
   labels and amber accents - the same calm palette as the decoder pages (LM_COL_*) */
static const lm_cols_t lm_cols_blue = {
    LM_COL_BG, LM_COL_CARD, LM_COL_CARDBRD, LM_COL_SEP, LM_COL_TRACK, LM_COL_TICK,
    LM_COL_BTN, LM_COL_BTNBRD, LM_COL_BTNTXT, LM_COL_TITLE,
    LM_COL_SPECBG, LM_COL_GRID, LM_COL_PASSBG, LM_COL_PASSEDGE, LM_COL_RULBG, LM_COL_RULBRD, LM_COL_MARK,
    LM_COL_RXBG, LM_COL_TXBG, LM_COL_DEC,
    LM_COL_TRC0A, LM_COL_TRC0B, LM_COL_TRC1B, LM_COL_TRCBR, HH_RGB565(20, 34, 58),
    LM_COL_SMFILL, LM_COL_SMRED, LM_COL_OK, LM_COL_TEXT, LM_COL_LABEL, LM_COL_VALUE, LM_COL_CYAN,
    LM_COL_GREEN, LM_COL_RED, LM_COL_ORANGE, LM_COL_YELLOW, LM_COL_DIMTXT, LM_COL_HINT
};

/* palette selected by the style setting alone (used by the scope/waterfall DEFAULT preset so the
   COLOURS page preview matches the main screen) */
static const lm_cols_t* lm_cols_style(void)
{
    return (ts.modern_ui_style != 0) ? &lm_cols_blue : &lm_cols_dark;
}

static bool lm_style_blue(void)
{
    return ts.modern_ui_style != 0;
}

/* main-screen vertical geometry of the active style (v131: the two chip rows BW/STEP/AGC and
   DSP/AFG/RFG/WPM are GONE - their functions moved to the physical keys and encoders with
   on-screen popups - so the title band and the spectrum area start right under the frequency
   row at y=69 and the freed 33 px went to the scope and the waterfall):
   title band 69..80, spectrum 81..210 in the slate-navy style (v174: dual view scope 52 px
   81..132, ruler 14 px 133..146, waterfall 64 px 147..210 - the operator asked for a slightly
   smaller scope and a bigger waterfall, "putem mici un pic spectrum scope si sa marim un pic
   waterfalul?"; it was 62 / 14 / 54; single view stays 116 px + ruler at the bottom, bottom
   follows the actual button row 212..235). */
#define LM_SPEC_TOP          69      /* title band top = right below the frequency underline (66..67) */
static uint16_t lm_title_y(void)      { return LM_SPEC_TOP; }
static uint16_t lm_spec_y(void)       { return (uint16_t)(LM_SPEC_TOP + LM_TITLE_H); }     /* 81 */
static uint16_t lm_spec_bottom(void)  { return (uint16_t)(lm_btn_y() - 1); }   /* exclusive */
static uint16_t lm_scope_dual_h(void) { return lm_style_blue() ? 52 : 48; }   /* v174: was 62 / 58 */
static uint16_t lm_chips_bottom(void) { return LM_SPEC_TOP; }  /* exclusive (no chip rows any more) */

/* palette for the drawing functions: the slate-navy style palette when the modern style is ON
   (main screen, popups, tile menu AND the top bar on the decoder pages, which all draw with the
   same LM_COL_* slate-navy colours), else the old neutral grey/amber look */
static const lm_cols_t* lm_cols_main(void)
{
    return lm_style_blue() ? &lm_cols_blue : &lm_cols_dark;
}

/* condensed 4x8 pixel font (advance 5 px, pixels in bits 7..4) used by the classic-blue single
   row of info chips - ASCII 32..127, lowercase maps to uppercase except a small 'k' */
static const uint8_t lm_cf_font[96][8] = {
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* space */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* ! */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* " */
    { 0x50, 0x50, 0xF0, 0x50, 0x50, 0xF0, 0x50, 0x50 },  /* # */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* $ */
    { 0xD0, 0xD0, 0x10, 0x20, 0x20, 0x40, 0x80, 0xB0 },  /* % */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* & */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* ' */
    { 0x40, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x40 },  /* ( */
    { 0x40, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x40 },  /* ) */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* * */
    { 0x00, 0x40, 0x40, 0xF0, 0xF0, 0x40, 0x40, 0x00 },  /* + */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x60, 0x40 },  /* , */
    { 0x00, 0x00, 0x00, 0xF0, 0xF0, 0x00, 0x00, 0x00 },  /* - */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x60, 0x60 },  /* . */
    { 0x10, 0x10, 0x20, 0x20, 0x20, 0x20, 0x80, 0x80 },  /* / */
    { 0x60, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x60 },  /* 0 */
    { 0x40, 0xC0, 0x40, 0x40, 0x40, 0x40, 0x40, 0xE0 },  /* 1 */
    { 0x60, 0x90, 0x10, 0x20, 0x20, 0x80, 0x80, 0xF0 },  /* 2 */
    { 0xE0, 0x10, 0x10, 0x60, 0x60, 0x10, 0x10, 0xE0 },  /* 3 */
    { 0x90, 0x90, 0x90, 0xF0, 0xF0, 0x10, 0x10, 0x10 },  /* 4 */
    { 0xF0, 0x80, 0x80, 0xE0, 0xE0, 0x10, 0x10, 0xE0 },  /* 5 */
    { 0x60, 0x80, 0x80, 0xE0, 0xE0, 0x90, 0x90, 0x60 },  /* 6 */
    { 0xF0, 0x10, 0x10, 0x20, 0x20, 0x20, 0x20, 0x20 },  /* 7 */
    { 0x60, 0x90, 0x90, 0x60, 0x60, 0x90, 0x90, 0x60 },  /* 8 */
    { 0x60, 0x90, 0x90, 0x70, 0x70, 0x10, 0x10, 0x60 },  /* 9 */
    { 0x00, 0x40, 0x40, 0x00, 0x00, 0x40, 0x40, 0x00 },  /* : */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* ; */
    { 0x10, 0x30, 0x70, 0xF0, 0xF0, 0x70, 0x30, 0x10 },  /* < */
    { 0x00, 0xF0, 0x00, 0xF0, 0xF0, 0x00, 0x00, 0x00 },  /* = */
    { 0x80, 0xC0, 0xE0, 0xF0, 0xF0, 0xE0, 0xC0, 0x80 },  /* > */
    { 0x60, 0x90, 0x10, 0x20, 0x20, 0x40, 0x00, 0x40 },  /* ? */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* @ */
    { 0x60, 0x90, 0x90, 0xF0, 0xF0, 0x90, 0x90, 0x90 },  /* A */
    { 0xE0, 0x90, 0x90, 0xE0, 0xE0, 0x90, 0x90, 0xE0 },  /* B */
    { 0x70, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x70 },  /* C */
    { 0xE0, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0xE0 },  /* D */
    { 0xF0, 0x80, 0x80, 0xE0, 0xE0, 0x80, 0x80, 0xF0 },  /* E */
    { 0xF0, 0x80, 0x80, 0xE0, 0xE0, 0x80, 0x80, 0x80 },  /* F */
    { 0x70, 0x80, 0x80, 0xB0, 0xB0, 0x90, 0x90, 0x70 },  /* G */
    { 0x90, 0x90, 0x90, 0xF0, 0xF0, 0x90, 0x90, 0x90 },  /* H */
    { 0xE0, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0xE0 },  /* I */
    { 0x30, 0x10, 0x10, 0x10, 0x10, 0x10, 0x90, 0x60 },  /* J */
    { 0x90, 0x90, 0xA0, 0xC0, 0xC0, 0xA0, 0x90, 0x90 },  /* K */
    { 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0xF0 },  /* L */
    { 0x90, 0xF0, 0xF0, 0x90, 0x90, 0x90, 0x90, 0x90 },  /* M */
    { 0x90, 0xD0, 0xB0, 0x90, 0x90, 0x90, 0x90, 0x90 },  /* N */
    { 0x60, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x60 },  /* O */
    { 0xE0, 0x90, 0x90, 0xE0, 0xE0, 0x80, 0x80, 0x80 },  /* P */
    { 0x60, 0x90, 0x90, 0x90, 0x90, 0x90, 0xA0, 0x50 },  /* Q */
    { 0xE0, 0x90, 0x90, 0xE0, 0xE0, 0xA0, 0x90, 0x90 },  /* R */
    { 0x70, 0x80, 0x80, 0x60, 0x60, 0x10, 0x10, 0xE0 },  /* S */
    { 0xF0, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40 },  /* T */
    { 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x60 },  /* U */
    { 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x60, 0x60 },  /* V */
    { 0x90, 0x90, 0x90, 0x90, 0x90, 0xF0, 0xF0, 0x90 },  /* W */
    { 0x90, 0x90, 0x60, 0x60, 0x60, 0x60, 0x90, 0x90 },  /* X */
    { 0x90, 0x90, 0x60, 0x60, 0x60, 0x40, 0x40, 0x40 },  /* Y */
    { 0xF0, 0x10, 0x10, 0x60, 0x60, 0x80, 0x80, 0xF0 },  /* Z */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* [ */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* \ */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* ] */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* ^ */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* _ */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* ` */
    { 0x60, 0x90, 0x90, 0xF0, 0xF0, 0x90, 0x90, 0x90 },  /* a */
    { 0xE0, 0x90, 0x90, 0xE0, 0xE0, 0x90, 0x90, 0xE0 },  /* b */
    { 0x70, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x70 },  /* c */
    { 0xE0, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0xE0 },  /* d */
    { 0xF0, 0x80, 0x80, 0xE0, 0xE0, 0x80, 0x80, 0xF0 },  /* e */
    { 0xF0, 0x80, 0x80, 0xE0, 0xE0, 0x80, 0x80, 0x80 },  /* f */
    { 0x70, 0x80, 0x80, 0xB0, 0xB0, 0x90, 0x90, 0x70 },  /* g */
    { 0x90, 0x90, 0x90, 0xF0, 0xF0, 0x90, 0x90, 0x90 },  /* h */
    { 0xE0, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0xE0 },  /* i */
    { 0x30, 0x10, 0x10, 0x10, 0x10, 0x10, 0x90, 0x60 },  /* j */
    { 0x00, 0x80, 0x80, 0xA0, 0xA0, 0xC0, 0xA0, 0x80 },  /* k */
    { 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0xF0 },  /* l */
    { 0x90, 0xF0, 0xF0, 0x90, 0x90, 0x90, 0x90, 0x90 },  /* m */
    { 0x90, 0xD0, 0xB0, 0x90, 0x90, 0x90, 0x90, 0x90 },  /* n */
    { 0x60, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x60 },  /* o */
    { 0xE0, 0x90, 0x90, 0xE0, 0xE0, 0x80, 0x80, 0x80 },  /* p */
    { 0x60, 0x90, 0x90, 0x90, 0x90, 0x90, 0xA0, 0x50 },  /* q */
    { 0xE0, 0x90, 0x90, 0xE0, 0xE0, 0xA0, 0x90, 0x90 },  /* r */
    { 0x70, 0x80, 0x80, 0x60, 0x60, 0x10, 0x10, 0xE0 },  /* s */
    { 0xF0, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40 },  /* t */
    { 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x60 },  /* u */
    { 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x60, 0x60 },  /* v */
    { 0x90, 0x90, 0x90, 0x90, 0x90, 0xF0, 0xF0, 0x90 },  /* w */
    { 0x90, 0x90, 0x60, 0x60, 0x60, 0x60, 0x90, 0x90 },  /* x */
    { 0x90, 0x90, 0x60, 0x60, 0x60, 0x40, 0x40, 0x40 },  /* y */
    { 0xF0, 0x10, 0x10, 0x60, 0x60, 0x80, 0x80, 0xF0 },  /* z */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* { */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* | */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* } */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /* ~ */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },  /*  */
};

static uint16_t lm_cf_w(const char* s)
{
    return (uint16_t)((s != NULL) ? strlen(s) * 5u : 0u);
}

/* draw condensed text (7 px tall, 5 px advance) in ONE bulk window */
static void lm_text_cf(uint16_t x, uint16_t y, const char* s, uint16_t fg, uint16_t bg)
{
    if (s == NULL || s[0] == 0) return;
    uint16_t n = (uint16_t)strlen(s);
    if (x >= LM_W) return;
    if ((uint32_t)x + n * 5u > LM_W) n = (uint16_t)((LM_W - x) / 5u);
    if (n == 0) return;
    const uint16_t w = (uint16_t)(n * 5u);
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, w, y, 8);
    for (int r = 0; r < 8; r++) {
        for (uint16_t i = 0; i < n; i++) {
            unsigned char c = (unsigned char)s[i];
            if (c < 32u || c > 127u) c = ' ';
            const uint8_t bits = lm_cf_font[c - 32u][r];
            for (int k = 0; k < 4; k++) lm_rowbuf[i * 5u + (uint16_t)k] = ((bits >> (7 - k)) & 1u) ? fg : bg;
            lm_rowbuf[i * 5u + 4u] = bg;
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* forward declarations inside the modern renderer */
static void lm_draw_freq_area(void);
static void lm_draw_middle_force(void);
static void lm_refresh_periodic(void);
static void lm_draw_all(void);
static bool lm_overlay_active(void);
static void lm_overlay_tick(void);
static bool lm_overlay_touch(int px, int py, bool long_press);
static void lm_overlay_reset(void);
static void lm_encpop_show(uint8_t enc);
static void lm_swr_start(void);
static void lm_conf_open_sweep(void);       /* v181: START/CANCEL warning before the SWR sweep (like TUNE) */
static bool lm_pill_lit(uint8_t a, bool snap_armed, bool split_on, bool tune_on);
/* v137: FT8 on the main screen */
static void lm_ft8main_force(void);
static void lm_ft8main_draw(void);
static void lm_ft8main_toggle(void);
static void lm_ft8main_open_page(bool map);
static void lm_ft8main_open_myinfo(void);
static void lm_ft8main_fsel_open(void);
static int  lm_fsel_touch(int px, int py);
static void lm_fsel_redraw_owner(void);
static void lm_ftx_rx_service(void);
static void lm_myinfo_open(void);
static float32_t lm_center_shift(void);
static void lm_menu_open(void);
static void lm_menu_close(void);
static void lm_menu_touch(int px, int py, bool long_press);
static void lm_freq_open(void);
static void lm_freq_touch(int px, int py, bool long_press);
static void lm_ft8_open(void);
static void lm_ft8_touch(int px, int py, bool long_press);
static void lm_ft8_tick(void);
static void lm_myinfo_touch(int px, int py, bool long_press);
static void lm_colors_open(void);
static void lm_colors_touch(int px, int py, bool long_press);
static void lm_sstv_open(void);
static void lm_sstv_touch(int px, int py, bool long_press);
static void lm_sstv_tick(void);
static void lm_wspr_open(void);
static void lm_wspr_touch(int px, int py, bool long_press);
static void lm_wspr_tick(void);
static void lm_wspr_draw_all(void);
static void lm_wrx_open(void);
static void lm_wrx_touch(int px, int py, bool long_press);
static void lm_wrx_tick(void);
static void lm_wrx_close(void);
static void lm_cwmsg_open(void);
static void lm_cwmsg_touch(int px, int py, bool long_press);
static void lm_cwmsg_tick(void);
static void lm_cwmsg_close(void);
static void lm_bc_open(void);
static void lm_bc_touch(int px, int py, bool long_press);
static void lm_bc_tick(void);
static void lm_bc_close(void);
/* broadcast listening on the main screen: STOP LISTEN pill + saved HAM station */
static bool lm_bcast_listening(void);
static void lm_bc_stop_listen(void);
static bool lm_bcast_band_picked(uint8_t bm);
static void lm_rtty_open(void);
static void lm_rtty_touch(int px, int py, bool long_press);
static void lm_rtty_tick(void);
static void lm_rtty_close(void);
static void lm_navtex_open(void);
static void lm_navtex_touch(int px, int py, bool long_press);
static void lm_navtex_tick(void);
static void lm_cwb_open(void);
static void lm_ibp_open(void);
static void lm_cwb_touch(int px, int py, bool long_press);
static void lm_ibp_touch(int px, int py, bool long_press);
static void lm_hfdl_open(void);
static void lm_hfdl_touch(int px, int py, bool long_press);
static void lm_hfdl_tick(void);
/* leave a decoder page opened from the tile menu: back to the menu page holding its tile */
static void lm_return_to_menu(void);

bool UiModern_ConfigEnabled(void)
{
    return ts.modern_main_ui != 0;
}

bool UiModern_IsActive(void)
{
    return lm.active && !hh_special_mode() && !UiHandheld_IsActive();
}

/* ------------------------------------------------- landscape low-level draw */

/* solid fill in ONE classic window with bulk pixel stream (landscape: x/y as on the panel) */
static void lm_fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (x >= LM_W || y >= LM_H || w == 0 || h == 0) return;
    if ((uint32_t)x + w > LM_W) w = (uint16_t)(LM_W - x);
    if ((uint32_t)y + h > LM_H) h = (uint16_t)(LM_H - y);
    uint32_t total = (uint32_t)w * (uint32_t)h;
    const uint32_t maxbuf = (uint32_t)(sizeof(hh_fillbuf) / sizeof(hh_fillbuf[0]));
    uint32_t chunk = (total < maxbuf) ? total : maxbuf;
    for (uint32_t i = 0; i < chunk; i++) hh_fillbuf[i] = color;
    UiLcdHy28_BulkPixel_OpenWrite(x, w, y, h);
    while (total) {
        uint32_t c = (total < chunk) ? total : chunk;
        UiLcdHy28_BulkPixel_PutBuffer(hh_fillbuf, c);
        total -= c;
    }
    UiLcdHy28_BulkPixel_CloseWrite();
}

static void lm_round_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r, uint16_t color)
{
    if (w < 5 || h < 5 || r == 0) {
        lm_fill(x, y, w, h, color);
        return;
    }
    if ((uint16_t)(2 * r) > w) r = (uint8_t)(w / 2);
    if ((uint16_t)(2 * r) > h) r = (uint8_t)(h / 2);
    int rr = (int)r;
    for (int j = 0; j < rr && j < (int)h; j++) {
        uint8_t inset = hh_round_inset(rr, j);
        if ((uint16_t)(2 * inset) < w) lm_fill((uint16_t)(x + inset), (uint16_t)(y + j), (uint16_t)(w - 2 * inset), 1, color);
    }
    int mid_h = (int)h - 2 * rr;
    if (mid_h > 0) lm_fill(x, (uint16_t)(y + rr), w, (uint16_t)mid_h, color);
    for (int j = rr - 1; j >= 0; j--) {
        uint8_t inset = hh_round_inset(rr, j);
        if ((uint16_t)(2 * inset) < w) lm_fill((uint16_t)(x + inset), (uint16_t)(y + h - 1 - j), (uint16_t)(w - 2 * inset), 1, color);
    }
}

/* complete rounded rectangle (border + fill + bg outside the corners) written in ONE bulk LCD
   window using lm_rowbuf - used for dynamically redrawn elements (buttons, tiles, cards, pills)
   so a redraw never flashes the background first */
static void lm_round_panel(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r,
                           uint16_t border, uint16_t fill, uint16_t bg)
{
    if (w == 0 || h == 0 || x >= LM_W || y >= LM_H) return;
    if ((uint32_t)x + w > LM_W) w = (uint16_t)(LM_W - x);
    if ((uint32_t)y + h > LM_H) h = (uint16_t)(LM_H - y);
    if (w > LM_W) w = LM_W;
    if ((uint16_t)(2 * r) > w) r = (uint8_t)(w / 2);
    if ((uint16_t)(2 * r) > h) r = (uint8_t)(h / 2);
    const int rr = (int)r;
    const int ri = (rr > 1) ? rr - 1 : 0;
    const int inner_h = (int)h - 2;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, w, y, h);
    for (int j = 0; j < (int)h; j++) {
        int d = (j < (int)h - 1 - j) ? j : ((int)h - 1 - j);
        int ins = (d < rr) ? (int)hh_round_inset(rr, d) : 0;
        int ins_in = 0x7FFF;
        if (ri > 0 && j >= 1 && j <= (int)h - 2 && inner_h > 0) {
            int dj = j - 1;
            int d2 = (dj < inner_h - 1 - dj) ? dj : (inner_h - 1 - dj);
            ins_in = (d2 < ri) ? (1 + (int)hh_round_inset(ri, d2)) : 1;
        }
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < (int)w; k++) {
            uint16_t c;
            if (k < ins || k >= (int)w - ins) c = bg;
            else if (k >= ins_in && k < (int)w - ins_in) c = fill;
            else c = border;
            row[k] = c;
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

static uint8_t lm_adv(uint8_t font)
{
    const sFONT* cf = UiLcdHy28_Font(font);
    return (uint8_t)((cf->Width == 8 && cf->Height == 8) ? 7 : cf->Width);
}

static uint16_t lm_text_w(const char* s, uint8_t font)
{
    return (s != NULL) ? (uint16_t)(strlen(s) * lm_adv(font)) : 0;
}

/* ---- row-buffer primitives ----
   The periodically refreshed elements (CW decoder line, ruler, top bar, S-meter values, chips)
   are composed row by row in lm_rowbuf and written as ONE bulk LCD window. The classic
   UiLcdHy28_PrintText/UiLcdHy28_DrawChar path opens a separate LCD window for every character
   and the old clear-then-draw sequences left visible blank gaps - both made the screen flicker,
   especially while the CW decoder was updating the text line at audio speed. */
static void lm_row_span(uint16_t* row, int rw, int x, int y, int w, int h, int j, uint16_t col)
{
    if (row == NULL || j < y || j >= y + h) return;
    int x1 = x + w;
    if (x < 0) x = 0;
    if (x1 > rw) x1 = rw;
    for (int k = x; k < x1; k++) row[k] = col;
}

/* overlay one text line onto a row buffer (opaque cells, exactly like UiLcdHy28_DrawChar_1bit) */
static void lm_row_text_font(uint16_t* row, int rw, int x0, int ytop, int rowj,
                             const char* s, uint16_t fg, uint16_t bg, uint8_t font)
{
    if (row == NULL || s == NULL || s[0] == 0 || rw <= 0) return;
    const sFONT* cf = UiLcdHy28_Font(font);
    if (cf == NULL || cf->table == NULL || cf->BitCount != 1) return;
    const int jr = rowj - ytop;
    if (jr < 0 || jr >= (int)cf->Height) return;
    const int adv = lm_adv(font);
    const int gw = (int)cf->Width;
    const uint8_t* ch = (const uint8_t*)cf->table;
    for (int i = 0; s[i] != 0; i++) {
        const int gx = x0 + i * adv;
        if (gx >= rw) break;
        unsigned char sym = (unsigned char)s[i];
        if (sym < 0x20u || sym >= cf->maxCode) sym = ' ';
        if (gw <= 8) {
            const uint8_t* g = ch + (size_t)(sym - 0x20u) * (size_t)cf->Height;
            const uint32_t bits = (uint32_t)g[jr] << 24;
            for (int k = 0; k < gw; k++) {
                const int px = gx + k;
                if (px >= 0 && px < rw) row[px] = ((bits >> (31 - k)) & 1u) ? fg : bg;
            }
        } else {
            const uint8_t* g = ch + (size_t)(sym - 0x20u) * (size_t)cf->Height * 2u;
            if (gw <= 12) {
                const uint32_t bits = ((uint32_t)g[jr * 2 + 1] << 24) | ((uint32_t)g[jr * 2] << 16);
                for (int k = 0; k < gw; k++) {
                    const int px = gx + k;
                    if (px >= 0 && px < rw) row[px] = ((bits >> (31 - k)) & 1u) ? fg : bg;
                }
            } else {
                /* 16 px wide fonts (16x24): table rows stored LSB first (see DrawChar_1bit) */
                const uint32_t interim = ((uint32_t)g[jr * 2 + 1] << 8) | (uint32_t)g[jr * 2];
                for (int k = 0; k < gw; k++) {
                    const int px = gx + k;
                    if (px >= 0 && px < rw) row[px] = ((interim >> k) & 1u) ? fg : bg;
                }
            }
        }
    }
}

static void lm_row_text_c(uint16_t* row, int rw, int x, int ytop, int w, int rowj,
                          const char* s, uint16_t fg, uint16_t bg, uint8_t font)
{
    const int tw = (int)lm_text_w(s, font);
    const int sx = x + ((w > tw) ? ((w - tw) / 2) : 0);
    lm_row_text_font(row, rw, sx, ytop, rowj, s, fg, bg, font);
}

/* condensed 4x8 font (lm_cf_font): 4 px glyph + 1 px spacing, used on chips and the clock */
static void lm_row_text_cf(uint16_t* row, int rw, int x0, int jr, const char* s, uint16_t fg, uint16_t bg)
{
    if (row == NULL || s == NULL || jr < 0 || jr >= 8) return;
    for (int i = 0; s[i] != 0; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 32u || c > 127u) c = ' ';
        const uint8_t bits = lm_cf_font[c - 32u][jr];
        const int gx = x0 + i * 5;
        if (gx >= rw) break;
        for (int k = 0; k < 4; k++) {
            const int px = gx + k;
            if (px >= 0 && px < rw) row[px] = ((bits >> (7 - k)) & 1u) ? fg : bg;
        }
        if (gx + 4 >= 0 && gx + 4 < rw) row[gx + 4] = bg;
    }
}

/* one row of a 1 px border rounded panel (same geometry as lm_round_panel) */
static void lm_row_pill(uint16_t* row, int rw, int x, int y, int w, int h, int r, int j,
                        uint16_t border, uint16_t fill, uint16_t bg)
{
    if (row == NULL || j < y || j >= y + h || w <= 0 || h <= 0) return;
    if (2 * r > w) r = w / 2;
    if (2 * r > h) r = h / 2;
    const int rr = r;
    const int ri = (rr > 1) ? rr - 1 : 0;
    const int inner_h = h - 2;
    const int jj = j - y;
    const int d = (jj < h - 1 - jj) ? jj : (h - 1 - jj);
    const int ins = (d < rr) ? (int)hh_round_inset(rr, d) : 0;
    int ins_in = 0x7FFF;
    if (ri > 0 && jj >= 1 && jj <= h - 2 && inner_h > 0) {
        const int dj = jj - 1;
        const int d2 = (dj < inner_h - 1 - dj) ? dj : (inner_h - 1 - dj);
        ins_in = (d2 < ri) ? (1 + (int)hh_round_inset(ri, d2)) : 1;
    }
    for (int k = 0; k < w; k++) {
        const int px = x + k;
        if (px < 0 || px >= rw) continue;
        uint16_t c;
        if (k < ins || k >= w - ins) c = bg;
        else if (k >= ins_in && k < w - ins_in) c = fill;
        else c = border;
        row[px] = c;
    }
}

/* text drawn as ONE bulk window (every glyph row composed in lm_rowbuf and streamed) -
   replacing per-character LCD windows; opaque background, so overwriting a value in place
   never flashes the cell */
static uint16_t lm_text(uint16_t x, uint16_t y, const char* s, uint16_t fg, uint16_t bg, uint8_t font)
{
    if (s == NULL || s[0] == 0) return x;
    const uint16_t tw = lm_text_w(s, font);
    const sFONT* cf = UiLcdHy28_Font(font);
    if (cf != NULL && cf->table != NULL && cf->BitCount == 1 && strchr(s, '\n') == NULL &&
        x < LM_W && y < LM_H) {
        const int n = (int)strlen(s);
        const int adv = lm_adv(font);
        int w = (n > 0) ? ((n - 1) * adv + (int)cf->Width) : 0;
        int h = (int)cf->Height;
        if ((int)x + w > LM_W) w = LM_W - (int)x;
        if ((int)y + h > LM_H) h = LM_H - (int)y;
        if (w > 0 && h > 0) {
            hh_begin();
            UiLcdHy28_BulkPixel_OpenWrite(x, (uint16_t)w, y, (uint16_t)h);
            for (int j = 0; j < h; j++) {
                uint16_t* row = lm_rowbuf;
                for (int k = 0; k < w; k++) row[k] = bg;
                lm_row_text_font(row, w, 0, 0, j, s, fg, bg, font);
                UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
            }
            UiLcdHy28_BulkPixel_CloseWrite();
            hh_end();
        }
        return (uint16_t)(x + tw);
    }
    hh_begin();
    UiLcdHy28_PrintText(x, y, s, fg, bg, font);
    hh_end();
    return (uint16_t)(x + tw);
}

static uint16_t lm_text_c(uint16_t x, uint16_t y, uint16_t w, const char* s, uint16_t fg, uint16_t bg, uint8_t font)
{
    uint16_t tw = lm_text_w(s, font);
    uint16_t sx = x + ((w > tw) ? (uint16_t)((w - tw) / 2) : 0);
    return lm_text(sx, y, s, fg, bg, font);
}

/* =====================================================================================
 **   v161: HUD BOOT / POWER-OFF SCREENS ("neon target" style after the operator's mock-up).
 **   Both screens share the same look: deep-blue radial gradient with a faint grid,
 **   concentric target rings and a hexagon, a top HUD bar with the antenna + battery icons
 **   between two dashes, corner brackets and the footer "UHSDR 3.3.0 <dot> MODERN vNNN <dot>
 **   GNU GPLv3" / repo. Boot: big "mcHF QRP", spaced "TRANSCEIVER", the operator callsign
 **   from MY INFO ("DE <CALL>", amber), the percentage above a glowing pill progress bar and
 **   the boot messages under it. Power-off: "Powering off", "73 DE <CALL>" (or "73 <dot> SEE
 **   YOU SOON"), the status line (amber saving -> green saved / red failed / cyan not saving)
 **   and the same percentage + progress bar.
 **   Text uses the anti-aliased fonts in ui_hudfont.h (4-bit alpha, glyph 0x7E = middle dot);
 **   there is no frame buffer, so every glyph pixel is blended over the HUD background
 **   computed on the fly. All drawing runs inside hh_begin()/hh_end(): during
 **   ts.powering_down the classic UI is swallowed by UiHandheld_ClassicDrawBlocked() and the
 **   HUD still needs to draw.
 ** ===================================================================================== */
#define HUD_W             320
#define HUD_H             240
#define HUD_CX            160
#define HUD_CY            104                   /* radial gradient / rings centre */

#define HUD_TITLE_Y       48                    /* "mcHF QRP" / "Powering off" (hud_title) */
#define HUD_SUB_Y         81                    /* "T R A N S C E I V E R" / "73 ..." */
#define HUD_CALL_Y        96                    /* boot: "DE <CALL>" */
#define HUD_STATUS_Y      98                    /* power-off: status line */
#define HUD_STATUS_X      60
#define HUD_STATUS_W      200
#define HUD_PCT_Y         119                   /* percentage above the bar */
#define HUD_PCT_X         160
#define HUD_PCT_CLRW      52
#define HUD_BAR_X         46
#define HUD_BAR_Y         138
#define HUD_BAR_W         228
#define HUD_BAR_H         14
#define HUD_LOG_Y         160                   /* boot messages under the bar */
#define HUD_LOG_DY        13
#define HUD_LOG_LAST      186
#define HUD_FOOT1_Y       202
#define HUD_FOOT2_Y       217

#define HUD_COL_BGC       HH_RGB565(24, 33, 52)     /* radial gradient centre (v163: dark slate like the v159/v160 screens) */
#define HUD_COL_BGE       HH_RGB565(11, 16, 28)     /* radial gradient edge */
#define HUD_COL_GRID      HH_RGB565(70, 92, 128)
#define HUD_COL_RING      HH_RGB565(84, 110, 150)
#define HUD_COL_LINE      HH_RGB565(128, 166, 214)
#define HUD_COL_TITLE     HH_RGB565(240, 247, 255)
#define HUD_COL_SUB       HH_RGB565(152, 180, 212)
#define HUD_COL_FOOT      HH_RGB565(152, 180, 212)
#define HUD_COL_PCT       HH_RGB565(232, 244, 255)
#define HUD_COL_AMBER     HH_RGB565(255, 198, 96)
#define HUD_COL_RED       HH_RGB565(255, 112, 98)
#define HUD_COL_GREEN     HH_RGB565(124, 232, 144)
#define HUD_COL_CYAN      HH_RGB565(124, 218, 252)
#define HUD_COL_GLOW      HH_RGB565(64, 150, 230)
#define HUD_COL_BORDER    HH_RGB565(120, 190, 240)
#define HUD_COL_TRACK     HH_RGB565(12, 30, 66)
#define HUD_COL_FILL_A    HH_RGB565(28, 108, 208)
#define HUD_COL_FILL_B    HH_RGB565(104, 222, 255)
#define HUD_COL_EDGE      HH_RGB565(206, 246, 255)
#define HUD_COL_BANBG     HH_RGB565(56, 16, 18)     /* red banner pill fill */

static const char* hud_callsign(void);          /* operator callsign from MY INFO (defined below) */

/* HUD background pixel: deep-blue radial gradient (brighter centre), faint grid (20 px),
   three concentric target rings (r = 78 / 108 / 138) and a hexagon (R = 146), all centred
   on (HUD_CX, HUD_CY). Integer math only: this is called for every pixel of every element
   drawn on the HUD background (text, lines, icons, bar glow). */
static uint16_t hud_bg_px(int x, int y)
{
    const int dx = x - HUD_CX, dy = y - HUD_CY;
    const int ax = (dx < 0) ? -dx : dx;
    const int ay = (dy < 0) ? -dy : dy;
    const int32_t r2 = ax * ax + ay * ay;
    int t = (int)((r2 * 380) >> 16);                /* 0 centre .. 256 far corner */
    if (t > 256) t = 256;
    uint16_t c = hh_lerp565(HUD_COL_BGC, HUD_COL_BGE, t);
    if ((x % 20) == 0 || ((y + 16) % 20) == 0) c = hh_lerp565(c, HUD_COL_GRID, 30);
    if (r2 >= 5964 && r2 <= 6204) c = hh_lerp565(c, HUD_COL_RING, 64);        /* r = 78 */
    else if (r2 >= 11514 && r2 <= 11814) c = hh_lerp565(c, HUD_COL_RING, 40); /* r = 108 */
    else if (r2 >= 18924 && r2 <= 19164) c = hh_lerp565(c, HUD_COL_RING, 20); /* r = 138 */
    {   /* hexagon: vertices left / right at +-146 px (rho = distance to the hex outline) */
        const int rho1 = ax + ((ay * 592) >> 10);
        const int rho2 = (ay * 1182) >> 10;
        const int rho = (rho1 > rho2) ? rho1 : rho2;
        if (rho >= 144 && rho <= 148) c = hh_lerp565(c, HUD_COL_RING, 24);
    }
    return c;
}

/* full-screen HUD background in one bulk window (row by row in lm_rowbuf) */
static void hud_draw_bg(void)
{
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(0, HUD_W, 0, HUD_H);
    for (int y = 0; y < HUD_H; y++) {
        for (int x = 0; x < HUD_W; x++) lm_rowbuf[x] = hud_bg_px(x, y);
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, HUD_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* horizontal / vertical 1-px line blended over the HUD background */
static void hud_hline(int x0, int y, int len, uint16_t col, int alpha)
{
    if (len <= 0 || y < 0 || y >= HUD_H) return;
    if (x0 < 0) { len += x0; x0 = 0; }
    if (x0 + len > HUD_W) len = HUD_W - x0;
    if (len <= 0) return;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x0, (uint16_t)len, (uint16_t)y, 1);
    for (int i = 0; i < len; i++) lm_rowbuf[i] = hh_lerp565(hud_bg_px(x0 + i, y), col, alpha);
    UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)len);
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

static void hud_vline(int x, int y0, int len, uint16_t col, int alpha)
{
    if (len <= 0 || x < 0 || x >= HUD_W) return;
    if (y0 < 0) { len += y0; y0 = 0; }
    if (y0 + len > HUD_H) len = HUD_H - y0;
    if (len <= 0) return;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x, 1, (uint16_t)y0, (uint16_t)len);
    for (int i = 0; i < len; i++) lm_rowbuf[i] = hh_lerp565(hud_bg_px(x, y0 + i), col, alpha);
    UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)len);
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* erase a rectangle back to the clean HUD background (before redrawing a dynamic text line) */
static void hud_clear_bg(int x, int y, int w, int h)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > HUD_W) w = HUD_W - x;
    if (y + h > HUD_H) h = HUD_H - y;
    if (w <= 0 || h <= 0) return;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x, (uint16_t)w, (uint16_t)y, (uint16_t)h);
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) lm_rowbuf[i] = hud_bg_px(x + i, y + j);
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* ---- HUD anti-aliased text (ui_hudfont.h: 4-bit alpha, variable width) ---- */
typedef struct {
    const uint8_t*  bits;
    const uint8_t*  w;
    const uint8_t*  adv;
    const int8_t*   lx;
    const int8_t*   ty;
    const uint16_t* off;
    uint8_t         h;
    uint8_t         first;
    uint8_t         count;
} hud_font_t;

#define HUD_F_TITLE 0
#define HUD_F_SMALL 1

static const hud_font_t hud_fonts[2] = {
    { hud_title_bits, hud_title_w, hud_title_adv, hud_title_lx, hud_title_ty, hud_title_off, hud_title_H, hud_title_FIRST, hud_title_COUNT },
    { hud_small_bits, hud_small_w, hud_small_adv, hud_small_lx, hud_small_ty, hud_small_off, hud_small_H, hud_small_FIRST, hud_small_COUNT }
};

static int hud_glyph(const hud_font_t* ft, int c)
{
    if (c < (int)ft->first || c >= (int)ft->first + (int)ft->count) c = (int)ft->first;
    return c - (int)ft->first;
}

/* ink bounds of a string relative to pen x = 0 (for exact centring) */
static void hud_ink_bounds(const char* s, int f, int* lo, int* hi)
{
    const hud_font_t* ft = &hud_fonts[f];
    int pen = 0, a = 0x7FFF, b = -0x7FFF;
    if (s != NULL) {
        while (*s != 0) {
            const int idx = hud_glyph(ft, (unsigned char)*s++);
            const int gw = ft->w[idx];
            if (gw > 0) {
                const int l = pen + ft->lx[idx];
                const int r = l + gw - 1;
                if (l < a) a = l;
                if (r > b) b = r;
            }
            pen += ft->adv[idx];
        }
    }
    if (b < a) { a = 0; b = 0; }
    *lo = a;
    *hi = b;
}

/* draw a string with its cell top at (x, y); each glyph is one bulk window, alpha blended
   over the HUD background gradient (solid == true: over a solid pill colour instead) */
static int hud_text_draw(int x, int y, const char* s, uint16_t fg, int f, bool solid, uint16_t solid_bg)
{
    const hud_font_t* ft = &hud_fonts[f];
    const int fh = (int)ft->h;
    int pen = x;
    if (s == NULL) return pen;
    while (*s != 0) {
        const int idx = hud_glyph(ft, (unsigned char)*s++);
        const int gw = ft->w[idx];
        const int adv = ft->adv[idx];
        if (gw > 0) {
            const int gx = pen + ft->lx[idx];
            const int ty = (int)ft->ty[idx];
            const int gy = y + ty;
            const int gh = fh - ty;
            if (gx >= 0 && gx + gw <= HUD_W && gy >= 0 && gy + gh <= HUD_H) {
                const int rb = (gw + 1) >> 1;
                const uint8_t* base = ft->bits + ft->off[idx];
                hh_begin();
                UiLcdHy28_BulkPixel_OpenWrite((uint16_t)gx, (uint16_t)gw, (uint16_t)gy, (uint16_t)gh);
                for (int r = 0; r < gh; r++) {
                    const uint8_t* row = base + r * rb;
                    for (int k = 0; k < gw; k++) {
                        const int a = (k & 1) ? (row[k >> 1] & 0x0F) : (row[k >> 1] >> 4);
                        const uint16_t bg = solid ? solid_bg : hud_bg_px(gx + k, gy + r);
                        lm_rowbuf[k] = (a == 0) ? bg : ((a >= 15) ? fg : hh_lerp565(bg, fg, a * 17));
                    }
                    UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)gw);
                }
                UiLcdHy28_BulkPixel_CloseWrite();
                hh_end();
            }
        }
        pen += adv;
    }
    return pen;
}

/* centred text on the HUD background */
static void hud_text_c(int cx, int y, const char* s, uint16_t fg, int f)
{
    int lo, hi;
    hud_ink_bounds(s, f, &lo, &hi);
    hud_text_draw(cx - (lo + hi) / 2, y, s, fg, f, false, 0);
}

/* centred text over a solid colour (inside a filled pill) */
static void hud_text_cs(int cx, int y, const char* s, uint16_t fg, int f, uint16_t solid_bg)
{
    int lo, hi;
    hud_ink_bounds(s, f, &lo, &hi);
    hud_text_draw(cx - (lo + hi) / 2, y, s, fg, f, true, solid_bg);
}

/* "((o))" antenna icon centred on (cx, cy) */
static void hud_icon_ant(int cx, int cy)
{
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)(cx - 10), 21, (uint16_t)(cy - 10), 21);
    for (int j = -10; j <= 10; j++) {
        for (int i = -10; i <= 10; i++) {
            const int d2 = i * i + j * j;
            const int ax = (i < 0) ? -i : i;
            const int ay = (j < 0) ? -j : j;
            int a = 0;
            if (d2 <= 3) a = 15;                                 /* centre dot */
            else if (ax * 2 >= ay) {                             /* left / right arcs */
                if (d2 >= 20 && d2 <= 27) a = 13;                /* inner arc, r ~ 4.8 */
                else if (d2 >= 55 && d2 <= 66) a = 9;            /* outer arc, r ~ 7.7 */
            }
            const uint16_t bg = hud_bg_px(cx + i, cy + j);
            lm_rowbuf[i + 10] = (a == 0) ? bg : hh_lerp565(bg, HUD_COL_LINE, a * 17);
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 21);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* battery icon: 17x11 body with cut corners, nub on the right, two charge bars; top-left at (bx, by) */
static void hud_icon_bat(int bx, int by)
{
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)bx, 20, (uint16_t)by, 11);
    for (int j = 0; j < 11; j++) {
        for (int i = 0; i < 20; i++) {
            int a = 0;
            if (((j == 0 || j == 10) && i >= 1 && i <= 15)
                || ((i == 0 || i == 16) && j >= 1 && j <= 9)) a = 15;            /* outline */
            else if (i >= 17 && i <= 18 && j >= 3 && j <= 7) a = 13;             /* nub */
            else if ((i >= 2 && i <= 6) && j >= 2 && j <= 8) a = 11;             /* bar 1 */
            else if ((i >= 8 && i <= 12) && j >= 2 && j <= 8) a = 11;            /* bar 2 */
            const uint16_t bg = hud_bg_px(bx + i, by + j);
            lm_rowbuf[i] = (a == 0) ? bg : hh_lerp565(bg, HUD_COL_LINE, a * 17);
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 20);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* HUD frame: top bar (two dashes with end ticks, antenna + battery icons in the gap) and
   the four corner brackets */
static void hud_chrome(void)
{
    hud_hline(12, 17, 107, HUD_COL_LINE, 130);
    hud_vline(118, 12, 6, HUD_COL_LINE, 130);
    hud_hline(201, 17, 107, HUD_COL_LINE, 130);
    hud_vline(201, 12, 6, HUD_COL_LINE, 130);
    hud_icon_ant(146, 14);
    hud_icon_bat(163, 9);
    hud_hline(8, 7, 13, HUD_COL_LINE, 120);
    hud_vline(8, 7, 13, HUD_COL_LINE, 120);
    hud_hline(299, 7, 13, HUD_COL_LINE, 120);
    hud_vline(311, 7, 13, HUD_COL_LINE, 120);
    hud_hline(8, 232, 13, HUD_COL_LINE, 120);
    hud_vline(8, 220, 13, HUD_COL_LINE, 120);
    hud_hline(299, 232, 13, HUD_COL_LINE, 120);
    hud_vline(311, 220, 13, HUD_COL_LINE, 120);
}

/* footer: "UHSDR 3.3.0 <dot> MODERN vNNN <dot> GNU GPLv3" + repository (the MODERN tag the
   operator asked for sits right here between the firmware version and the licence) */
static void hud_footer(void)
{
    char line[72];
    uint32_t clr = 0;
    const char* fw = UiMenu_GetSystemInfo(&clr, INFO_FW_VERSION);
    snprintf(line, sizeof(line), "UHSDR %s \x7E %s \x7E %s", fw, UHSDR_MODERN_UI_SHORT, UHSDR_LICENCE);
    hud_text_c(HUD_CX, HUD_FOOT1_Y, line, HUD_COL_FOOT, HUD_F_SMALL);
    hud_text_c(HUD_CX, HUD_FOOT2_Y, UHSDR_REPO, HUD_COL_FOOT, HUD_F_SMALL);
}

/* pill (stadium) with 2 px border and outer glow, blended over the HUD background */
static void hud_pill(int x, int y, int w, int h, uint16_t border, uint16_t fill, int glow)
{
    const float cx = (float)x + (float)w / 2.0f;
    const float cy = (float)y + (float)h / 2.0f;
    const float hw = (float)w / 2.0f;
    const float hh = (float)h / 2.0f;
    const float r = hh;
    const int bx = x - 4, by = y - 4, bw = w + 8, bh = h + 8;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)bx, (uint16_t)bw, (uint16_t)by, (uint16_t)bh);
    for (int py = by; py < by + bh; py++) {
        for (int px = bx; px < bx + bw; px++) {
            const float qx = fabsf((float)px + 0.5f - cx) - (hw - r);
            const float qy = fabsf((float)py + 0.5f - cy) - (hh - r);
            const float ox = (qx > 0.0f) ? qx : 0.0f;
            const float oy = (qy > 0.0f) ? qy : 0.0f;
            const float m = (qx > qy) ? qx : qy;
            const float sdf = sqrtf(ox * ox + oy * oy) + ((m < 0.0f) ? m : 0.0f) - r;
            uint16_t c;
            if (sdf > 3.5f) {
                c = hud_bg_px(px, py);
            } else if (sdf > 0.0f) {
                const float g = 1.0f - sdf / 3.5f;
                c = hh_lerp565(hud_bg_px(px, py), border, (int)(g * g * (float)glow));
            } else if (sdf > -2.0f) {
                c = border;
            } else {
                c = fill;
            }
            lm_rowbuf[px - bx] = c;
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)bw);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* boots the HUD splash: background + frame + title/subtitle + footer, returns the first y
   of the message area under the progress bar; the callsign is added later by
   UiModern_BootCallsign (config is loaded only after this runs) */
uint16_t UiModern_BootInit(void)
{
    hud_draw_bg();
    hud_chrome();
    hud_text_c(HUD_CX, HUD_TITLE_Y, TRX_NAME, HUD_COL_TITLE, HUD_F_TITLE);
    hud_text_c(HUD_CX, HUD_SUB_Y, "T R A N S C E I V E R", HUD_COL_SUB, HUD_F_SMALL);
    hud_footer();
    /* empty progress bar + 0 % */
    UiModern_BootProgress(0);
    return HUD_LOG_Y;
}

/* v161: operator callsign from MY INFO (amber) on the boot screen; v162: just the callsign
   (no "DE " prefix). Called at the start of UiDriver_StartUpScreenFinish: the configuration
   (ts.modern_myinfo) is loaded only after UiModern_BootInit ran. Draws nothing when no
   callsign is configured. */
void UiModern_BootCallsign(void)
{
    const char* call = hud_callsign();
    if (call == NULL || call[0] == 0) return;
    hud_text_c(HUD_CX, HUD_CALL_Y, call, HUD_COL_AMBER, HUD_F_SMALL);
}

/* one or more message lines ('\n' separated) in the message area under the progress bar:
   error = red, otherwise amber notice. Returns the next free y. */
uint16_t UiModern_BootLog(uint16_t y, const char* txt, bool error)
{
    if (txt == NULL) return y;
    const uint16_t fg = error ? HUD_COL_RED : HUD_COL_AMBER;
    const char* p = txt;
    while (*p != 0) {
        char part[80];
        int n = 0;
        while (*p != 0 && *p != '\n' && n < (int)sizeof(part) - 1) part[n++] = *p++;
        if (*p == '\n') p++;
        part[n] = 0;
        if (n == 0) continue;
        if (y > HUD_LOG_LAST) break;
        hud_text_c(HUD_CX, y, part, fg, HUD_F_SMALL);
        y = (uint16_t)(y + HUD_LOG_DY);
    }
    return y;
}

/* percentage line above the bar: clear a fixed band first (the digit count and the glyph
   widths change with the value) then draw "NN%" centred in the HUD font */
static void hud_pct_draw(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    char t[8];
    snprintf(t, sizeof(t), "%d%%", pct);
    hud_clear_bg(HUD_PCT_X - HUD_PCT_CLRW / 2, HUD_PCT_Y, HUD_PCT_CLRW, hud_small_H);
    hud_text_c(HUD_PCT_X, HUD_PCT_Y, t, HUD_COL_PCT, HUD_F_SMALL);
}

/* glowing pill progress bar (0..100): outer cyan glow, 2 px bright border, dark track and a
   cyan gradient fill pill with a white-hot leading edge; one bulk window per frame (no
   flicker). Shared by the boot screen and the power-off save progress. */
static void hud_bar(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    const int x = HUD_BAR_X, y = HUD_BAR_Y, w = HUD_BAR_W, h = HUD_BAR_H;
    const int r = h / 2;                               /* pill end radius (7) */
    const float cx = (float)(x + w / 2);
    const float cy = (float)(y + h / 2);
    const float hw = (float)w / 2.0f;
    const float hh = (float)h / 2.0f;
    const int inner_w = w - 4;                         /* inside the 2 px border */
    const int fw = (inner_w * pct + 50) / 100;
    const int fill_x0 = x + 2;
    const float f_hw = (float)fw / 2.0f;
    const float f_cx = (float)fill_x0 + f_hw;
    float f_r = (float)(r - 2);
    if (f_hw < f_r) f_r = f_hw;
    const int bx = x - 4, by = y - 4, bw = w + 8, bh = h + 8;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)bx, (uint16_t)bw, (uint16_t)by, (uint16_t)bh);
    for (int py = by; py < by + bh; py++) {
        int v = (py - y) * 256 / h;                    /* 0 top .. 256 bottom of the bar */
        if (v < 0) v = 0;
        if (v > 256) v = 256;
        for (int px = bx; px < bx + bw; px++) {
            const float qx = fabsf((float)px + 0.5f - cx) - (hw - (float)r);
            const float qy = fabsf((float)py + 0.5f - cy) - (hh - (float)r);
            const float ox = (qx > 0.0f) ? qx : 0.0f;
            const float oy = (qy > 0.0f) ? qy : 0.0f;
            const float m = (qx > qy) ? qx : qy;
            const float sdf = sqrtf(ox * ox + oy * oy) + ((m < 0.0f) ? m : 0.0f) - (float)r;
            uint16_t c;
            if (sdf > 3.5f) {
                c = hud_bg_px(px, py);
            } else if (sdf > 0.0f) {
                const float g = 1.0f - sdf / 3.5f;
                c = hh_lerp565(hud_bg_px(px, py), HUD_COL_GLOW, (int)(g * g * 128.0f));
            } else if (sdf > -2.0f) {
                /* 2 px border, brighter at the top */
                c = hh_lerp565(HUD_COL_BORDER, HH_RGB565(84, 156, 238), v);
            } else {
                int is_fill = 0;
                if (fw > 0) {
                    const float fx = fabsf((float)px + 0.5f - f_cx) - (f_hw - f_r);
                    const float fy = fabsf((float)py + 0.5f - cy) - ((float)(r - 2) - f_r);
                    const float fox = (fx > 0.0f) ? fx : 0.0f;
                    const float foy = (fy > 0.0f) ? fy : 0.0f;
                    const float fm = (fx > fy) ? fx : fy;
                    const float fsdf = sqrtf(fox * fox + foy * foy) + ((fm < 0.0f) ? fm : 0.0f) - f_r;
                    is_fill = (fsdf <= 0.0f);
                }
                if (is_fill) {
                    const int fxr = (px - fill_x0) * 256 / (inner_w > 1 ? inner_w - 1 : 1);
                    uint16_t fc = hh_lerp565(HUD_COL_FILL_A, HUD_COL_FILL_B, (fxr > 256) ? 256 : fxr);
                    if (fw >= 8 && px > fill_x0 + fw - 14) {       /* white-hot leading edge */
                        int e = (px - (fill_x0 + fw - 14)) * 18;
                        if (e > 200) e = 200;
                        fc = hh_lerp565(fc, HUD_COL_EDGE, e);
                    }
                    c = fc;
                } else {
                    /* track: slightly lighter towards the top */
                    c = hh_lerp565(HUD_COL_TRACK, HH_RGB565(22, 54, 108), (v < 110) ? (110 - v) : 0);
                }
            }
            lm_rowbuf[px - bx] = c;
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)bw);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

void UiModern_BootProgress(int pct)
{
    hud_pct_draw(pct);
    hud_bar(pct);
}

/* red "boot delay" banner in place of the percentage + progress bar (errors/warnings logged) */
void UiModern_BootBanner(const char* txt)
{
    /* clear the percentage + bar zone (including the old bar glow) to the clean background */
    hud_clear_bg(38, 115, 244, 44);
    hud_pill(36, 123, 248, 26, HUD_COL_RED, HUD_COL_BANBG, 120);
    if (txt != NULL) {
        hud_text_cs(HUD_CX, 129, txt, HUD_COL_TITLE, HUD_F_SMALL, HUD_COL_BANBG);
    }
}

/* =====================================================================================
 **   v161: HUD POWER-OFF SCREEN (drawn by UiDriver_PowerDownCleanup while the settings are
 **   saved): same HUD look as the boot splash - "Powering off", "73 DE <CALL>" from MY INFO
 **   (or "73 <dot> SEE YOU SOON" when no callsign is set), the status line (amber SAVING ->
 **   green SETTINGS SAVED / red SAVE FAILED / cyan NOT SAVING), the percentage + glowing
 **   progress bar and the footer with the MODERN version tag.
 ** ===================================================================================== */
void UiModern_PowerOffStatus(int kind, const char* txt)
{
    uint16_t fg = HUD_COL_AMBER;
    switch (kind) {
    case UI_PWROFF_OK:   fg = HUD_COL_GREEN; break;
    case UI_PWROFF_ERR:  fg = HUD_COL_RED;   break;
    case UI_PWROFF_INFO: fg = HUD_COL_CYAN;  break;
    default:             fg = HUD_COL_AMBER; break;
    }
    /* wipe the status line (text width changes) back to the clean HUD background, then draw */
    hud_clear_bg(HUD_STATUS_X, HUD_STATUS_Y, HUD_STATUS_W, hud_small_H);
    if (txt != NULL) {
        hud_text_c(HUD_CX, HUD_STATUS_Y, txt, fg, HUD_F_SMALL);
    }
}

void UiModern_PowerOffScreen(bool saving)
{
    char line[24];
    const char* call = hud_callsign();

    hud_draw_bg();
    hud_chrome();
    hud_text_c(HUD_CX, HUD_TITLE_Y, "Powering off", HUD_COL_TITLE, HUD_F_TITLE);
    if (call != NULL && call[0] != 0) snprintf(line, sizeof(line), "73 DE %s", call);
    else snprintf(line, sizeof(line), "73 \x7E SEE YOU SOON");
    hud_text_c(HUD_CX, HUD_SUB_Y, line, HUD_COL_AMBER, HUD_F_SMALL);
    hud_footer();

    /* saving: the status line is painted right away by UiDriver_SaveConfiguration
       ("SAVING TO FLASH..." / "SAVING TO EEPROM..."); not saving: the info text is final */
    if (!saving) {
        UiModern_PowerOffStatus(UI_PWROFF_INFO, "NOT SAVING SETTINGS");
    }
    UiModern_BootProgress(0);
}

/* v161: save progress (0..100) called by UiConfiguration_SaveEepromValues through the progress
   callback installed by UiDriver_SaveConfiguration: fills the HUD percentage + glow bar */
void UiModern_PowerOffProgress(int pct)
{
    hud_pct_draw(pct);
    hud_bar(pct);
}

static uint16_t lm_text_r(uint16_t xr, uint16_t y, const char* s, uint16_t fg, uint16_t bg, uint8_t font)
{
    uint16_t tw = lm_text_w(s, font);
    return lm_text((xr > tw) ? (uint16_t)(xr - tw) : 0, y, s, fg, bg, font);
}

/* v148: BOLD variant of the 12x12 text ("portocaliu si bold ca la rtty" for the CW DECODE
   decoded line): every glyph pixel is smeared one pixel to the right (the 12x12 glyphs only
   use the left 8 columns of their 12 px cell, so the smear fits without changing the 12 px
   advance: still 24 characters in 288 px). Drawn as ONE bulk window with opaque background
   (same idea as lm_text, so redrawing the line never flashes). */
static void lm_text_bold12(uint16_t x, uint16_t y, const char* s, uint16_t fg, uint16_t bg)
{
    if (s == NULL || s[0] == 0) return;
    const sFONT* cf = UiLcdHy28_Font(HH_F_MID);
    if (cf == NULL || cf->table == NULL || cf->BitCount != 1 || x >= LM_W || y >= LM_H) return;
    const int adv = (int)cf->Width;                 /* 12 */
    const int n = (int)strlen(s);
    int w = n * adv + 1;
    if ((int)x + w > LM_W) w = LM_W - (int)x;
    int h = (int)cf->Height;
    if ((int)y + h > LM_H) h = LM_H - (int)y;
    if (w <= 0 || h <= 0) return;
    const int gw = (int)cf->Width;
    const uint8_t* ch = (const uint8_t*)cf->table;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, (uint16_t)w, y, (uint16_t)h);
    for (int j = 0; j < h; j++) {
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < w; k++) row[k] = bg;
        for (int i = 0; i < n; i++) {
            unsigned char sym = (unsigned char)s[i];
            if (sym < 0x20u || sym >= cf->maxCode) sym = ' ';
            const uint8_t* g = ch + (size_t)(sym - 0x20u) * (size_t)cf->Height * 2u;
            const uint32_t bits = ((uint32_t)g[j * 2 + 1] << 24) | ((uint32_t)g[j * 2] << 16);
            const int gx = i * adv;
            for (int k = 0; k <= gw && gx + k < w; k++) {
                bool on = false;
                if (k < gw && ((bits >> (31 - k)) & 1u)) on = true;
                if (k > 0 && k - 1 < gw && ((bits >> (31 - (k - 1))) & 1u)) on = true;
                if (on) row[gx + k] = fg;
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* fixed width text field: source padded with spaces (and cut if longer) so it can be redrawn
   over the previous value without clearing the background first (= no flicker) */
static void lm_pad_field(char* dst, size_t nd, const char* src, int width)
{
    int l = (src != NULL) ? (int)strlen(src) : 0;
    if (l > width) l = width;
    if ((size_t)width + 1 > nd) width = (int)nd - 1;
    int i;
    for (i = 0; i < l && i < width; i++) dst[i] = src[i];
    for (; i < width; i++) dst[i] = ' ';
    dst[width] = 0;
}

/* tap feedback of the touch buttons: the tapped button is painted solid amber (dark text)
   for a moment, then repainted in its real state - so every press is visibly acknowledged */
static struct {
    uint8_t  active;
    uint8_t  screen;
    uint16_t x, y, w, h;
    uint8_t  font;
    char     label[16];
    uint32_t tick;
} lm_tap;
static void lm_tap_restore(void);

static void lm_tap_flash(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const char* label, uint8_t font)
{
    if (label == NULL || label[0] == 0 || x >= LM_W || y >= LM_H) return;
    /* a previous press highlight still showing: repaint that control first so rapid taps on
       different keys/buttons do not leave an old amber pill behind */
    if (lm_tap.active) {
        const uint8_t prev_screen = lm_tap.screen;
        lm_tap.active = 0;
        if (prev_screen == lm.screen) lm_tap_restore();
    }
    hh_begin();
    lm_round_panel(x, y, w, h, (h >= 30) ? 5 : 4, LM_COL_VALUE, LM_COL_VALUE, LM_COL_BG);
    lm_text_c(x, (uint16_t)(y + ((int)h - ((font == HH_F_TINY) ? 8 : 12)) / 2), w, label,
              LM_COL_BG, LM_COL_VALUE, font);
    hh_end();
    lm_tap.active = 1;
    lm_tap.screen = lm.screen;
    lm_tap.x = x; lm_tap.y = y; lm_tap.w = w; lm_tap.h = h;
    lm_tap.font = font;
    snprintf(lm_tap.label, sizeof(lm_tap.label), "%s", label);
    lm_tap.tick = ts.sysclock;
}

/* 8 x 8 antenna symbol of the status bar (bit 7 = leftmost pixel) */
static const uint8_t lm_ic_ant[8] = { 0x18, 0x18, 0x24, 0x24, 0x42, 0x42, 0x81, 0xC3 };

static void lm_icon8(const uint8_t* bits, uint16_t x, uint16_t y, uint16_t fg, uint16_t bg)
{
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, 8, y, 8);
    for (uint16_t r = 0; r < 8; r++) {
        for (uint16_t c = 0; c < 8; c++) lm_rowbuf[c] = ((bits[r] >> (7 - c)) & 1u) ? fg : bg;
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 8);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* ------------------------------------------------------------- status bar */

static void lm_top_texts(char* volt, size_t nv, uint16_t* vcol, char* temp, size_t nt,
                         char* ptxt, size_t np, uint16_t* pcol, char* band, size_t nb, char* dbm, size_t nd)
{
    uint32_t v = pwmt.voltage;
    *vcol = hh_battery_color(v);
    {
        uint32_t v10 = (v + 5u) / 10u;          /* tenths of volt */
        snprintf(volt, nv, "%lu.%luV", (unsigned long)(v10 / 10u), (unsigned long)(v10 % 10u));
    }

    temp[0] = 0;
    if (lo.sensor_present && RadioManagement_TcxoIsEnabled() && lo.temp > 0 && lo.temp < 1000000) {
        int32_t t10 = lo.temp / 1000;           /* tenths of degrees C, same scale as UiDriver_DisplayTemperature */
        if (t10 <= 1000) snprintf(temp, nt, "%ld.%ldC", (long)(t10 / 10), (long)(t10 % 10));
    }
    if (temp[0] == 0) snprintf(temp, nt, "--.-C");

    char pstr[8];
    UiDriver_Power2String(pstr, sizeof(pstr), ts.power);
    snprintf(ptxt, np, "%s", pstr);
    const lm_cols_t* C = lm_cols_main();
    uint16_t pc = C->text;
    if (RadioManagement_IsTxDisabled()) pc = C->dimtxt;
    else if (ts.tx_power_factor == 0) pc = C->red;
    else if (ts.power_modified) pc = C->orange;
    *pcol = pc;

    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    snprintf(band, nb, "%s", (b != NULL && b->name != NULL) ? b->name : "");

    if (ts.txrx_mode == TRX_MODE_RX) {
        long dbmhz = lroundf(sm.dbmhz);         /* averaged value, like the classic dBm/Hz display */
        snprintf(dbm, nd, "%lddBm/Hz", dbmhz);
    } else {
        snprintf(dbm, nd, "TX");
    }
}

/* static content of the top bar composed row by row and written in ONE bulk window: the old
   clear-whole-bar-then-redraw sequence flashed the full status bar whenever the battery
   voltage / temperature / PWR / TX state changed. Opaque fields, single atomic update. */
static void lm_top_draw_static(const lm_cols_t* C, const char* v5, const char* t5, const char* p4,
                               const char* band, uint16_t vcol, uint16_t pcol, bool tx, bool blue)
{
    const uint16_t bc = tx ? C->red : C->green;
    const uint16_t bb = tx ? C->txbg : C->rxbg;
    uint32_t v = pwmt.voltage;
    int frac = 0;
    if (v > 960) frac = (int)((v - 960) * 100 / (1260 - 960));
    if (frac < 0) frac = 0;
    if (frac > 100) frac = 100;
    int fw = (7 * frac) / 100;
    if (frac > 0 && fw == 0) fw = 1;
    (void)band;

    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, 0, LM_TOP_H);
    for (int j = 0; j < LM_TOP_H; j++) {
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < LM_W; k++) row[k] = C->bg;
        if (blue) {
            /* classic layout: RX/TX pill at the left, PWR next to it, clock in the freed middle
               (drawn in the clk block at x=140), right group: temperature + voltage + battery icon */
            lm_row_pill(row, LM_W, 3, 1, 22, 10, 3, j, bc, bb, C->bg);
            lm_row_text_c(row, LM_W, 4, 2, 20, j, tx ? "TX" : "RX", bc, bb, HH_F_TINY);
            lm_row_text_font(row, LM_W, 31, 2, j, "PWR:", C->label, C->bg, HH_F_TINY);
            lm_row_text_font(row, LM_W, 62, 2, j, p4, pcol, C->bg, HH_F_TINY);
            if (cwb.armed) {
                lm_row_text_font(row, LM_W, 96, 2, j, "BCN", cwb.tx_active ? C->red : C->value, C->bg, HH_F_TINY);
            }
            lm_row_span(row, LM_W, 215, 2, 2, 5, j, C->label);
            lm_row_span(row, LM_W, 214, 6, 4, 3, j, C->label);
            lm_row_span(row, LM_W, 215, 9, 2, 1, j, C->label);
            lm_row_text_font(row, LM_W, 220, 2, j, t5, C->text, C->bg, HH_F_TINY);
            lm_row_text_font(row, LM_W, 259, 2, j, v5, C->text, C->bg, HH_F_TINY);
            lm_row_span(row, LM_W, 306, 2, 9, 1, j, C->label);
            lm_row_span(row, LM_W, 306, 8, 9, 1, j, C->label);
            lm_row_span(row, LM_W, 305, 3, 1, 5, j, C->label);
            lm_row_span(row, LM_W, 315, 3, 1, 5, j, C->label);
            lm_row_span(row, LM_W, 316, 4, 2, 3, j, C->label);
            if (fw > 0) lm_row_span(row, LM_W, 307, 4, fw, 3, j, vcol);
        } else {
            /* dark layout: battery left, RX/TX, PWR, antenna+band, dBm/Hz, clock right */
            lm_row_span(row, LM_W, 4, 2, 9, 1, j, C->label);
            lm_row_span(row, LM_W, 4, 8, 9, 1, j, C->label);
            lm_row_span(row, LM_W, 3, 3, 1, 5, j, C->label);
            lm_row_span(row, LM_W, 13, 3, 1, 5, j, C->label);
            lm_row_span(row, LM_W, 14, 4, 2, 3, j, C->label);
            if (fw > 0) lm_row_span(row, LM_W, 5, 4, fw, 3, j, vcol);
            lm_row_text_font(row, LM_W, 17, 2, j, v5, C->text, C->bg, HH_F_TINY);
            lm_row_span(row, LM_W, 54, 2, 2, 5, j, C->label);
            lm_row_span(row, LM_W, 53, 6, 4, 3, j, C->label);
            lm_row_span(row, LM_W, 54, 9, 2, 1, j, C->label);
            lm_row_text_font(row, LM_W, 60, 2, j, t5, C->text, C->bg, HH_F_TINY);
            lm_row_pill(row, LM_W, 98, 1, 22, 10, 3, j, bc, bb, C->bg);
            lm_row_text_c(row, LM_W, 99, 2, 20, j, tx ? "TX" : "RX", bc, bb, HH_F_TINY);
            lm_row_text_font(row, LM_W, 122, 2, j, "PWR:", C->label, C->bg, HH_F_TINY);
            lm_row_text_font(row, LM_W, 150, 2, j, p4, pcol, C->bg, HH_F_TINY);
            lm_row_text_font(row, LM_W, 187, 2, j, band, C->text, C->bg, HH_F_TINY);
            {
                const int jr = j - 2;
                if (jr >= 0 && jr < 8) {
                    for (int c = 0; c < 8; c++) {
                        const uint16_t px = (uint16_t)(178 + c);
                        row[px] = ((lm_ic_ant[jr] >> (7 - c)) & 1u) ? C->label : C->bg;
                    }
                }
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, LM_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* one small atomically drawn top-bar element (classic-blue layout incremental updates) */
static void lm_top_draw_pill(const lm_cols_t* C, bool tx)
{
    const uint16_t bc = tx ? C->red : C->green;
    const uint16_t bb = tx ? C->txbg : C->rxbg;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(3, 22, 1, 10);
    for (int j = 0; j < 10; j++) {
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < 22; k++) row[k] = C->bg;
        lm_row_pill(row, 22, 0, 0, 22, 10, 3, j, bc, bb, C->bg);
        lm_row_text_c(row, 22, 1, 1, 20, j, tx ? "TX" : "RX", bc, bb, HH_F_TINY);
        UiLcdHy28_BulkPixel_PutBuffer(row, 22);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* battery interior (between the static frame lines) + proportional fill, one small window */
static void lm_top_draw_battery(const lm_cols_t* C, uint16_t vcol)
{
    uint32_t v = pwmt.voltage;
    int frac = 0;
    if (v > 960) frac = (int)((v - 960) * 100 / (1260 - 960));
    if (frac < 0) frac = 0;
    if (frac > 100) frac = 100;
    int fw = (7 * frac) / 100;
    if (frac > 0 && fw == 0) fw = 1;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(306, 9, 3, 5);
    for (int j = 0; j < 5; j++) {
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < 9; k++) row[k] = C->bg;
        if (j >= 1 && j <= 3) {
            for (int k = 0; k < fw && k < 7; k++) row[1 + k] = vcol;
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, 9);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* status bar: static part redrawn atomically (one bulk window) when battery/temp/badge/PWR/band
   changes; in the classic-blue layout only the field that actually changed is updated (small
   single-window draws); the dBm/Hz field (dark style) and the UTC clock are drawn alone as
   opaque padded fields over their old pixels - no background fill, so no flicker in the top bar */
static void lm_draw_top(bool force)
{
    const lm_cols_t* C = lm_cols_main();
    char volt[10], temp[10], ptxt[8], band[12], dbmtxt[16], clktxt[12];
    uint16_t vcol, pcol;
    const bool tx = (ts.txrx_mode == TRX_MODE_TX);
    lm_top_texts(volt, sizeof(volt), &vcol, temp, sizeof(temp), ptxt, sizeof(ptxt), &pcol, band, sizeof(band), dbmtxt, sizeof(dbmtxt));
    {
        uint8_t hh_, mm_, ss_;
        UiSwClock_GetUtc(NULL, NULL, NULL, &hh_, &mm_, &ss_);
        snprintf(clktxt, sizeof(clktxt), "%02u:%02u:%02u", (unsigned)hh_, (unsigned)mm_, (unsigned)ss_);
    }
    char sig[64];
    snprintf(sig, sizeof(sig), "%s|%s|%s|%s|%u|%u|%d|%u%u", volt, temp, ptxt, band, (unsigned)vcol, (unsigned)pcol, tx ? 1 : 0,
             (unsigned)(cwb.armed ? 1u : 0u), (unsigned)(cwb.tx_active ? 1u : 0u));
    const bool static_changed = force || (strcmp(sig, lm.top_sig) != 0);
    const bool dbm_changed = static_changed || (strcmp(dbmtxt, lm.dbm_sig) != 0);
    const bool clk_changed = static_changed || (strcmp(clktxt, lm.clock_sig) != 0);
    if (!static_changed && !dbm_changed && !clk_changed) return;

    if (static_changed) {
        snprintf(lm.top_sig, sizeof(lm.top_sig), "%s", sig);
        char v5[8], t5[8], p4[8];
        lm_pad_field(v5, sizeof(v5), volt, 5);
        lm_pad_field(t5, sizeof(t5), temp, 5);
        lm_pad_field(p4, sizeof(p4), ptxt, 4);
        const uint8_t bcn = (uint8_t)((cwb.armed ? 1u : 0u) | (cwb.tx_active ? 2u : 0u));
        if (force || !lm_style_blue()) {
            lm_top_draw_static(C, v5, t5, p4, band, vcol, pcol, tx, lm_style_blue());
        } else {
            /* classic-blue top bar: update only the element that changed, each in one small
               bulk window - no whole-bar rewrite when voltage/temperature/PWR/BCN changes */
            if ((uint8_t)(tx ? 1 : 0) != lm.top_tx_seen) {
                lm.top_tx_seen = tx ? 1 : 0;
                lm_top_draw_pill(C, tx);
            }
            if (strcmp(p4, lm.top_p4) != 0 || pcol != lm.top_pcol_seen) {
                lm_text(62, 2, p4, pcol, C->bg, HH_F_TINY);
            }
            if (bcn != lm.top_bcn_seen) {
                if (cwb.armed) lm_text(96, 2, "BCN", cwb.tx_active ? C->red : C->value, C->bg, HH_F_TINY);
                else lm_text(96, 2, "   ", C->bg, C->bg, HH_F_TINY);
            }
            if (strcmp(t5, lm.top_t5) != 0) lm_text(220, 2, t5, C->text, C->bg, HH_F_TINY);
            if (strcmp(v5, lm.top_v5) != 0) lm_text(259, 2, v5, C->text, C->bg, HH_F_TINY);
            if (strcmp(v5, lm.top_v5) != 0 || vcol != lm.top_vcol_seen) lm_top_draw_battery(C, vcol);
        }
        snprintf(lm.top_v5, sizeof(lm.top_v5), "%s", v5);
        snprintf(lm.top_t5, sizeof(lm.top_t5), "%s", t5);
        snprintf(lm.top_p4, sizeof(lm.top_p4), "%s", p4);
        lm.top_vcol_seen = vcol;
        lm.top_pcol_seen = pcol;
        lm.top_tx_seen = tx ? 1 : 0;
        lm.top_bcn_seen = bcn;
    }
    if (dbm_changed && !lm_style_blue()) {
        /* dBm/Hz text right aligned with its right edge at x=274 (the UTC clock HH:MM:SS in the
           condensed 4x7 font sits at x=278..317); when the band name reaches into the field or
           the text would not fit, the "/Hz" suffix is dropped, so nothing is overwritten */
        char tmp[16];
        snprintf(tmp, sizeof(tmp), "%s", dbmtxt);
        const int adv = (int)lm_adv(HH_F_TINY);
        const int right = 274;
        int region_x = 187 + (int)strlen(band) * adv + 1;
        if (region_x < 208) region_x = 208;
        if (strchr(tmp, '/') != NULL && region_x + (int)strlen(tmp) * adv > right) {
            char* sl = strchr(tmp, '/');
            if (sl != NULL) *sl = 0;
        }
        int len = (int)strlen(tmp);
        while (len > 1 && region_x + len * adv > right) {
            tmp[--len] = 0;
        }
        const int txp = right - len * adv;
        snprintf(lm.dbm_sig, sizeof(lm.dbm_sig), "%s", dbmtxt);
        if (txp >= region_x && region_x < LM_W) {
            int w = right + 1 - region_x;           /* one pixel more: glyph cell is 8 px wide */
            if (region_x + w > LM_W) w = LM_W - region_x;
            if (w > 0) {
                hh_begin();
                UiLcdHy28_BulkPixel_OpenWrite((uint16_t)region_x, (uint16_t)w, 2, 8);
                for (int j = 0; j < 8; j++) {
                    uint16_t* row = lm_rowbuf;
                    for (int k = 0; k < w; k++) row[k] = C->bg;
                    lm_row_text_font(row, w, txp - region_x, 0, j, tmp, C->text, C->bg, HH_F_TINY);
                    UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
                }
                UiLcdHy28_BulkPixel_CloseWrite();
                hh_end();
            }
        }
    }
    if (clk_changed) {
        /* UTC clock with seconds HH:MM:SS - condensed 4x8 font (5 px per char, 40 px wide),
           classic: in the freed space after PWR (x=140); dark: right aligned at x=317 */
        snprintf(lm.clock_sig, sizeof(lm.clock_sig), "%s", clktxt);
        lm_text_cf((uint16_t)(lm_style_blue() ? 140 : (LM_W - 2 - 40)), 2, clktxt, C->text, C->bg);
    }
}

/* ------------------------------------------------------- S/Po meter panel */

/* geometry of the segmented S-meter inside the meter panel (no text label any more: the
   scale uses the whole panel height and SWR / PWR sit on one line at the right) */
#define LM_SM_BX            8
#define LM_SM_BW            180
#define LM_SM_BY            16
#define LM_SM_BH            10
#define LM_SM_NSEG          36

/* meter views of the S/P panel: tap the panel to cycle S-meter -> ALC -> AUD (22.12, the
   operator: "il putem face ca atunci cand dam click pe el in loc de s 1 s2 s3 sa fie ALC si
   AUD?" / "adica toggle s-metru/ alc/aud"). The S view is the RX signal meter and the TX
   power bar (unchanged); ALC and AUD are the classic TX meter scales (METER_ALC / METER_AUDIO
   of the classic screen): ALC = dB of ALC gain reduction 0..32 (red above 13), AUD = TX audio
   peak level in dB around the reference (red from unit 22). Units 0..33 span the bar exactly
   like the classic meter (SMETER_MAX_LEVEL 33). */
#define LM_MV_S     0
#define LM_MV_ALC   1
#define LM_MV_AUD   2
#define LM_MV_COUNT 3
#define LM_MV_UNITS 33

/* x of scale unit u (0..33) along the bar */
static uint16_t lm_meter_tick_x(int u)
{
    if (u < 0) u = 0;
    int x = LM_SM_BX + (u * LM_SM_BW) / LM_MV_UNITS;
    if (x > LM_SM_BX + LM_SM_BW - 1) x = LM_SM_BX + LM_SM_BW - 1;
    return (uint16_t)x;
}

/* scale label centred under the bar at unit u (tiny font like the S labels) */
static void lm_meter_lab_u(int u, const char* s, uint16_t col, uint16_t bg)
{
    const int w = (int)lm_text_w(s, HH_F_TINY);
    int x0 = (int)lm_meter_tick_x(u) - w / 2;
    if (x0 < LM_SM_BX) x0 = LM_SM_BX;
    lm_text((uint16_t)x0, 30, s, col, bg, HH_F_TINY);
}

/* per-mille position along the bar for the S-count (same scale the handheld uses) */
static uint16_t lm_sm_pos(uint32_t cnt)
{
    static const uint16_t acnt[8] = { 2, 6, 10, 14, 18, 22, 26, 30 };
    static const uint16_t apos[8] = { 30, 180, 270, 355, 430, 570, 770, 915 };
    if (cnt <= 1) return 0;
    if (cnt <= acnt[0]) return apos[0];
    if (cnt >= acnt[7]) {
        if (cnt == acnt[7]) return apos[7];
        uint32_t p = apos[7] + (cnt - 30u) * (1000u - apos[7]) / 3u;
        return (uint16_t)(p > 1000u ? 1000u : p);
    }
    for (int i = 0; i < 7; i++) {
        if (cnt >= acnt[i] && cnt <= acnt[i + 1]) {
            uint32_t p = apos[i] + (cnt - acnt[i]) * (uint32_t)(apos[i + 1] - apos[i]) / (uint32_t)(acnt[i + 1] - acnt[i]);
            return (uint16_t)p;
        }
    }
    return apos[7];
}

/* v183: S-meter colour ramp (operator: "S-metrul sa fie colorat frumos ... la semnalele S9+
   ii tot alb ... sa il facem sa fie colorat cand is semnale puternice"): the filled segments
   of the RX S-meter bar are coloured by signal strength, aligned with the scale labels:
   S1..S5 green, S5..S9 yellow, S9..+20 orange, +20..+40 red, +40..+60 bright red, blended
   smoothly between the stops. Only the RX S-meter uses the ramp; the TX power bar and the
   ALC / AUD meters keep the plain fill colour. */
static uint16_t lm_sm_seg_col(const lm_cols_t* C, int seg)
{
    typedef struct { uint8_t s; uint16_t col; } smstop_t;
    const smstop_t st[5] = {
        { 0,  C->green },
        { 8,  C->yellow },
        { 15, C->orange },
        { 21, C->smred },
        { 27, C->red },
    };
    if (seg <= (int)st[0].s) return st[0].col;
    for (int i = 1; i < 5; i++) {
        if (seg <= (int)st[i].s) {
            const int span = (int)st[i].s - (int)st[i - 1].s;
            const int d = seg - (int)st[i - 1].s;
            const uint8_t a = (uint8_t)((d * 15 + span / 2) / span);
            return lm_blend565(st[i].col, st[i - 1].col, a);
        }
    }
    return st[4].col;
}

/* static part of the panel: frame, labels, scale ticks. Drawn on full redraws. */
#define LM_SM_NLAB          9
static const char* const lm_sm_lab[LM_SM_NLAB] = { "S1", "S3", "S5", "S7", "S9", "+20", "+40", "+60", "dB" };
/* label centres as fractions (per-mille) of the bar width */
static const uint16_t lm_sm_labp[LM_SM_NLAB] = { 20, 120, 220, 320, 420, 560, 700, 840, 955 };

static void lm_panel_static(void)
{
    const lm_cols_t* C = lm_cols_main();
    hh_begin();
    lm_round_rect(LM_PANEL_X, LM_PANEL_Y, LM_PANEL_W, LM_PANEL_H, 5, C->cardbrd);
    lm_round_rect((uint16_t)(LM_PANEL_X + 1), (uint16_t)(LM_PANEL_Y + 1), (uint16_t)(LM_PANEL_W - 2),
                  (uint16_t)(LM_PANEL_H - 2), 4, C->card);
    if (lm.meter_view == LM_MV_S) {
        /* S-meter scale: labels under the bar (no "S/Po" text label: the scale fills the panel) */
        for (int i = 0; i < LM_SM_NLAB; i++) {
            uint16_t w = lm_text_w(lm_sm_lab[i], HH_F_TINY);
            int cx = LM_SM_BX + (int)((uint32_t)lm_sm_labp[i] * LM_SM_BW / 1000u);
            int x0 = cx - (int)w / 2;
            if (x0 < LM_SM_BX - 2) x0 = LM_SM_BX - 2;
            if (x0 + (int)w > LM_SM_BX + LM_SM_BW) x0 = LM_SM_BX + LM_SM_BW - (int)w;
            /* v183: the S9+ labels (+20, +40, +60) are red like the tick zone above them */
            lm_text((uint16_t)x0, 30, lm_sm_lab[i], (i >= 5 && i <= 7) ? C->smred : C->label, C->card, HH_F_TINY);
        }
        /* tick marks between bar and labels; the +20..+60 zone in red (like the reference photo) */
        for (int i = 0; i < 8; i++) {
            int cx = LM_SM_BX + (int)((uint32_t)lm_sm_labp[i] * LM_SM_BW / 1000u);
            uint16_t tc = (i >= 5) ? C->smred : C->tick;
            lm_fill((uint16_t)cx, 27, 1, 2, tc);
        }
        {
            int xa = LM_SM_BX + (int)((uint32_t)lm_sm_labp[5] * LM_SM_BW / 1000u);
            int xb = LM_SM_BX + (int)((uint32_t)lm_sm_labp[7] * LM_SM_BW / 1000u);
            if (xb > xa + 1) lm_fill((uint16_t)(xa + 1), 28, (uint16_t)(xb - xa), 1, C->smred);
        }
    } else {
        /* ALC / AUD scales (classic layouts): coloured tag at the left, numbers under the bar
           at units 8/16/24/32 (ALC: 8, 16, 24, 32; AUD: -12, -4, 4, 12), a tick every 2 units
           and the red zone above the classic red threshold (ALC 14+, AUD 22+) */
        const bool alc = (lm.meter_view == LM_MV_ALC);
        lm_text(LM_SM_BX, 30, alc ? "ALC" : "AUD", alc ? C->yellow : C->cyan, C->card, HH_F_TINY);
        static const uint8_t lu[4] = { 8, 16, 24, 32 };
        for (int k = 0; k < 4; k++) {
            char s[6];
            if (alc) snprintf(s, sizeof(s), "%u", (unsigned)lu[k]);
            else snprintf(s, sizeof(s), "%d", (int)lu[k] - 20);
            lm_meter_lab_u((int)lu[k], s, C->label, C->card);
        }
        for (int u = 0; u <= 32; u += 2) {
            const bool red = alc ? (u >= 14) : (u >= 22);
            lm_fill(lm_meter_tick_x(u), 27, 1, 2, red ? C->smred : C->tick);
        }
        {
            const uint16_t xa = lm_meter_tick_x(alc ? 14 : 22);
            const uint16_t xb = (uint16_t)(LM_SM_BX + LM_SM_BW);
            if (xb > xa + 1) lm_fill((uint16_t)(xa + 1), 28, (uint16_t)(xb - xa - 1), 1, C->smred);
        }
    }
    hh_end();
}

/* classic TX meter values in meter units 0..33 (same arithmetic as UiDriver_HandleTXMeters):
   ALC = -10*log10(alc_val^2) dB of gain reduction; AUD = 10*log10((peak_audio/10000)^2) + 11
   (labels are unit-20 dB) */
static float lm_alc_units(void)
{
    const float v = ads.alc_val;
    if (!(v > 0.0f)) return 0.0f;
    float u = -20.0f * log10f(v);
    if (u < 0.0f) u = 0.0f;
    if (u > (float)LM_MV_UNITS) u = (float)LM_MV_UNITS;
    return u;
}

static uint16_t lm_units_pos(float u)
{
    if (!(u > 0.0f)) return 0;
    if (u > (float)LM_MV_UNITS) u = (float)LM_MV_UNITS;
    return (uint16_t)(u * (1000.0f / (float)LM_MV_UNITS) + 0.5f);
}

/* dynamic part: segmented S-meter (or TX power / ALC / AUD meter) + SWR/PWR numbers. Everything
   is built in pixel buffers and written as single bulk windows -> no flicker. Both styles show
   the SWR and PWR values as numbers right of their labels; the S/Po readout under the label is
   drawn in the dark style only (classic-blue keeps the panel airy like the photo). */
static void lm_draw_panel(bool force)
{
    const lm_cols_t* C = lm_cols_main();
    const bool tx = (ts.txrx_mode == TRX_MODE_TX);
    if ((uint8_t)(tx ? 1 : 0) != lm.meter_tx_seen) {
        lm.meter_tx_seen = tx ? 1 : 0;
        if (!tx) lm.aud_peak = 0.0f;
        force = true;
    }
    const uint8_t view = lm.meter_view;
    uint16_t pos = 0;
    float pwr = swrm.fwd_pwr;
    if (!(pwr >= 0.0f)) pwr = 0.0f;
    char swr_txt[8], pwr_txt[10];
    uint16_t swr_col = C->dimtxt, pwr_col = C->dimtxt;
    if (tx) {
        float swr = swrm.vswr;
        if (pwr > 0.05f && swr >= 1.0f) {
            unsigned s10 = (unsigned)(swr * 10.0f + 0.5f);
            if (s10 < 10u) s10 = 10u;
            if (s10 > 99u) snprintf(swr_txt, sizeof(swr_txt), ">9");
            else snprintf(swr_txt, sizeof(swr_txt), "%u.%u", s10 / 10u, s10 % 10u);
            swr_col = (swr <= 1.5f) ? C->green : ((swr <= 2.5f) ? C->value : C->red);
        } else {
            snprintf(swr_txt, sizeof(swr_txt), "--");
        }
        unsigned p10 = (unsigned)(pwr * 10.0f + 0.5f);
        snprintf(pwr_txt, sizeof(pwr_txt), "%u.%uW", p10 / 10u, p10 % 10u);
        pwr_col = C->value;
        if (view == LM_MV_ALC) {
            pos = lm_units_pos(lm_alc_units());
        } else if (view == LM_MV_AUD) {
            /* TX audio peak level with peak-hold decay (panel refreshes ~12 times a second) */
            const float pa = (ads.peak_audio > 0.0f) ? ads.peak_audio : 0.0f;
            const float hold = lm.aud_peak * 0.86f;
            lm.aud_peak = (pa > hold) ? pa : hold;
            float u = 0.0f;
            if (lm.aud_peak > 0.0f) {
                u = 20.0f * log10f(lm.aud_peak / 10000.0f) + 11.0f;
                if (u < 0.0f) u = 0.0f;
            }
            pos = lm_units_pos(u);
        } else {
            int pf = (int)(pwr * 20.0f);
            if (pf < 0) pf = 0;
            if (pf > 100) pf = 100;
            pos = (uint16_t)(pf * 10);
        }
    } else {
        snprintf(swr_txt, sizeof(swr_txt), "--");
        snprintf(pwr_txt, sizeof(pwr_txt), "--");
        if (view == LM_MV_S) {
            int cnt = (int)sm.s_count;
            if (cnt < 1) cnt = 1;
            if (cnt > 33) cnt = 33;
            pos = lm_sm_pos((uint32_t)cnt);
        }
    }

    /* main bar: 36 segments, 4 px + 1 px gap = 180 px (background of remaining column = panel);
       streamed row by row through lm_rowbuf in ONE bulk window. Redrawn only when the bar
       position/mode changes; when only a few segments change, only the changed span is
       rewritten (S-meter moves with every received audio sample - rewriting the full bar was
       visible flicker on the main screen). The SWR/PWR labels/numbers are not touched here. */
    const int fill_seg = ((int)pos * LM_SM_NSEG + 500) / 1000;
    /* v183: RX S-meter = coloured ramp (green -> yellow -> orange -> red with the signal
       strength); TX power / ALC / AUD bars keep the plain fill colour */
    const bool sm_ramp = (!tx && view == LM_MV_S);
    if (force || !lm.meter_bar_valid) {
        lm.meter_bar_valid = 1;
        lm.meter_fill_seen = (uint8_t)fill_seg;
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite(LM_SM_BX, LM_SM_BW, LM_SM_BY, LM_SM_BH);
        for (int j = 0; j < LM_SM_BH; j++) {
            uint16_t* row = lm_rowbuf;
            for (int k = 0; k < LM_SM_BW; k++) {
                int seg = k / 5;
                int within = k % 5;
                if (seg >= LM_SM_NSEG || within >= 4) row[k] = C->card;       /* gap / panel bg */
                else if (seg < fill_seg) row[k] = sm_ramp ? lm_sm_seg_col(C, seg) : C->smfill;
                else row[k] = C->track;
            }
            UiLcdHy28_BulkPixel_PutBuffer(row, LM_SM_BW);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
    } else if (fill_seg != (int)lm.meter_fill_seen) {
        const int oldseg = (int)lm.meter_fill_seen;
        const int s0 = (fill_seg < oldseg) ? fill_seg : oldseg;
        const int s1 = (fill_seg > oldseg) ? fill_seg : oldseg;
        const int x0 = s0 * 5;
        const int dw = (s1 - s0) * 5;
        if (dw > 0 && x0 + dw <= LM_SM_BW) {
            hh_begin();
            UiLcdHy28_BulkPixel_OpenWrite((uint16_t)(LM_SM_BX + x0), (uint16_t)dw, LM_SM_BY, LM_SM_BH);
            for (int j = 0; j < LM_SM_BH; j++) {
                uint16_t* row = lm_rowbuf;
                for (int k = 0; k < dw; k++) {
                    const int kk = x0 + k;
                    const int seg = kk / 5;
                    const int within = kk % 5;
                    if (seg >= LM_SM_NSEG || within >= 4) row[k] = C->card;
                    else if (seg < fill_seg) row[k] = sm_ramp ? lm_sm_seg_col(C, seg) : C->smfill;
                    else row[k] = C->track;
                }
                UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)dw);
            }
            UiLcdHy28_BulkPixel_CloseWrite();
            hh_end();
        }
        lm.meter_fill_seen = (uint8_t)fill_seg;
    }

    /* SWR / PWR on ONE line at the right of the panel: tiny grey labels + bold numbers in
       fixed fields (right aligned, opaque spaces overwrite an old longer value). Labels are
       static (drawn once / on full redraw); numbers only when their text or colour changes. */
    const uint16_t bx = 198;                    /* block 198..316 */
    if (force || !lm.meter_lab_seen) {
        lm.meter_lab_seen = 1;
        hh_begin();
        lm_text(bx, 23, "SWR", C->label, C->card, HH_F_TINY);
        lm_text((uint16_t)(bx + 55), 23, "PWR", C->label, C->card, HH_F_TINY);
        hh_end();
    }
    char txtsig[48];
    snprintf(txtsig, sizeof(txtsig), "%d|%s|%s|%u|%u", tx ? 1 : 0, swr_txt, pwr_txt,
             (unsigned)swr_col, (unsigned)pwr_col);
    if (force || strcmp(txtsig, lm.meter_txt_sig) != 0) {
        char fs[8], fp[10];
        snprintf(fs, sizeof(fs), "%3s", swr_txt);
        snprintf(fp, sizeof(fp), "%5s", pwr_txt);
        snprintf(lm.meter_txt_sig, sizeof(lm.meter_txt_sig), "%s", txtsig);
        hh_begin();
        lm_text((uint16_t)(bx + 23), 21, fs, swr_col, C->card, HH_F_SMALL);
        lm_text((uint16_t)(bx + 78), 21, fp, pwr_col, C->card, HH_F_SMALL);
        hh_end();
    }
}

/* tap on the S/P meter panel: next meter view (S-meter -> ALC -> AUD -> S-meter). The whole
   panel is repainted: static frame + the new scale, then the bar and the SWR/PWR block. */
static void lm_meter_next_view(void)
{
    lm.meter_view = (uint8_t)((lm.meter_view + 1u) % LM_MV_COUNT);
    lm_panel_static();
    lm.meter_bar_valid = 0;
    lm.meter_fill_seen = 0;
    lm.meter_lab_seen = 0;
    lm.meter_txt_sig[0] = 0;
    lm_draw_panel(true);
}

/* ------------------------------------------------------- frequency block */

static int lm_freq_digits(uint32_t f)
{
    int top = 0;
    uint32_t t = f;
    for (int k = 0; k < 10; k++) {
        if (t) top = k;
        t /= 10u;
    }
    return top + 1;
}

/* mode text for the outline pill: CW-U / CW-L / LSB / USB / AM / SAM / FM / RTTY / PSK */
static void lm_band_mode_text(char* out, size_t n)
{
    if (ts.dmod_mode == DEMOD_CW) {
        snprintf(out, n, "CW-%c", ts.cw_lsb ? 'L' : 'U');
    } else {
        snprintf(out, n, "%s", hh_mode_str(ts.dmod_mode, ts.digital_mode));
    }
}

/* band name of the current frequency ("20m", "40m", "70cm", "Gen" ...) shown next to the VFO
   label under the frequency: "VFO A / 20m  14.060.000 MHz  [CW-U]" (22.12: "cred ca ii necesar
   langa frecventa sa apara si banda de lucru") */
static const char* lm_band_name(void)
{
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    return (b != NULL && b->name != NULL) ? b->name : "";
}

/* layout of the big frequency row: digits (18 px cells) + MHz centred between the VFO label
   and the mode pill; the mode pill is right-aligned at the end of the row (the old FILn text
   at the right was removed) */
static void lm_freq_layout(void)
{
    uint32_t f = hh_display_freq();
    int n = lm_freq_digits(f);
    if (n > 10) n = 10;
    int gaps = (n - 1) / 3;
    int total = n * LM_FREQ_CW + gaps * LM_FREQ_GAP;
    char mode[8];
    lm_band_mode_text(mode, sizeof(mode));
    int ml = (int)strlen(mode);
    lm_pill_w = (uint16_t)(ml * 8 + 12);
    if (ml > 4) lm_pill_w = 4 * 8 + 12;
    const uint16_t px = (uint16_t)(LM_FREQ_PILL_RIGHT - (int)lm_pill_w);
    lm_pill_x = px;
    const int group = total + ((n < 10) ? (4 + 24) : 0);
    const int avail = (int)px - 4 - LM_FREQ_X0;
    const int gx = LM_FREQ_X0 + ((avail > group) ? ((avail - group) / 2) : 0);
    int x = gx;
    for (int i = 0; i < n; i++) {
        int k = n - 1 - i;
        lm_freq_x[i] = (uint16_t)x;
        lm_freq_k[i] = (uint8_t)k;
        x += LM_FREQ_CW;
        if (k > 0 && (k % 3) == 0) x += LM_FREQ_GAP;
    }
    lm_freq_n = (uint8_t)n;
    lm_mhz_x = (uint16_t)(gx + total + 4);
}

/* mode pill (outlined rounded rect like "CW-U" in the reference), right end of the frequency row */
static void lm_draw_mode_pill(void)
{
    const lm_cols_t* C = lm_cols_main();
    char mode[12], fsig[24];
    lm_band_mode_text(mode, sizeof(mode));
    snprintf(fsig, sizeof(fsig), "%s|%u|%u", mode, (unsigned)lm_pill_x, (unsigned)lm_pill_w);
    if (strcmp(fsig, lm.mode_sig) == 0) return;
    snprintf(lm.mode_sig, sizeof(lm.mode_sig), "%s", fsig);

    /* right-end zone (widest pill = 4 chars + 12): background clear, outlined rounded pill and
       the mode text are composed row by row and written in ONE bulk window (the old clear +
       panel + text sequence flashed the mode pill on every mode change) */
    {
        const int x0 = LM_FREQ_PILL_RIGHT - 44;
        const int zw = LM_W - x0;
        const int px = (int)lm_pill_x - x0;
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x0, (uint16_t)zw, LM_FREQ_Y, 24);
        for (int j = 0; j < 24; j++) {
            uint16_t* row = lm_rowbuf;
            for (int k = 0; k < zw; k++) row[k] = C->bg;
            lm_row_pill(row, zw, px, 46 - LM_FREQ_Y, (int)lm_pill_w, 16, 4, j, C->btntxt, C->bg, C->bg);
            lm_row_text_c(row, zw, px, 48 - LM_FREQ_Y, (int)lm_pill_w, j, mode, C->btntxt, C->bg, HH_F_SMALL);
            UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)zw);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
    }
}

/* --- modern frequency digits: anti-aliased 18x24 glyphs (ui_modern_freqfont.h), blended
   between the text and background colours of the style palette --- */
static uint16_t lm_blend565(uint16_t fg, uint16_t bg, uint8_t a)
{
    if (a == 0) return bg;
    if (a >= 15) return fg;
    uint32_t fr = (fg >> 11) & 0x1Fu, fgg = (fg >> 5) & 0x3Fu, fb = fg & 0x1Fu;
    uint32_t br = (bg >> 11) & 0x1Fu, bgg = (bg >> 5) & 0x3Fu, bb = bg & 0x1Fu;
    uint32_t r = (fr * a + br * (15u - a) + 7u) / 15u;
    uint32_t g = (fgg * a + bgg * (15u - a) + 7u) / 15u;
    uint32_t b = (fb * a + bb * (15u - a) + 7u) / 15u;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static void lm_draw_freq_digit(uint16_t x, uint16_t y, uint8_t d, uint16_t fg, uint16_t bg)
{
    if (d > 9u || x >= LM_W || y >= LM_H) return;
    if ((uint32_t)x + LM_FREQ_CW > LM_W || (uint32_t)y + 24u > LM_H) return;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, LM_FREQ_CW, y, 24);
    for (int r = 0; r < 24; r++) {
        for (int c = 0; c < LM_FREQ_CW; c++) {
            const uint8_t byte = lm_fm_font[d][r][c >> 1];
            const uint8_t a = (c & 1) ? (uint8_t)(byte & 0x0Fu) : (uint8_t)(byte >> 4);
            lm_rowbuf[c] = lm_blend565(fg, bg, a);
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, LM_FREQ_CW);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* v152: split line helper - one text row of the 16x24 font (HH_F_BIG) with a custom advance.
   The glyph ink stays inside columns 0..12 of the 16 px cell (digits: 2..12), so with advance
   13 the cells never touch; for very long frequencies (advance < 13) the cell is clipped to
   the advance so a glyph never overwrites the previous one. */
static void lm_row_text_big_adv(uint16_t* row, int rw, int x0, int jr, const char* s,
                                uint16_t fg, uint16_t bg, int adv)
{
    if (row == NULL || s == NULL || jr < 0 || jr >= 24 || adv < 6) return;
    const sFONT* cf = UiLcdHy28_Font(HH_F_BIG);
    if (cf == NULL || cf->table == NULL || cf->BitCount != 1) return;
    const uint8_t* ch = (const uint8_t*)cf->table;
    const int gw = (int)cf->Width;              /* 16 */
    const int draww = (adv < gw) ? adv : gw;
    for (int i = 0; s[i] != 0; i++) {
        const int gx = x0 + i * adv;
        if (gx >= rw) break;
        unsigned char sym = (unsigned char)s[i];
        if (sym < 0x20u || sym >= cf->maxCode) sym = ' ';
        const uint8_t* g = ch + (size_t)(sym - 0x20u) * (size_t)cf->Height * 2u;
        const uint32_t interim = ((uint32_t)g[jr * 2 + 1] << 8) | (uint32_t)g[jr * 2];
        for (int k = 0; k < draww; k++) {
            const int px = gx + k;
            if (px >= 0 && px < rw) row[px] = ((interim >> k) & 1u) ? fg : bg;
        }
    }
}

/* frequency area: big digits or the split line. Background cleared only when the layout
   changes (digit count / split); otherwise glyph cells are redrawn opaque in place = no
   flicker while tuning. Amber underline under the digit matching the tuning step. */
static void lm_draw_freq_area(void)
{
    const lm_cols_t* C = lm_cols_main();
    uint32_t f = hh_display_freq();
    const bool sp = is_splitmode();
    const bool tx = (ts.txrx_mode == TRX_MODE_TX);     /* v155: TX = frequency digits red, RX = white */
    /* v181: TX OFF (practice mode, TX DISABLE) = orange frequency digits, so the operator sees
       at a glance that the radio will not transmit (operator: "cand apas tx off frecventa sa
       aiba alta culoare decat alb. sa se stie ca is tx off") */
    const bool txdis = RadioManagement_IsTxDisabled();
    const uint8_t fstate = tx ? 1u : (txdis ? 2u : 0u);     /* 0 RX white, 1 TX red, 2 TX OFF orange */
    uint32_t txf = hh_split_tx_freq();
    uint32_t step = (uint32_t)df.tuning_step;
    char mode_s[12];
    lm_band_mode_text(mode_s, sizeof(mode_s));
    int ml = (int)strlen(mode_s);
    if (ml > 4) ml = 4;
    const uint16_t new_pill_w = (uint16_t)(ml * 8 + 12);
    const char* bname = lm_band_name();
    const int16_t rit = ts.rit_value;                  /* v167: RIT offset shown instead of the band name */
    char sig[72];
    snprintf(sig, sizeof(sig), "%d|%lu|%lu|%u|%lu|%u|%s|%u|%d", sp ? 1 : 0, (unsigned long)f, (unsigned long)txf,
             (unsigned)is_vfo_b(), (unsigned long)step, (unsigned)new_pill_w, sp ? "" : bname, (unsigned)fstate, (int)rit);
    if (strcmp(sig, lm.freq_sig) == 0) return;
    snprintf(lm.freq_sig, sizeof(lm.freq_sig), "%s", sig);
    const bool tx_changed = (fstate != lm.freq_tx_seen);
    lm.freq_tx_seen = fstate;
    const uint16_t freq_col = (fstate == 1u) ? C->red : ((fstate == 2u) ? C->orange : C->text);
    const int n = lm_freq_digits(f);
    const bool layout_changed = (sp != (lm.freq_sp_seen != 0)) ||
                                (!sp && (n != (int)lm.freq_n_seen || new_pill_w != lm.pill_w_seen));
    if (!sp) lm.pill_w_seen = new_pill_w;
    const uint8_t vfo = is_vfo_b() ? 1u : 0u;
    const bool vfo_changed = (vfo != lm.freq_vfo_seen);
    const bool rit_changed = (rit != lm.rit_seen);
    const bool band_changed = (strcmp(bname, lm.band_seen) != 0) || rit_changed;
    lm.rit_seen = rit;
    lm.freq_sp_seen = sp ? 1 : 0;
    lm.freq_n_seen = (uint8_t)n;
    lm.freq_vfo_seen = vfo;
    snprintf(lm.band_seen, sizeof(lm.band_seen), "%s", bname);

    hh_begin();
    if (layout_changed && !sp) {
        /* v152: the split branch below writes the whole 320 x 26 block as ONE bulk window
           (background included), so the pre-clear is only needed when leaving split */
        lm_fill(0, LM_FREQ_Y, LM_W, (uint16_t)(LM_STEP_LINE_Y + 2 - LM_FREQ_Y), C->bg);
    }
    if (!sp) {
        lm_freq_layout();
        char chars[12];
        for (int i = 0; i < (int)lm_freq_n; i++) {
            int k = (int)lm_freq_k[i];
            uint32_t p10 = 1;
            for (int j = 0; j < k; j++) p10 *= 10u;
            chars[i] = (char)('0' + (int)((f / p10) % 10u));
        }
        chars[lm_freq_n] = 0;
        /* left label column (rows 42..65): the VFO name on the first 12 px line and the band
           name ("20m") on the second line, both 8x12. v167: while RIT is active the second line
           shows the RIT offset instead ("RIT+60", up to 8 chars = 64 px; the column is cleared
           only up to the first frequency digit so the digits are never touched) */
        char blab[12];
        const uint16_t lbl_w = ((uint16_t)lm_freq_x[0] < 66u) ? (uint16_t)lm_freq_x[0] : 66u;
        if (rit != 0) {
            snprintf(blab, sizeof(blab), "RIT%+d", (int)rit * 20);
            if (strlen(blab) * 8u + 2u > (uint32_t)lbl_w) snprintf(blab, sizeof(blab), "R%+d", (int)rit * 20);
            if (strlen(blab) * 8u + 2u > (uint32_t)lbl_w && lbl_w > 2u) blab[(lbl_w - 2u) / 8u] = 0;
        } else {
            snprintf(blab, sizeof(blab), "%s", bname);
        }
        if ((vfo_changed || band_changed) && !layout_changed) {
            lm_fill(0, LM_FREQ_Y, lbl_w, 24, C->bg);   /* clear the VFO/band/RIT label column only */
            lm.mode_sig[0] = 0;                     /* pill layout may have been cleared by split before */
        }
        if (layout_changed || vfo_changed || band_changed) {
            lm_text(2, LM_FREQ_Y, vfo ? "VFO B" : "VFO A", C->label, C->bg, HH_F_SMALL);
            if (blab[0] != 0) lm_text(2, (uint16_t)(LM_FREQ_Y + 13), blab, (rit != 0) ? C->orange : C->value, C->bg, HH_F_SMALL);
            if (layout_changed && n < 10 && lm_mhz_x + 24 <= lm_pill_x) {
                lm_text(lm_mhz_x, 50, "MHz", C->label, C->bg, HH_F_SMALL);
            }
        }
        /* only the digits that actually changed are redrawn while tuning (no whole-block redraw);
           v155: a TX/RX change repaints all digits in the new colour (red while transmitting) */
        for (int i = 0; i < (int)lm_freq_n; i++) {
            if (!layout_changed && !tx_changed && chars[i] == lm.freq_chars[i]) continue;
            int k = (int)lm_freq_k[i];
            uint16_t x = lm_freq_x[i];
            lm_draw_freq_digit(x, LM_FREQ_Y, (uint8_t)(chars[i] - '0'), freq_col, C->bg);
            if (layout_changed && k > 0 && (k % 3) == 0) {
                lm_fill((uint16_t)(x + LM_FREQ_CW + 4), (uint16_t)(LM_FREQ_Y + 20), 2, 2, C->label);
            }
        }
        memcpy(lm.freq_chars, chars, (size_t)lm_freq_n + 1);
        /* dynamic tune marker: amber line under the digit matching the tuning step
           (only the old / new 16 px segments are touched, never the whole line) */
        uint16_t ux = 0xFFFF;
        if (lm_freq_n > 0) {
            int sk = hh_step_digit_pow();
            if (sk > (int)lm_freq_k[0]) sk = (int)lm_freq_k[0];
            for (int i = 0; i < (int)lm_freq_n; i++) {
                if ((int)lm_freq_k[i] == sk) { ux = lm_freq_x[i]; break; }
            }
        }
        if (layout_changed) {
            if (ux != 0xFFFF) lm_fill(ux, LM_STEP_LINE_Y, LM_FREQ_CW, 2, C->value);
        } else if (ux != lm.underline_x) {
            if (lm.underline_x != 0xFFFF) lm_fill(lm.underline_x, LM_STEP_LINE_Y, LM_FREQ_CW, 2, C->bg);
            if (ux != 0xFFFF) lm_fill(ux, LM_STEP_LINE_Y, LM_FREQ_CW, 2, C->value);
        }
        lm.underline_x = ux;
    } else {
        /* v152: split on ONE line: RX A 14060.250   TX B 14061.000 (RX B / TX A after swapping),
           in the 16x24 font with a tightened advance + the 8x12 labels. The whole 320 x 26
           frequency block (background + labels + both frequencies) is composed in lm_rowbuf
           and written as ONE bulk window, so tuning or swapping VFO redraws it in place with
           no clear-then-draw flicker. Tap the left half (RX) = band chooser, right half (TX)
           = swap VFO. */
        char b1[16], b2[16], l1[8], l2[8];
        snprintf(b1, sizeof(b1), "%lu.%03lu", (unsigned long)(f / 1000u), (unsigned long)(f % 1000u));
        snprintf(b2, sizeof(b2), "%lu.%03lu", (unsigned long)(txf / 1000u), (unsigned long)(txf % 1000u));
        snprintf(l1, sizeof(l1), "RX %c", is_vfo_b() ? 'B' : 'A');
        snprintf(l2, sizeof(l2), "TX %c", is_vfo_b() ? 'A' : 'B');
        const int nl1 = (int)strlen(b1), nl2 = (int)strlen(b2);
        int maxlen = (nl1 > nl2) ? nl1 : nl2;
        if (maxlen < 4) maxlen = 4;
        /* 9-char frequencies (all HF/6m: 14060.250) use advance 13; longer ones (e.g. 2m
           via transverter) squeeze the advance so both still fit in the 320 px row */
        int adv = 13;
        if (maxlen > 9) {
            const int avail = LM_W - 2 * LM_SPLIT_MARGIN - 2 * (LM_SPLIT_LBL_W + LM_SPLIT_LBL_GAP) - 2 * 13;
            adv = avail / (2 * (maxlen - 1));
            if (adv < 8) adv = 8;
            if (adv > 13) adv = 13;
        }
        const int w2 = (nl2 - 1) * adv + 13;
        const int xl_lab = LM_SPLIT_MARGIN;
        const int xl_frq = xl_lab + LM_SPLIT_LBL_GAP + LM_SPLIT_LBL_W;
        const int xr_lab = LM_W - LM_SPLIT_MARGIN - (LM_SPLIT_LBL_GAP + LM_SPLIT_LBL_W + w2);
        const int xr_frq = xr_lab + LM_SPLIT_LBL_GAP + LM_SPLIT_LBL_W;
        const uint16_t y0 = LM_FREQ_Y;
        const uint16_t bh = (uint16_t)(LM_STEP_LINE_Y + 2 - LM_FREQ_Y);     /* 26 rows */
        const int ly = ((int)bh - 12) / 2 - 2;                              /* 5: 8x12 labels, ink centred on the digit ink */
        UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, y0, bh);
        for (int j = 0; j < (int)bh; j++) {
            uint16_t* row = lm_rowbuf;
            for (int k = 0; k < LM_W; k++) row[k] = C->bg;
            if (j < 24) {
                /* 16x24 frequencies on rows 0..23 (same height/position as the normal digits);
                   v155: while transmitting the TX frequency (right block) turns red, the RX one
                   and both in RX stay white */
                lm_row_text_big_adv(row, LM_W, xl_frq, j, b1, C->text, C->bg, adv);
                lm_row_text_big_adv(row, LM_W, xr_frq, j, b2,
                                    (fstate == 1u) ? C->red : ((fstate == 2u) ? C->orange : C->text), C->bg, adv);
            }
            const int lj = j - ly;
            if (lj >= 0 && lj < 12) {
                lm_row_text_font(row, LM_W, xl_lab, 0, lj, l1, C->value, C->bg, HH_F_SMALL);
                lm_row_text_font(row, LM_W, xr_lab, 0, lj, l2, C->cyan, C->bg, HH_F_SMALL);
            }
            UiLcdHy28_BulkPixel_PutBuffer(row, LM_W);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        lm.underline_x = 0xFFFF;
        lm.freq_chars[0] = 0;
    }
    hh_end();
    if (!sp) {
        if (layout_changed) lm.mode_sig[0] = 0;
        lm_draw_mode_pill();
    }
}

/* ------------------------------------------------------ spectrum & waterfall */

typedef struct {
    bool     scope_on;
    bool     wf_on;
    uint16_t scope_y, scope_h;
    uint16_t ruler_y;
    uint16_t wfall_y, wfall_h;
} lm_specgeom_t;

static void lm_spec_geom(lm_specgeom_t* g)
{
    const bool sc = is_scopemode() != 0;
    const bool wf = is_waterfallmode() != 0;
    const uint16_t sy = lm_spec_y();
    const uint16_t bottom = lm_spec_bottom();
    const uint16_t big_h = (uint16_t)(bottom - sy - LM_RULER_H);
    g->scope_on = sc;
    g->wf_on = wf;
    if (sc && wf) {
        const uint16_t sh = lm_scope_dual_h();
        g->scope_y = sy;
        g->scope_h = sh;
        g->ruler_y = (uint16_t)(sy + sh);
        g->wfall_y = (uint16_t)(g->ruler_y + LM_RULER_H);
        g->wfall_h = (uint16_t)(bottom - g->wfall_y);
    } else if (sc) {
        g->scope_y = sy;
        g->scope_h = big_h;
        g->ruler_y = (uint16_t)(sy + big_h);
        g->wfall_y = 0;
        g->wfall_h = 0;
    } else {
        g->scope_y = 0;
        g->scope_h = 0;
        g->wfall_y = sy;
        g->wfall_h = big_h;
        g->ruler_y = (uint16_t)(sy + big_h);
    }
}

static bool lm_decoder_active(void)
{
    return (ts.dmod_mode == DEMOD_CW && ts.cw_decoder_enable) || (ts.dmod_mode == DEMOD_DIGI);
}

/* ---- CW DECODE panel (v131, reference photo 2): in CW with the decoder enabled the waterfall
   area (or the bottom of the scope when no waterfall is shown) is replaced by a "CW DECODE"
   window: title, RX chip, SPEED: NN WPM + level bar, and the decoded text on two big lines.
   A tap on the panel collapses it to the old thin overlay strip; a tap on the strip expands it
   again. DEMOD_DIGI keeps the thin strip as before. */
#define LM_CWDEC_H          54
static uint8_t lm_cwdec_collapsed;

static bool lm_cwdec_panel_on(void)
{
    return (ts.dmod_mode == DEMOD_CW) && (ts.cw_decoder_enable != 0) && !lm_cwdec_collapsed && !UiHandheld_3DModeActive();
}

/* decoder state for change detection: 0 off, 1 thin strip, 2 CW DECODE panel */
static uint8_t lm_dec_state(void)
{
    if (!lm_decoder_active()) return 0;
    return lm_cwdec_panel_on() ? 2 : 1;
}

/* thin decoder strip active (everything except the CW panel) */
static bool lm_dec_strip_on(void)
{
    return lm_decoder_active() && !lm_cwdec_panel_on();
}

/* area taken by the CW DECODE panel: the waterfall box, or the bottom LM_CWDEC_H rows of the
   scope-only view (the ruler stays below the scope) */
static void lm_cwdec_rect(const lm_specgeom_t* g, uint16_t* y, uint16_t* h)
{
    if (g->wf_on) {
        *y = g->wfall_y;
        *h = g->wfall_h;
    } else {
        *y = (uint16_t)(g->scope_y + g->scope_h - LM_CWDEC_H);
        *h = LM_CWDEC_H;
    }
}

/* last up to n-1 characters of the decoder text (thread safe snapshot, like lm_decoder_text) */
static void lm_cwdec_tail(char* out, size_t n, uint32_t* gen)
{
    out[0] = 0;
    if (gen != NULL) *gen = 0;
    const char* txt = UiDriver_TextMsgGet();
    if (txt == NULL) return;
    char snap[MSG_BUFFER_SIZE];
    size_t i;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (i = 0; i < sizeof(snap) - 1; i++) {
        char c = txt[i];
        if (c == 0) break;
        snap[i] = c;
    }
    snap[i] = 0;
    if (gen != NULL) *gen = UiDriver_TextMsgGetGen();
    __set_PRIMASK(primask);
    const int len = (int)strlen(snap);
    const int maxc = (int)n - 1;
    const char* st = (len > maxc) ? (snap + (len - maxc)) : snap;
    snprintf(out, n, "%s", st);
}

/* signature of the panel content (text, speed, level bar, RX): drives the redraw */
static void lm_cwdec_sig(char* sig, size_t n)
{
    char t[80];
    uint32_t gen = 0;
    lm_cwdec_tail(t, sizeof(t), &gen);
    int lit;
    if (ts.txrx_mode == TRX_MODE_TX) lit = 10;
    else lit = ((int)lm_sm_pos(sm.s_count) * 10 + 500) / 1000;
    if (lit < 0) lit = 0;
    if (lit > 10) lit = 10;
    snprintf(sig, n, "%u|%u|%d|%s", (unsigned)cw_decoder_config.speed, (unsigned)lit, (ts.txrx_mode == TRX_MODE_TX) ? 1 : 0, t);
}

/* v145/v146: the decoded text is ONE line (operator: "decodarea sa fie pe o linis astfel putem
   mari fontul un pic"). v146: the 16x24 font was a bit too big ("cred ca ii un pic prea mare
   fontul la cw") -> the 12x12 font: 24 characters x 12 px = 288 px in the dark inset box
   (300 px inner width, 38 px high), still clearly bigger/wider than the old 8x12 cells.
   A short text is left aligned and padded with spaces (opaque cells, so a redraw overwrites
   the old line completely); longer text shows the last 24 characters (newest at the right). */
#define LM_CWDEC_CH 24
#define LM_CWDEC_CHW 12                                 /* advance of the 12x12 font */
#define LM_CWDEC_TX ((uint16_t)((LM_W - LM_CWDEC_CH * LM_CWDEC_CHW) / 2))   /* 16: centred 288 px line */
static void lm_cwdec_line(char* out)
{
    char t[80];
    lm_cwdec_tail(t, sizeof(t), NULL);
    const int len = (int)strlen(t);
    const int w = LM_CWDEC_CH;
    if (len > w) snprintf(out, w + 1, "%s", t + (len - w));
    else snprintf(out, w + 1, "%-*s", w, t);
}

/* v141: remembered state of the CW DECODE panel so the periodic refresh repaints ONLY the
   parts that changed (bar segments, speed number, decoded text lines). The old code wiped the
   whole panel area and redrew the complete card on every level-bar / text change, which
   flickered the panel while the decoder was running. */
static struct {
    uint8_t  valid;
    uint16_t y0;
    uint8_t  speed;
    uint8_t  lit;            /* 0..10 level-bar segments */
    uint16_t spd_x;          /* x where the speed number started when last drawn */
    uint16_t tx_y;           /* v174: row of the decoded text line (the panel fills the waterfall box) */
    uint32_t lh;             /* v145/v146: FNV hash of the decoded text line (was 80 B of strings
                                saved for the stack headroom; the overflow at v144 hit tcount under _ebss) */
} lm_cwdec_drawn;

static uint32_t lm_cwdec_hash(const char* s)
{
    uint32_t h = 2166136261u;
    while (s != NULL && *s) { h ^= (uint8_t)*s++; h *= 16777619u; }
    return h;
}

/* v146: speed text of the CW DECODE panel; cw_decoder_config.speed is 0 while the decoder has
   not synchronized to a signal yet ("0 indicates no signal condition" in cw_decoder.c) - show
   "--WPM" then instead of a confusing "0WPM" (the classic display does the same: " --") */
static void lm_cwdec_speed_txt(char* out, size_t n)
{
    if (cw_decoder_config.speed == 0) snprintf(out, n, "--WPM");
    else snprintf(out, n, "%uWPM", (unsigned)cw_decoder_config.speed);
}

static int lm_cwdec_level(void)
{
    int lit;
    if (ts.txrx_mode == TRX_MODE_TX) lit = 10;
    else lit = ((int)lm_sm_pos(sm.s_count) * 10 + 500) / 1000;
    if (lit < 0) lit = 0;
    if (lit > 10) lit = 10;
    return lit;
}

static void lm_draw_cwdec_panel(uint16_t y0, uint16_t h0)
{
    const lm_cols_t* C = lm_cols_main();
    const uint16_t x = 6, w = LM_W - 12;
    /* v174: the card fills the whole waterfall box (the taller waterfall of v174 would leave a
       dark band under a fixed 54 px card in CW with the decoder on) */
    const uint16_t ph = (h0 >= LM_CWDEC_H) ? h0 : LM_CWDEC_H;
    const int lit = lm_cwdec_level();
    /* whole area first (covers the old waterfall / scope rows of that region) */
    hh_begin();
    lm_fill(0, y0, LM_W, h0, C->bg);
    hh_end();
    lm_round_panel(x, y0, w, ph, 7, C->cardbrd, C->card, C->bg);
    /* v139: ONE header line - "CW DECODE" (left, amber), the light RX chip, the level bar and
       "SPEED: NN WPM" (right-aligned in front of the bar). The old centred title row and the
       separate info row are merged; the freed height goes to the decoded text box. */
    lm_text((uint16_t)(x + 8), (uint16_t)(y0 + 1), "CW DECODE", C->value, C->card, HH_F_SMALL);
    lm_round_panel((uint16_t)(x + 82), (uint16_t)(y0 + 2), 26, 11, 2, C->text, C->text, C->card);
    lm_text_c((uint16_t)(x + 82), (uint16_t)(y0 + 3), 26, "RX", C->bg, C->text, HH_F_TINY);
    uint16_t sx;
    {
        char num[10];
        lm_cwdec_speed_txt(num, sizeof(num));
        const uint16_t bw = 88;                       /* 10 cells x 7 + 9 gaps x 2 */
        const uint16_t bx = (uint16_t)(x + w - 8 - bw);
        const uint16_t nw = (uint16_t)lm_text_w(num, HH_F_SMALL);
        const uint16_t lw = 7 * 8;                    /* "SPEED: " */
        sx = (uint16_t)(bx - 6 - lw - nw);
        lm_text(sx, (uint16_t)(y0 + 1), "SPEED: ", C->cyan, C->card, HH_F_SMALL);
        lm_text((uint16_t)(sx + lw), (uint16_t)(y0 + 1), num, C->value, C->card, HH_F_SMALL);
        for (int i = 0; i < 10; i++) {
            lm_fill((uint16_t)(bx + i * 9), (uint16_t)(y0 + 3), 7, 8, (i < lit) ? C->green : C->sep);
        }
    }
    /* decoded text: dark inset box (like the photo) with ONE line in the 12x12 font
       (v146; rows y0+15..y0+52, the 12 px line centred at y0+28; v174: the box and the line
       follow the card height ph = the waterfall box: box ph-16 tall, line centred in it) */
    const uint16_t box_h = (uint16_t)(ph - 16u);
    const uint16_t tx_y = (uint16_t)(y0 + 15u + (box_h - 12u) / 2u);
    {
        char line[40];
        lm_cwdec_line(line);
        lm_round_panel((uint16_t)(x + 4), (uint16_t)(y0 + 15), (uint16_t)(w - 8), box_h, 4, C->sep, C->specbg, C->card);
        lm_text_bold12(LM_CWDEC_TX, tx_y, line, C->value, C->specbg);   /* v148: amber/orange bold like the RTTY terminal */
        lm_cwdec_drawn.lh = lm_cwdec_hash(line);
    }
    lm_cwdec_drawn.tx_y = tx_y;
    lm_cwdec_drawn.valid = 1;
    lm_cwdec_drawn.y0 = y0;
    lm_cwdec_drawn.speed = (uint8_t)cw_decoder_config.speed;
    lm_cwdec_drawn.lit = (uint8_t)lit;
    lm_cwdec_drawn.spd_x = sx;
}

/* v141: partial repaint of the CW DECODE panel: only the changed pieces are written (each as
   its own single bulk window, opaque), never a fill of the whole panel area - so the panel
   does not flicker while the decoder updates the text and the level bar */
static void lm_cwdec_refresh(uint16_t y0, uint16_t h0)
{
    if (!lm_cwdec_drawn.valid || lm_cwdec_drawn.y0 != y0) {
        lm_draw_cwdec_panel(y0, h0);
        return;
    }
    const lm_cols_t* C = lm_cols_main();
    const uint16_t x = 6, w = LM_W - 12;
    const uint16_t bw = 88;                           /* 10 cells x 7 + 9 gaps x 2 */
    const uint16_t bx = (uint16_t)(x + w - 8 - bw);
    const int lit = lm_cwdec_level();
    /* level bar: only the segments whose state changed */
    if ((uint8_t)lit != lm_cwdec_drawn.lit) {
        const int old = lm_cwdec_drawn.lit;
        for (int i = 0; i < 10; i++) {
            const bool was = (i < old), now = (i < lit);
            if (was != now) lm_fill((uint16_t)(bx + i * 9), (uint16_t)(y0 + 3), 7, 8, now ? C->green : C->sep);
        }
        lm_cwdec_drawn.lit = (uint8_t)lit;
    }
    /* speed: clear the old "SPEED: NN WPM" block with the card colour, redraw label + number */
    if ((uint8_t)cw_decoder_config.speed != lm_cwdec_drawn.speed) {
        char num[10];
        lm_cwdec_speed_txt(num, sizeof(num));
        const uint16_t nw = (uint16_t)lm_text_w(num, HH_F_SMALL);
        const uint16_t lw = 7 * 8;                    /* "SPEED: " */
        const uint16_t sx = (uint16_t)(bx - 6 - lw - nw);
        const uint16_t fx = (sx < lm_cwdec_drawn.spd_x) ? sx : lm_cwdec_drawn.spd_x;
        lm_fill(fx, (uint16_t)(y0 + 1), (uint16_t)((bx - 6) - fx), 12, C->card);
        lm_text(sx, (uint16_t)(y0 + 1), "SPEED: ", C->cyan, C->card, HH_F_SMALL);
        lm_text((uint16_t)(sx + lw), (uint16_t)(y0 + 1), num, C->value, C->card, HH_F_SMALL);
        lm_cwdec_drawn.speed = (uint8_t)cw_decoder_config.speed;
        lm_cwdec_drawn.spd_x = sx;
    }
    /* decoded text: overwrite the opaque 24-char 12x12 line only when it changed */
    {
        char line[40];
        lm_cwdec_line(line);
        const uint32_t hl = lm_cwdec_hash(line);
        if (hl != lm_cwdec_drawn.lh) {
            lm_text_bold12(LM_CWDEC_TX, lm_cwdec_drawn.tx_y, line, C->value, C->specbg);
            lm_cwdec_drawn.lh = hl;
        }
    }
}

static uint16_t lm_decoder_y(const lm_specgeom_t* g)
{
    if (g->wf_on) return (uint16_t)(g->wfall_y + g->wfall_h - LM_DEC_H);
    return (uint16_t)(g->scope_y + g->scope_h - LM_DEC_H);
}

/* 2D waterfall with the decoder line active: the waterfall keeps its FULL height and the CW
   decoder / RIGI text is overlaid transparently on its bottom LM_DEC_H rows (same position the
   old black strip had). Scope-only view, disabled waterfall and the 3D waterfall keep the
   black strip below the display instead. */
static bool lm_dec_overlay_mode(const lm_specgeom_t* g)
{
    return lm_dec_strip_on() && g->wf_on && g->wfall_h >= LM_DEC_H &&
           ts.waterfall.speed != 0 && !UiHandheld_3DModeActive();
}

static bool lm_decoder_field(char* field, size_t nf);
static void lm_dec_prepare_masks(const char* field);
static void lm_dec_overlay_row(uint16_t* row, int rw, int strip_row, uint16_t fg, uint16_t outline);

/* Tuning line fixed in the middle (same rule as the handheld screen, 320 wide): the spectrum
   views are centred on sd.marker_pos[0]. Returns the engine columns to shift. */
static float32_t lm_center_shift(void)
{
    if (!UiModern_IsActive()) return 0.0f;
    if (sd.marker_num != 1 || sd.hz_per_pixel <= 0.0f) return 0.0f;
    const float32_t c0 = (float32_t)LM_W / 2.0f - 0.5f;
    const float32_t d = sd.marker_pos[0] - c0;
    if (d > 48.0f || d < -48.0f) return 0.0f;
    return d;
}

/* screen columns of a marker at engine coordinate mx, shifted by the same integer cs as the
   spectrum data: a line that falls between two pixel centres covers both pixels, otherwise the
   nearest one - so the drawn marker lies exactly on the frequency of the data columns */
static void lm_mark_cols(float32_t mx, int* a, int* b)
{
    int i = (int)floorf(mx);
    const float32_t f = mx - (float32_t)i;
    if (f >= 0.75f) { i++; *a = i; *b = i; }
    else if (f > 0.25f) { *a = i; *b = i + 1; }
    else { *a = i; *b = i; }
}

/* v153: Scope Light - the classic Display > Scope Light setting (FLAGS1_SCOPE_LIGHT_ENABLE, the
   flag toggled by the old menu entry) is honoured by the modern main screen too: the scope
   trace is drawn as a thin line through the sample points (no filled bars / gradient body),
   like the classic light scope, and the title band reads "SPECTRUM SCOPE LIGHT". */
static bool lm_scope_light(void)
{
    return (ts.flags1 & FLAGS1_SCOPE_LIGHT_ENABLE) != 0;
}

static uint32_t lm_scope_sig(void)
{
    uint32_t s = 0x7654321u;
    for (uint16_t i = 0; i < LM_W; i++) s = (s * 33u) ^ (uint32_t)sd.Old_PosData[i];
    s = (s * 33u) ^ ((uint32_t)(is_scopemode() ? 1u : 0u) << 1) ^ ((uint32_t)(is_waterfallmode() ? 1u : 0u) << 2);
    s = (s * 33u) ^ ((uint32_t)sd.magnify << 3);
    s = (s * 33u) ^ ((uint32_t)sd.scope_size << 8) ^ ((uint32_t)sd.scope_ystart << 16);
    s = (s * 33u) ^ ((uint32_t)(lm_decoder_active() ? 1u : 0u) << 20) ^ ((uint32_t)ts.scope_speed << 21);
    s = (s * 33u) ^ ((uint32_t)(lm_scope_light() ? 1u : 0u) << 22);   /* v153: Scope Light on/off */
    uint16_t nmk = sd.marker_num;
    if (nmk > SPECTRUM_MAX_MARKER) nmk = SPECTRUM_MAX_MARKER;
    s = (s * 33u) ^ (uint32_t)nmk;
    for (uint16_t i = 0; i < nmk; i++) s = (s * 33u) ^ (uint32_t)(uint16_t)(int16_t)(sd.marker_pos[i] * 4.0f);
    float32_t fw = 0.0f, left = 0.0f;
    UiSpectrum_CalculateDisplayFilterBW(&fw, &left);
    s = (s * 29u) ^ (uint32_t)(int16_t)left ^ ((uint32_t)(int16_t)(left + fw) << 16);
    return s;
}

/* modern scope (reference photo): dark navy background, subtle grid, tinted passband box,
   blue filled trace (glow: darker body, bright top edge, tall peaks near white), orange centre
   line on top, -/+span labels and "0" at the top. Data: sd.Old_PosData[] (320 columns). */
/* overlay one 8x8 1-bit text line onto a row buffer (opaque cells, advance 7 like the LCD
   driver) - used to bake scope span labels into the bulk frame so they never flicker */
static void lm_rowbuf_text(uint16_t* row, int x0, int j, const char* s, uint16_t fg, uint16_t bg, const sFONT* cf)
{
    if (row == NULL || s == NULL || cf == NULL || cf->table == NULL || cf->BitCount != 1) return;
    if (cf->Width > 8 || j < 0 || j >= (int)cf->Height) return;
    const uint8_t* ch = (const uint8_t*)cf->table;
    const int adv = (cf->Width == 8 && cf->Height == 8) ? 7 : (int)cf->Width;
    for (int i = 0; s[i] != 0; i++) {
        unsigned char sym = (unsigned char)s[i];
        if (sym < 0x20U || sym >= (unsigned)cf->maxCode) sym = ' ';
        const uint8_t bits = ch[(uint32_t)(sym - 32U) * (uint32_t)cf->Height + (uint32_t)j];
        const int gx = x0 + i * adv;
        for (int c = 0; c < (int)cf->Width; c++) {
            const int x = gx + c;
            if (x >= 0 && x < LM_W) row[x] = ((bits >> (7 - c)) & 1U) ? fg : bg;
        }
    }
}

/* ---------------------------------------- modern scope / waterfall colour palettes
   22.12, the operator about the relative waterfall scaling of v121-v123 ("ii enervant ca
   palpaie culoarea in functie de semnal. cred ca ii mai bine sa ramanem la o culoare de
   waterfall si doar la scope sa avem mai multe optiuni de culori") + the FT-710 photo:
     waterfall  = ONE fixed ramp for the whole modern screen: the weak-signal DX ramp of 20.12
                  (lm_pal_wf_weak, bright already at the low levels; the one the operator
                  called "superb" on 20.12/21.12), applied ABSOLUTELY to the waterfall levels.
                  No per-frame relative scaling and no LUT: the colours never move with the
                  signal. (The v127 recalibration and the v128 SDR-colour ramp were reverted
                  on 22.12: "nu ti-am cerut sa modifici wf ... ii urat ca noaptea".)
                  Noise cleaning is the Wfall Noise menu setting (engine, ui_spectrum.c).
                  ts.modern_wf_pal / the old BLUE..ICE tiles are legacy (kept in the config
                  storage only so existing EEPROMs keep their layout).
     scope      = selectable colour (ts.modern_scope_col): GREEN, BLUE, RED, YELLOW, MAGENTA,
                  WHITE, CYAN, ORANGE, LIME, PINK, RAINBOW + v150: TEAL, VIOLET, GOLD, MINT,
                  FIRE, ICE. Since v170 EVERY colour except RAINBOW is a weak-signal gradient
                  trace: lo -> mid -> highm by height and a white cap at the top of the trace,
                  the look LIME / FIRE / ICE (green / red / blue) had since v150 and the
                  operator asked for the rest of the colours too ("te rog fa si restul
                  culorilor cum este albastru si rosu, verde (au albul acela sus)"); RAINBOW
                  follows the rainbow ramp by height, like the app's rainbow scope.
                  v150: the COLOURS page also selects the scope GRID colour (ts.modern_grid_col)
                  and the centre / marker LINE colour (ts.modern_line_col) from the shared
                  lm_misc_rgb swatch list (0 = AUTO, 1..10 = swatch). The grid is dimmed to
                  the AUTO strength (blend 76/256 with the background); the line (scope
                  centre/TX markers and the waterfall marker line) uses the colour as is. */
#define LM_SCOPECOL_COUNT 17

typedef struct {
    uint16_t bg, grid, passbg, passedge, mark, bodybase;
    uint16_t lo, mid, highm, hi;                /* weak-signal trace ramp (LIME) */
    uint16_t key;                               /* the scope colour itself (flat trace, like the app) */
    uint8_t  body_k;                            /* weak-signal body fill blend 0..255 (0 = 120) */
    uint8_t  trace2;                            /* 1 = second trace pixel is brightened too (gradient traces) */
    uint8_t  rainbow;                           /* 1 = trace + fill follow the rainbow ramp by height */
    uint8_t  weak;                              /* 1 = weak-signal gradient trace (every colour but RAINBOW since v170) */
    uint8_t  light_key;                         /* Scope Light line colour: 1 = the key colour (the 13 gradients added in v170), 0 = the top colour (LIME / FIRE / ICE / RAINBOW, unchanged since v154) */
    uint16_t wf[NUMBER_WATERFALL_COLOURS + 1];  /* 0..63 data colours, 64 = marker line colour */
} lm_pal_t;

static lm_pal_t lm_pal;
static uint32_t lm_pal_sig;
static bool     lm_pal_valid;

static const char* const lm_scopecol_name[LM_SCOPECOL_COUNT] = {
    "GREEN", "BLUE", "RED", "YELLOW", "MAGENTA", "WHITE", "CYAN", "ORANGE", "LIME", "PINK", "RAINBOW",
    "TEAL", "VIOLET", "GOLD", "MINT", "FIRE", "ICE"
};
#define LM_SCOPE_RAINBOW 10
#define LM_SCOPE_LIME    8
#define LM_SCOPE_FIRE    15
#define LM_SCOPE_ICE     16

/* v141: the waterfall ramp is no longer fixed: the modern waterfall follows the classic
   Display > Wfall Colours scheme (ts.waterfall.color_scheme), which can be changed from the
   new tile menu as well. The weak-signal DX ramp the modern screen used up to v140 is still
   available as the "Weak DX" scheme (waterfall_weak_dx[] in waterfall_colours.h, exact copy
   of the old lm_pal_wf_weak() table); UiSpectrum_WaterfallPalette() returns the table of the
   selected scheme (shared with the classic waterfall). */

/* the app's rainbow (RH_RAINBOW): indigo floor -> blue -> cyan -> green -> yellow -> red -> white */
static const uint8_t lm_rb_stops[13][3] = {
    {10, 4, 45}, {36, 18, 120}, {0, 72, 230}, {0, 170, 255}, {0, 240, 230}, {40, 245, 130},
    {190, 255, 70}, {255, 225, 50}, {255, 150, 20}, {255, 55, 55}, {255, 80, 200},
    {220, 150, 255}, {255, 255, 255}
};

/* the app's scope colours (RH_SCOPE_COLORS) + v150 additions; index 8 = LIME, 10 = RAINBOW,
   15/16 = FIRE/ICE. Since v170 every non-rainbow colour takes its trace + chip gradient from
   lm_grad_presets; this table only names the representative RGB of each chip (KEY colour)
   and is the fallback key for the (unreachable) non-gradient branch */
static const uint8_t lm_scope_rgb[LM_SCOPECOL_COUNT][3] = {
    {70, 220, 110}, {120, 190, 255}, {255, 110, 110}, {255, 220, 90}, {235, 120, 255},
    {234, 244, 255}, {90, 230, 255}, {255, 170, 60}, {190, 255, 80}, {255, 140, 200},
    {150, 180, 255},
    {0, 215, 190}, {170, 120, 255}, {255, 195, 30}, {110, 255, 190}, {255, 110, 20}, {0, 170, 255}
};

/* v150: weak-signal gradient traces (LIME = the 20.12 look, FIRE, ICE): lo -> mid -> highm -> hi
   by height (same formula as the old LIME branch of lm_scope_trace_col).
   v170: the remaining flat colours got the same gradient ("te rog fa si restul culorilor cum
   este albastru si rosu, verde (au albul acela sus)" - the three gradient presets are ICE =
   blue, FIRE = red, LIME = green, each rising lo -> mid -> highm and ending in a white cap at
   the top of the trace). The table is indexed by the scope colour index; slot 10 (RAINBOW) is
   unused (its ramp is lm_rb_stops). LIME / FIRE / ICE entries are unchanged. */
typedef struct {
    uint16_t key, lo, mid, highm, hi, bodybase;
    uint8_t  body_k;
} lm_grad_t;
static const lm_grad_t lm_grad_presets[LM_SCOPECOL_COUNT] = {
    /* 0 GREEN   */ { HH_RGB565(70, 220, 110), HH_RGB565(0, 120, 62), HH_RGB565(70, 220, 110),
                     HH_RGB565(165, 245, 150), HH_RGB565(238, 255, 238), HH_RGB565(0, 10, 4), 150 },
    /* 1 BLUE    */ { HH_RGB565(120, 190, 255), HH_RGB565(10, 80, 190), HH_RGB565(95, 170, 255),
                     HH_RGB565(175, 218, 255), HH_RGB565(240, 248, 255), HH_RGB565(0, 6, 20), 150 },
    /* 2 RED     */ { HH_RGB565(255, 110, 110), HH_RGB565(165, 20, 24), HH_RGB565(255, 90, 84),
                     HH_RGB565(255, 172, 150), HH_RGB565(255, 244, 236), HH_RGB565(18, 2, 2), 150 },
    /* 3 YELLOW  */ { HH_RGB565(255, 220, 90), HH_RGB565(188, 118, 0), HH_RGB565(255, 205, 40),
                     HH_RGB565(255, 236, 130), HH_RGB565(255, 255, 236), HH_RGB565(16, 12, 0), 150 },
    /* 4 MAGENTA */ { HH_RGB565(235, 120, 255), HH_RGB565(150, 20, 200), HH_RGB565(225, 90, 255),
                     HH_RGB565(245, 172, 255), HH_RGB565(255, 240, 255), HH_RGB565(14, 0, 18), 150 },
    /* 5 WHITE   */ { HH_RGB565(234, 244, 255), HH_RGB565(105, 125, 160), HH_RGB565(190, 208, 235),
                     HH_RGB565(236, 244, 255), HH_RGB565(255, 255, 255), HH_RGB565(6, 8, 12), 150 },
    /* 6 CYAN    */ { HH_RGB565(90, 230, 255), HH_RGB565(0, 110, 170), HH_RGB565(60, 215, 255),
                     HH_RGB565(160, 240, 255), HH_RGB565(240, 255, 255), HH_RGB565(0, 8, 14), 150 },
    /* 7 ORANGE  */ { HH_RGB565(255, 170, 60), HH_RGB565(190, 70, 0), HH_RGB565(255, 150, 40),
                     HH_RGB565(255, 205, 110), HH_RGB565(255, 248, 232), HH_RGB565(18, 8, 0), 150 },
    /* 8 LIME    */ { HH_RGB565(190, 255, 80), HH_RGB565(0, 196, 96), HH_RGB565(128, 246, 72),
                     HH_RGB565(255, 226, 40), HH_RGB565(255, 255, 255), HH_RGB565(0, 12, 8), 150 },
    /* 9 PINK    */ { HH_RGB565(255, 140, 200), HH_RGB565(190, 40, 110), HH_RGB565(255, 120, 190),
                     HH_RGB565(255, 186, 225), HH_RGB565(255, 242, 250), HH_RGB565(16, 2, 10), 150 },
    /* 10 RAINBOW - unused (lm_rb_stops ramp) */ { 0, 0, 0, 0, 0, 0, 0 },
    /* 11 TEAL    */ { HH_RGB565(0, 215, 190), HH_RGB565(0, 112, 112), HH_RGB565(0, 205, 180),
                     HH_RGB565(112, 240, 222), HH_RGB565(238, 255, 250), HH_RGB565(0, 10, 10), 150 },
    /* 12 VIOLET  */ { HH_RGB565(170, 120, 255), HH_RGB565(70, 30, 170), HH_RGB565(150, 90, 255),
                     HH_RGB565(205, 170, 255), HH_RGB565(245, 240, 255), HH_RGB565(8, 4, 18), 150 },
    /* 13 GOLD    */ { HH_RGB565(255, 195, 30), HH_RGB565(170, 100, 0), HH_RGB565(255, 185, 20),
                     HH_RGB565(255, 225, 120), HH_RGB565(255, 252, 232), HH_RGB565(16, 10, 0), 150 },
    /* 14 MINT    */ { HH_RGB565(110, 255, 190), HH_RGB565(0, 140, 110), HH_RGB565(90, 245, 180),
                     HH_RGB565(180, 255, 220), HH_RGB565(240, 255, 248), HH_RGB565(0, 10, 8), 150 },
    /* 15 FIRE    */ { HH_RGB565(255, 150, 30), HH_RGB565(190, 36, 10), HH_RGB565(255, 100, 20),
                     HH_RGB565(255, 196, 36), HH_RGB565(255, 250, 230), HH_RGB565(18, 4, 0), 150 },
    /* 16 ICE     */ { HH_RGB565(90, 210, 255), HH_RGB565(0, 80, 190), HH_RGB565(0, 170, 255),
                     HH_RGB565(150, 225, 255), HH_RGB565(255, 255, 255), HH_RGB565(0, 6, 20), 150 }
};

/* gradient preset of a scope colour index: v170 every colour except RAINBOW is a weak-signal
   gradient preset (the table is indexed by the scope colour); -1 = RAINBOW (own ramp) */
static int lm_scope_grad_idx(uint8_t sc)
{
    if (sc == LM_SCOPE_RAINBOW || sc >= LM_SCOPECOL_COUNT) return -1;
    return (int)sc;
}

/* weak-signal gradient colour at height t = 0..100 (0 floor, 100 top) */
static uint16_t lm_grad_trace_col(const lm_grad_t* g, int t)
{
    if (t > 88) return g->hi;
    if (t > 55) return hh_lerp565(g->mid, g->highm, ((t - 55) * 256) / 33);
    return hh_lerp565(g->lo, g->mid, (t * 256) / 55);
}

/* v150: shared swatch list of the GRID and CENTRE line colour rows (AUTO + these 10) */
#define LM_MISCCOL_COUNT 10
static const uint8_t lm_misc_rgb[LM_MISCCOL_COUNT][3] = {
    {235, 240, 250},   /* WHITE */
    {150, 160, 180},   /* GREY */
    {255, 104, 72},    /* ORANGE */
    {255, 170, 60},    /* AMBER */
    {255, 220, 90},    /* YELLOW */
    {110, 220, 120},   /* GREEN */
    {90, 230, 255},    /* CYAN */
    {120, 170, 255},   /* BLUE */
    {190, 120, 255},   /* VIOLET */
    {255, 110, 190}    /* PINK */
};

/* t = 0..256 along the rainbow stops */
static uint16_t lm_rainbow_at(int t)
{
    if (t < 0) t = 0;
    if (t > 256) t = 256;
    const int p = t * 12;
    int i = p >> 8;
    if (i > 11) i = 11;
    const int f = p - (i << 8);
    return hh_lerp565(HH_RGB565(lm_rb_stops[i][0], lm_rb_stops[i][1], lm_rb_stops[i][2]),
                      HH_RGB565(lm_rb_stops[i + 1][0], lm_rb_stops[i + 1][1], lm_rb_stops[i + 1][2]), f);
}

/* the scope trace colour at height t = 0..100 (0 = floor, 100 = top): shared by the scope
   drawing and the COLOURS page preview. The app's look (21.12 photo 1000179629): the ten scope
   colours are flat, RAINBOW is the rainbow ramp by height, and LIME keeps the 20.12
   weak-signal gradient (green -> lime -> yellow -> white). */
static uint16_t lm_scope_trace_col(const lm_pal_t* p, int t)
{
    if (p->rainbow) return lm_rainbow_at((t * 256) / 100);
    if (p->weak) {
        if (t > 88) return p->hi;
        if (t > 55) return hh_lerp565(p->mid, p->highm, ((t - 55) * 256) / 33);
        return hh_lerp565(p->lo, p->mid, (t * 256) / 55);
    }
    return p->key;
}

/* the fill under the trace, row j of H (0 = top): the app's vertical gradient - the colour by
   height (rainbow: the ramp, flat colours: the colour itself) over the background with the
   app's own alpha stops (rainbow 0.26/0.30/0.36/0.44/0.58, flat 0.16/0.34/0.58, top -> bottom).
   The weak-signal LIME trace keeps its old per-column body glow (bodybase/body_k). */
static uint16_t lm_scope_body_col(const lm_pal_t* p, int j, int H)
{
    const int h = (H > 1) ? (H - 1) : 1;
    int t = ((h - j) * 256) / h;                    /* 0 bottom .. 256 top */
    if (t < 0) t = 0;
    if (t > 256) t = 256;
    const int pp = 256 - t;                         /* 0 top .. 256 bottom */
    int a;
    if (p->rainbow) {
        if (pp < 77) a = 67 + (pp * 10) / 77;               /* 0.26 -> 0.30 */
        else if (pp < 141) a = 77 + ((pp - 77) * 15) / 64;  /* 0.30 -> 0.36 */
        else if (pp < 205) a = 92 + ((pp - 141) * 21) / 64; /* 0.36 -> 0.44 */
        else a = 113 + ((pp - 205) * 35) / 51;              /* 0.44 -> 0.58 */
        return hh_lerp565(p->bg, lm_rainbow_at(t), a);
    }
    if (pp < 141) a = 41 + (pp * 46) / 141;          /* 0.16 -> 0.34 (top 55 %) */
    else a = 87 + ((pp - 141) * 61) / 115;           /* 0.34 -> 0.58 */
    return hh_lerp565(p->bg, p->key, a);
}

static uint32_t lm_pal_calc_sig(void)
{
    uint32_t s = (uint32_t)ts.modern_scope_col * 2246822519u;
    s = s * 31u + (uint32_t)(lm_style_blue() ? 1u : 0u);   /* style switch invalidates */
    s = s * 31u + (uint32_t)(ts.waterfall.color_scheme & 0xFFu);  /* v141: Wfall Colours scheme */
    s = s * 31u + (uint32_t)(ts.modern_grid_col & 0xFFu);         /* v150: grid colour (AUTO/swatch) */
    s = s * 31u + (uint32_t)(ts.modern_line_col & 0xFFu);         /* v150: centre line colour (AUTO/swatch) */
    return s;
}

static const lm_pal_t* lm_palette_get(void)
{
    const lm_cols_t* C = lm_cols_style();
    const uint32_t sig = lm_pal_calc_sig();
    if (lm_pal_valid && sig == lm_pal_sig) return &lm_pal;
    lm_pal_valid = true;
    lm_pal_sig = sig;
    lm_pal_t* p = &lm_pal;
    memset(p, 0, sizeof(*p));
    uint8_t sc = ts.modern_scope_col;
    if (sc >= LM_SCOPECOL_COUNT) sc = LM_SCOPE_RAINBOW;

    /* v141: waterfall ramp = the classic Display > Wfall Colours scheme selected in the old
       menu (reachable from the new tile menu too), applied ABSOLUTELY to the waterfall levels
       (the colours never move with the signal). "Weak DX" is the weak-signal ramp the modern
       screen had as its fixed palette until v140; Grey/HotCold/Rainbow/Blue/INVGrey/Inferno/
       Sunset/Matrix are the classic schemes. Noise cleaning is still the Wfall Noise menu
       setting (engine, ui_spectrum.c). */
    {
        const uint16_t* wf = UiSpectrum_WaterfallPalette(ts.waterfall.color_scheme);
        for (int i = 0; i < NUMBER_WATERFALL_COLOURS; i++) p->wf[i] = wf[i];
    }

    /* scope colour: the trace, the fill gradient, the grid/passband tint and the marker */
    p->bg = C->specbg;
    uint16_t key;
    const int gi = lm_scope_grad_idx(sc);
    if (sc == LM_SCOPE_RAINBOW) {
        p->rainbow = 1;
        key = lm_rainbow_at(150);
        p->key = key;
    } else if (gi >= 0) {
        /* v150: weak-signal gradient scopes: LIME keeps the 20.12 look ("waterfallul este
           superb dar culorile la spectru nu imi plac. as vrea ceva mai vizibil pe spectru":
           green -> lime -> yellow -> white), FIRE and ICE are the new red-hot and icy ramps;
           v170: the remaining 13 colours got the same gradient (white cap at the top of the
           trace) - the preset table is indexed by the scope colour now. All have a brighter
           body fill and a two pixel bright trace (lm_grad_presets). */
        const lm_grad_t* gr = &lm_grad_presets[gi];
        key = gr->key;
        p->key = key; p->weak = 1;
        p->lo = gr->lo; p->mid = gr->mid; p->highm = gr->highm; p->hi = gr->hi;
        p->body_k = gr->body_k; p->trace2 = 1;
        p->bodybase = gr->bodybase;
        /* v170: Scope Light line - the 13 new gradients keep the key colour (as the flat
           colours always did), LIME / FIRE / ICE keep their top colour (unchanged since v154) */
        p->light_key = (sc != LM_SCOPE_LIME && sc != LM_SCOPE_FIRE && sc != LM_SCOPE_ICE) ? 1u : 0u;
    } else {
        /* unreachable since v170 (every colour except RAINBOW has a gradient preset) */
        const uint8_t* c = lm_scope_rgb[sc];
        key = HH_RGB565(c[0], c[1], c[2]);
        p->key = key;
        p->light_key = 1u;
    }
    /* v150: GRID colour (ts.modern_grid_col: 0 = AUTO dim tint of the trace colour, else a
       lm_misc_rgb swatch dimmed to the same AUTO strength); the passband box keeps its tint
       derived from the grid and the trace colour */
    const uint8_t gc = ts.modern_grid_col;
    if (gc >= 1 && gc <= LM_MISCCOL_COUNT) {
        const uint8_t* m = lm_misc_rgb[gc - 1];
        p->grid = hh_lerp565(p->bg, HH_RGB565(m[0], m[1], m[2]), 76);
    } else {
        p->grid = hh_lerp565(p->bg, key, 76);
    }
    p->passbg = hh_lerp565(p->bg, p->grid, 120);
    p->passedge = hh_lerp565(p->grid, key, 130);
    /* v150: centre / marker LINE colour (ts.modern_line_col: 0 = AUTO orange-red, else swatch);
       used for the scope centre/TX/CW markers and the waterfall marker line */
    const uint8_t lc = ts.modern_line_col;
    if (lc >= 1 && lc <= LM_MISCCOL_COUNT) {
        const uint8_t* m = lm_misc_rgb[lc - 1];
        p->mark = HH_RGB565(m[0], m[1], m[2]);
    } else {
        p->mark = HH_RGB565(255, 104, 72);
    }
    p->wf[NUMBER_WATERFALL_COLOURS] = p->mark;
    return p;
}

static void lm_draw_scope(uint16_t sy, uint16_t H)
{
    const lm_cols_t* C = lm_cols_main();
    if (!is_scopemode() || H < 8) { lm_scope_hold_valid = 0; return; }
    const lm_pal_t* pal = lm_palette_get();
    hh_begin();
    if (ts.scope_speed == 0) {
        lm_scope_hold_valid = 0;
        lm_fill(0, sy, LM_W, H, pal->bg);
        lm_text_c(0, (uint16_t)(sy + ((int)H - 12) / 2), LM_W, "DISABLED", HH_COL_SPEC_DIS, pal->bg, HH_F_SMALL);
        hh_end();
        return;
    }
    const int cs = hh_shift_i(lm_center_shift());
    float32_t fw = 0.0f, left = 0.0f;
    UiSpectrum_CalculateDisplayFilterBW(&fw, &left);
    int il = (int)(left - (float32_t)cs);
    int ir = (int)(left + fw - (float32_t)cs);
    if (il < 0) il = 0;
    if (ir > LM_W - 1) ir = LM_W - 1;
    /* carrier / 0 line(s) at the real RX frequency column(s): the display is LO-centred in the
       default frequency-translation modes (the dial sits off-centre where rx_carrier_pos is),
       so the "0" bar must follow marker_pos, not stay in the middle of the screen */
    int nmk = (int)sd.marker_num;
    if (nmk > SPECTRUM_MAX_MARKER) nmk = SPECTRUM_MAX_MARKER;
    int mka[SPECTRUM_MAX_MARKER], mkb[SPECTRUM_MAX_MARKER];
    float32_t m0x = (float32_t)LM_W / 2.0f - 0.5f;
    for (int i = 0; i < nmk; i++) {
        const float32_t mx = sd.marker_pos[i] - (float32_t)cs;
        lm_mark_cols(mx, &mka[i], &mkb[i]);
        if (i == 0) m0x = mx;
    }
    uint8_t hgrid[128];
    memset(hgrid, 0, sizeof(hgrid));
    if (H <= sizeof(hgrid)) {
        for (int k = 1; k < 6; k++) {
            int gy = ((int)H * k) / 6;
            if (gy > 0 && gy < (int)H && gy < (int)sizeof(hgrid)) hgrid[gy] = 1;
        }
    }
    const int base_y = (int)sd.scope_ystart + (int)sd.scope_size;
    int ssz = (int)sd.scope_size;
    if (ssz < 1) ssz = 1;
    if (lm_scope_hold_h != H) {
        lm_scope_hold_h = H;
        lm_scope_hold_valid = 0;
    }
    const bool light = lm_scope_light();                    /* v153: Scope Light (v154: crop look) */
    for (uint16_t x = 0; x < LM_W; x++) {
        int sx = (int)x + cs;
        if (sx < 0) sx = -sx - 1;
        if (sx >= LM_W) sx = 2 * LM_W - 1 - sx;
        int hgt = base_y - (int)sd.Old_PosData[sx];
        if (hgt < 0) hgt = 0;
        if (hgt > ssz) hgt = ssz;
        int hpx = (hgt * ((int)H - 1) + ssz / 2) / ssz;
        if (hgt > 0 && hpx < 1) hpx = 1;
        if (hpx > (int)H) hpx = (int)H;
        /* temporal smoothing (anti-flicker): quick rise, slower fall, no single-frame noise jitter.
           v154 Scope Light: NOT applied - the light line follows the raw sample heights of every
           frame, like the classic light scope (spiky trace of the reference crop) */
        if (lm_scope_hold_valid && !light) {
            const int prev = (int)lm_scope_hold[x];
            const int d = hpx - prev;
            if (d > 0) hpx = prev + (d * 3 + 4) / 8;          /* rise ~37 % per frame */
            else hpx = prev - ((-d + 4) / 8);                 /* fall ~12 % per frame */
            if (hpx < 0) hpx = 0;
            if (hpx > (int)H) hpx = (int)H;
        }
        lm_scope_hold[x] = (uint8_t)hpx;
        lm_col_h[x] = (uint8_t)hpx;
        int t = (hpx * 100) / (int)H;
        const uint16_t col = lm_scope_trace_col(pal, t);
        lm_col_c[x] = col;
        if (pal->weak) {
            lm_col_b[x] = hh_lerp565(pal->bodybase, col, pal->body_k ? pal->body_k : 120);   /* softer body: less bright area redrawn */
        }
    }
    lm_scope_hold_valid = light ? 0 : 1;
    /* span labels (-<khz>k / 0 / +<khz>k): baked into the same bulk stream as the scope rows, so
       they are never erased between frames (the old post-stream text redraw blinked) */
    char llbl[10], rlbl[10];
    {
        /* span labels are the frequency offsets from the 0 bar (the RX carrier marker) to the
           left and right screen edges - symmetric (-24k / +24k) when the marker is centred */
        float32_t lx0 = m0x;
        if (lx0 < 0.0f) lx0 = 0.0f;
        if (lx0 > (float32_t)(LM_W - 1)) lx0 = (float32_t)(LM_W - 1);
        int khz_l = (int)lroundf(sd.hz_per_pixel * lx0 / 1000.0f);
        int khz_r = (int)lroundf(sd.hz_per_pixel * ((float32_t)(LM_W - 1) - lx0) / 1000.0f);
        if (khz_l < 1) khz_l = 1;
        if (khz_r < 1) khz_r = 1;
        if (khz_l >= 1000) snprintf(llbl, sizeof(llbl), "-%dk", khz_l / 1000);
        else snprintf(llbl, sizeof(llbl), "-%dk", khz_l);
        if (khz_r >= 1000) snprintf(rlbl, sizeof(rlbl), "+%dk", khz_r / 1000);
        else snprintf(rlbl, sizeof(rlbl), "+%dk", khz_r);
    }
    const sFONT* lf = UiLcdHy28_Font(HH_F_TINY);
    const int ladv = (int)lm_adv(HH_F_TINY);
    const int lx = 3;
    const int rx = LM_W - 3 - (int)strlen(rlbl) * ladv;
    int cx0 = (int)lroundf(m0x) - ladv / 2;                 /* "0" sits on top of the marker bar */
    if (cx0 < 0) cx0 = 0;
    if (cx0 > LM_W - ladv) cx0 = LM_W - ladv;
    UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, sy, H);
    /* v154 Scope Light trace colour: ONE flat bright colour for the whole line (the palette's top
       colour: white for RAINBOW, the "hi" stop for LIME / FIRE / ICE) - like the pale line of
       the reference crop. v170: the 13 new gradients draw the line in their key colour
       (light_key, the colour the flat chips of v150 used) */
    const uint16_t light_col = light ? (pal->light_key ? pal->key : lm_scope_trace_col(pal, 100)) : 0;
    for (uint16_t j = 0; j < H; j++) {
        uint16_t* row = lm_rowbuf;
        const uint16_t fill = pal->weak ? 0 : lm_scope_body_col(pal, (int)j, (int)H);   /* the app's height gradient, one colour per row */
        for (uint16_t x = 0; x < LM_W; x++) {
            const int h = (int)lm_col_h[x];
            uint16_t c;
            if (light) {
                /* v154 Scope Light (reference crop): plain background - NO grid lines - only the
                   subtle passband tint; the trace is a 2 px thick bright line through the sample
                   points: column x carries the vertical segment that joins the sample point of
                   column x-1 with its own sample (sample row = H - h, a zero height sits on the
                   bottom row) - the connected polyline gives the continuous line look, with no
                   body fill underneath (classic light scope, UiSpectrum_DrawLine) */
                c = ((int)x >= il && (int)x <= ir && il != ir) ? pal->passbg : pal->bg;
                const int yc = (h > 0) ? ((int)H - h) : ((int)H - 1);
                const int hp = (x > 0) ? (int)lm_col_h[x - 1] : h;
                const int yp = (hp > 0) ? ((int)H - hp) : ((int)H - 1);
                const int y0 = (yp < yc) ? yp : yc;
                const int y1 = (yp < yc) ? yc : yp;
                const int yt = (y0 > 0) ? (y0 - 1) : 0;         /* 2 px thick: one extra row on top */
                if ((int)j >= yt && (int)j <= y1) c = light_col;
            } else {
                if (j < (uint16_t)sizeof(hgrid) && hgrid[j]) c = pal->grid;
                else if (((x % 40) == 0) && x != 0 && (x % 80) != 0) c = pal->grid;
                else if ((int)x >= il && (int)x <= ir) c = (((int)x == il) || ((int)x == ir)) ? pal->passedge : pal->passbg;
                else c = pal->bg;
                if ((int)j >= (int)H - h) {
                    if ((int)j == (int)H - h) c = lm_col_c[x];
                    else if (pal->trace2 && (int)j == (int)H - h + 1) c = hh_lerp565(pal->bodybase, lm_col_c[x], 205);
                    else c = pal->weak ? lm_col_b[x] : fill;
                }
            }
            /* v154: in light mode the marker / centre line runs over the full height (no span labels
               baked in the top rows any more); normal mode keeps the top rows free for the labels */
            if (light || j >= 11) {
                for (int i = 0; i < nmk; i++) {
                    if ((int)x == mka[i] || (int)x == mkb[i]) { c = pal->mark; break; }   /* 0 / carrier line on top */
                }
            }
            row[x] = c;
        }
        if (!light && (int)j < 8) {
            lm_rowbuf_text(row, lx, (int)j, llbl, C->label, pal->bg, lf);
            lm_rowbuf_text(row, cx0, (int)j, "0", C->text, pal->bg, lf);
            lm_rowbuf_text(row, rx, (int)j, rlbl, C->label, pal->bg, lf);
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, LM_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* 2D waterfall: same alignment/palette rules as the classic/handheld drawing (ring lines mapped
   to R display rows, frequency alignment offsets per line, marker columns in the palette's
   centre colour). Landscape: row-major bulk window 320 x R. When the CW decoder / RIGI line is
   active the waterfall keeps its FULL height and the text is overlaid transparently on the
   bottom LM_DEC_H rows in the same bulk stream (no black band, waterfall visible behind the
   text except on the glyph pixels). */

/* prepared state of one waterfall frame (row mapping, palette, marker columns), shared by the
   full waterfall draw and by the bottom-strip redraw used when only the decoder text changes */
typedef struct {
    const lm_pal_t* p;
    const uint16_t* pal;
    uint16_t row_w;
    int cs;
    int nmk;
    int mka[SPECTRUM_MAX_MARKER], mkb[SPECTRUM_MAX_MARKER];
    uint16_t mcol;
} lm_wfd_t;

static bool lm_wf_prepare(lm_wfd_t* w, uint16_t R)
{
    const lm_pal_t* p = lm_palette_get();
    memset(w, 0, sizeof(*w));
    w->p = p;
    const uint16_t row_w = (sd.Slayout != NULL) ? sd.Slayout->wfall.w : 0;
    const uint32_t size = sd.wfall_size;
    if (ts.waterfall.speed == 0 || row_w == 0 || size == 0 || row_w > LM_W || R == 0 || R > LM_WF_LINES_MAX) return false;
    w->row_w = row_w;
    const int cs = hh_shift_i(lm_center_shift());
    w->cs = cs;
    const uint32_t base = (sd.wfall_line + size - 1u) % size;
    int16_t prev_off = 0;
    uint32_t prev_li = 0xFFFFFFFFu;
    for (uint16_t j = 0; j < R; j++) {
        uint32_t li = ((uint32_t)j * size) / (uint32_t)R;
        if (li >= size) li = size - 1u;
        uint32_t idx = (base + size - li) % size;
        lm_wf_lines[j] = &sd.waterfall[idx * row_w];
        if (li != prev_li) {
            int32_t off = 0;
            if (sd.hz_per_pixel > 0.0f) {
                int32_t diff = (int32_t)sd.waterfall_frequencies[idx] - (int32_t)sd.FFT_frequency;
                off = (int32_t)((float32_t)diff / sd.hz_per_pixel);
            }
            if (off >= (int32_t)row_w || off <= -(int32_t)row_w) off = (int32_t)row_w - 1;
            prev_off = (int16_t)off;
            prev_li = li;
        }
        lm_wf_off[j] = prev_off;
    }
    /* fixed waterfall palette (p->wf = the weak-signal DX ramp): every waterfall level maps to
       the same colour on every frame - no relative scaling, the colours never follow the signal */
    w->pal = p->wf;
    int nmk = (int)sd.marker_num;
    if (nmk > SPECTRUM_MAX_MARKER) nmk = SPECTRUM_MAX_MARKER;
    w->nmk = nmk;
    for (int i = 0; i < nmk; i++) lm_mark_cols(sd.marker_pos[i] - (float32_t)cs, &w->mka[i], &w->mkb[i]);
    w->mcol = w->pal[NUMBER_WATERFALL_COLOURS];
    return true;
}

/* compose display row j (0 = top) of a prepared waterfall frame into row[0..LM_W-1] */
static void lm_wf_compose_row(uint16_t* row, uint16_t j, const lm_wfd_t* w)
{
    const uint8_t* line = lm_wf_lines[j];
    const int off = (int)lm_wf_off[j];
    const int row_w = (int)w->row_w;
    for (uint16_t x = 0; x < LM_W; x++) {
        bool is_mk = false;
        for (int i = 0; i < w->nmk; i++) {
            if (w->mka[i] == (int)x || w->mkb[i] == (int)x) { is_mk = true; break; }
        }
        uint16_t c;
        if (is_mk) {
            c = w->mcol;
        } else {
            int ecol = (int)x + w->cs;
            if (ecol < 0) ecol = -ecol - 1;
            if (ecol >= row_w) ecol = 2 * row_w - 1 - ecol;
            int sidx = ecol - off;
            if (sidx >= 0 && sidx < row_w) {
                uint8_t cidx = line[sidx];
                if (cidx > NUMBER_WATERFALL_COLOURS) cidx = NUMBER_WATERFALL_COLOURS;
                c = w->pal[cidx];
            } else {
                c = w->p->bg;
            }
        }
        row[x] = c;
    }
}

static void lm_draw_waterfall(uint16_t wy, uint16_t R)
{
    const lm_pal_t* p = lm_palette_get();
    hh_begin();
    lm_wfd_t w;
    if (!lm_wf_prepare(&w, R)) {
        lm_fill(0, wy, LM_W, R, p->bg);
        if (ts.waterfall.speed == 0) lm_text_c(0, (uint16_t)(wy + ((int)R - 12) / 2), LM_W, "DISABLED", HH_COL_SPEC_DIS, p->bg, HH_F_SMALL);
        hh_end();
        return;
    }
    const lm_cols_t* C = lm_cols_main();
    char field[52];
    const bool dec = (R >= LM_DEC_H) && lm_decoder_field(field, sizeof(field));
    if (dec) lm_dec_prepare_masks(field);
    const uint16_t j0 = (uint16_t)(R - LM_DEC_H);
    UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, wy, R);
    for (uint16_t j = 0; j < R; j++) {
        lm_wf_compose_row(lm_rowbuf, j, &w);
        if (dec && j >= j0) lm_dec_overlay_row(lm_rowbuf, LM_W, (int)(j - j0), C->dec, 0x0000);
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, LM_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* only the bottom LM_DEC_H rows of the waterfall (with the decoder text overlaid): used when
   just the decoded text changed, so the full waterfall does not have to be rewritten */
static void lm_draw_waterfall_dec_line(uint16_t wy, uint16_t R)
{
    lm_wfd_t w;
    if (R < LM_DEC_H || !lm_wf_prepare(&w, R)) return;
    const lm_cols_t* C = lm_cols_main();
    char field[52];
    const bool dec = lm_decoder_field(field, sizeof(field));
    if (dec) lm_dec_prepare_masks(field);
    const uint16_t y0 = (uint16_t)(wy + R - LM_DEC_H);
    const uint16_t j0 = (uint16_t)(R - LM_DEC_H);
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, y0, LM_DEC_H);
    for (uint16_t k = 0; k < LM_DEC_H; k++) {
        lm_wf_compose_row(lm_rowbuf, (uint16_t)(j0 + k), &w);
        if (dec) lm_dec_overlay_row(lm_rowbuf, LM_W, (int)k, C->dec, 0x0000);
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, LM_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* 3D waterfall in the modern box: same 3D renderer as the handheld screen (columns rendered by
   hh3d_render_col, 320 wide, dial-centred shift) */
static void lm_draw_waterfall3d(uint16_t wy, uint16_t R)
{
    const lm_pal_t* p = lm_palette_get();
    hh_begin();
    int N = (ts.waterfall.speed != 0) ? hh3d_prepare(LM_W, R) : 0;
    if (N <= 0) {
        lm_fill(0, wy, LM_W, R, p->bg);
        if (ts.waterfall.speed == 0) lm_text_c(0, (uint16_t)(wy + ((int)R - 12) / 2), LM_W, "DISABLED", HH_COL_SPEC_DIS, p->bg, HH_F_SMALL);
        hh_end();
        return;
    }
    hh3d_pal = p->wf;                                               /* fixed waterfall palette for the 3D mountain too */
    hh3d_shift = (int)hh_shift_i(lm_center_shift());
    for (uint16_t x0 = 0; x0 < LM_W; x0 += HH3D_STRIP) {
        const uint16_t sw = (uint16_t)((LM_W - x0 < HH3D_STRIP) ? (LM_W - x0) : HH3D_STRIP);
        for (uint16_t i = 0; i < sw; i++) {
            hh3d_render_col((int)(x0 + i));
            for (uint16_t row = 0; row < R; row++) {
                hh3d_strip[(uint32_t)row * sw + i] = hh3d_col[row];
            }
        }
        UiLcdHy28_BulkPixel_OpenWrite(x0, sw, wy, R);
        UiLcdHy28_BulkPixel_PutBuffer(hh3d_strip, (uint32_t)sw * R);
        UiLcdHy28_BulkPixel_CloseWrite();
    }
    hh_end();
}

/* frequency ruler: big 8x12 labels (like the reference photo) between scope and waterfall;
   same frequency arithmetic as the classic/handheld ruler; 5 labels if they fit, else 3 */
static int lm_ruler_labels(hh_rlabel_t* lab)
{
    float32_t freq = (float32_t)RadioManagement_GetRXDialFrequency();
    if (ts.dmod_mode == DEMOD_CW) freq += (float32_t)RadioManagement_GetCWDialOffset();
    /* v158: at 48k the modern/handheld screens run the FFT on the translated IQ (dial-centred),
       the classic screen on the LO-centred raw IQ (centre = dial + translate) */
    if ((sd.magnify == 0 || ts.iq_freq_mode == FREQ_IQ_CONV_SLIDE) && !UiSpectrum_DialCentredSpectrum()) {
        freq += (float32_t)AudioDriver_GetTranslateFreq();
    }
    /* v158: the engine data is centred on dial + marker offset (CW: sidetone) at every span */
    freq += (float32_t)UiSpectrum_MarkerCentreOffset();
    /* same integer column shift as the scope/waterfall data, so the labels sit exactly on the
       columns of the displayed spectrum */
    freq += (float32_t)hh_shift_i(lm_center_shift()) * sd.hz_per_pixel;
    if (sd.magnify < 3) freq = roundf(freq / 1000.0f);
    else if (sd.magnify < 5) freq = roundf(freq / 100.0f) / 10.0f;
    else freq = roundf(freq / 50.0f) / 20.0f;
    const float32_t grat = 6.0f / (float32_t)(1 << sd.magnify);

    /* centres for the middle labels, indexed like idx5/idx3 (k=0 and k=4 of the 5-label set are
       the edge labels and are positioned separately: x=2 and right aligned) */
    static const uint16_t slot5[5] = { 0, 80, 160, 240, 0 };
    static const uint16_t slot3[3] = { 80, 160, 240 };
    static const uint16_t slot1[1] = { 160 };
    static const int idx5[5] = { -4, -2, 0, 2, 4 };
    static const int idx3[3] = { -2, 0, 2 };
    static const int idx1[1] = { 0 };

    int n = 5;
    const int* iset = idx5;
    const uint16_t* sset = slot5;
    for (int pass = 0; pass < 3; pass++) {
        n = (pass == 0) ? 5 : ((pass == 1) ? 3 : 1);
        iset = (pass == 0) ? idx5 : ((pass == 1) ? idx3 : idx1);
        sset = (pass == 0) ? slot5 : ((pass == 1) ? slot3 : slot1);
        for (int k = 0; k < n; k++) {
            const int idx = iset[k];
            char txt[12];
            if (sd.magnify < 3) {
                long khz = lroundf(freq + (float32_t)idx * grat);
                snprintf(txt, sizeof(txt), "%ld", khz);
            } else {
                float32_t v = freq + (float32_t)idx * grat;
                long cents = lroundf(v * 100.0f);
                long whole = cents / 100;
                long frac = cents % 100;
                if (frac < 0) frac += 100;
                if ((frac % 10) == 0) snprintf(txt, sizeof(txt), "%ld.%ld", whole, frac / 10);
                else snprintf(txt, sizeof(txt), "%ld.%02ld", whole, frac);
            }
            snprintf(lab[k].txt, sizeof(lab[k].txt), "%s", txt);
            int w = (int)strlen(txt) * 8;
            if (n == 5 && k == 0) {
                lab[k].x = 2;
            } else if (n == 5 && k == 4) {
                lab[k].x = (uint16_t)(LM_W - 2 - w);
            } else {
                int x = (int)sset[k] - w / 2;
                if (x < 0) x = 0;
                if (x + w > LM_W) x = LM_W - w;
                lab[k].x = (uint16_t)x;
            }
        }
        if (hh_rlabels_fit(lab, n)) break;     /* v181: 5 labels, else 3, else just the centre one */
    }
    return n;
}

static void lm_draw_ruler(bool force)
{
    const lm_cols_t* C = lm_cols_main();
    lm_specgeom_t g;
    lm_spec_geom(&g);
    const uint16_t ry = g.ruler_y;
    hh_rlabel_t lab[5];
    const int n = lm_ruler_labels(lab);
    char sig[80];
    int p = snprintf(sig, sizeof(sig), "%u", (unsigned)ry);
    for (int i = 0; i < n && p < (int)sizeof(sig) - 12; i++) {
        p += snprintf(sig + p, sizeof(sig) - (size_t)p, "|%u:%s", (unsigned)lab[i].x, lab[i].txt);
    }
    if (!force && strcmp(sig, lm.ruler_sig) == 0) return;
    snprintf(lm.ruler_sig, sizeof(lm.ruler_sig), "%s", sig);

    /* the whole ruler strip (background, border rows and the labels baked in) is composed row
       by row and written in ONE bulk window: tuning the radio no longer flashes the ruler
       blank between the background fill and the per-character text windows */
    const sFONT* cf = UiLcdHy28_Font(HH_F_SMALL);
    const int ty = (LM_RULER_H - (int)cf->Height) / 2;
    const int center = (n == 5) ? 2 : ((n == 3) ? 1 : 0);   /* v181: 1-label fallback: the only label is the centre */
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, ry, LM_RULER_H);
    for (int j = 0; j < LM_RULER_H; j++) {
        uint16_t* row = lm_rowbuf;
        const uint16_t base = (j == 0 || j == LM_RULER_H - 1) ? C->rulbrd : C->rulbg;
        for (int x = 0; x < LM_W; x++) row[x] = base;
        if (j >= ty && j < ty + (int)cf->Height) {
            const int jr = j - ty;
            for (int i = 0; i < n; i++) {
                lm_rowbuf_text(row, lab[i].x, jr, lab[i].txt,
                               (i == center) ? C->text : C->label, base, cf);
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, LM_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* decoder line (CW decoder / RIGI) shown as a strip under the waterfall (or under the scope when
   no waterfall is displayed), so the modern screen keeps the CW decoder text of the handheld */
static void lm_decoder_text(char* out, size_t n, bool* show)
{
    out[0] = 0;
    *show = lm_decoder_active();
    if (!*show) return;
    const char* txt = UiDriver_TextMsgGet();
    if (txt == NULL) return;
    char snap[MSG_BUFFER_SIZE];
    size_t i;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (i = 0; i < sizeof(snap) - 1; i++) {
        char c = txt[i];
        if (c == 0) break;
        snap[i] = c;
    }
    snap[i] = 0;
    __set_PRIMASK(primask);
    int len = (int)strlen(snap);
    const int maxch = 45;               /* 45 chars x 7 px advance (last glyph ends at x=315) */
    const char* start = snap;
    if (len > maxch) start += (len - maxch);
    snprintf(out, n, "%s", start);
}

/* 45-char right-aligned decoder field: the decoded text starts at the RIGHT edge of the screen
   and flows leftwards (a short line has the empty space on the left, not on the right).
   Also snapshots the text into lm.dec_shown for the change detection of lm_refresh_periodic.
   Returns true when the decoder line is shown. */
static bool lm_decoder_field(char* field, size_t nf)
{
    if (nf == 0) return false;
    field[0] = 0;
    char txt[64];
    bool show;
    lm_decoder_text(txt, sizeof(txt), &show);
    snprintf(lm.dec_shown, sizeof(lm.dec_shown), "%s", txt);
    lm.dec_show_seen = show ? 1 : 0;
    if (!show) return false;
    const int maxch = 45;
    const char* s = txt;
    int l = (int)strlen(s);
    if (l > maxch) { s += (l - maxch); l = maxch; }
    const int n = ((int)nf - 1 < maxch) ? ((int)nf - 1) : maxch;
    int pad = maxch - l;
    if (pad > n) pad = n;
    int k = 0;
    for (int i = 0; i < pad; i++) field[k++] = ' ';
    for (int i = 0; i < l && k < n; i++) field[k++] = s[i];
    while (k < n) field[k++] = ' ';         /* fixed width: overwrites old text in place */
    field[k] = 0;
    return true;
}

/* glyph-pixel mask of one 8 px text row of the decoder field, bit-packed (1 bit per pixel;
   3 rows x 40 bytes keep the RAM cost tiny) */
#define LM_DEC_MASK_W ((LM_W + 31) / 32)
static void lm_dec_glyph_row(uint32_t* m, int rw, const char* field, int jr)
{
    const int nw = (rw + 31) / 32;
    for (int i = 0; i < nw; i++) m[i] = 0;
    if (jr < 0 || jr >= 8 || field == NULL || nw > LM_DEC_MASK_W) return;
    const sFONT* cf = UiLcdHy28_Font(HH_F_TINY);
    if (cf == NULL || cf->table == NULL || cf->BitCount != 1) return;
    const int gw = (int)cf->Width;              /* 8 px glyph, 7 px advance */
    if (gw > 8) return;
    const uint8_t* ch = (const uint8_t*)cf->table;
    for (int i = 0; field[i] != 0; i++) {
        const int gx = i * 7;
        if (gx >= rw) break;
        unsigned char sym = (unsigned char)field[i];
        if (sym < 0x20U || sym >= (unsigned)cf->maxCode) sym = ' ';
        const uint8_t bits = ch[(uint32_t)(sym - 32U) * (uint32_t)cf->Height + (uint32_t)jr];
        for (int k = 0; k < gw; k++) {
            const int x = gx + k;
            if (x < 0 || x >= rw) continue;
            const uint32_t b = 1u << (x & 31);
            if ((bits >> (7 - k)) & 1U) m[x >> 5] |= b;
            else m[x >> 5] &= ~b;
        }
    }
}

static bool lm_dec_bit(const uint32_t* m, int x)
{
    return ((m[x >> 5] >> (x & 31)) & 1u) != 0;
}

/* glyph masks of the 8 text rows of the decoder line, built once per draw (lm_dec_prepare_masks)
   and reused for every overlaid strip row */
static uint32_t lm_dec_mrows[8][LM_DEC_MASK_W];
static const uint32_t lm_dec_mzero[LM_DEC_MASK_W];      /* all zero: row outside the glyph area */

static void lm_dec_prepare_masks(const char* field)
{
    if (field == NULL) field = "";
    for (int jr = 0; jr < 8; jr++) lm_dec_glyph_row(lm_dec_mrows[jr], LM_W, field, jr);
}

/* overlay one row of the 12 px decoder strip onto a waterfall row buffer (transparent overlay:
   glyph pixels in fg with a 1 px dark outline for contrast, every other pixel stays waterfall).
   strip_row 0..11; the glyph rows are strip rows 2..9, the outline may reach rows 1 and 10. */
static void lm_dec_overlay_row(uint16_t* row, int rw, int strip_row, uint16_t fg, uint16_t outline)
{
    if (row == NULL || rw <= 0 || rw > LM_W) return;
    const int jr = strip_row - 2;
    if (jr < -1 || jr > 8) return;
    const uint32_t* mc = (jr >= 0 && jr < 8) ? lm_dec_mrows[jr] : lm_dec_mzero;
    const uint32_t* mp = (jr - 1 >= 0 && jr - 1 < 8) ? lm_dec_mrows[jr - 1] : lm_dec_mzero;
    const uint32_t* mn = (jr + 1 >= 0 && jr + 1 < 8) ? lm_dec_mrows[jr + 1] : lm_dec_mzero;
    for (int x = 0; x < rw; x++) {
        if (lm_dec_bit(mc, x)) { row[x] = fg; continue; }
        const bool nb = (x > 0 && lm_dec_bit(mc, x - 1)) ||
                        (x + 1 < rw && lm_dec_bit(mc, x + 1)) ||
                        lm_dec_bit(mp, x) || lm_dec_bit(mn, x);
        if (nb) row[x] = outline;
    }
}

/* clear=true: full strip redraw (layout change); clear=false: the text is drawn as a fixed
   45-char padded field from the very left edge (x=0) over its old pixels in ONE bulk window
   (lm_text) - no left gap, and no flicker while the decoder updates at audio speed.
   Black strip used under the scope (waterfall off) and for the 3D / disabled waterfall views;
   over the 2D waterfall the text is overlaid instead (lm_dec_overlay_row). */
static void lm_draw_decoder(uint16_t y0, bool clear)
{
    const lm_cols_t* C = lm_cols_main();
    char field[52];
    lm_decoder_field(field, sizeof(field));
    hh_begin();
    if (clear) lm_fill(0, y0, LM_W, LM_DEC_H, C->specbg);
    if (field[0] != 0) lm_text(0, (uint16_t)(y0 + 2), field, C->dec, C->specbg, HH_F_TINY);
    hh_end();
}

static void lm_draw_hint(void)
{
    const lm_cols_t* C = lm_cols_main();
    hh_begin();
    lm_fill(0, lm_spec_y(), LM_W, (uint16_t)(lm_spec_bottom() - lm_spec_y()), C->bg);
    if (ts.tp == NULL || !ts.tp->present) {
        lm_text_c(0, 144, LM_W, "No touch panel detected", C->hint, C->bg, HH_F_SMALL);
    } else {
        lm_text_c(0, 134, LM_W, "Touch not calibrated", C->hint, C->bg, HH_F_SMALL);
        lm_text_c(0, 152, LM_W, "Touch the screen at power-on to calibrate", C->hint, C->bg, HH_F_SMALL);
    }
    hh_end();
}

/* dBm/Hz readout at the right side of the "SPECTRUM SCOPE" title band (classic style): the
   top bar stays free for the clock. Small 8x8 font, fixed 10-char field right aligned inside
   the 12 px band (rows +2..+9, between the borders), drawn opaque -> no flicker. */
static char lm_scope_dbm_sig[16];
static void lm_draw_scope_dbm(bool force)
{
    if (!lm_style_blue()) return;
    const lm_cols_t* C = lm_cols_main();
    char t[16], field[16];
    if (ts.txrx_mode == TRX_MODE_RX) snprintf(t, sizeof(t), "%lddBm/Hz", lroundf(sm.dbmhz));
    else snprintf(t, sizeof(t), "TX");
    snprintf(field, sizeof(field), "%10s", t);
    if (!force && strcmp(field, lm_scope_dbm_sig) == 0) return;
    snprintf(lm_scope_dbm_sig, sizeof(lm_scope_dbm_sig), "%s", field);
    lm_text((uint16_t)(LM_W - 3 - 10 * 7), (uint16_t)(lm_title_y() + 2), field, C->label, C->title, HH_F_TINY);
}

/* v132: active DSP function tag at the left of the title band ("A-NOTCH", "NOTCH", "PEAK",
   "NR", ...) so the operator can see on the main screen that (and which) DSP function is on;
   empty when DSP is off. Fixed 9-char field (opaque) -> no leftovers when the mode changes. */
static char lm_dsp_tag_sig[16];
static const char* lm_dsp_tag_name(void)
{
    switch (ts.dsp.mode) {
    case DSP_SWITCH_NR:           return "NR";
    case DSP_SWITCH_ANR:          return "A-NR";
    case DSP_SWITCH_NOTCH:        return "A-NOTCH";
    case DSP_SWITCH_NR_AND_NOTCH: return "NR+NOTCH";
    case DSP_SWITCH_NOTCH_MANUAL: return "NOTCH";
    case DSP_SWITCH_PEAK_FILTER:  return "PEAK";
    default:                      return "";
    }
}
static void lm_draw_dsp_tag(bool force)
{
    const lm_cols_t* C = lm_cols_main();
    char field[16];
    /* v139: 8-char field (57 px, x 44..100) - the old "%-9s" field was 64 px wide (44..107) and
       its opaque background ate the left half of the "S" of the centred "SPECTRUM SCOPE" title
       (starts at x=104). "NR+NOTCH" is the longest name and fits 8 chars exactly. */
    snprintf(field, sizeof(field), "%-8s", lm_dsp_tag_name());
    if (!force && strcmp(field, lm_dsp_tag_sig) == 0) return;
    snprintf(lm_dsp_tag_sig, sizeof(lm_dsp_tag_sig), "%s", field);
    /* v136: moved right (x=44) - the tuning step is shown at the left end of the title band */
    lm_text(44, (uint16_t)(lm_title_y() + 2), field, C->green, C->title, HH_F_TINY);
}

/* v136: tuning step at the left end of the title band ("1Hz", "5Hz", "100Hz", "500Hz", "1k", ...)
   - the STEP chip was removed with the chip rows, so the operator could no longer see the step
   he was changing with STEP+/- (only the amber dynamic-tune underline under the digit remained).
   Amber like the underline; fixed 5-char field (opaque) -> overwritten in place when it changes. */
static char lm_step_tag_sig[12];
static void lm_draw_step_tag(bool force)
{
    const lm_cols_t* C = lm_cols_main();
    char st[10], field[12];
    hh_step_text(st, sizeof(st));
    snprintf(field, sizeof(field), "%-5s", st);
    if (!force && strcmp(field, lm_step_tag_sig) == 0) return;
    snprintf(lm_step_tag_sig, sizeof(lm_step_tag_sig), "%s", field);
    lm_text(4, (uint16_t)(lm_title_y() + 2), field, C->value, C->title, HH_F_TINY);
}

/* delimiter band between the chips and the spectrum ("SPECTRUM SCOPE") */
static void lm_draw_title(void)
{
    const lm_cols_t* C = lm_cols_main();
    hh_begin();
    const uint16_t ty = lm_title_y();
    lm_fill(0, ty, LM_W, LM_TITLE_H, C->title);
    lm_fill(0, ty, LM_W, 1, C->cardbrd);
    lm_fill(0, (uint16_t)(ty + LM_TITLE_H - 1), LM_W, 1, C->rulbrd);
    if (lm_scope_light()) {
        /* v153 Scope Light: the title band reads "SPECTRUM SCOPE LIGHT" (v153 photo). 20 chars in
           the 8x12 font are 160 px (x 80..240) and would run into the opaque DSP tag field
           (44..100), so the longer title is drawn in the 8x8 font (141 px) centred in the free
           band between the DSP tag and the dBm/Hz readout (starts at x=247): x 104..244 */
        lm_text_c(101, (uint16_t)(ty + 2), 146, "SPECTRUM SCOPE LIGHT", C->btntxt, C->title, HH_F_TINY);
    } else {
        lm_text_c(0, ty, LM_W, "SPECTRUM SCOPE", C->btntxt, C->title, HH_F_SMALL);
    }
    hh_end();
    lm_draw_scope_dbm(true);
    lm_draw_dsp_tag(true);
    lm_draw_step_tag(true);
}

static void lm_draw_middle_force(void)
{
    const lm_cols_t* C = lm_cols_main();
    lm_specgeom_t g;
    lm_spec_geom(&g);
    lm_scope_hold_valid = 0;            /* full redraw: show the trace without smoothing lag */
    lm.dec_show_seen = lm_dec_state();
    if (!hh_touch_calibrated()) {
        lm_draw_hint();
        return;
    }
    const uint16_t ty = lm_title_y();
    const uint16_t sy = lm_spec_y();
    const uint16_t sb = lm_spec_bottom();
    /* v145: no blanking fill of the whole middle before the redraw. Every element below paints
       its complete rectangle opaquely (title band, scope / waterfall / CW panel / FT8 view or
       the DISABLED box, ruler), so the old lm_fill(bg) over 120 px was only a visible flash:
       the operator saw the whole screen "refreshing" when the VOL/RFG/WPM encoder popup faded
       (every volume adjustment) in USB, CW, broadcast - everywhere. */
    lm_draw_title();
    if (lmfm.on) {
        /* v137: main-screen FT8/FT4 view (audio spectrum + waterfall + decode table) */
        lm_ft8main_force();
        lm.scope_sig = lm_scope_sig();
        lm.wf_line_seen = sd.wfall_line;
        return;
    }
    if (!g.scope_on && !g.wf_on) {
        hh_begin();
        lm_fill(0, sy, LM_W, (uint16_t)(sb - sy), C->specbg);
        lm_text_c(0, (uint16_t)(sy + (sb - sy - 12) / 2), LM_W, "DISABLED", HH_COL_SPEC_DIS, C->specbg, HH_F_SMALL);
        hh_end();
        lm.scope_sig = lm_scope_sig();
        lm.wf_line_seen = sd.wfall_line;
        lm_draw_ruler(true);
        return;
    }
    const int dec_h = lm_dec_strip_on() ? LM_DEC_H : 0;
    const bool dec_over = lm_dec_overlay_mode(&g);
    const bool cwpan = lm_cwdec_panel_on();
    if (g.scope_on) {
        uint16_t sh = g.scope_h;
        if (dec_h && !g.wf_on) sh = (uint16_t)(sh - dec_h);
        if (cwpan && !g.wf_on) sh = (uint16_t)(sh - LM_CWDEC_H);
        lm_draw_scope(g.scope_y, sh);
        if (dec_h && !g.wf_on) lm_draw_decoder((uint16_t)(g.scope_y + sh), true);
        lm.scope_sig = lm_scope_sig();
    }
    if (g.wf_on) {
        if (cwpan) {
            /* v131: the CW DECODE panel replaces the waterfall box */
            uint16_t py, ph;
            lm_cwdec_rect(&g, &py, &ph);
            lm_draw_cwdec_panel(py, ph);
        } else if (dec_over) {
            /* full-height waterfall with the decoder text overlaid on its bottom rows */
            lm_draw_waterfall(g.wfall_y, g.wfall_h);
        } else {
            uint16_t wh = (uint16_t)(g.wfall_h - dec_h);
            if (UiHandheld_3DModeActive()) lm_draw_waterfall3d(g.wfall_y, wh);
            else lm_draw_waterfall(g.wfall_y, wh);
            if (dec_h) lm_draw_decoder((uint16_t)(g.wfall_y + wh), true);
        }
        lm.wf_line_seen = sd.wfall_line;
    } else if (cwpan) {
        /* scope-only view: the CW DECODE panel takes the bottom LM_CWDEC_H rows of the scope */
        uint16_t py, ph;
        lm_cwdec_rect(&g, &py, &ph);
        lm_draw_cwdec_panel(py, ph);
    }
    lm_draw_ruler(true);
}

static void lm_refresh_spectrum(void)
{
    if (!hh_touch_calibrated()) return;
    if (lm_overlay_active()) return;              /* popup/window over the spectrum: keep the frozen frame */
    if (lmfm.on) return;                          /* v137: the FT8 main view owns the spectrum area */
    lm_specgeom_t g;
    lm_spec_geom(&g);
    const int dec_h = lm_dec_strip_on() ? LM_DEC_H : 0;
    const bool dec_over = lm_dec_overlay_mode(&g);
    const bool cwpan = lm_cwdec_panel_on();
    if (g.scope_on) {
        uint32_t ss = lm_scope_sig();
        if (ss != lm.scope_sig) {
            uint16_t sh = g.scope_h;
            if (dec_h && !g.wf_on) sh = (uint16_t)(sh - dec_h);
            if (cwpan && !g.wf_on) sh = (uint16_t)(sh - LM_CWDEC_H);
            lm_draw_scope(g.scope_y, sh);
            lm.scope_sig = ss;
        }
    }
    if (cwpan) {
        /* the CW DECODE panel covers the waterfall box: no waterfall rows to repaint here, the
           panel itself is refreshed by lm_refresh_periodic when the text changes */
        lm.wf_line_seen = sd.wfall_line;
    } else if (g.wf_on && sd.wfall_line != lm.wf_line_seen) {
        if (dec_over) {
            lm_draw_waterfall(g.wfall_y, g.wfall_h);       /* includes the text overlay */
        } else {
            uint16_t wh = (uint16_t)(g.wfall_h - dec_h);
            if (UiHandheld_3DModeActive()) lm_draw_waterfall3d(g.wfall_y, wh);
            else lm_draw_waterfall(g.wfall_y, wh);
        }
        lm.wf_line_seen = sd.wfall_line;
    }
}

/* ------------------------------------------------------------ bottom buttons */

/* v149: SPAN pill label = "SPAN <span>k". sd.magnify (Touch menu > SPAN, formerly Spectrum
   Magnify) selects 1x..32x -> the scope/waterfall shows 48 kHz / 2^magnify around the dial:
   48k, 24k, 12k, 6k, 3k, 1.5k. The IQ stream is 48 kHz, so 1x (48k) is the widest span. */
static const char* const lm_span_txt[MAGNIFY_NUM] = { "48k", "24k", "12k", "6k", "3k", "1.5k" };

static void lm_span_label(char* out, size_t n)
{
    uint8_t m = sd.magnify;
    if (m >= (uint8_t)MAGNIFY_NUM) m = MAGNIFY_MIN;
    snprintf(out, n, "SPAN %s", lm_span_txt[m]);
}

/* v176: CW decoder on/off - moved from the old "CW DEC" bottom pill (v132) into the MENU 2 popup
   now that the CW row mirrors F1-F5 again. Switching ON starts from a clean decoder state:
   the states recorded while it was off are dropped and the timing averages are re-learned
   (v157: before, the first characters after switching on came out of the stale buffer as a
   burst of garbage). Lit state (MENU 2 cell): ON while ts.cw_decoder_enable != 0. */
static void lm_cwdec_toggle(void)
{
    if (ts.cw_decoder_enable == 0) {
        CwDecoder_Reset();                 /* safe here: decoder still disabled */
    }
    ts.cw_decoder_enable = (uint8_t)((ts.cw_decoder_enable != 0) ? 0 : 1);
    ts.menu_var_changed = 1;
    if (ts.dmod_mode == DEMOD_CW) UiDriver_UpdateDemodSpecificDisplayAfterParamChange();
    Board_RedLed(LED_STATE_OFF);
}

static void lm_btn_layout(void)
{
    /* pick the label/action set of the current mode, compute the widths from the text
       (8x12 font, 8 px advance, 6 px padding) and share the spare width evenly */
    const bool cw = (ts.dmod_mode == DEMOD_CW);
    /* v178: CW row / FT8 main view row / the mirror row with SPAN for every other mode
       (SSB, AM, SAM, FM, RTTY, PSK) */
    const char* const* labs = cw ? lm_btn_lab_cw : (lmfm.on ? lm_btn_lab_ft8 : lm_btn_lab_ssb);
    const uint8_t* acts = cw ? lm_btn_act_cw : (lmfm.on ? lm_btn_act_ft8 : lm_btn_act_ssb);
    const uint8_t n = cw ? (uint8_t)(sizeof(lm_btn_act_cw) / sizeof(lm_btn_act_cw[0]))
                         : (lmfm.on ? (uint8_t)LM_BTN_N_FT8 : (uint8_t)LM_BTN_N_SSB);
    lm_btn_cur_n = n;
    uint16_t w[LM_BTN_NUM];
    int sum = 0;
    for (uint8_t i = 0; i < n; i++) {
        /* v137: the FT8 protocol button shows the current protocol (FT8 / FT4), like the page */
        if (!cw && lmfm.on && i == 0) snprintf(lm_btn_cur_lab[i], sizeof(lm_btn_cur_lab[i]), "%s", Ft8_RxIsFt4() ? "FT4" : "FT8");
        else if (acts[i] == LM_BA_SPAN) lm_span_label(lm_btn_cur_lab[i], sizeof(lm_btn_cur_lab[i]));   /* v149: SPAN 48k .. SPAN 1.5k */
        else snprintf(lm_btn_cur_lab[i], sizeof(lm_btn_cur_lab[i]), "%s", labs[i]);
        lm_btn_cur_act[i] = acts[i];
        w[i] = (uint16_t)(strlen(lm_btn_cur_lab[i]) * 8 + 6);
        sum += (int)w[i];
    }
    const int x0 = 2, x1 = 318, gap = 4;
    int avail = (x1 - x0) - (int)(n - 1) * gap;
    if (sum > avail) {
        /* too wide for one row: shave the excess off the pills round-robin (1 px at a time) */
        int excess = sum - avail;
        while (excess > 0) {
            bool any = false;
            for (uint8_t i = 0; i < n && excess > 0; i++) {
                if (w[i] > 20) { w[i]--; excess--; any = true; }
            }
            if (!any) break;
        }
    }
    sum = 0;
    for (uint8_t i = 0; i < n; i++) sum += (int)w[i];
    avail = (x1 - x0) - (int)(n - 1) * gap;
    int extra = avail - sum;
    if (extra > 0) {
        for (uint8_t i = 0; i < n; i++) w[i] = (uint16_t)(w[i] + extra / (int)n + ((i < (uint8_t)(extra % (int)n)) ? 1 : 0));
    }
    int x = x0;
    for (uint8_t i = 0; i < n; i++) {
        lm_btn_x[i] = (uint16_t)x;
        lm_btn_wd_arr[i] = (uint8_t)w[i];
        x += (int)w[i] + gap;
    }
}

/* mode-dependent bottom pills (see lm_btn_lab_cw / lm_btn_lab_ssb). Lit (amber) states:
   CW TUNE while snap is armed, TUNE while the tune carrier is on, SPLIT while split is on.
   The whole row is wiped only when the set of buttons changes (mode switch CW <-> other) or
   on a full redraw; single buttons redraw only when their lit state changes. */
static void lm_draw_buttons(bool force)
{
    const lm_cols_t* C = lm_cols_main();
    const bool cls = lm_style_blue();
    const bool snap_armed = sc.snap;
    const bool split_on = is_splitmode();
    const bool tune_on = (ts.tune != 0);
    const uint16_t y = lm_btn_y(), h = lm_btn_h();
    const uint8_t aux = lm_bcast_listening() ? 1u : 0u;

    if (aux != lm.aux_seen) {
        lm.aux_seen = aux;
        force = true;                   /* state changed: repaint the whole button row */
    }
    if (aux) {
        /* listening to a broadcast frequency on the main screen: the whole button row becomes
           one big amber STOP LISTEN pill - a tap puts back the HAM station saved before the
           broadcast (band, frequency, mode) */
        if (!force) return;
        hh_begin();
        lm_fill(0, y, LM_W, h, C->bg);
        hh_end();
        lm_round_panel(64, y, 192, h, (uint16_t)(h / 2), C->value, C->value, C->bg);
        lm_text_c(64, (uint16_t)(y + (h - 12) / 2), 192, "STOP LISTEN", C->bg, C->value, HH_F_SMALL);
        memset(lm.btn_seen, 0xFF, sizeof(lm.btn_seen));    /* the normal buttons redraw when it ends */
        return;
    }

    lm_btn_layout();
    /* row signature: button count + actions + labels (changes on a CW <-> other mode switch,
       FT8 on/off, FT8 <-> FT4 protocol) */
    char rsig[96];
    int p = snprintf(rsig, sizeof(rsig), "%u", (unsigned)lm_btn_cur_n);
    for (uint8_t i = 0; i < lm_btn_cur_n && p < (int)sizeof(rsig) - 4; i++) p += snprintf(rsig + p, sizeof(rsig) - (size_t)p, "|%u:%s", (unsigned)lm_btn_cur_act[i], lm_btn_cur_lab[i]);
    if (strcmp(rsig, lm_btn_row_sig) != 0) {
        snprintf(lm_btn_row_sig, sizeof(lm_btn_row_sig), "%s", rsig);
        force = true;
        memset(lm.btn_seen, 0xFF, sizeof(lm.btn_seen));
    }
    if (force) {
        /* wipe the whole button row first: no leftovers from the STOP LISTEN pill, its tap
           flash or a button tap highlight can survive in the gaps between the buttons */
        hh_begin();
        lm_fill(0, y, LM_W, h, C->bg);
        hh_end();
    }
    for (uint8_t i = 0; i < lm_btn_cur_n; i++) {
        const uint16_t x = lm_btn_x[i], w = lm_btn_wd(i);
        const uint8_t a = lm_btn_cur_act[i];
        const bool lit = lm_pill_lit(a, snap_armed, split_on, tune_on);
        const uint8_t seen = (uint8_t)((lit ? 1u : 0u) | (cls ? 2u : 0u));
        if (!force && seen == lm.btn_seen[i]) continue;
        lm.btn_seen[i] = seen;
        uint16_t brd = lit ? C->value : C->btnbrd;
        uint16_t txt = lit ? C->value : C->btntxt;
        lm_round_panel(x, y, w, h, cls ? 4 : 6, brd, C->btn, C->bg);
        lm_text_c(x, (uint16_t)(y + (h - 12) / 2), w, lm_btn_cur_lab[i], txt, C->btn, HH_F_SMALL);
    }
}

/* ======================================================== main-screen overlays (v131)
   The two chip rows of the main screen are gone (v131): the encoders keep their fixed roles
   (AF = volume, RF = RF gain, RIT = WPM) and the functions of the old pills are reached through
   the physical keys and encoders, with popups drawn over the spectrum area:
     - encoder popup: "VOL 12" / "RFG 15" / "WPM 22" appears while a small encoder is turned and
       fades after ~1.2 s (the CW-window look: rounded card, label left, amber value in a dark
       inset box);
     - BW window (physical BW key, short or long): BW (+ SIDETONE in CW) - the row title is "CW"
       in CW mode, exactly like the reference photo;
     - DSP window (physical DSP key): NR / A-NOTCH / NOTCH / PEAK - tap a row = switch that DSP
       function on/off, the encoders adjust the value of the selected row;
     - SWR SWEEP page (tile menu, v140: line graph): 17 points across +/-80 kHz around the dial
       (10 kHz step), transmitting the tune carrier for 350 ms per point (~6 s in band).
   While an overlay covers the spectrum area the scope/waterfall refresh is frozen and the
   middle area is repainted when it closes. */

#define LM_OVL_NONE   0
#define LM_OVL_ENCPOP 1
#define LM_OVL_WIN    2
#define LM_OVL_SWR    3
#define LM_OVL_PWR    4      /* v154: TX power chooser popup (tap the PWR pill in the top bar) */
#define LM_OVL_MENU2  5      /* v167: MENU 2 quick operating popup (v176: long press F1 / on-screen MENU pill) */
#define LM_OVL_TUNE   6      /* v176: TUNE confirmation popup (START / CANCEL before the carrier starts) */
#define LM_WIN_BW     1
#define LM_WIN_DSP    2
#define LM_WIN_NB     3      /* v141: NB popup (SSB pill): noise blanker on/off + level */
#define LM_WIN_NR     4      /* v141: NR popup (SSB pill): noise reduction on/off + strength */
#define LM_WIN_MIC    5      /* v141: MIC-COMP popup (SSB pill): BOTH rows - mic gain + compressor level */
#define LM_SWR_PTS    17     /* v140: 17 points x 10 kHz = +/-80 kHz (was 9 x 20 kHz): finer graph */
#define LM_SWR_STEP   10000u /* Hz between sweep points */

#define LM_WIN_X      40
#define LM_WIN_W      240
#define LM_WIN_TH     16      /* title strip height */
#define LM_WIN_RH     23      /* row height */
#define LM_WIN_RG     4       /* gap between rows */
#define LM_WIN_PAD    5

typedef struct {
    char     lab[12];
    char     val[10];
    char     unit[6];
    uint8_t  active;
} lm_wrow_t;

typedef struct {
    uint8_t  kind;                 /* LM_OVL_* */
    /* encoder popup */
    uint8_t  ep_enc;
    uint32_t ep_tick;
    uint8_t  ep_style;             /* classic encoder state: 0 NORM, 1 CAROUSEL, 2/3 TUNE (assign) */
    char     ep_lab[8], ep_val[10];
    /* window */
    uint8_t  win_kind;             /* LM_WIN_* */
    uint8_t  win_sel;
    uint8_t  win_rows_seen;
    char     win_sig[128];         /* content last drawn (change detection while the window is up) */
    /* SWR sweep */
    uint8_t  sw_running;
    uint8_t  sw_idx;
    uint8_t  sw_best;              /* 0xFF = none */
    uint8_t  sw_err;               /* 0 none, 1 TX busy, 2 TX disabled, 3 SAM, 4 not a ham band */
    uint8_t  sw_valid[LM_SWR_PTS];
    uint16_t sw_val[LM_SWR_PTS];   /* SWR x 100, 0 = no reading */
    uint32_t sw_freq[LM_SWR_PTS];
    uint32_t sw_t0, sw_guard;
    uint32_t sw_orig;              /* dial frequency before the sweep (restored at the end) */
    /* v154: TX power chooser popup (LM_OVL_PWR): ts.sysclock when it was opened (auto fade) */
    uint32_t pwr_tick;
    /* (v178: m2_tune_owned removed - the TUNE cell left MENU 2; TUNE is on F5 / the TUNE pill) */
    /* v181: LM_OVL_TUNE confirmation card kind: LM_CONF_TUNE or LM_CONF_SWEEP (what START runs) */
    uint8_t  conf_kind;
    /* VFO encoder detents collected in the audio ISR while a window is open (WIN rows, MENU 2
       cell selection since v181) */
    volatile int16_t pend_vfo;
    volatile uint8_t pend_dirty;
} lm_ovl_t;
static lm_ovl_t lovl;
static void lm_m2_close(void);      /* v167: defined in the MENU 2 section (used by lm_win_open) */

static bool lm_overlay_active(void)
{
    return lovl.kind != LM_OVL_NONE;
}

/* v141: active-state queries shared by the SSB pills and their popups.
   NB is effective when the blanker is enabled (physical NB key flag) and its level is > 0;
   NR is on when the DSP mode is NR (or NR+NOTCH). */
static bool lm_nb_is_on(void)
{
    return ((ts.dsp.active & DSP_NB_ENABLE) != 0) && (ts.dsp.nb_setting > 0);
}

static bool lm_nr_is_on(void)
{
    const uint8_t m = ts.dsp.mode;
    return (m == DSP_SWITCH_NR) || (m == DSP_SWITCH_NR_AND_NOTCH);
}

/* v144: NB / NR on/off switch shared by the SSB pill taps and the popup rows.
   NB: ON from OFF gets a usable level of 5 (the blanker needs the level > 0 too);
   NR: DSP mode NR on / OFF with the same rules as the DSP window (UiDriver_IsDspModeAllowed). */
static void lm_nb_toggle(void)
{
    if (lm_nb_is_on()) {
        ts.dsp.active &= (uint8_t)(~DSP_NB_ENABLE);
    } else {
        ts.dsp.active |= DSP_NB_ENABLE;
        if (ts.dsp.nb_setting == 0) ts.dsp.nb_setting = 5;
    }
    ts.menu_var_changed = 1;
}

static void lm_nr_toggle(void)
{
    if (lm_nr_is_on()) {
        UiDriver_UpdateDSPmode(DSP_SWITCH_OFF);
        ts.menu_var_changed = 1;
    } else if (UiDriver_IsDspModeAllowed(DSP_SWITCH_NR)) {
        UiDriver_UpdateDSPmode(DSP_SWITCH_NR);
        ts.menu_var_changed = 1;
    }
}

/* lit state of the bottom pills (amber). CW row: snap armed / decoder on. FT8 view: protocol
   FT4 / HOLD. SSB row (v141): BW lit while its popup is open, NB / NR lit while the function
   is active, MIC-COMP lit while the compressor is on or its popup is open. */
static bool lm_pill_lit(uint8_t a, bool snap_armed, bool split_on, bool tune_on)
{
    switch (a) {
    case LM_BA_CWTUNE:   return snap_armed;
    case LM_BA_SPLIT:    return split_on;
    case LM_BA_TUNE:     return tune_on;
    case LM_BA_CWDEC:    return ts.cw_decoder_enable != 0;
    case LM_BA_FT8:      return lmfm.on != 0;
    case LM_BA_FT8PROTO: return (lmfm.on != 0) && Ft8_RxIsFt4();
    case LM_BA_HOLDCLR:  return lmfm.hold != 0;
    case LM_BA_SPAN:     return sd.magnify != 0;     /* v149: lit while zoomed in (span < 48 kHz) */
    case LM_BA_BW:       return (lovl.kind == LM_OVL_WIN) && (lovl.win_kind == LM_WIN_BW);
    case LM_BA_NB:       return lm_nb_is_on();
    case LM_BA_NR:       return lm_nr_is_on();
    case LM_BA_MICOMP:   return ((lovl.kind == LM_OVL_WIN) && (lovl.win_kind == LM_WIN_MIC)) ||
                                (ts.tx_comp_level != TX_AUDIO_COMPRESSION_MIN);
    default:             return false;
    }
}

/* ---------------------------------------------------- encoder popup (VOL/RFG/WPM) */

#define LM_ENCPOP_W   150
#define LM_ENCPOP_H   40

static void lm_encpop_geom(uint16_t* x, uint16_t* y, uint16_t* vx, uint16_t* vy, uint16_t* vbw, uint16_t* vbh)
{
    *x = (uint16_t)((LM_W - LM_ENCPOP_W) / 2);
    *y = (uint16_t)(lm_spec_y() + 10);
    *vbw = 66;
    *vbh = (uint16_t)(LM_ENCPOP_H - 12);
    *vx = (uint16_t)(*x + LM_ENCPOP_W - 6 - *vbw);
    *vy = (uint16_t)(*y + 6);
}

/* v141: only the value box is repainted when the value changes while the same popup stays up.
   Turning an encoder called lm_encpop_draw on every detent, which rewrote the whole card
   (border, fill, label, box) each time and flickered the popup. */
static void lm_encpop_draw_value(void)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t x, y, vx, vy, vbw, vbh;
    lm_encpop_geom(&x, &y, &vx, &vy, &vbw, &vbh);
    (void)x; (void)y;
    lm_round_panel(vx, vy, vbw, vbh, 4, C->sep, C->bg, C->card);
    lm_text_c(vx, (uint16_t)(vy + (vbh - 12) / 2), vbw, lovl.ep_val, C->value, C->bg, HH_F_SMALL);
}

static void lm_encpop_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t x, y, vx, vy, vbw, vbh;
    lm_encpop_geom(&x, &y, &vx, &vy, &vbw, &vbh);
    const uint16_t w = LM_ENCPOP_W, h = LM_ENCPOP_H;
    /* v134: amber border while the encoder is in the assign (hold) state (style >= 2), so the
       selection mode stays visible on screen (the popup does not fade while that state lasts) */
    const uint16_t brd = (lovl.ep_style >= 2u) ? C->value : C->cardbrd;
    lm_round_panel(x, y, w, h, 6, brd, C->card, C->bg);
    lm_text((uint16_t)(x + 12), (uint16_t)(y + (h - 12) / 2), lovl.ep_lab, C->label, C->card, HH_F_SMALL);
    lm_encpop_draw_value();
}

/* read the classic encoder display of encoder enc: label (AFG -> VOL so the operator sees
   "VOL 12" as requested) + value + state style; redraw the popup when something changed
   (or force); does NOT touch ep_tick (the caller / the tick manage the lifetime) */
static void lm_encpop_update(uint8_t enc, bool force)
{
    if (enc > 2) return;
    char lab[12], val[10];
    uint8_t style = 0;
    UiDriver_GetEncoderDisplay(enc, lab, sizeof(lab), val, sizeof(val), &style);
    const char* vp = val;
    while (*vp == ' ') vp++;
    char lab2[8];
    if (strcmp(lab, "AFG") == 0) snprintf(lab2, sizeof(lab2), "VOL");
    else snprintf(lab2, sizeof(lab2), "%s", lab);
    const bool same_card = (lovl.kind == LM_OVL_ENCPOP) && (lovl.ep_enc == enc) && (lovl.ep_style == style) &&
                           (strcmp(lovl.ep_lab, lab2) == 0);
    if (!force && same_card && strcmp(lovl.ep_val, vp) == 0) return;
    snprintf(lovl.ep_lab, sizeof(lovl.ep_lab), "%s", lab2);
    snprintf(lovl.ep_val, sizeof(lovl.ep_val), "%s", vp);
    lovl.ep_enc = enc;
    lovl.ep_style = style;
    lovl.kind = LM_OVL_ENCPOP;
    if (same_card && !force) lm_encpop_draw_value();     /* v141: value box only, no card flicker */
    else lm_encpop_draw();
}

/* show the popup for encoder enc (0..2): the default roles AF = volume, RF = RF gain, RIT = WPM
   (see UiDriver_ModernEncoderDefaults); what is displayed comes from the classic encoder display */
static void lm_encpop_show(uint8_t enc)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return;
    if (lovl.kind == LM_OVL_WIN || lovl.kind == LM_OVL_SWR || lovl.kind == LM_OVL_PWR || lovl.kind == LM_OVL_MENU2 || lovl.kind == LM_OVL_TUNE) return;     /* a modal popup owns the screen */
    if (enc > 2) return;
    lovl.ep_tick = ts.sysclock;
    /* force = false: after a fade lovl.kind is NONE, so the first call still draws the full
       card; while the popup is already up only the value box is repainted (v141) */
    lm_encpop_update(enc, false);
}

/* ---------------------------------------------------- BW / DSP windows */

/* one number of a filter path name for the BW row: "750Hz" -> "750" (kind 1: the unit "Hz" is
   appended by the caller), "2.7k" -> "2.7" (kind 2: unit "kHz"), other -> as is (kind 0) */
static uint8_t lm_bw_num(const char* nm, char* out, size_t n)
{
    if (out == NULL || n == 0) return 0;
    out[0] = 0;
    if (nm == NULL) return 0;
    const size_t l = strlen(nm);
    if (l > 2 && nm[l - 2] == 'H' && nm[l - 1] == 'z') {
        size_t k = l - 2;
        if (k > n - 1) k = n - 1;
        memcpy(out, nm, k);
        out[k] = 0;
        return 1;
    }
    if (l > 1 && nm[l - 1] == 'k' && nm[0] >= '0' && nm[0] <= '9') {
        size_t k = l - 1;
        if (k > n - 1) k = n - 1;
        memcpy(out, nm, k);
        out[k] = 0;
        return 2;
    }
    snprintf(out, n, "%s", nm);
    return 0;
}

/* true when a filter path name is a number ("750Hz", "2.7k"), false for shape names like
   "LPF" / "BPF" / "AM/SAM" / "FM" */
static bool lm_bw_isnum(const char* nm)
{
    return (nm != NULL && nm[0] >= '0' && nm[0] <= '9');
}

static uint8_t lm_win_rows(lm_wrow_t* r)
{
    memset(r, 0, 5 * sizeof(*r));
    if (lovl.win_kind == LM_WIN_BW) {
        /* v137: BW shows the complete filter path like the classic UI / the old BW chip:
           "<filter width>/<passband centre>", e.g. "300/750 Hz" (CW Filter: the 300 Hz wide
           filter centred on 750 Hz audio). v138: in the modes whose paths only carry a shape
           name (SSB: "LPF"/"BPF", AM/SAM: "AM/SAM", FM: "FM") the BW row shows the filter
           bandwidth from the filter name instead ("2.7 kHz", "4.6 kHz", ...). */
        const char* names[2] = { NULL, NULL };
        AudioFilter_GetNamesOfFilterPath(ts.filter_path, names);
        const bool fn_num = lm_bw_isnum(names[0]);
        const bool pn_num = lm_bw_isnum(names[1]);
        char fn[12], pn[12], num[20], unit[6];
        num[0] = 0; unit[0] = 0;
        if (fn_num && pn_num) {
            /* CW / narrow SSB paths: filter width / passband centre */
            const uint8_t fk = lm_bw_num(names[0], fn, sizeof(fn));
            const uint8_t pk = lm_bw_num(names[1], pn, sizeof(pn));
            if (fk == pk && strcmp(fn, pn) != 0) snprintf(num, sizeof(num), "%s/%s", fn, pn);
            else snprintf(num, sizeof(num), "%s", pn[0] ? pn : fn);
            if (fk == 1) snprintf(unit, sizeof(unit), "Hz");
            else if (fk == 2) snprintf(unit, sizeof(unit), "kHz");
        } else {
            /* shape-named paths (LPF / BPF / AM/SAM / FM): show the filter bandwidth */
            const char* src = fn_num ? names[0] : ((names[0] != NULL && names[0][0]) ? names[0] : names[1]);
            const uint8_t k = lm_bw_num(src, fn, sizeof(fn));
            snprintf(num, sizeof(num), "%s", fn);
            if (k == 1) snprintf(unit, sizeof(unit), "Hz");
            else if (k == 2) snprintf(unit, sizeof(unit), "kHz");
        }
        snprintf(r[0].lab, sizeof(r[0].lab), "BW");
        snprintf(r[0].val, sizeof(r[0].val), "%s", num);
        snprintf(r[0].unit, sizeof(r[0].unit), "%s", unit);
        r[0].active = 1;
        if (ts.dmod_mode == DEMOD_CW) {
            snprintf(r[1].lab, sizeof(r[1].lab), "SIDETONE");
            snprintf(r[1].val, sizeof(r[1].val), "%lu", (unsigned long)ts.cw_sidetone_freq);
            snprintf(r[1].unit, sizeof(r[1].unit), "Hz");
            r[1].active = 1;
            return 2;
        }
        /* v180: SSB (USB/LSB) - the BW window also carries the two speech TX rows that used to
           live in the MIC-COMP popup (its pill left the row in v178): MIC = microphone gain
           (ts.tx_gain[TX_AUDIO_MIC], always the mic gain whatever the TX audio source is,
           same rule as v143) and COMP = speech compressor level (OFF / 0..12 / CUS). Tap a
           row to select it, then any small encoder or the VFO knob adjusts it; a tap on the BW
           row still steps to the next filter. */
        if (ts.dmod_mode == DEMOD_USB || ts.dmod_mode == DEMOD_LSB) {
            snprintf(r[1].lab, sizeof(r[1].lab), "MIC");
            snprintf(r[1].val, sizeof(r[1].val), "%u", (unsigned)ts.tx_gain[TX_AUDIO_MIC]);
            r[1].active = 1;
            snprintf(r[2].lab, sizeof(r[2].lab), "COMP");
            if (ts.tx_comp_level == TX_AUDIO_COMPRESSION_MIN) snprintf(r[2].val, sizeof(r[2].val), "OFF");
            else if (ts.tx_comp_level >= TX_AUDIO_COMPRESSION_MAX) snprintf(r[2].val, sizeof(r[2].val), "CUS");
            else snprintf(r[2].val, sizeof(r[2].val), "%d", (int)ts.tx_comp_level);
            r[2].active = (uint8_t)((ts.tx_comp_level != TX_AUDIO_COMPRESSION_MIN) ? 1 : 0);
            return 3;
        }
        return 1;
    }
    if (lovl.win_kind == LM_WIN_NB) {
        /* v141: NB popup (SSB pill): noise blanker level; ON/OFF tag + tap on the row switches
           the blanker on/off (the level > 0 is what makes it effective, so "OFF" = level 0) */
        snprintf(r[0].lab, sizeof(r[0].lab), "NB");
        if (ts.dsp.nb_setting > 0) snprintf(r[0].val, sizeof(r[0].val), "%u", (unsigned)ts.dsp.nb_setting);
        else snprintf(r[0].val, sizeof(r[0].val), "OFF");
        r[0].active = lm_nb_is_on() ? 1 : 0;
        return 1;
    }
    if (lovl.win_kind == LM_WIN_NR) {
        /* v141: NR popup (SSB pill): noise reduction strength; ON/OFF tag + tap on the row
           switches NR on/off (same DSP mode rules as the DSP window) */
        snprintf(r[0].lab, sizeof(r[0].lab), "NR");
        snprintf(r[0].val, sizeof(r[0].val), "%u", (unsigned)ts.dsp.nr_strength);
        r[0].active = lm_nr_is_on() ? 1 : 0;
        return 1;
    }
    if (lovl.win_kind == LM_WIN_MIC) {
        /* v141: MIC-COMP popup (SSB pill): BOTH rows - microphone gain and the speech
           compressor level (OFF / 0..12 / CUS) - both adjustable.
           v143: row 0 is ALWAYS the microphone gain (ts.tx_gain[TX_AUDIO_MIC], label "MIC"),
           whatever TX audio source is selected (the operator: "normal, sa fie MIC nu DIG":
           with Mic/Line Select = DIGITAL the old label showed "DIG" and the gain of the
           digital source instead of the mic gain) */
        snprintf(r[0].lab, sizeof(r[0].lab), "MIC");
        snprintf(r[0].val, sizeof(r[0].val), "%u", (unsigned)ts.tx_gain[TX_AUDIO_MIC]);
        r[0].active = 1;
        snprintf(r[1].lab, sizeof(r[1].lab), "COMP");
        if (ts.tx_comp_level == TX_AUDIO_COMPRESSION_MIN) snprintf(r[1].val, sizeof(r[1].val), "OFF");
        else if (ts.tx_comp_level >= TX_AUDIO_COMPRESSION_MAX) snprintf(r[1].val, sizeof(r[1].val), "CUS");
        else snprintf(r[1].val, sizeof(r[1].val), "%d", (int)ts.tx_comp_level);
        r[1].active = (uint8_t)((ts.tx_comp_level != TX_AUDIO_COMPRESSION_MIN) ? 1 : 0);
        return 2;
    }
    /* DSP window: NR (strength), NB (noise blanker level, v180), A-NOTCH (auto notch on/off),
       NOTCH (manual notch frequency), PEAK (peak filter frequency) - each with its real value */
    const uint8_t m = ts.dsp.mode;
    snprintf(r[0].lab, sizeof(r[0].lab), "NR");
    snprintf(r[0].val, sizeof(r[0].val), "%u", (unsigned)ts.dsp.nr_strength);
    r[0].active = (uint8_t)((m == DSP_SWITCH_NR || m == DSP_SWITCH_NR_AND_NOTCH) ? 1 : 0);
    /* v180: NB row (operator: "la NR te rog adauga si NB pe langa NR A-NOTCH NOTCH PEAK"):
       noise blanker level with the ON/OFF tag - same semantics as the old NB popup: level 0
       shows OFF, turning the level up from OFF switches the blanker on (NB flag + level > 0),
       a tap on the row toggles the blanker on/off */
    snprintf(r[1].lab, sizeof(r[1].lab), "NB");
    if (ts.dsp.nb_setting > 0) snprintf(r[1].val, sizeof(r[1].val), "%u", (unsigned)ts.dsp.nb_setting);
    else snprintf(r[1].val, sizeof(r[1].val), "OFF");
    r[1].active = lm_nb_is_on() ? 1 : 0;
    snprintf(r[2].lab, sizeof(r[2].lab), "A-NOTCH");
    snprintf(r[2].val, sizeof(r[2].val), "%s", (m == DSP_SWITCH_NOTCH) ? "ON" : "OFF");
    r[2].active = (uint8_t)((m == DSP_SWITCH_NOTCH) ? 1 : 0);
    snprintf(r[3].lab, sizeof(r[3].lab), "NOTCH");
    snprintf(r[3].val, sizeof(r[3].val), "%lu", (unsigned long)ts.dsp.notch_frequency);
    snprintf(r[3].unit, sizeof(r[3].unit), "Hz");
    r[3].active = (uint8_t)((m == DSP_SWITCH_NOTCH_MANUAL) ? 1 : 0);
    snprintf(r[4].lab, sizeof(r[4].lab), "PEAK");
    snprintf(r[4].val, sizeof(r[4].val), "%lu", (unsigned long)ts.dsp.peak_frequency);
    snprintf(r[4].unit, sizeof(r[4].unit), "Hz");
    r[4].active = (uint8_t)((m == DSP_SWITCH_PEAK_FILTER) ? 1 : 0);
    return 5;
}

/* v180: row metrics depend on the number of rows: the DSP window now has 5 rows (NR, NB,
   A-NOTCH, NOTCH, PEAK) and must still fit the 130 px spectrum area (81..211) - 5 rows use
   compact rows (19 px, 2 px gap: card 16 + 5 * 21 + 5 = 126 px); up to 4 rows keep the
   original 23 px rows / 4 px gap. */
static uint8_t lm_win_rh(uint8_t n) { return (n > 4) ? 19 : LM_WIN_RH; }
static uint8_t lm_win_rg(uint8_t n) { return (n > 4) ? 2 : LM_WIN_RG; }

static void lm_win_geom(uint8_t rows, uint16_t* y, uint16_t* h)
{
    *h = (uint16_t)(LM_WIN_TH + rows * (lm_win_rh(rows) + lm_win_rg(rows)) + LM_WIN_PAD);
    const uint16_t sy = lm_spec_y(), sb = lm_spec_bottom();
    *y = (uint16_t)(sy + ((sb - sy > *h) ? ((sb - sy - *h) / 2) : 0));
}

/* signature of the window content (row labels, values, active flags, selection, kind) */
static void lm_win_sig(char* sig, size_t n)
{
    lm_wrow_t r[5];
    const uint8_t m = lm_win_rows(r);
    int p = snprintf(sig, n, "%u|%u|%u", (unsigned)lovl.win_kind, (unsigned)m, (unsigned)lovl.win_sel);
    for (uint8_t i = 0; i < m && p < (int)n - 24; i++) {
        p += snprintf(sig + p, n - (size_t)p, "|%s=%s%s%c", r[i].lab, r[i].val, r[i].unit, r[i].active ? '+' : '-');
    }
}

/* geometry of row i (n rows in the window): row top ry and the value box top-left (vx, vy) */
#define LM_WIN_VBW 104
static void lm_win_row_geom(uint8_t i, uint8_t n, uint16_t* ry, uint16_t* vx, uint16_t* vy)
{
    uint16_t y, h;
    lm_win_geom(n, &y, &h);
    *ry = (uint16_t)(y + LM_WIN_TH + 2 + i * (lm_win_rh(n) + lm_win_rg(n)));
    *vx = (uint16_t)(LM_WIN_X + LM_WIN_W - 12 - LM_WIN_VBW);
    *vy = (uint16_t)(*ry + 3);
}

/* v135: only the value box of row i is repainted on encoder turns (the full window redraw on every
   detent flickered) - border, fill, amber/dim number and the unit, all inside the row's own fill */
static void lm_win_draw_value(const lm_wrow_t* r, uint8_t i, uint8_t n)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t ry, vx, vy;
    lm_win_row_geom(i, n, &ry, &vx, &vy);
    (void)ry;
    const uint16_t vbh = (uint16_t)(lm_win_rh(n) - 6);     /* v180: 17 px, or 13 px in the 5-row DSP window */
    lm_round_panel(vx, vy, LM_WIN_VBW, vbh, 3, C->sep, C->bg, C->track);
    const uint16_t vfg = r[i].active ? C->value : C->dimtxt;
    const uint16_t ty = (uint16_t)(vy + (vbh - 12) / 2);
    int ux = (int)vx + LM_WIN_VBW - 6;
    if (r[i].unit[0]) {
        ux -= (int)strlen(r[i].unit) * 8;
        lm_text((uint16_t)(ux + 3), ty, r[i].unit, C->label, C->bg, HH_F_SMALL);
    }
    const int nw = (int)strlen(r[i].val) * 8;
    lm_text((uint16_t)(ux - 3 - nw), ty, r[i].val, vfg, C->bg, HH_F_SMALL);
}

/* one complete row: pill (amber border when selected), label, ON/OFF tag (DSP) and value box */
static void lm_win_draw_row(const lm_wrow_t* r, uint8_t i, uint8_t n)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t ry, vx, vy;
    lm_win_row_geom(i, n, &ry, &vx, &vy);
    const bool sel = (i == lovl.win_sel);
    const uint16_t fil = C->track;
    const uint8_t rh = lm_win_rh(n);                     /* v180: 23 px, or 19 px in the 5-row DSP window */
    lm_round_panel((uint16_t)(LM_WIN_X + 6), ry, (uint16_t)(LM_WIN_W - 12), rh, 4, sel ? C->value : C->sep, fil, C->card);
    lm_text((uint16_t)(LM_WIN_X + 14), (uint16_t)(ry + (rh - 12) / 2), r[i].lab, sel ? C->value : C->label, fil, HH_F_SMALL);
    /* v132: explicit ON/OFF state tag between the label and the value box (DSP window):
       green ON = that DSP function is active, grey OFF = not active. v141: the same tag for
       the NB and NR popups (SSB pills) */
    if (lovl.win_kind == LM_WIN_DSP || lovl.win_kind == LM_WIN_NB || lovl.win_kind == LM_WIN_NR) {
        const uint16_t ty = (uint16_t)(vy + ((rh - 6) - 12) / 2);
        const char* st = r[i].active ? "ON" : "OFF";
        const uint16_t sw = (uint16_t)(strlen(st) * 8);
        lm_text((uint16_t)(vx - 8 - sw), ty, st, r[i].active ? C->green : C->dimtxt, fil, HH_F_SMALL);
    }
    lm_win_draw_value(r, i, n);
}

/* partial repaints used by the adjustment paths (update the content signature as well, so the
   tick's change detector does not trigger a full redraw afterwards) */
static void lm_win_redraw_value(void)
{
    lm_wrow_t r[5];
    const uint8_t n = lm_win_rows(r);
    if (lovl.win_sel < n) lm_win_draw_value(r, lovl.win_sel, n);
    lm_win_sig(lovl.win_sig, sizeof(lovl.win_sig));
}
static void lm_win_redraw_row(uint8_t i)
{
    lm_wrow_t r[5];
    const uint8_t n = lm_win_rows(r);
    if (i < n) lm_win_draw_row(r, i, n);
    lm_win_sig(lovl.win_sig, sizeof(lovl.win_sig));
}

static void lm_win_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    lm_wrow_t r[5];
    const uint8_t n = lm_win_rows(r);
    uint16_t y, h;
    lm_win_geom(n, &y, &h);
    const uint16_t x = LM_WIN_X, w = LM_WIN_W;
    lm_win_sig(lovl.win_sig, sizeof(lovl.win_sig));
    lovl.win_rows_seen = n;
    lm_round_panel(x, y, w, h, 6, C->cardbrd, C->card, C->bg);
    lm_fill((uint16_t)(x + 4), (uint16_t)(y + 3), (uint16_t)(w - 8), 14, C->title);
    const char* title = (lovl.win_kind == LM_WIN_DSP) ? "DSP" :
                        (lovl.win_kind == LM_WIN_NB) ? "NB" :
                        (lovl.win_kind == LM_WIN_NR) ? "NR" :
                        (lovl.win_kind == LM_WIN_MIC) ? "MIC-COMP" :
                        ((ts.dmod_mode == DEMOD_CW) ? "CW" : "BW");
    lm_text_c(x, (uint16_t)(y + 4), w, title, C->value, C->title, HH_F_SMALL);
    for (uint8_t i = 0; i < n; i++) lm_win_draw_row(r, i, n);
}

static void lm_win_close(void)
{
    if (lovl.kind != LM_OVL_WIN) return;
    lovl.kind = LM_OVL_NONE;
    lovl.pend_vfo = 0;
    lovl.pend_dirty = 0;
    lm_draw_middle_force();
}

static void lm_win_open(uint8_t kind)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return;
    if (lovl.kind == LM_OVL_SWR) return;
    if (lovl.kind == LM_OVL_WIN && lovl.win_kind == kind) { lm_win_close(); return; }   /* same key = close */
    if (lovl.kind == LM_OVL_MENU2) lm_m2_close();       /* v167: MENU 2 closes (and stops its carrier) */
    /* (re)draw the spectrum underneath first when switching between the two windows or when an
       encoder popup / the v154 power chooser was up: the old popup/window may reach outside the
       new window's rectangle */
    if (lovl.kind == LM_OVL_WIN || lovl.kind == LM_OVL_ENCPOP || lovl.kind == LM_OVL_PWR || lovl.kind == LM_OVL_TUNE) lm_draw_middle_force();
    lovl.kind = LM_OVL_WIN;
    lovl.win_kind = kind;
    lovl.win_sel = 0;
    lovl.pend_vfo = 0;
    lovl.pend_dirty = 0;
    if (kind == LM_WIN_DSP) {
        /* v180: DSP window rows: 0 NR, 1 NB, 2 A-NOTCH, 3 NOTCH, 4 PEAK - preselect the row
           of the active DSP function */
        switch (ts.dsp.mode) {
        case DSP_SWITCH_NOTCH:         lovl.win_sel = 2; break;
        case DSP_SWITCH_NOTCH_MANUAL:  lovl.win_sel = 3; break;
        case DSP_SWITCH_PEAK_FILTER:   lovl.win_sel = 4; break;
        default:                       lovl.win_sel = 0; break;
        }
    }
    lm_win_draw();
}

/* v141: NR strength step (same rules as the classic NR encoder: 5-step, 1 at the extremes,
   skips 11 / 189) - shared by the DSP window row and the NR popup */
static bool lm_nr_strength_adjust(int dir)
{
    const uint8_t step = (uint8_t)((ts.dsp.nr_strength >= 190 || ts.dsp.nr_strength <= 10) ? 1 : DSP_NR_STRENGTH_STEP);
    int v = (int)ts.dsp.nr_strength + dir * (int)step;
    if (v < DSP_NR_STRENGTH_MIN) v = DSP_NR_STRENGTH_MIN;
    if (v > DSP_NR_STRENGTH_MAX) v = DSP_NR_STRENGTH_MAX;
    if (v == 189) v = 185;
    if (v == 11) v = 15;
    if ((uint8_t)v == ts.dsp.nr_strength) return false;
    ts.dsp.nr_strength = (uint8_t)v;
    nr_params.alpha = 0.799f + ((float32_t)ts.dsp.nr_strength / 1000.0f);
    ts.menu_var_changed = 1;
    return true;
}

/* v180: microphone gain / speech compressor adjust steps (1 per detent) - shared by the SSB
   BW window rows (MIC, COMP) and the old MIC-COMP popup. MIC always adjusts
   ts.tx_gain[TX_AUDIO_MIC] (label "MIC", v143: independent of the selected TX audio source;
   the codec is updated at once); COMP steps -1 = OFF .. 12, 13 = CUS. */
static bool lm_mic_gain_adjust(int dir)
{
    int v = (int)ts.tx_gain[TX_AUDIO_MIC] + dir;
    if (v < MIC_GAIN_MIN) v = MIC_GAIN_MIN;
    if (v > MIC_GAIN_MAX) v = MIC_GAIN_MAX;
    if ((uint8_t)v == ts.tx_gain[TX_AUDIO_MIC]) return false;
    ts.tx_gain[TX_AUDIO_MIC] = (uint8_t)v;
    Codec_SwitchMicTxRxMode(ts.txrx_mode);
    ts.menu_var_changed = 1;
    return true;
}

static bool lm_comp_level_adjust(int dir)
{
    int v = (int)ts.tx_comp_level + dir;
    if (v < TX_AUDIO_COMPRESSION_MIN) v = TX_AUDIO_COMPRESSION_MIN;
    if (v > TX_AUDIO_COMPRESSION_MAX) v = TX_AUDIO_COMPRESSION_MAX;
    if ((int16_t)v == ts.tx_comp_level) return false;
    ts.tx_comp_level = (int16_t)v;
    AudioManagement_CalcTxCompLevel();
    ts.menu_var_changed = 1;
    return true;
}

/* v180: NB level step (same rules as the old NB popup: 1 per detent, 0 = OFF; turning it up
   from OFF switches the blanker on - the NB flag alone is not enough, the level must be > 0).
   Shared by the DSP window NB row and the old NB popup. */
static bool lm_nb_level_adjust(int dir)
{
    int v = (int)ts.dsp.nb_setting + dir;
    if (v < 0) v = 0;
    if (v > MAX_NB_SETTING) v = MAX_NB_SETTING;
    if ((uint8_t)v == ts.dsp.nb_setting) return false;
    ts.dsp.nb_setting = (uint8_t)v;
    if (v > 0 && (ts.dsp.active & DSP_NB_ENABLE) == 0) ts.dsp.active |= DSP_NB_ENABLE;
    ts.menu_var_changed = 1;
    return true;
}

/* adjust the value of row 'row' by dir (+1/-1 detent); returns true when something changed */
static bool lm_win_adjust(uint8_t row, int dir)
{
    if (lovl.kind != LM_OVL_WIN) return false;
    bool ch = false;
    if (lovl.win_kind == LM_WIN_BW) {
        if (row == 0) {
            /* v132: in CW all applicable filters are selectable here (every CW filter width down
               to the 100 Hz ones, not only the four CW Filter 1..4 presets). v138: the other
               modes step through their preset filters (SSB Filter 1..4, AM Filter 1..4, the FM
               set): PATH_ALL_APPLICABLE there walked the raw path table (LPF/BPF duplicates,
               narrow CW paths, AM/SAM triplets) which made no sense on screen. */
            const uint16_t q = ((ts.dmod_mode == DEMOD_CW) ? PATH_ALL_APPLICABLE : PATH_USE_RULES) |
                               ((dir < 0) ? PATH_DOWN : PATH_UP);
            AudioFilter_NextApplicableFilterPath(q,
                                                 AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode), ts.filter_path);
            AudioDriver_SetProcessingChain(ts.dmod_mode, false);
            lm.scope_sig ^= 1u;
            ts.menu_var_changed = 1;
            ch = true;
        } else if (row == 1 && ts.dmod_mode == DEMOD_CW) {
            long v = (long)ts.cw_sidetone_freq + (long)dir * 10L;
            if (v < CW_SIDETONE_FREQ_MIN) v = CW_SIDETONE_FREQ_MIN;
            if (v > CW_SIDETONE_FREQ_MAX) v = CW_SIDETONE_FREQ_MAX;
            if ((uint32_t)v != ts.cw_sidetone_freq) {
                ts.cw_sidetone_freq = (uint32_t)v;
                float freq[2] = { (float32_t)ts.cw_sidetone_freq, 0.0f };
                softdds_configRunIQ(freq, ts.samp_rate, 0);
                UiDriver_FrequencyUpdateLOandDisplay(false);
                CwDecode_Filter_Set();
                ts.menu_var_changed = 1;
                ch = true;
            }
        } else if ((ts.dmod_mode == DEMOD_USB || ts.dmod_mode == DEMOD_LSB) && (row == 1 || row == 2)) {
            /* v180: SSB BW window: row 1 = MIC (microphone gain), row 2 = COMP (compressor) */
            ch = (row == 1) ? lm_mic_gain_adjust(dir) : lm_comp_level_adjust(dir);
        }
    } else if (lovl.win_kind == LM_WIN_NB) {
        /* v141: NB popup: 1 step per detent, 0 = OFF; turning it up from OFF switches the
           blanker on (the NB flag alone is not enough: the level must be > 0) */
        if (row == 0) ch = lm_nb_level_adjust(dir);
    } else if (lovl.win_kind == LM_WIN_NR) {
        /* v141: NR popup: NR strength (same step rules as the DSP window row) */
        if (row == 0) ch = lm_nr_strength_adjust(dir);
    } else if (lovl.win_kind == LM_WIN_MIC) {
        /* v141: MIC-COMP popup: both rows adjustable - row 0 microphone gain, row 1
           compressor level (no longer opened from the main screen since v178; kept alive).
           v180: the steps live in lm_mic_gain_adjust / lm_comp_level_adjust (shared with the
           MIC / COMP rows of the SSB BW window) */
        if (row == 0) ch = lm_mic_gain_adjust(dir);
        else if (row == 1) ch = lm_comp_level_adjust(dir);
    } else {
        /* v180: DSP window rows: 0 NR, 1 NB, 2 A-NOTCH (tap only), 3 NOTCH, 4 PEAK */
        switch (row) {
        case 0:     /* NR strength: same step rules as the classic NR control */
            ch = lm_nr_strength_adjust(dir);
            break;
        case 1:     /* v180: NB level (same rules as the old NB popup) */
            ch = lm_nb_level_adjust(dir);
            break;
        case 3: case 4: {   /* manual notch / peak frequency: 5 Hz per detent, clamped */
            const float32_t maxf = (ts.filters_p->sample_rate_dec == RX_DECIMATION_RATE_24KHZ) ? 10000.0f : 5000.0f;
            volatile ulong* pf = (row == 3) ? &ts.dsp.notch_frequency : &ts.dsp.peak_frequency;
            long v = (long)(*pf) + 5L * (long)dir;
            if (v > (long)maxf) v = (long)maxf;
            if (v < (long)MIN_PEAK_NOTCH_FREQ) v = (long)MIN_PEAK_NOTCH_FREQ;
            if ((ulong)v != *pf) {
                *pf = (ulong)v;
                AudioDriver_SetProcessingChain(ts.dmod_mode, false);
                ts.menu_var_changed = 1;
                ch = true;
            }
            break; }
        default:
            break;
        }
    }
    return ch;
}

/* DSP window: tap a row = switch that DSP function on (off when it is already active).
   v141: in the NB popup a tap on the row switches the noise blanker on/off (when switched on
   from OFF it gets a usable level of 5); in the NR popup a tap switches NR on/off with the
   same DSP-mode rules as the NR row of the DSP window. */
static void lm_win_tap_toggle(uint8_t row)
{
    if (lovl.win_kind == LM_WIN_NB) {
        if (row == 0) {
            lm_nb_toggle();
            lm_win_draw();
        }
        return;
    }
    if (lovl.win_kind == LM_WIN_NR) {
        if (row == 0) {
            lm_nr_toggle();
            lm_win_draw();
        }
        return;
    }
    if (lovl.win_kind != LM_WIN_DSP || row > 4) return;
    if (row == 1) {                     /* v180: NB row: same toggle as the old NB popup */
        lm_nb_toggle();
        lm_win_draw();
        return;
    }
    static const uint8_t tgt[4] = { DSP_SWITCH_NR, DSP_SWITCH_NOTCH, DSP_SWITCH_NOTCH_MANUAL, DSP_SWITCH_PEAK_FILTER };
    const uint8_t m = ts.dsp.mode;
    const uint8_t want = tgt[(row == 0) ? 0 : (uint8_t)(row - 1)];   /* rows 0, 2, 3, 4 -> NR, NOTCH, NOTCH MANUAL, PEAK */
    const bool on = (want == DSP_SWITCH_NR) ? (m == DSP_SWITCH_NR || m == DSP_SWITCH_NR_AND_NOTCH) : (m == want);
    if (on) {
        UiDriver_UpdateDSPmode(DSP_SWITCH_OFF);
        ts.menu_var_changed = 1;
    } else if (UiDriver_IsDspModeAllowed(want)) {
        UiDriver_UpdateDSPmode(want);
        ts.menu_var_changed = 1;
    }
    lm_win_draw();
}

static bool lm_win_touch(int px, int py, bool long_press)
{
    (void)long_press;
    lm_wrow_t r[5];
    const uint8_t n = lm_win_rows(r);
    uint16_t y, h;
    lm_win_geom(n, &y, &h);
    if (px < LM_WIN_X || px >= LM_WIN_X + LM_WIN_W || py < (int)y || py >= (int)(y + h)) {
        lm_win_close();
        return true;
    }
    const int top = (int)y + LM_WIN_TH + 2;
    if (py < top) return true;                          /* title strip: swallow */
    const int wrh = (int)lm_win_rh(n), wrg = (int)lm_win_rg(n);   /* v180: compact rows for 5 rows */
    const int row = (py - top) / (wrh + wrg);
    const int within = (py - top) % (wrh + wrg);
    if (row < 0 || row >= n || within >= wrh) return true;
    const uint8_t prev = lovl.win_sel;
    lovl.win_sel = (uint8_t)row;
    if (lovl.win_kind == LM_WIN_BW) {
        bool ch = false;
        if (row == 0) ch = lm_win_adjust(0, +1);        /* tap on BW = next filter, like the old BW pill */
        if (prev != (uint8_t)row) {                     /* only the two affected rows are repainted */
            lm_win_redraw_row(prev);
            lm_win_redraw_row((uint8_t)row);
        }
        if (ch) lm_win_redraw_value();
    } else if (lovl.win_kind == LM_WIN_MIC) {
        /* v141: MIC-COMP popup: a tap only selects the row (MIC or COMP) that the encoders /
           VFO knob adjust - both rows stay visible and adjustable */
        if (prev != (uint8_t)row) {
            lm_win_redraw_row(prev);
            lm_win_redraw_row((uint8_t)row);
        }
    } else {
        lm_win_tap_toggle((uint8_t)row);
    }
    return true;
}

/* ---------------------------------------------------- MENU 2 quick operating popup (v167)

   Operator's idea: a second menu in popup style, opened with a LONG PRESS of the physical
   MODE key (G1) on the modern main screen (short press still opens the tile menu). It holds
   the "essential operating" controls that are otherwise missing or buried in the tile menu:

     LOCK            frequency lock (protects the dial from accidental touches)
                     (TUNE was here until v178: it is on F5 / the bottom TUNE pill now)
     IN              TX input source: MIC -> L>L -> L>R -> DIG -> DIQ, the same cycle as the
                     classic IN encoder (DIG / DIQ are lit amber: digital work on USB)
     TX              transmit enable / practice mode (TX OFF lit amber)
     AGC             WDSP AGC mode: VLONG / LONG / SLOW / MED / FAST / OFF
     CW MSG          opens the CW keyer messages page (the same page as the tile menu CW MSG
                     tile: 6 messages, encoder/tap to pick, press to send)
     WF NOISE        waterfall noise cleaning WEAK / MEDIUM / HARD
     SCOPE           spectrum view DUAL -> WFALL -> SCOPE -> WF 3D -> DUAL

   v168: SPLIT (already on the main screen / long press on the frequency row) and SWR SWEEP
   (reached from tile menu page 2) were removed - 10 cells in a 5 x 2 grid.
   v169: BRIGHT removed and replaced by CW MSG (the operator's request; brightness stays in the
   tile menu Display group).
   v170: the two RIT cells were removed as well - RIT stays reachable through the encoder
   function assignment (the operator: "scoate din meniul2 rit-ul (il pot accesa altcumva)").
   The popup no longer touches ts.rit_value and the VFO knob / small encoders do nothing while
   it is open. The RIT indicator in the frequency block (v167: "RIT+60" instead of the band
   name, driven by ts.rit_value from the RIT encoder) stays.
   v176: opened with a LONG PRESS of F1 (physical) or a long press on the on-screen MENU pill
   (the physical MODE key is the mode-change key again; the tile menu stays on F1 short / MENU
   pill tap). Two cells were added now that CW DECODER and SPAN left the bottom row: CW DEC
   (the CW decoder on/off that used to be the "CW DEC" pill) and SPAN (the spectrum span that
   used to be the "SPAN" pill: tap cycles 48k .. 1.5k, long press = back to 48k).
   v178: the TUNE cell was removed (operator: "din meniu 2 scoate te rog tune, acuma il avem
   fizic pe tasta f5 si ecran") - TUNE is on F5 and on the bottom TUNE pill, both with the
   START/CANCEL confirmation.
   v181: SWR SWEEP is back as a MENU 2 cell (operator: "introdu in menu 2 si swr sweep si tot
   asa cu avertizare ca la tune") - tapping it closes MENU 2 and shows the same START/CANCEL
   confirmation card before the sweep transmits (the tile menu SWR SWEEP tile asks the same
   way now). 10 cells again, 5 x 2 grid (56 x 34 px, card 310 x 97 px):
     LOCK | IN | TX | AGC | CW MSG  /  CW DEC | W.NOISE | SCOPE | SPAN | SWR (value SWEEP).
   v181: selection with the encoders too (operator: "selectia sa se faca cu encoder si click
   encoder dar si cu touchscreen"): turning the VFO knob or any small encoder moves an amber
   selection frame across the cells (lovl.win_sel, wrapping), a short encoder button press
   activates the selected cell, a long press closes MENU 2; tapping a cell on the touchscreen
   selects AND runs it, as before. The popup stays on screen until closed (v168: no idle
   timeout): tap outside the card, a second long press of F1 / the MENU pill, the encoder long
   press, or opening another popup / the tile menu closes it. */
#define LM_M2_COLS      5
#define LM_M2_ROWS      2
#define LM_M2_N         (LM_M2_COLS * LM_M2_ROWS)
#define LM_M2_CW        56
#define LM_M2_CH        34
#define LM_M2_GAP       5
#define LM_M2_RGAP      5
#define LM_M2_PAD       5
#define LM_M2_TH        14
#define LM_M2_W         (2 * LM_M2_PAD + LM_M2_COLS * LM_M2_CW + (LM_M2_COLS - 1) * LM_M2_GAP)          /* 310 */
#define LM_M2_H         (LM_M2_TH + 5 + LM_M2_ROWS * LM_M2_CH + (LM_M2_ROWS - 1) * LM_M2_RGAP + 5)     /* 97 */

enum { LM_M2_LOCK = 0, LM_M2_IN, LM_M2_TX, LM_M2_AGC, LM_M2_CWMSG, LM_M2_CWDEC,
       LM_M2_WFNOISE, LM_M2_SCOPE, LM_M2_SPAN, LM_M2_SWR };

static const char* const lm_m2_in_lab[TX_AUDIO_NUM] = { "MIC", "L>L", "L>R", "DIG", "DIQ" };
static const char* const lm_m2_agc_lab[6] = { "VLONG", "LONG", "SLOW", "MED", "FAST", "OFF" };

static void lm_m2_geom(uint16_t* cx, uint16_t* cy)
{
    const uint16_t sy = lm_spec_y(), sb = lm_spec_bottom();
    *cx = (uint16_t)((LM_W - LM_M2_W) / 2);
    *cy = (uint16_t)(sy + ((sb - sy > LM_M2_H) ? ((sb - sy - LM_M2_H) / 2) : 0));
}

static void lm_m2_cell_rect(uint8_t i, uint16_t* x, uint16_t* y)
{
    uint16_t cx, cy;
    lm_m2_geom(&cx, &cy);
    const uint8_t r = (uint8_t)(i / LM_M2_COLS), c = (uint8_t)(i % LM_M2_COLS);
    *x = (uint16_t)(cx + LM_M2_PAD + c * (LM_M2_CW + LM_M2_GAP));
    *y = (uint16_t)(cy + LM_M2_TH + 5 + r * (LM_M2_CH + LM_M2_RGAP));
}

/* text of cell i: tiny label, 8x12 value, lit = solid amber (active / special state) */
static void lm_m2_cell_text(uint8_t i, const char** lab, char* val, size_t nv, bool* lit)
{
    *lit = false;
    *lab = "";
    val[0] = 0;
    switch (i) {
    case LM_M2_LOCK:
        *lab = "LOCK";
        snprintf(val, nv, "%s", ts.frequency_lock ? "ON" : "OFF");
        *lit = (ts.frequency_lock != 0);
        break;
    case LM_M2_IN:
        *lab = "IN";
        if (ts.tx_audio_source < TX_AUDIO_NUM) snprintf(val, nv, "%s", lm_m2_in_lab[ts.tx_audio_source]);
        else snprintf(val, nv, "?");
        *lit = (ts.tx_audio_source == TX_AUDIO_DIG || ts.tx_audio_source == TX_AUDIO_DIGIQ);
        break;
    case LM_M2_TX: {
        const bool dis = RadioManagement_IsTxDisabled();
        *lab = "TX";
        snprintf(val, nv, "%s", dis ? "OFF" : "ON");
        *lit = dis;
        break;
    }
    case LM_M2_AGC:
        *lab = "AGC";
        if (agc_wdsp_conf.mode < 6) snprintf(val, nv, "%s", lm_m2_agc_lab[agc_wdsp_conf.mode]);
        else snprintf(val, nv, "?");
        *lit = (agc_wdsp_conf.mode == 5);
        break;
    case LM_M2_CWMSG:
        *lab = "CW MSG";
        snprintf(val, nv, "%s", "KEYER");
        break;
    case LM_M2_CWDEC:
        *lab = "CW DEC";                         /* v176: the old bottom pill, now a MENU 2 cell */
        snprintf(val, nv, "%s", ts.cw_decoder_enable ? "ON" : "OFF");
        *lit = (ts.cw_decoder_enable != 0);
        break;
    case LM_M2_WFNOISE:
        *lab = "W.NOISE";                        /* 7 chars (49 px in the 8x8 tiny font): fits the 56 px cell */
        snprintf(val, nv, "%s", (ts.waterfall.noise == WATERFALL_NOISE_WEAK) ? "WEAK" :
                                 (ts.waterfall.noise == WATERFALL_NOISE_HARD) ? "HARD" : "MEDIUM");
        break;
    case LM_M2_SCOPE: {
        *lab = "SCOPE";
        const SpectrumMode_t m = UiDriver_GetSpectrumMode();
        if (m == SPECTRUM_DUAL) snprintf(val, nv, "%s", "DUAL");
        else if (m == SPECTRUM_SCOPE) snprintf(val, nv, "%s", "SCOPE");
        else snprintf(val, nv, "%s", ((ts.expflags2 & EXPFLAGS2_WFALL3D) != 0) ? "WF 3D" : "WFALL");
        break;
    }
    case LM_M2_SPAN: {                           /* v176: the old SPAN pill, now a MENU 2 cell */
        uint8_t m = sd.magnify;
        if (m >= (uint8_t)MAGNIFY_NUM) m = MAGNIFY_MIN;
        *lab = "SPAN";
        snprintf(val, nv, "%s", lm_span_txt[m]);
        *lit = (sd.magnify != 0);                /* lit while zoomed in (span < 48 kHz), like the pill was */
        break;
    }
    case LM_M2_SWR:                              /* v181: SWR sweep - action cell (asks START/CANCEL before keying) */
        *lab = "SWR";
        snprintf(val, nv, "%s", "SWEEP");
        break;
    default:
        break;
    }
}

/* one MENU 2 cell: tiny label + 8x12 value. lit = solid amber (active state, like the old
   pills); the selection frame (lovl.win_sel - moved by the encoders or touch, v181) is an
   amber outline over the dark track fill */
static void lm_m2_draw_cell(uint8_t i)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t bx, by;
    lm_m2_cell_rect(i, &bx, &by);
    const char* lab;
    char val[12];
    bool lit;
    lm_m2_cell_text(i, &lab, val, sizeof(val), &lit);
    const bool sel = (i == lovl.win_sel);
    const uint16_t brd = (lit || sel) ? C->value : C->btnbrd;
    const uint16_t fil = lit ? C->value : (sel ? C->track : C->btn);
    const uint16_t lfg = lit ? C->bg : (sel ? C->value : C->label);
    const uint16_t vfg = lit ? C->bg : (sel ? C->text : C->value);
    lm_round_panel(bx, by, LM_M2_CW, LM_M2_CH, 4, brd, fil, C->card);
    lm_text_c(bx, (uint16_t)(by + 5), LM_M2_CW, lab, lfg, fil, HH_F_TINY);
    lm_text_c(bx, (uint16_t)(by + 16), LM_M2_CW, val, vfg, fil, HH_F_SMALL);
}

static void lm_m2_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t cx, cy;
    lm_m2_geom(&cx, &cy);
    hh_begin();
    lm_round_panel(cx, cy, LM_M2_W, LM_M2_H, 7, C->cardbrd, C->card, C->bg);
    lm_fill((uint16_t)(cx + 4), (uint16_t)(cy + 3), (uint16_t)(LM_M2_W - 8), 14, C->title);
    lm_text_c(cx, (uint16_t)(cy + 4), LM_M2_W, "MENU 2", C->value, C->title, HH_F_SMALL);
    hh_end();
    for (uint8_t i = 0; i < LM_M2_N; i++) lm_m2_draw_cell(i);
}

/* v181: move the amber selection across the MENU 2 cells (encoder turns, dir +-1, wraps) and
   repaint only the two cells that changed */
static void lm_m2_cursor_move(int dir)
{
    if (dir == 0) return;
    const uint8_t prev = lovl.win_sel;
    int ns = (int)prev + ((dir > 0) ? 1 : -1);
    if (ns < 0) ns = LM_M2_N - 1;
    if (ns >= LM_M2_N) ns = 0;
    if ((uint8_t)ns == prev) return;
    lovl.win_sel = (uint8_t)ns;
    lm_m2_draw_cell(prev);
    lm_m2_draw_cell((uint8_t)ns);
}

/* cell under the point (0..LM_M2_N-1) or -1 */
static int lm_m2_hit(int px, int py)
{
    for (uint8_t i = 0; i < LM_M2_N; i++) {
        uint16_t bx, by;
        lm_m2_cell_rect(i, &bx, &by);
        if (px >= (int)bx && px < (int)(bx + LM_M2_CW) && py >= (int)by && py < (int)(by + LM_M2_CH)) return (int)i;
    }
    return -1;
}

static void lm_m2_close(void)
{
    if (lovl.kind != LM_OVL_MENU2) return;
    lovl.pend_vfo = 0;
    lovl.pend_dirty = 0;
    lovl.kind = LM_OVL_NONE;
    lm_draw_middle_force();
}

static void lm_m2_open(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return;
    if (lovl.kind == LM_OVL_SWR) return;
    if (lovl.kind == LM_OVL_MENU2) { lm_m2_close(); return; }
    if (lovl.kind != LM_OVL_NONE) lm_draw_middle_force();   /* clear the other popup under */
    lovl.kind = LM_OVL_MENU2;
    lovl.win_sel = 0;                   /* v181: selection starts on the first cell (encoder / touch cursor) */
    lovl.pend_vfo = 0;
    lovl.pend_dirty = 0;
    lm_m2_draw();
}

/* tap (or long press) on a MENU 2 cell */
static void lm_m2_act(uint8_t i, bool long_press)
{
    switch (i) {
    case LM_M2_LOCK: ts.frequency_lock = !ts.frequency_lock; break;
    case LM_M2_IN:
        ts.tx_audio_source = (uint8_t)((ts.tx_audio_source + 1u) % TX_AUDIO_NUM);
        ts.menu_var_changed = 1;
        break;
    case LM_M2_TX:
        UiDriver_ToggleTxDisable();
        break;
    case LM_M2_AGC:
        agc_wdsp_conf.mode = (uint8_t)((agc_wdsp_conf.mode >= 5) ? 0 : (agc_wdsp_conf.mode + 1));
        agc_wdsp_conf.switch_mode = 1;
        AudioDriver_AgcWdsp_Set();
        ts.menu_var_changed = 1;
        break;
    case LM_M2_CWMSG:
        lm_m2_close();                  /* popup closes (stops its carrier if any) */
        lm_cwmsg_open();                /* CW keyer messages page, same as the tile menu tile */
        return;
    case LM_M2_CWDEC:                   /* v176: CW decoder on/off (same as the old CW DEC pill) */
        lm_cwdec_toggle();
        break;
    case LM_M2_WFNOISE:
        ts.waterfall.noise = (uint8_t)((ts.waterfall.noise >= WATERFALL_NOISE_MAX) ? WATERFALL_NOISE_MIN : (ts.waterfall.noise + 1));
        ts.menu_var_changed = 1;
        break;
    case LM_M2_SCOPE:
        UiAction_ToggleWaterfallScopeDisplay();     /* redraws the middle under the popup */
        break;
    case LM_M2_SPAN:                    /* v176: same as the old SPAN pill: tap cycles 48k .. 1.5k,
                                           long press = back to the full 48 kHz span */
        if (long_press) {
            if (sd.magnify != MAGNIFY_MIN) {
                sd.magnify = MAGNIFY_MIN;
                UiDriver_SpectrumChangeLayoutParameters();
                ts.menu_var_changed = 1;
            }
        } else {
            sd.magnify = (uint8_t)(((uint16_t)sd.magnify + 1u) % (uint16_t)MAGNIFY_NUM);
            UiDriver_SpectrumChangeLayoutParameters();
            ts.menu_var_changed = 1;
        }
        break;
    case LM_M2_SWR:                     /* v181: SWR sweep from MENU 2 - close the popup and show the
                                           START/CANCEL warning on the main screen (like TUNE) */
        lm_m2_close();
        lm_conf_open_sweep();
        return;
    default:
        return;
    }
    lm_m2_draw();                       /* refresh the card (values / lit cells) */
}

/* ---------------------------------------------------- TX power chooser popup (v154)

   Operator's request: "5/4/3/2/1/0.5/0.2/0.1 si sa fie cu un popup pe ecran" - the discrete
   levels of the mchf_rf_power_levels[] ladder (5 W, 4 W, 3 W, 2 W, 1 W, 0.5 W, 0.2 W, 0.1 W)
   as a 2 x 4 grid of buttons in a small card over the spectrum area. Opened by tapping the
   PWR pill in the top bar (was: cycle through the levels); a tap on a button sets that power
   level (RadioManagement_SetPowerLevel), closes the popup and updates the top bar; a tap
   anywhere else (or the ~4 s timeout) closes it. FULL (max power) stays reachable in the
   classic UI / the classic power key - the popup offers the 8 levels asked for. */
#define LM_PWR_N        8
#define LM_PWR_COLS     4
#define LM_PWR_CW       66      /* button cell 66 x 34 */
#define LM_PWR_CH       34
#define LM_PWR_GAP      6
#define LM_PWR_PAD      8
#define LM_PWR_TH       16      /* title strip */
#define LM_PWR_CARD_W   (2 * LM_PWR_PAD + LM_PWR_COLS * LM_PWR_CW + (LM_PWR_COLS - 1) * LM_PWR_GAP)   /* 298 */
#define LM_PWR_CARD_H   (LM_PWR_TH + 8 + 2 * LM_PWR_CH + LM_PWR_GAP + 8)                               /* 106 */
#define LM_PWR_TIMEOUT  400u    /* ~4 s (ts.sysclock = 10 ms ticks) */

static const uint8_t lm_pwr_levels[LM_PWR_N] = {
    PA_LEVEL_HIGH, PA_LEVEL_4W, PA_LEVEL_3W, PA_LEVEL_MEDIUM,
    PA_LEVEL_LOW, PA_LEVEL_MINIMAL, PA_LEVEL_200MW, PA_LEVEL_100MW
};
static const char* const lm_pwr_labels[LM_PWR_N] = { "5W", "4W", "3W", "2W", "1W", "0.5W", "0.2W", "0.1W" };

static void lm_pwr_geom(uint16_t* cx, uint16_t* cy)
{
    const uint16_t sy = lm_spec_y(), sb = lm_spec_bottom();
    *cx = (uint16_t)((LM_W - LM_PWR_CARD_W) / 2);
    *cy = (uint16_t)(sy + ((sb - sy > LM_PWR_CARD_H) ? ((sb - sy - LM_PWR_CARD_H) / 2) : 0));
}

static void lm_pwr_cell_rect(uint8_t i, uint16_t* x, uint16_t* y)
{
    uint16_t cx, cy;
    lm_pwr_geom(&cx, &cy);
    const uint8_t r = (uint8_t)(i / LM_PWR_COLS), c = (uint8_t)(i % LM_PWR_COLS);
    *x = (uint16_t)(cx + LM_PWR_PAD + c * (LM_PWR_CW + LM_PWR_GAP));
    *y = (uint16_t)(cy + LM_PWR_TH + 8 + r * (LM_PWR_CH + LM_PWR_GAP));
}

static void lm_pwr_close(void)
{
    if (lovl.kind != LM_OVL_PWR) return;
    lovl.kind = LM_OVL_NONE;
    lm_draw_middle_force();
}

static void lm_pwr_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t cx, cy;
    lm_pwr_geom(&cx, &cy);
    hh_begin();
    lm_round_panel(cx, cy, LM_PWR_CARD_W, LM_PWR_CARD_H, 7, C->cardbrd, C->card, C->bg);
    lm_fill((uint16_t)(cx + 4), (uint16_t)(cy + 3), (uint16_t)(LM_PWR_CARD_W - 8), 14, C->title);
    lm_text_c(cx, (uint16_t)(cy + 4), LM_PWR_CARD_W, "TX POWER", C->value, C->title, HH_F_SMALL);
    hh_end();
    for (uint8_t i = 0; i < LM_PWR_N; i++) {
        uint16_t bx, by;
        lm_pwr_cell_rect(i, &bx, &by);
        const bool sel = ((uint8_t)ts.power_level == lm_pwr_levels[i]);
        const uint16_t brd = sel ? C->value : C->btnbrd;
        const uint16_t fil = sel ? C->value : C->btn;      /* current level: solid amber like a lit pill */
        const uint16_t fg = sel ? C->bg : C->btntxt;
        lm_round_panel(bx, by, LM_PWR_CW, LM_PWR_CH, 5, brd, fil, C->card);
        lm_text_c(bx, (uint16_t)(by + (LM_PWR_CH - 12) / 2), LM_PWR_CW, lm_pwr_labels[i], fg, fil, HH_F_SMALL);
    }
}

/* button cell under the point (0..LM_PWR_N-1) or -1 */
static int lm_pwr_hit(int px, int py)
{
    for (uint8_t i = 0; i < LM_PWR_N; i++) {
        uint16_t bx, by;
        lm_pwr_cell_rect(i, &bx, &by);
        if (px >= (int)bx && px < (int)bx + LM_PWR_CW && py >= (int)by && py < (int)by + LM_PWR_CH) return (int)i;
    }
    return -1;
}

/* apply button cell i: set the power level, close the popup, refresh the top bar (PWR text) */
static void lm_pwr_set(uint8_t i)
{
    if (i >= LM_PWR_N) return;
    RadioManagement_SetPowerLevel(ts.band_effective, (power_level_t)lm_pwr_levels[i]);
    lm_pwr_close();
    lm_draw_top(true);
}

/* open the chooser (PWR pill tap); a second tap on the pill closes it again */
static void lm_pwr_open(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return;
    if (lovl.kind == LM_OVL_SWR) return;
    if (lovl.kind == LM_OVL_PWR) { lm_pwr_close(); return; }
    if (lovl.kind == LM_OVL_MENU2) lm_m2_close();       /* v167: MENU 2 closes (and stops its carrier) */
    if (lovl.kind == LM_OVL_WIN || lovl.kind == LM_OVL_ENCPOP || lovl.kind == LM_OVL_TUNE) lm_draw_middle_force();   /* clear the old popup under */
    lovl.kind = LM_OVL_PWR;
    lovl.pwr_tick = ts.sysclock;
    lm_pwr_draw();
}

/* ---------------------------------------------------- TUNE / SWR SWEEP confirmation popup (v176, v181)

   Operator's request: with TUNE back on the F5 pill and on the physical F5 key, other users
   could press it with no antenna connected. Starting the tune carrier from the modern screen
   now asks first: a small card over the spectrum area - title "TUNE CARRIER", the question
   "ANTENNA CONNECTED?" and two buttons, START (amber) and CANCEL. The hook
   UiModern_ConfirmTune (called from UiAction_ToggleTuneMode before the carrier is switched on)
   covers the physical F5 short press, the on-screen TUNE pill and the tile menu TUNE tile
   (the MENU 2 TUNE cell was removed in v178); stopping an active carrier is never delayed.
   A second F5 press while
   the card is up closes it (cancel), as does CANCEL or a tap outside the card.
   v181: the same card (lovl.conf_kind = LM_CONF_SWEEP, title "SWR SWEEP", question
   "TX 17 POINTS - ANTENNA OK?") warns before the SWR sweep starts, from the MENU 2 SWR cell
   and from the tile menu SWR SWEEP tile (operator: "introdu in menu 2 si swr sweep si tot
   asa cu avertizare ca la tune"); START then runs lm_swr_start() on the main screen. */
#define LM_TC_W       220
#define LM_TC_H       68
#define LM_TC_BW      88
#define LM_TC_BH      26
#define LM_TC_BGAP    12
#define LM_TC_TH      14
#define LM_CONF_TUNE  0      /* START = tune carrier (UiDriver_ToggleTuneModeConfirmed) */
#define LM_CONF_SWEEP 1      /* START = SWR sweep (lm_swr_start) */

static void lm_tc_geom(uint16_t* cx, uint16_t* cy)
{
    const uint16_t sy = lm_spec_y(), sb = lm_spec_bottom();
    *cx = (uint16_t)((LM_W - LM_TC_W) / 2);
    *cy = (uint16_t)(sy + ((sb - sy > LM_TC_H) ? ((sb - sy - LM_TC_H) / 2) : 0));
}

static void lm_tc_btn_rect(uint8_t i, uint16_t* x, uint16_t* y)
{
    uint16_t cx, cy;
    lm_tc_geom(&cx, &cy);
    const uint16_t x0 = (uint16_t)(cx + (LM_TC_W - (2 * LM_TC_BW + LM_TC_BGAP)) / 2);
    *x = (uint16_t)(x0 + i * (LM_TC_BW + LM_TC_BGAP));
    *y = (uint16_t)(cy + LM_TC_TH + 6 + 14);     /* below the title strip + the question line */
}

static void lm_tc_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    const bool sweep = (lovl.conf_kind == LM_CONF_SWEEP);
    uint16_t cx, cy;
    lm_tc_geom(&cx, &cy);
    hh_begin();
    lm_round_panel(cx, cy, LM_TC_W, LM_TC_H, 7, C->cardbrd, C->card, C->bg);
    lm_fill((uint16_t)(cx + 4), (uint16_t)(cy + 3), (uint16_t)(LM_TC_W - 8), LM_TC_TH, C->title);
    lm_text_c(cx, (uint16_t)(cy + 4), LM_TC_W, sweep ? "SWR SWEEP" : "TUNE CARRIER", C->value, C->title, HH_F_SMALL);
    lm_text_c(cx, (uint16_t)(cy + 22), LM_TC_W, sweep ? "TX 17 POINTS - ANTENNA OK?" : "ANTENNA CONNECTED?",
              C->label, C->card, HH_F_TINY);
    hh_end();
    for (uint8_t i = 0; i < 2; i++) {
        uint16_t bx, by;
        lm_tc_btn_rect(i, &bx, &by);
        const bool start = (i == 0);
        const uint16_t brd = start ? C->value : C->btnbrd;
        const uint16_t fil = start ? C->value : C->btn;
        const uint16_t fg  = start ? C->bg : C->btntxt;
        lm_round_panel(bx, by, LM_TC_BW, LM_TC_BH, 5, brd, fil, C->card);
        lm_text_c(bx, (uint16_t)(by + (LM_TC_BH - 12) / 2), LM_TC_BW, start ? "START" : "CANCEL", fg, fil, HH_F_SMALL);
    }
}

/* button under the point: 0 = START, 1 = CANCEL, -1 = elsewhere on the card / outside */
static int lm_tc_hit(int px, int py)
{
    for (uint8_t i = 0; i < 2; i++) {
        uint16_t bx, by;
        lm_tc_btn_rect(i, &bx, &by);
        if (px >= (int)bx && px < (int)bx + LM_TC_BW && py >= (int)by && py < (int)by + LM_TC_BH) return (int)i;
    }
    return -1;
}

static void lm_tc_close(void)
{
    if (lovl.kind != LM_OVL_TUNE) return;
    lovl.kind = LM_OVL_NONE;
    lm_draw_middle_force();
}

static void lm_tc_open(uint8_t kind)
{
    lovl.kind = LM_OVL_TUNE;
    lovl.conf_kind = kind;
    lovl.pend_vfo = 0;
    lovl.pend_dirty = 0;
    lm_tc_draw();
}

/* v181: SWR SWEEP confirmation - the same START/CANCEL card as TUNE, kind SWEEP. Called from
   the MENU 2 SWR cell and from the tile menu SWR SWEEP tile (the sweep transmits the tune
   carrier over 17 points; the operator asked for the same warning as at TUNE). */
static void lm_conf_open_sweep(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return;
    if (lovl.kind == LM_OVL_SWR) return;
    if (lovl.kind == LM_OVL_MENU2) lm_m2_close();
    else if (lovl.kind == LM_OVL_WIN) lm_win_close();
    else if (lovl.kind == LM_OVL_PWR) lm_pwr_close();
    else if (lovl.kind != LM_OVL_NONE) lm_draw_middle_force();
    lm_tc_open(LM_CONF_SWEEP);
}

/* ---------------------------------------------------- SWR sweep (v140: 17 points x 10 kHz, +/-80 kHz) */

static uint8_t lm_swr_in_band(uint32_t f)
{
    const BandInfo* b = RadioManagement_GetBand(f);
    if (b == NULL || b->size == 0 || b->rx_only) return 0;   /* generic or RX-only band: no transmitting */
    return (uint8_t)((f >= b->tune && f <= b->tune + b->size) ? 1 : 0);
}

static void lm_swr_draw(void);

static void lm_swr_stop_tx(void)
{
    if (ts.tune) ts.tune = RadioManagement_Tune(false);
    lovl.sw_running = 0;
}

static void lm_swr_abort(void)
{
    if (lovl.kind != LM_OVL_SWR) return;
    if (lovl.sw_running) {
        lm_swr_stop_tx();
        df.tune_new = lovl.sw_orig;
    }
    lovl.kind = LM_OVL_NONE;
    lm_draw_middle_force();
}

static void lm_swr_start(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return;
    memset(lovl.sw_valid, 0, sizeof(lovl.sw_valid));
    memset(lovl.sw_val, 0, sizeof(lovl.sw_val));
    const uint32_t base = ((df.tune_new + 5000u) / 10000u) * 10000u;
    for (int i = 0; i < LM_SWR_PTS; i++) {
        int32_t f = (int32_t)base + (i - LM_SWR_PTS / 2) * (int32_t)LM_SWR_STEP;
        if (f < 100000) f = 100000;
        lovl.sw_freq[i] = (uint32_t)f;
    }
    lovl.kind = LM_OVL_SWR;
    lovl.sw_best = 0xFF;
    lovl.sw_idx = 0;
    lovl.sw_running = 0;
    lovl.sw_err = 0;
    lovl.sw_orig = df.tune_new;
    int first = -1;
    for (int i = 0; i < LM_SWR_PTS; i++) {
        if (lm_swr_in_band(lovl.sw_freq[i])) { first = i; break; }
    }
    if (ts.txrx_mode != TRX_MODE_RX) lovl.sw_err = 1;
    else if (RadioManagement_IsTxDisabled()) lovl.sw_err = 2;
    else if (ts.dmod_mode == DEMOD_SAM) lovl.sw_err = 3;
    else if (is_splitmode()) lovl.sw_err = 5;   /* TX VFO differs from the dial: the sweep would transmit elsewhere */
    else if (first < 0) lovl.sw_err = 4;
    if (lovl.sw_err != 0) { lm_swr_draw(); return; }
    ts.tune = RadioManagement_Tune(true);
    if (!ts.tune) { lovl.sw_err = 2; lm_swr_draw(); return; }
    lovl.sw_running = 1;
    lovl.sw_guard = ts.sysclock;
    lovl.sw_t0 = ts.sysclock;
    lovl.sw_idx = (uint8_t)first;
    df.tune_new = lovl.sw_freq[first];
    lm_swr_draw();
}

/* state machine: 350 ms of carrier per point, then one SWR reading (the value computed by
   RadioManagement_UpdatePowerAndVSWR from swrm.vswr), then the next frequency. Points outside
   the current ham band are never transmitted on: they are skipped (shown as "---"). */
static void lm_swr_tick(void)
{
    if (lovl.kind != LM_OVL_SWR || !lovl.sw_running) return;
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lovl.sw_guard) > 1500u || ts.txrx_mode != TRX_MODE_TX) {   /* watchdog / TX lost */
        lm_swr_abort();
        return;
    }
    if ((uint32_t)(now - lovl.sw_t0) < 35u) return;
    const int i = (int)lovl.sw_idx;
    const uint32_t f = lovl.sw_freq[i];
    const float pwr = swrm.fwd_pwr;
    const float swr = swrm.vswr;
    const bool ok = (lm_swr_in_band(f) != 0) && (pwr >= SWR_MIN_CALC_POWER) && (swr >= 1.0f) && (swr < 100.0f);
    uint16_t v = 0;
    if (ok) {
        float s = swr;
        if (s > 9.99f) s = 9.99f;
        v = (uint16_t)(s * 100.0f + 0.5f);
        if (v < 100u) v = 100u;
    }
    lovl.sw_val[i] = v;
    lovl.sw_valid[i] = ok ? 1 : 0;
    /* v140: best point tracked live so the graph highlights it while the sweep runs */
    if (ok && (lovl.sw_best == 0xFF || v < lovl.sw_val[lovl.sw_best])) lovl.sw_best = (uint8_t)i;
    int j = -1;
    for (int k = i + 1; k < LM_SWR_PTS; k++) {
        if (lm_swr_in_band(lovl.sw_freq[k])) { j = k; break; }
    }
    if (j < 0) {
        /* finished: carrier off, dial back to where it was, pick the best point */
        lm_swr_stop_tx();
        df.tune_new = lovl.sw_orig;
        lovl.sw_idx = LM_SWR_PTS;
        uint16_t best = 0xFFFF;
        lovl.sw_best = 0xFF;
        for (int k = 0; k < LM_SWR_PTS; k++) {
            if (lovl.sw_valid[k] && lovl.sw_val[k] > 0 && lovl.sw_val[k] < best) { best = lovl.sw_val[k]; lovl.sw_best = (uint8_t)k; }
        }
        lm_swr_draw();
        return;
    }
    lovl.sw_idx = (uint8_t)j;
    df.tune_new = lovl.sw_freq[j];
    lovl.sw_t0 = now;
    lm_swr_draw();
}

/* v140: SWR sweep GRAPH helpers. lm_swr_y maps an SWR value (x100) to a pixel row: 1.0 sits on
   the base line, 5.0 on the top grid line (values above 5.0 are clamped to the top).
   lm_swr_col gives the curve/point colour: green <= 1.5, yellow <= 2.5, red above. */
static int lm_swr_y(uint16_t v, uint16_t base, uint16_t top)
{
    if (v <= 100u) return (int)base;
    int y = (int)base - (int)(((uint32_t)(v - 100u) * (uint32_t)(base - top) + 200u) / 400u);
    if (y < (int)top) y = (int)top;
    if (y > (int)base) y = (int)base;
    return y;
}

static uint16_t lm_swr_col(const lm_cols_t* C, uint16_t v)
{
    return (v <= 150u) ? C->green : ((v <= 250u) ? C->yellow : C->red);
}

static void lm_swr_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    const uint16_t x = 4, y = lm_title_y(), w = LM_W - 8;
    const uint16_t h = (uint16_t)(lm_spec_bottom() - y + 1);
    lm_round_panel(x, y, w, h, 6, C->cardbrd, C->card, C->bg);
    lm_fill((uint16_t)(x + 4), (uint16_t)(y + 3), (uint16_t)(w - 8), 14, C->title);
    lm_text_c(x, (uint16_t)(y + 4), w, "SWR SWEEP", C->value, C->title, HH_F_SMALL);
    lm_text_r((uint16_t)(x + w - 8), (uint16_t)(y + 6), lovl.sw_running ? "TAP: STOP" : "TAP: CLOSE", C->label, C->title, HH_F_TINY);
    char st[48];
    if (lovl.sw_err != 0) {
        const char* m = "SWR SWEEP";
        switch (lovl.sw_err) {
        case 1: m = "RADIO IS TRANSMITTING"; break;
        case 2: m = "TX DISABLED"; break;
        case 3: m = "NOT AVAILABLE IN SAM"; break;
        case 4: m = "NOT IN A HAM BAND"; break;
        case 5: m = "SPLIT IS ON - TURN IT OFF"; break;
        default: break;
        }
        lm_text_c(x, (uint16_t)(y + 44), w, m, C->text, C->card, HH_F_SMALL);
        return;
    }
    /* v175: the sweep labels show the carrier frequency the TUNE tone really transmits on:
       in CW RX-offset display modes the raw VFO step sits one sidetone away from it, the same
       rule as the main frequency display (hh_cw_corrected_freq) */
    if (lovl.sw_running) {
        const uint32_t f = hh_cw_corrected_freq(lovl.sw_freq[lovl.sw_idx]);
        snprintf(st, sizeof(st), "MEASURING %lu.%03lu MHz (%u/%u)", (unsigned long)(f / 1000000u), (unsigned long)((f / 1000u) % 1000u), (unsigned)(lovl.sw_idx + 1), (unsigned)LM_SWR_PTS);
    } else if (lovl.sw_best != 0xFF) {
        const uint32_t f = hh_cw_corrected_freq(lovl.sw_freq[lovl.sw_best]);
        const uint16_t v = lovl.sw_val[lovl.sw_best];
        snprintf(st, sizeof(st), "BEST %lu.%03lu MHz  SWR %u.%02u", (unsigned long)(f / 1000000u), (unsigned long)((f / 1000u) % 1000u), (unsigned)(v / 100u), (unsigned)(v % 100u));
    } else {
        snprintf(st, sizeof(st), "NO READING (LOW POWER)");
    }
    lm_text_c(x, (uint16_t)(y + 19), w, st, C->text, C->card, HH_F_TINY);
    /* v140: SWR sweep GRAPH (line chart, antenna-analyser style) instead of the bar chart:
       x = frequency (17 samples, 10 kHz apart = 160 kHz span), y = SWR from 1.0 (base line) to
       5.0 (top grid line) with grid lines at 1.0/1.5/2.0/2.5/3.0/4.0/5.0 labelled at the left.
       Valid samples are joined by a 2 px line coloured by SWR (green/yellow/red), drawn as 3x3
       markers (best point 5x5 amber + its SWR value above it); samples outside the ham band
       are skipped (gap in the curve, never transmitted on); frequency labels under the axis
       every 4th sample (40 kHz: -80/-40/0/+40/+80 kHz). The whole chart is composed row by row
       in ONE bulk window (no big stack arrays). */
    const uint16_t px0 = (uint16_t)(x + 26);              /* y axis (room left for the SWR labels) */
    const uint16_t px1 = (uint16_t)(x + w - 24);          /* last sample column (room for its label) */
    const uint16_t ptop = (uint16_t)(y + 42);             /* SWR 5.0 grid line (10 px for labels above) */
    const uint16_t base = (uint16_t)(y + h - 16);         /* SWR 1.0 axis line */
    const uint16_t gy0 = (uint16_t)(y + 29);              /* bulk window top row */
    const uint16_t gy1 = (uint16_t)(base + 10);           /* bulk window bottom row (inclusive) */
    static const uint8_t tick_v[7] = { 10, 15, 20, 25, 30, 40, 50 };     /* SWR x10 */
    static const char* const tick_s[7] = { "1.0", "1.5", "2.0", "2.5", "3.0", "4.0", "5.0" };
    int xi[LM_SWR_PTS], yi[LM_SWR_PTS];
    for (int i = 0; i < LM_SWR_PTS; i++) {
        /* evenly spaced from px0 (first sample) to px1 (last sample): i * width / (N - 1) */
        xi[i] = (int)px0 + (i * (int)(px1 - px0) + (LM_SWR_PTS - 1) / 2) / (LM_SWR_PTS - 1);
        yi[i] = (lovl.sw_valid[i] && lovl.sw_val[i] > 0) ? lm_swr_y(lovl.sw_val[i], base, ptop) : -1;
    }
    const sFONT* tiny = UiLcdHy28_Font(HH_F_TINY);
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, w, gy0, (uint16_t)(gy1 - gy0 + 1));
    for (uint16_t ay = gy0; ay <= gy1; ay++) {
        uint16_t* row = lm_rowbuf;
        const int yj = (int)ay;
        for (uint16_t k = 0; k < w; k++) row[k] = C->card;
        if (ay <= base) {
            /* horizontal grid lines of the SWR scale (1.0 = the base line itself) */
            for (int t = 0; t < 7; t++) {
                if (yj == lm_swr_y((uint16_t)(tick_v[t] * 10), base, ptop)) {
                    const uint16_t gc = (t == 0) ? C->label : C->rulbrd;
                    for (int cx = (int)px0 - x; cx <= (int)px1 - x; cx++) row[cx] = gc;
                }
            }
            /* y axis (left) and x axis (bottom) */
            if (ay >= ptop) row[(int)px0 - x] = C->label;
            if (ay == base) {
                for (int cx = (int)px0 - x; cx <= (int)px1 - x; cx++) row[cx] = C->label;
            }
            /* curve: 2 px interpolated line between neighbouring valid samples */
            for (int i = 0; i + 1 < LM_SWR_PTS; i++) {
                if (yi[i] < 0 || yi[i + 1] < 0) continue;
                const int xa = xi[i], xb = xi[i + 1];
                const int ya = yi[i], yb = yi[i + 1];
                for (int cx = xa + 1; cx < xb; cx++) {
                    const int yv = ya + ((yb - ya) * (cx - xa) + (xb - xa) / 2) / (xb - xa);
                    if (yj == yv || yj == yv + 1) {
                        const int vv = (int)lovl.sw_val[i] +
                                       (((int)lovl.sw_val[i + 1] - (int)lovl.sw_val[i]) * (cx - xa) + (xb - xa) / 2) / (xb - xa);
                        row[cx - x] = lm_swr_col(C, (vv < 100) ? 100u : (uint16_t)vv);
                    }
                }
            }
            /* sample markers: 3x3, the best point 5x5 amber */
            for (int i = 0; i < LM_SWR_PTS; i++) {
                if (yi[i] < 0) continue;
                const bool best = (lovl.sw_best == (uint8_t)i);
                const int half = best ? 2 : 1;
                if (yj < yi[i] - half || yj > yi[i] + half) continue;
                const uint16_t mc = best ? C->value : lm_swr_col(C, lovl.sw_val[i]);
                for (int cx = xi[i] - half; cx <= xi[i] + half; cx++) {
                    if (cx >= (int)px0 && cx <= (int)px1) row[cx - x] = mc;
                }
            }
        }
        if (tiny != NULL) {
            /* SWR scale labels (right aligned to the y axis) */
            for (int t = 0; t < 7; t++) {
                const int ly = lm_swr_y((uint16_t)(tick_v[t] * 10), base, ptop) - 4;
                const int j = yj - ly;
                if (j >= 0 && j < 8) {
                    const int lx = (int)px0 - 3 - (int)lm_text_w(tick_s[t], HH_F_TINY);
                    lm_rowbuf_text(row, lx - x, j, tick_s[t], C->label, C->card, tiny);
                }
            }
            /* SWR value above the best point only (amber): with 17 samples (16 px apart) a
               number on every point would overlap the neighbours; the y scale + the BEST line
               give the values, the best point's number sits right on the marker */
            if (lovl.sw_best != 0xFF && (int)lovl.sw_best < LM_SWR_PTS && yi[lovl.sw_best] >= 0) {
                const int i = (int)lovl.sw_best;
                const uint16_t v = lovl.sw_val[i];
                char t[8];
                snprintf(t, sizeof(t), "%u.%u", (unsigned)(v / 100u), (unsigned)((v % 100u) / 10u));
                int ly = yi[i] - 11;
                if (ly < (int)gy0) ly = (int)gy0;
                const int j = yj - ly;
                if (j >= 0 && j < 8) {
                    const int tw = (int)lm_text_w(t, HH_F_TINY);
                    int lx = xi[i] - tw / 2;
                    if (lx < (int)x + 2) lx = (int)x + 2;
                    if (lx + tw > (int)(x + w) - 2) lx = (int)(x + w) - 2 - tw;
                    lm_rowbuf_text(row, lx - x, j, t, C->value, C->card, tiny);
                }
            }
            /* frequency labels under the axis every 4th sample (40 kHz): -80/-40/0/+40/+80 kHz;
               samples outside the ham band were never transmitted on and simply leave a gap */
            for (int i = 0; i < LM_SWR_PTS; i += 4) {
                char fl[12];
                const uint32_t f = hh_cw_corrected_freq(lovl.sw_freq[i]);   /* v175: as transmitted / displayed */
                snprintf(fl, sizeof(fl), "%lu.%03lu", (unsigned long)(f / 1000000u), (unsigned long)((f / 1000u) % 1000u));
                const int ly = (int)base + 2;
                const int j = yj - ly;
                if (j >= 0 && j < 8) {
                    const int tw = (int)lm_text_w(fl, HH_F_TINY);
                    int lx = xi[i] - tw / 2;
                    if (lx < (int)x + 2) lx = (int)x + 2;
                    if (lx + tw > (int)(x + w) - 2) lx = (int)(x + w) - 2 - tw;
                    lm_rowbuf_text(row, lx - x, j, fl, C->label, C->card, tiny);
                }
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* ---------------------------------------------------- overlay plumbing */

/* one pass of the pulse driven state (called from UiModern_Tick on the main screen) */
static void lm_overlay_tick(void)
{
    if (lovl.pend_dirty) {
        const int16_t st = lovl.pend_vfo;
        lovl.pend_vfo = 0;
        lovl.pend_dirty = 0;
        if (lovl.kind == LM_OVL_WIN && st != 0) {
            const int dir = (st < 0) ? -1 : 1;
            int n = (st < 0) ? -(int)st : (int)st;
            if (n > 8) n = 8;
            bool ch = false;
            while (n-- > 0) ch = lm_win_adjust(lovl.win_sel, dir) || ch;
            if (ch) lm_win_redraw_value();              /* value box only: no flicker */
        }
        if (lovl.kind == LM_OVL_MENU2 && st != 0) {
            /* v181: MENU 2 open: the VFO knob moves the amber selection across the cells
               (the detents are collected in the ISR and applied here) */
            const int dir = (st < 0) ? -1 : 1;
            int n = (st < 0) ? -(int)st : (int)st;
            if (n > 8) n = 8;
            while (n-- > 0) lm_m2_cursor_move(dir);
        }
    }
    if (lovl.kind == LM_OVL_WIN) {
        /* the content changed behind the window (mode switch from the physical MODE key, DSP
           mode switched elsewhere, ...): redraw; the spectrum is restored first when the number
           of rows changed (the new window can be larger than the old one) */
        char sig[128];
        lm_win_sig(sig, sizeof(sig));
        if (strcmp(sig, lovl.win_sig) != 0) {
            lm_wrow_t r[5];
            if (lm_win_rows(r) != lovl.win_rows_seen) lm_draw_middle_force();
            lm_win_draw();
        }
    }
    if (lovl.kind == LM_OVL_ENCPOP) {
        const uint8_t enc = lovl.ep_enc;
        if (enc < 3) {
            /* classic encoder state: style = enc_state >> 6 (ENC_STATE_BITS in ui_driver.c);
               styles 2/3 = TUNE_NORM / TUNE_CAROUSEL (hold = assign state) */
            const uint8_t style = (uint8_t)(ts.enc_state[enc] >> 6);
            if (style >= 2u) {
                /* v134: hold (assign) state: the popup stays on screen and keeps showing what
                   the knob selects (AGC, SQL, RIT, INPUT DIG IQ, ...) - it does not fade */
                lovl.ep_tick = ts.sysclock;
            }
            lm_encpop_update(enc, false);       /* follow the encoder slot / assignment changes */
        }
        if ((uint32_t)(ts.sysclock - lovl.ep_tick) > 120u) {
            lovl.kind = LM_OVL_NONE;
            lm_draw_middle_force();
        }
    } else if (lovl.kind == LM_OVL_PWR) {
        /* v154: the power chooser fades after ~4 s (the card sits over the frozen spectrum) */
        if ((uint32_t)(ts.sysclock - lovl.pwr_tick) > LM_PWR_TIMEOUT) {
            lovl.kind = LM_OVL_NONE;
            lm_draw_middle_force();
        }
    } else if (lovl.kind == LM_OVL_SWR) {
        lm_swr_tick();
    }
}

/* touch on the main screen while an overlay is up: true = consumed */
static bool lm_overlay_touch(int px, int py, bool long_press)
{
    if (lovl.kind == LM_OVL_TUNE) {
        /* v176: TUNE confirmation: START really switches the carrier on (same path as F5, no
           second confirmation); CANCEL or any tap outside the card closes it, nothing is keyed.
           v181: kind SWEEP - START runs the SWR sweep instead (lm_swr_start draws its page) */
        const int hit = lm_tc_hit(px, py);
        if (hit == 0) {
            const uint8_t ck = lovl.conf_kind;
            lovl.kind = LM_OVL_NONE;
            if (ck == LM_CONF_SWEEP) {
                lm_swr_start();
            } else {
                UiDriver_ToggleTuneModeConfirmed();
                lm_draw_middle_force();
            }
        } else {
            lm_tc_close();
        }
        return true;
    }
    if (lovl.kind == LM_OVL_MENU2) {
        /* v167: MENU 2: a tap on a cell runs its action (card stays, values update); a tap
           outside the card closes it. v181: the tapped cell also takes the selection frame
           (same cursor the encoders move) */
        const int hit = lm_m2_hit(px, py);
        if (hit >= 0) {
            lovl.win_sel = (uint8_t)hit;
            lm_m2_act((uint8_t)hit, long_press);
        } else {
            lm_m2_close();
        }
        return true;
    }
    if (lovl.kind == LM_OVL_PWR) {
        /* v154: tap a level button = set that power level and close; any other tap (the PWR pill
           again, outside the card, the pill row) closes the chooser */
        const int hit = lm_pwr_hit(px, py);
        if (hit >= 0) lm_pwr_set((uint8_t)hit);
        else lm_pwr_close();
        return true;
    }
    if (lovl.kind == LM_OVL_SWR) {
        if (lovl.sw_running) lm_swr_abort();
        else { lovl.kind = LM_OVL_NONE; lm_draw_middle_force(); }
        return true;
    }
    if (lovl.kind == LM_OVL_WIN) {
        /* v144: a tap on the bottom pill row while a popup is open acts on that pill:
           NB / NR pills TOGGLE their function right away (popup stays open, shows the new
           ON/OFF); the pill of the open BW / MIC-COMP popup closes it; another pill closes
           the current popup and its normal action runs (opens its own popup / FT8) */
        const uint16_t by = lm_btn_y(), bh = lm_btn_h();
        if (!lm_bcast_listening() && py >= (int)by && py < (int)(by + bh)) {
            lm_btn_layout();
            uint8_t act = 0xFF;
            for (int i = 0; i < (int)lm_btn_cur_n; i++) {
                if (px >= (int)lm_btn_x[i] && px < (int)lm_btn_x[i] + (int)lm_btn_wd(i)) {
                    act = lm_btn_cur_act[i];
                    break;
                }
            }
            if (act == LM_BA_NB || act == LM_BA_NR) {
                const uint8_t want = (act == LM_BA_NB) ? LM_WIN_NB : LM_WIN_NR;
                if (act == LM_BA_NB) lm_nb_toggle();
                else lm_nr_toggle();
                if (lovl.win_kind == want) {
                    lm_win_draw();                  /* same popup stays: show the new ON/OFF */
                } else {
                    lm_win_close();
                    lm_win_open(want);
                }
                lm_draw_buttons(false);
                return true;
            }
            if (act == LM_BA_BW || act == LM_BA_MICOMP) {
                const uint8_t want = (act == LM_BA_BW) ? LM_WIN_BW : LM_WIN_MIC;
                if (lovl.win_kind == want) { lm_win_close(); return true; }   /* same pill = close */
            }
            lm_win_close();
            return false;                       /* let the normal button handling run for this pill */
        }
        return lm_win_touch(px, py, long_press);
    }
    return false;
}

/* drop any overlay (leaving the main screen / opening the tile menu) */
static void lm_overlay_reset(void)
{
    if (lovl.kind == LM_OVL_SWR && lovl.sw_running) {
        lm_swr_stop_tx();
        df.tune_new = lovl.sw_orig;
    }
    lovl.sw_running = 0;
    lovl.kind = LM_OVL_NONE;
    lovl.pend_vfo = 0;
    lovl.pend_dirty = 0;
}

/* ---- hooks called from ui_driver.c (physical keys / encoders) ---- */

static bool lm_fsel_busy(void);     /* v139: frequency-list overlay up (struct fsel is declared below) */

/* physical BW key (short or long): open/toggle the BW window on the modern main screen */
bool UiModern_KeyBW(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return false;
    if (lovl.kind == LM_OVL_SWR) return true;
    if (lm_fsel_busy()) return true;                  /* v139: frequency list overlay open: swallow the key */
    lm_win_open(LM_WIN_BW);
    return true;
}

/* physical DSP key: open/toggle the DSP window (not in FM: there is no DSP there, as classic) */
bool UiModern_KeyDSP(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return false;
    if (lovl.kind == LM_OVL_SWR) return true;
    if (lm_fsel_busy()) return true;                  /* v139: frequency list overlay open: swallow the key */
    if (ts.dmod_mode == DEMOD_FM) return true;
    lm_win_open(LM_WIN_DSP);
    return true;
}

/* v156: physical power key (G3, short press) - on the modern main screen it opens / toggles the
   TX power chooser popup (5W..0.1W), the same popup as the PWR pill tap, instead of cycling
   through the levels; the long press (FULL power) stays unchanged */
bool UiModern_PowerKey(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return false;
    if (lovl.kind == LM_OVL_SWR) return true;         /* sweep owns the screen: swallow the key */
    if (lm_fsel_busy()) return true;                  /* frequency list overlay open: swallow the key */
    lm_pwr_open();                                    /* opens; a second press closes it again */
    return true;
}

/* v176: F1 LONG press - on the modern main screen it opens / toggles the MENU 2 quick operating
   popup (was the MODE key long press in v167; the physical MODE key is the mode-change key
   again). The tile menu stays on F1 short / on-screen MENU pill tap, MENU 2 on F1 long /
   MENU pill long press.
   Returns false when not on the modern main screen (classic F1 long keeps saving the config;
   in the tile menu F1 long also keeps the classic save). */
bool UiModern_Menu2Key(void)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return false;
    if (lovl.kind == LM_OVL_SWR) return true;         /* sweep owns the screen: swallow the key */
    if (lm_fsel_busy()) return true;                  /* frequency list overlay open: swallow the key */
    lm_m2_open();                                     /* opens; a second long press closes it */
    return true;
}

/* v176: TUNE confirmation hook - called from UiAction_ToggleTuneMode before the carrier is
   switched on. true = the start was intercepted (confirmation popup shown / key swallowed),
   the caller must not start the carrier; false = not ours (classic UI, handheld portrait,
   decoder pages), the carrier starts immediately as before. Stopping an active carrier never
   reaches this hook (it is only called when !ts.tune). */
bool UiModern_ConfirmTune(void)
{
    if (!UiModern_IsActive()) return false;
    if (lm.screen == LM_SCREEN_MENU) {
        lm_menu_close();                  /* TUNE tile / F5 in the tile menu: ask on the main screen */
    } else if (lm.screen != LM_SCREEN_MAIN) {
        return false;                     /* decoder pages keep the immediate F5 carrier */
    }
    if (lovl.kind == LM_OVL_SWR) return true;          /* sweep owns the carrier: swallow the key */
    if (lm_fsel_busy()) return true;                   /* frequency list overlay open: swallow the key */
    if (lovl.kind == LM_OVL_TUNE) { lm_tc_close(); return true; }   /* second F5 = cancel */
    if (lovl.kind == LM_OVL_MENU2) lm_m2_close();
    else if (lovl.kind == LM_OVL_WIN) lm_win_close();
    else if (lovl.kind == LM_OVL_PWR) lm_pwr_close();
    else if (lovl.kind == LM_OVL_ENCPOP) lm_draw_middle_force();    /* clear the encoder card under */
    lm_tc_open(LM_CONF_TUNE);
    return true;
}

/* v180: physical F2 in SSB (USB/LSB), AM, SAM, RTTY and PSK (DEMOD_DIGI) = the SPAN pill:
   short press cycles the spectrum span 48k -> 24k -> 12k -> 6k -> 3k -> 1.5k -> 48k, long
   press = back to the full 48 kHz span (same actions as LM_BA_SPAN / the SPAN pill). In CW
   F2 stays the CW TN / snap key; FM (not in the operator's list), the FT8 main view, the
   classic UI and the handheld portrait keep the classic F2 (snap). Returns false when not
   handled so the caller runs the classic snap action. */
bool UiModern_KeySpan(bool long_press)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return false;
    if (lmfm.on) return false;                            /* FT8 main view row is its own */
    if (ts.dmod_mode == DEMOD_CW || ts.dmod_mode == DEMOD_FM) return false;
    if (lovl.kind == LM_OVL_SWR) return true;             /* sweep owns the screen */
    if (lm_fsel_busy()) return true;                      /* frequency list overlay open */
    if (lovl.kind != LM_OVL_NONE) return true;            /* popup open: swallowed */
    if (!long_press) {
        sd.magnify = (uint8_t)(((uint16_t)sd.magnify + 1u) % (uint16_t)MAGNIFY_NUM);
        UiDriver_SpectrumChangeLayoutParameters();
        ts.menu_var_changed = 1;
    } else if (sd.magnify != MAGNIFY_MIN) {
        sd.magnify = MAGNIFY_MIN;
        UiDriver_SpectrumChangeLayoutParameters();
        ts.menu_var_changed = 1;
    }
    lm_draw_buttons(false);                               /* pill label SPAN 48k .. SPAN 1.5k */
    return true;
}

/* v132: the encoder BUTTONS on the modern main screen work like before v131 again (classic
   short press = next encoder function, hold = tune/assign state where the same knob selects
   the function, e.g. RIT for the encoder that acts as WPM, carousel if enabled): ui_driver.c
   calls UiModern_EncoderPress again as it did before. The turning popup below stays: whatever
   the encoder currently is (VOL / RFG / WPM / RIT / ...) is shown when it is turned. */

/* a small encoder was turned (classic rotation already done): show the VOL/RFG/WPM popup */
void UiModern_EncoderTurned(uint8_t enc)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_MAIN) return;
    if (lovl.kind == LM_OVL_WIN || lovl.kind == LM_OVL_SWR || lovl.kind == LM_OVL_PWR || lovl.kind == LM_OVL_MENU2 || lovl.kind == LM_OVL_TUNE) return;
    if (lm_fsel_busy()) return;                       /* v139: no VOL/RFG popup over the frequency list */
    lm_encpop_show(enc);
}

/* VFO (main) encoder while a window is open: collect the detents (audio ISR context), the
   main loop applies them in lm_overlay_tick; the radio does not tune underneath the popup */
bool UiModern_VfoEncoderStep(int8_t dir)
{
    if (!lm.active || lm.screen != LM_SCREEN_MAIN) return false;
    if (lovl.kind == LM_OVL_WIN) {
        if (dir != 0) { lovl.pend_vfo += dir; lovl.pend_dirty = 1; }
        return true;
    }
    if (lovl.kind == LM_OVL_MENU2) {
        /* v181: MENU 2 open: the VFO knob moves the amber selection across the cells (the
           detents are collected here and applied by the main loop, like the BW/DSP rows) */
        if (dir != 0) { lovl.pend_vfo += dir; lovl.pend_dirty = 1; }
        return true;
    }
    if (lovl.kind == LM_OVL_TUNE) return true;      /* v176: TUNE/SWR confirmation open: no tuning underneath */
    if (lovl.kind == LM_OVL_SWR) return true;
    return false;
}

bool UiModern_SweepBusy(void)
{
    return lm.active && lm.screen == LM_SCREEN_MAIN && lovl.kind == LM_OVL_SWR;
}

/* ------------------------------------------------ band + mode chooser (landscape) */
#define LM_BAND_COLS        6
#define LM_BAND_X0          6
#define LM_BAND_CELL_W      48
#define LM_BAND_GAP         4
#define LM_BAND_Y0          22
#define LM_BAND_Y1          154
#define LM_MODE_COLS        5
#define LM_MODE_CELL_W      58
#define LM_MODE_GAP         4
#define LM_MODE_Y0          162
#define LM_MODE_Y1          236

enum {
    LM_MODE_LSB = 0,
    LM_MODE_USB,
    LM_MODE_CWL,
    LM_MODE_CWU,
    LM_MODE_AM,
    LM_MODE_SAM,
    LM_MODE_FM,
    LM_MODE_RTTY,
    LM_MODE_PSK,
    LM_MODE_KINDS
};

static const char* const lm_mode_labels[LM_MODE_KINDS] = { "LSB", "USB", "CW L", "CW U", "AM", "SAM", "FM", "RTTY", "PSK" };
static uint8_t lm_mode_list[LM_MODE_KINDS];
static uint8_t lm_mode_n;

static const BandInfo* lm_band_items[MAX_BANDS];
static uint8_t lm_band_n;

static void lm_band_build(void)
{
    uint8_t n = 0;
    for (int pass = 0; pass < 2 && n == 0; pass++) {
        n = 0;
        for (int i = 0; i < MAX_BANDS; i++) {
            const BandInfo* bi = bandInfo[i];
            if (bi == NULL || bi->name == NULL || RadioManagement_IsGenericBand(bi)) continue;
            uint8_t bm = (uint8_t)bi->band_mode;
            if (bm >= MAX_BAND_NUM) continue;
#ifndef USE_MEMORY_MODE
            if (pass == 0 && !band_enabled[bm]) continue;
#endif
            if (n < MAX_BANDS) lm_band_items[n++] = bi;
        }
    }
    for (int a = 0; a < n; a++) {
        for (int b = a + 1; b < n; b++) {
            if (lm_band_items[b]->tune < lm_band_items[a]->tune) {
                const BandInfo* t = lm_band_items[a];
                lm_band_items[a] = lm_band_items[b];
                lm_band_items[b] = t;
            }
        }
    }
    lm_band_n = n;
}

static void lm_mode_build(void)
{
    uint8_t n = 0;
    lm_mode_list[n++] = LM_MODE_LSB;
    lm_mode_list[n++] = LM_MODE_USB;
    lm_mode_list[n++] = LM_MODE_CWL;
    lm_mode_list[n++] = LM_MODE_CWU;
    if (RadioManagement_IsApplicableDemodMode(DEMOD_AM)) lm_mode_list[n++] = LM_MODE_AM;
    if (RadioManagement_IsApplicableDemodMode(DEMOD_SAM)) lm_mode_list[n++] = LM_MODE_SAM;
    if (RadioManagement_IsApplicableDemodMode(DEMOD_FM)) lm_mode_list[n++] = LM_MODE_FM;
    if (RadioManagement_IsApplicableDemodMode(DEMOD_DIGI)) {
        lm_mode_list[n++] = LM_MODE_RTTY;
        lm_mode_list[n++] = LM_MODE_PSK;
    }
    lm_mode_n = n;
}

static bool lm_mode_is_current(uint8_t kind)
{
    switch (kind) {
    case LM_MODE_LSB:  return ts.dmod_mode == DEMOD_LSB;
    case LM_MODE_USB:  return ts.dmod_mode == DEMOD_USB;
    case LM_MODE_CWL:  return ts.dmod_mode == DEMOD_CW && ts.cw_lsb;
    case LM_MODE_CWU:  return ts.dmod_mode == DEMOD_CW && !ts.cw_lsb;
    case LM_MODE_AM:   return ts.dmod_mode == DEMOD_AM;
    case LM_MODE_SAM:  return ts.dmod_mode == DEMOD_SAM;
    case LM_MODE_FM:   return ts.dmod_mode == DEMOD_FM;
    case LM_MODE_RTTY: return ts.dmod_mode == DEMOD_DIGI && ts.digital_mode == DigitalMode_RTTY;
    case LM_MODE_PSK:  return ts.dmod_mode == DEMOD_DIGI && ts.digital_mode == DigitalMode_BPSK;
    default: return false;
    }
}

/* ---------------------------------------------------------------- band plan (v145)
   Mode <-> frequency segment linkage on every ham band (IARU R1 practice):
   - choosing a mode (chooser page, band+mode page, long press on the mode pill = cycle) jumps
     the dial into that mode's segment of the current band when it is outside it: CW -> CW
     segment, USB/LSB -> phone segment; already inside the segment = frequency untouched;
   - turning the VFO from USB/LSB into the CW segment switches the mode to CW, and turning
     from CW into the phone segment switches back to LSB (below 10 MHz) or USB (above); the
     CW sideband follows the current CW offset setting (RadioManagement_CalculateCWSidebandMode).
   Segments [lo, hi] in Hz; 0 = no such segment (30m phone in R1, 60m / 23cm / Gen untouched). */
typedef struct {
    uint8_t  band_mode;
    uint32_t cw_lo, cw_hi, cw_def;
    uint32_t ssb_lo, ssb_hi, ssb_def;
} lm_plan_t;

static const lm_plan_t lm_plan_tab[] = {
    { BAND_MODE_160,   1810000,   1838000,   1830000,   1843000,   2000000,   1850000 },
    { BAND_MODE_80,    3500000,   3570000,   3560000,   3600000,   3800000,   3650000 },
    { BAND_MODE_40,    7000000,   7040000,   7030000,   7050000,   7200000,   7100000 },
    { BAND_MODE_30,    10100000,  10130000,  10120000,  0,         0,         0       },
    { BAND_MODE_20,    14000000,  14070000,  14060000,  14112000,  14350000,  14200000 },
    { BAND_MODE_17,    18068000,  18095000,  18090000,  18105000,  18168000,  18130000 },
    { BAND_MODE_15,    21000000,  21070000,  21060000,  21110000,  21450000,  21300000 },
    { BAND_MODE_12,    24890000,  24915000,  24910000,  24930000,  24990000,  24950000 },
    { BAND_MODE_10,    28000000,  28070000,  28060000,  28190000,  29700000,  28500000 },
    { BAND_MODE_6,     50000000,  50100000,  50090000,  50100000,  52000000,  50150000 },
    { BAND_MODE_4,     70000000,  70100000,  70090000,  70100000,  70500000,  70150000 },
    { BAND_MODE_2,     144000000, 144150000, 144050000, 144150000, 144400000, 144300000 },
    { BAND_MODE_70,    432000000, 432100000, 432050000, 432100000, 432500000, 432200000 },
    { BAND_MODE_630,   472000,    479000,    475500,    0,         0,         0       },
    { BAND_MODE_2200,  135700,    137800,    136500,    0,         0,         0       },
};
#define LM_PLAN_N ((int)(sizeof(lm_plan_tab) / sizeof(lm_plan_tab[0])))

static struct {
    uint32_t last_f;
    uint8_t  primed;
} lm_plan_st;

static const lm_plan_t* lm_plan_get(uint8_t band_mode)
{
    for (int i = 0; i < LM_PLAN_N; i++)
        if (lm_plan_tab[i].band_mode == band_mode) return &lm_plan_tab[i];
    return NULL;
}

/* plan of the ham band containing f (NULL for generic / rx-only bands and non-ham frequencies) */
static const lm_plan_t* lm_plan_current(uint32_t f)
{
    if (f < 100000UL) return NULL;
    const BandInfo* b = RadioManagement_GetBand(f);
    if (b == NULL || b->size == 0 || b->rx_only) return NULL;
    if (!RadioManagement_FreqIsInBand(b, f)) return NULL;
    return lm_plan_get((uint8_t)b->band_mode);
}

/* after a mode was chosen by hand: jump into the chosen mode's segment when the dial is
   outside it (all ham bands; AM/FM/SAM/DIGI and modes without a segment stay on frequency) */
static void lm_plan_after_mode(uint8_t kind)
{
    if (ts.txrx_mode != TRX_MODE_RX) return;
    if (UiDriver_IsAuxTuning() || lm_bcast_listening()) return;
    const uint32_t f = df.tune_new;
    const lm_plan_t* p = lm_plan_current(f);
    if (p == NULL) return;
    uint32_t tgt = 0;
    if (kind == LM_MODE_CWL || kind == LM_MODE_CWU) {
        if (p->cw_lo != 0 && (f < p->cw_lo || f > p->cw_hi)) tgt = p->cw_def;
    } else if (kind == LM_MODE_LSB || kind == LM_MODE_USB) {
        if (p->ssb_lo != 0 && (f < p->ssb_lo || f > p->ssb_hi)) tgt = p->ssb_def;
    }
    if (tgt == 0 || tgt == f) return;
    const BandInfo* b = RadioManagement_GetBand(f);
    if (b == NULL || !RadioManagement_FreqIsInBand(b, tgt)) return;
    df.tune_new = tgt;
    /* v172: the plan targets (20m CW -> 14060.000) are frequencies the operator expects to
       read on screen; in CW RX-offset modes the VFO sits one sidetone away, so the raw target
       landed on screen as 14060.600 ("daca ii 14060 ii 14060 nu 14060.6") */
    if (kind == LM_MODE_CWL || kind == LM_MODE_CWU) df.tune_new = hh_cw_dial_for_display(tgt);
    lm_plan_st.last_f = df.tune_new;
    lm_plan_st.primed = 1;
}

/* VFO tuning across the band: entering the CW segment from USB/LSB switches to CW, entering
   the phone segment from CW switches back to LSB/USB (main screen, RX, no split, not while the
   FT8 main view or broadcast listening owns the radio) */
static void lm_plan_vfo_tick(void)
{
    if (!lm.active || lm.screen != LM_SCREEN_MAIN) return;
    if (lmfm.on) return;
    if (ts.txrx_mode != TRX_MODE_RX) return;
    if (is_splitmode()) return;
    if (UiDriver_IsAuxTuning() || lm_bcast_listening()) return;
    const uint32_t f = df.tune_new;
    if (!lm_plan_st.primed) { lm_plan_st.primed = 1; lm_plan_st.last_f = f; return; }
    if (f == lm_plan_st.last_f) return;
    lm_plan_st.last_f = f;
    const lm_plan_t* p = lm_plan_current(f);
    if (p == NULL) return;
    const bool in_cw  = (p->cw_lo != 0) && (f >= p->cw_lo) && (f <= p->cw_hi);
    const bool in_ssb = (p->ssb_lo != 0) && (f >= p->ssb_lo) && (f <= p->ssb_hi);
    const uint8_t m = ts.dmod_mode;
    if (in_cw && (m == DEMOD_USB || m == DEMOD_LSB)) {
        const uint32_t disp0 = hh_display_freq();  /* = the dial in SSB: the number on screen */
        ts.cw_lsb = RadioManagement_CalculateCWSidebandMode();
        UiDriver_SetDemodMode(DEMOD_CW);
        /* v173: the auto-switch keeps the shown frequency (14058 stays 14058, not 14058.6):
           the VFO takes the sidetone offset the CW RX-offset display expects */
        if (hh_cw_disp_mode()) df.tune_new = hh_cw_dial_for_display(disp0);
        lm_plan_st.last_f = df.tune_new;            /* the CW offset shift may move the dial */
        lm.scope_sig ^= 1u;
    } else if (in_ssb && m == DEMOD_CW) {
        const uint32_t disp0 = hh_display_freq();
        const bool had_off = hh_cw_disp_mode();
        UiDriver_SetDemodMode((f < 10000000UL) ? DEMOD_LSB : DEMOD_USB);
        if (had_off) df.tune_new = disp0;           /* v173: leave CW keeping the shown frequency */
        lm_plan_st.last_f = df.tune_new;
        lm.scope_sig ^= 1u;
    }
}

static void lm_apply_mode(uint8_t kind)
{
    /* v173: a mode change keeps the frequency shown on screen - entering or leaving the CW
       RX-offset display (screen = VFO +/- sidetone) must not add/subtract the sidetone from
       the number the operator set ("cand setez 14058 ii 14058 nu alte balarii") */
    const uint32_t disp0 = hh_display_freq();
    const bool had_off = hh_cw_disp_mode();
    switch (kind) {
    case LM_MODE_LSB: UiDriver_SetDemodMode(DEMOD_LSB); break;
    case LM_MODE_USB: UiDriver_SetDemodMode(DEMOD_USB); break;
    case LM_MODE_CWL: ts.cw_lsb = true;  UiDriver_SetDemodMode(DEMOD_CW); break;
    case LM_MODE_CWU: ts.cw_lsb = false; UiDriver_SetDemodMode(DEMOD_CW); break;
    case LM_MODE_AM:  UiDriver_SetDemodMode(DEMOD_AM); break;
    case LM_MODE_SAM: UiDriver_SetDemodMode(DEMOD_SAM); break;
    case LM_MODE_FM:  UiDriver_SetDemodMode(DEMOD_FM); break;
    case LM_MODE_RTTY: ts.digital_mode = DigitalMode_RTTY; UiDriver_SetDemodMode(DEMOD_DIGI); break;
    case LM_MODE_PSK:  ts.digital_mode = DigitalMode_BPSK; UiDriver_SetDemodMode(DEMOD_DIGI); break;
    default: break;
    }
    if (hh_cw_disp_mode()) df.tune_new = hh_cw_dial_for_display(disp0);   /* new mode: VFO +/- sidetone */
    else if (had_off) df.tune_new = disp0;                                 /* left the CW RX-offset display */
    lm_plan_after_mode(kind);                       /* v145: jump into the mode's band-plan segment */
}

static uint16_t lm_band_grid(uint8_t rows, uint16_t* y0)
{
    const uint16_t avail = (uint16_t)(LM_BAND_Y1 - LM_BAND_Y0);
    uint16_t h = (uint16_t)((avail - (uint16_t)(rows - 1u) * LM_BAND_GAP) / rows);
    if (h > 40) h = 40;
    const uint16_t total = (uint16_t)(rows * h + (rows - 1u) * LM_BAND_GAP);
    *y0 = (uint16_t)(LM_BAND_Y0 + (avail - total) / 2);
    return h;
}

static uint16_t lm_mode_grid(uint8_t rows, uint16_t* y0)
{
    const uint16_t avail = (uint16_t)(LM_MODE_Y1 - LM_MODE_Y0);
    uint16_t h = (uint16_t)((avail - (uint16_t)(rows - 1u) * LM_MODE_GAP) / rows);
    if (h > 30) h = 30;
    const uint16_t total = (uint16_t)(rows * h + (rows - 1u) * LM_MODE_GAP);
    *y0 = (uint16_t)(LM_MODE_Y0 + (avail - total) / 2);
    return h;
}

#define LM_MODE_X0  ((LM_W - (LM_MODE_COLS * LM_MODE_CELL_W + (LM_MODE_COLS - 1) * LM_MODE_GAP)) / 2)

static void lm_band_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    lm_band_build();
    lm_mode_build();
    const uint8_t btotal = (uint8_t)(lm_band_n + 2u);          /* bands + FREQ + BACK */
    const uint8_t brows = (uint8_t)((btotal + LM_BAND_COLS - 1u) / LM_BAND_COLS);
    uint16_t by0 = 0;
    const uint16_t bh = lm_band_grid(brows, &by0);
    const uint8_t mrows = (uint8_t)((lm_mode_n + LM_MODE_COLS - 1u) / LM_MODE_COLS);
    uint16_t my0 = 0;
    const uint16_t mh = lm_mode_grid(mrows, &my0);

    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, C->bg);
    lm_text(8, 3, "BAND", C->label, C->bg, HH_F_SMALL);
    {
        char mode[12], cur[24];
        lm_band_mode_text(mode, sizeof(mode));
        const BandInfo* b = (ts.band != NULL) ? ts.band : ts.band_effective;
        const char* band = (b != NULL && b->name != NULL) ? b->name : "";
        snprintf(cur, sizeof(cur), "%s %s", band, mode);
        lm_text_r((uint16_t)(LM_W - 8), 3, cur, C->value, C->bg, HH_F_SMALL);
    }
    lm_fill(0, 19, LM_W, 1, C->sep);
    lm_fill(8, 158, LM_W - 16, 1, C->sep);
    hh_end();
    for (uint8_t i = 0; i < btotal; i++) {
        const uint8_t col = (uint8_t)(i % LM_BAND_COLS);
        const uint8_t row = (uint8_t)(i / LM_BAND_COLS);
        const uint16_t x = (uint16_t)(LM_BAND_X0 + col * (LM_BAND_CELL_W + LM_BAND_GAP));
        const uint16_t y = (uint16_t)(by0 + row * (bh + LM_BAND_GAP));
        hh_begin();
        if (i < lm_band_n) {
            const BandInfo* bi = lm_band_items[i];
            const bool cur = (bi->band_mode == ts.band->band_mode);
            const uint16_t bg = cur ? C->value : C->card;
            const uint16_t brd = cur ? C->text : C->cardbrd;
            const uint16_t fg = cur ? C->bg : C->text;
            lm_round_panel(x, y, LM_BAND_CELL_W, bh, 4, brd, bg, C->bg);
            const uint16_t tw = lm_text_w(bi->name, HH_F_SMALL);
            lm_text((uint16_t)(x + (LM_BAND_CELL_W - tw) / 2), (uint16_t)(y + 3), bi->name, fg, bg, HH_F_SMALL);
            const VfoReg* vr = &vfo[get_active_vfo()].band[bi->band_mode];
            uint32_t f = vr->dial_value;
            if (f == 0 || f == 0xFFFFFFFFu) f = bi->tune;
            f = hh_band_mem_freq(f, vr->decod_mode, bi->band_mode);   /* v172: CW RX-offset as shown */
            char fb[12];
            hh_fmt_mhz(f, fb, sizeof(fb));
            const uint16_t fw = lm_text_w(fb, HH_F_TINY);
            lm_text((uint16_t)(x + (LM_BAND_CELL_W - fw) / 2), (uint16_t)(y + 21), fb,
                    cur ? C->bg : C->label, bg, HH_F_TINY);
        } else if (i == lm_band_n) {
            /* manual frequency entry keypad */
            lm_round_panel(x, y, LM_BAND_CELL_W, bh, 4, C->value, C->btn, C->bg);
            lm_text_c(x, (uint16_t)(y + ((int)bh - 12) / 2), LM_BAND_CELL_W, "FREQ", C->value, C->btn, HH_F_SMALL);
        } else {
            lm_round_panel(x, y, LM_BAND_CELL_W, bh, 4, C->btnbrd, C->btn, C->bg);
            lm_text_c(x, (uint16_t)(y + ((int)bh - 12) / 2), LM_BAND_CELL_W, "BACK", C->btntxt, C->btn, HH_F_SMALL);
        }
        hh_end();
    }
    for (uint8_t i = 0; i < lm_mode_n; i++) {
        const uint8_t col = (uint8_t)(i % LM_MODE_COLS);
        const uint8_t row = (uint8_t)(i / LM_MODE_COLS);
        const uint16_t x = (uint16_t)(LM_MODE_X0 + col * (LM_MODE_CELL_W + LM_MODE_GAP));
        const uint16_t y = (uint16_t)(my0 + row * (mh + LM_MODE_GAP));
        const uint8_t kind = lm_mode_list[i];
        const bool cur = lm_mode_is_current(kind);
        const uint16_t bg = cur ? C->value : C->card;
        const uint16_t brd = cur ? C->text : C->cardbrd;
        const uint16_t fg = cur ? C->bg : C->text;
        hh_begin();
        lm_round_panel(x, y, LM_MODE_CELL_W, mh, 4, brd, bg, C->bg);
        lm_text_c(x, (uint16_t)(y + ((int)mh - 12) / 2), LM_MODE_CELL_W, lm_mode_labels[kind], fg, bg, HH_F_SMALL);
        hh_end();
    }
}

static void lm_band_close(void)
{
    lm.screen = LM_SCREEN_MAIN;
    lm.last_tick = ts.sysclock;
    lm.last_spec_tick = ts.sysclock;
    lm_draw_all();
}

static void lm_band_open(void)
{
    if (lm.screen != LM_SCREEN_MAIN) return;
    lm_band_build();
    lm_mode_build();
    lm.screen = LM_SCREEN_BAND;
    lm_band_draw();
}

static void lm_band_touch(int px, int py, bool long_press)
{
    if (long_press) return;
    const uint8_t btotal = (uint8_t)(lm_band_n + 2u);
    const uint8_t brows = (uint8_t)((btotal + LM_BAND_COLS - 1u) / LM_BAND_COLS);
    uint16_t by0 = 0;
    const uint16_t bh = lm_band_grid(brows, &by0);
    for (uint8_t i = 0; i < btotal; i++) {
        const uint8_t col = (uint8_t)(i % LM_BAND_COLS);
        const uint8_t row = (uint8_t)(i / LM_BAND_COLS);
        const int x = LM_BAND_X0 + (int)col * (LM_BAND_CELL_W + LM_BAND_GAP);
        const int y = (int)by0 + (int)row * ((int)bh + LM_BAND_GAP);
        if (px >= x && px < x + LM_BAND_CELL_W && py >= y && py < y + (int)bh) {
            if (i < lm_band_n) {
                const uint8_t bm = (uint8_t)lm_band_items[i]->band_mode;
                if (lm_bcast_band_picked(bm)) {
                    /* broadcast listening: the saved HAM band = STOP LISTEN, any other band
                       leaves the broadcast tuning (never saved) and loads that band */
                } else if (bm != ts.band->band_mode) {
                    UiDriver_SelectBand(bm);
                }
                lm_band_draw();
            } else if (i == lm_band_n) {
                lm_freq_open();
            } else {
                lm_band_close();
            }
            return;
        }
    }
    const uint8_t mrows = (uint8_t)((lm_mode_n + LM_MODE_COLS - 1u) / LM_MODE_COLS);
    uint16_t my0 = 0;
    const uint16_t mh = lm_mode_grid(mrows, &my0);
    for (uint8_t i = 0; i < lm_mode_n; i++) {
        const uint8_t col = (uint8_t)(i % LM_MODE_COLS);
        const uint8_t row = (uint8_t)(i / LM_MODE_COLS);
        const int x = LM_MODE_X0 + (int)col * (LM_MODE_CELL_W + LM_MODE_GAP);
        const int y = (int)my0 + (int)row * ((int)mh + LM_MODE_GAP);
        if (px >= x && px < x + LM_MODE_CELL_W && py >= y && py < y + (int)mh) {
            lm_apply_mode(lm_mode_list[i]);
            lm_band_close();
            return;
        }
    }
}

/* ------------------------------------------------ quick mode chooser (LM_SCREEN_MODE)
   Tap the mode pill on the main screen ("UNDE AM AFISATA CASUTA CU MODUL DE LUCRU. CW SSB AM
   HAI SA IL FACE CU TOUCH. SA PUTEM SCHIMBA SI DE ACOLO MODUL DE LUCRU."): the applicable
   modes (same list as the MODE grid of the band page) as a grid of big tiles, the current mode
   lit amber. Tap a tile = apply that mode and return to the main screen; tap the header =
   cancel. Long press on the pill itself cycles to the next applicable mode directly. */
#define LM_MODE_PAGE_COLS   3
#define LM_MODE_PAGE_CELL_W 96
#define LM_MODE_PAGE_GAP    6
#define LM_MODE_PAGE_X0     ((LM_W - (LM_MODE_PAGE_COLS * LM_MODE_PAGE_CELL_W + (LM_MODE_PAGE_COLS - 1) * LM_MODE_PAGE_GAP)) / 2)
#define LM_MODE_PAGE_Y0     46
#define LM_MODE_PAGE_ROW_H  50
#define LM_MODE_PAGE_YGAP   8

static void lm_mode_page_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    lm_mode_build();
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, C->bg);
    lm_text(8, 3, "MODE", C->label, C->bg, HH_F_SMALL);
    {
        char mode[12], cur[24];
        lm_band_mode_text(mode, sizeof(mode));
        snprintf(cur, sizeof(cur), "%s %s", lm_band_name(), mode);
        lm_text_r((uint16_t)(LM_W - 8), 3, cur, C->value, C->bg, HH_F_SMALL);
    }
    lm_fill(0, 19, LM_W, 1, C->sep);
    lm_text_c(0, 222, LM_W, "Tap a mode, tap header to cancel", C->dimtxt, C->bg, HH_F_TINY);
    hh_end();
    for (uint8_t i = 0; i < lm_mode_n; i++) {
        const uint8_t col = (uint8_t)(i % LM_MODE_PAGE_COLS);
        const uint8_t row = (uint8_t)(i / LM_MODE_PAGE_COLS);
        const uint16_t x = (uint16_t)(LM_MODE_PAGE_X0 + col * (LM_MODE_PAGE_CELL_W + LM_MODE_PAGE_GAP));
        const uint16_t y = (uint16_t)(LM_MODE_PAGE_Y0 + row * (LM_MODE_PAGE_ROW_H + LM_MODE_PAGE_YGAP));
        const uint8_t kind = lm_mode_list[i];
        const bool cur = lm_mode_is_current(kind);
        const uint16_t bg = cur ? C->value : C->card;
        const uint16_t brd = cur ? C->text : C->cardbrd;
        const uint16_t fg = cur ? C->bg : C->text;
        hh_begin();
        lm_round_panel(x, y, LM_MODE_PAGE_CELL_W, LM_MODE_PAGE_ROW_H, 6, brd, bg, C->bg);
        lm_text_c(x, (uint16_t)(y + ((int)LM_MODE_PAGE_ROW_H - 12) / 2), LM_MODE_PAGE_CELL_W,
                  lm_mode_labels[kind], fg, bg, HH_F_SMALL);
        hh_end();
    }
}

static void lm_mode_page_open(void)
{
    if (lm.screen != LM_SCREEN_MAIN) return;
    lm_mode_build();
    lm.screen = LM_SCREEN_MODE;
    lm_mode_page_draw();
}

static void lm_mode_page_touch(int px, int py, bool long_press)
{
    if (py < 24) { lm_band_close(); return; }           /* tap the header = cancel */
    if (long_press) return;
    for (uint8_t i = 0; i < lm_mode_n; i++) {
        const uint8_t col = (uint8_t)(i % LM_MODE_PAGE_COLS);
        const uint8_t row = (uint8_t)(i / LM_MODE_PAGE_COLS);
        const int x = LM_MODE_PAGE_X0 + (int)col * (LM_MODE_PAGE_CELL_W + LM_MODE_PAGE_GAP);
        const int y = LM_MODE_PAGE_Y0 + (int)row * (LM_MODE_PAGE_ROW_H + LM_MODE_PAGE_YGAP);
        if (px >= x && px < x + LM_MODE_PAGE_CELL_W && py >= y && py < y + LM_MODE_PAGE_ROW_H) {
            const uint8_t kind = lm_mode_list[i];
            if (!lm_mode_is_current(kind)) lm_apply_mode(kind);
            lm_band_close();
            return;
        }
    }
}

/* long press on the mode pill: switch straight to the next applicable mode (same list order as
   the chooser) and redraw the main screen */
static void lm_mode_cycle(void)
{
    lm_mode_build();
    if (lm_mode_n == 0) return;
    uint8_t next = 0;
    for (uint8_t i = 0; i < lm_mode_n; i++) {
        if (lm_mode_is_current(lm_mode_list[i])) {
            next = (uint8_t)((i + 1u) % lm_mode_n);
            break;
        }
    }
    const uint8_t kind = lm_mode_list[next];
    if (!lm_mode_is_current(kind)) lm_apply_mode(kind);
    lm_band_close();
}

/* v176: physical MODE key (G1) on the modern main screen is the mode-change key again (it
   became the tile menu / MENU 2 key in v133/v167; those are back on F1 / the MENU pill).
   Short press = next applicable mode, the same list order as the touch mode chooser and the
   long press on the mode pill (lm_mode_cycle -> lm_apply_mode, which keeps the displayed
   frequency across the CW RX-offset, v173, and applies the v145 band-plan segment jump).
   Long press = alternative mode of the current family: LSB <-> USB and CW L <-> CW U through
   lm_apply_mode (same frequency-preserving path); AM/SAM/FM/DIGI fall back to the classic
   alternative-mode action (SAM sideband cycle, FM 5 kHz deviation, DIGI sideband).
   Returns false when not on the modern main screen (classic UI / handheld portrait keep the
   classic MODE key); true = handled or swallowed (tile menu, decoder pages, popups, sweep,
   frequency list, TX / tune / locked guards - same "no mode change" rules as classic). */
bool UiModern_KeyMode(bool alternative)
{
    if (!UiModern_IsActive()) return false;
    if (lm.screen != LM_SCREEN_MAIN) return true;            /* tile menu / pages: swallowed */
    if (lovl.kind == LM_OVL_SWR) return true;                /* sweep owns the screen */
    if (lm_fsel_busy()) return true;                         /* frequency list overlay open */
    if (lovl.kind != LM_OVL_NONE) return true;               /* popup open: swallowed */
    if (ts.tune || ts.txrx_mode != TRX_MODE_RX) return true; /* same guard as the classic key */
    if (!alternative) {
        lm_mode_cycle();
        return true;
    }
    lm_mode_build();
    uint8_t kind = 0xFF;
    for (uint8_t i = 0; i < lm_mode_n; i++) {
        if (lm_mode_is_current(lm_mode_list[i])) { kind = lm_mode_list[i]; break; }
    }
    uint8_t alt = 0xFF;
    switch (kind) {
    case LM_MODE_LSB: alt = LM_MODE_USB; break;
    case LM_MODE_USB: alt = LM_MODE_LSB; break;
    case LM_MODE_CWL: alt = LM_MODE_CWU; break;
    case LM_MODE_CWU: alt = LM_MODE_CWL; break;
    default: break;
    }
    if (alt != 0xFF) lm_apply_mode(alt);                     /* keeps the displayed frequency */
    else UiAction_ChangeDemodModeToAlternativeMode();        /* AM/SAM/FM/DIGI: classic alternative */
    return true;
}

/* ------------------------------------------------ manual frequency entry keypad (LM_SCREEN_FREQ) */
#define LMFQ_X0     12
#define LMFQ_W      96
#define LMFQ_Y0     96
#define LMFQ_H      32
#define LMFQ_XS     100
#define LMFQ_YS     36

static struct {
    char    dig[10];
    uint8_t len;
    char    msg[40];
    uint8_t msg_err;
    uint8_t cur_on;         /* encoder cursor visible on a keypad key */
    uint8_t key;            /* key under the cursor (row-major 0..11) */
    uint8_t dirty;          /* encoder moved in ISR: redraw in main loop */
    int16_t pend_steps;     /* accumulated encoder detents */
} lmfq;

static uint32_t lm_freq_value(void)
{
    uint32_t v = 0;
    for (uint8_t i = 0; i < lmfq.len; i++) v = v * 10u + (uint32_t)(lmfq.dig[i] - '0');
    return v;
}

static const char* lm_freq_key_label(int r, int c)
{
    static const char* const keys[4][3] = {
        { "1", "2", "3" }, { "4", "5", "6" }, { "7", "8", "9" }, { "DEL", "0", "OK" }
    };
    if (r < 0 || r > 3 || c < 0 || c > 2) return "";
    return keys[r][c];
}

static void lm_freq_draw_display(void)
{
    char buf[24];
    if (lmfq.len == 0) snprintf(buf, sizeof(buf), "0.000.000");
    else hh_fmt_freq_dots(lm_freq_value(), buf, sizeof(buf));
    hh_begin();
    lm_round_panel(6, 36, 308, 48, 6, LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    hh_end();
    lm_text_c(6, (uint16_t)(36 + (48 - 24) / 2), 308, buf, LM_COL_TEXT, LM_COL_CARD, HH_F_BIG);
    {
        char line[48];
        lm_pad_field(line, sizeof(line), lmfq.msg, 44);
        lm_text(6, 87, line, lmfq.msg_err ? LM_COL_ORANGE : LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    }
}

static void lm_freq_key_draw(int r, int c)
{
    const uint16_t x = (uint16_t)(LMFQ_X0 + c * LMFQ_XS);
    const uint16_t y = (uint16_t)(LMFQ_Y0 + r * LMFQ_YS);
    const char* lab = lm_freq_key_label(r, c);
    uint16_t fill = LM_COL_BTN, brd = LM_COL_BTNBRD, fg = LM_COL_BTNTXT;
    if (lmfq.cur_on && lmfq.key == (uint8_t)(r * 3 + c)) {
        /* encoder cursor on this key: amber outline, dark row (same style as the list cursor) */
        fill = LM_COL_TRACK; brd = LM_COL_VALUE; fg = LM_COL_VALUE;
    } else if (r == 3 && c == 2) { fill = LM_COL_OK; brd = LM_COL_GREEN; fg = LM_COL_TEXT; }
    else if (r == 3 && c == 0) { fg = LM_COL_ORANGE; }
    lm_round_panel(x, y, LMFQ_W, LMFQ_H, 5, brd, fill, LM_COL_BG);
    lm_text_c(x, (uint16_t)(y + (LMFQ_H - 12) / 2), LMFQ_W, lab, fg, fill, HH_F_SMALL);
}

/* encoder cursor: first turn shows it on the current key; further turns move it through the
   12 keys (row-major, wraps), redrawing only the old and the new key */
static void lm_freq_cursor_move(int steps)
{
    if (!lmfq.cur_on) {
        lmfq.cur_on = 1;
        lm_freq_key_draw(lmfq.key / 3, lmfq.key % 3);
        return;
    }
    if (steps == 0) return;
    int k = ((int)lmfq.key + steps) % 12;
    if (k < 0) k += 12;
    if ((uint8_t)k == lmfq.key) return;
    const uint8_t old = lmfq.key;
    lmfq.cur_on = 0;
    lm_freq_key_draw(old / 3, old % 3);
    lmfq.key = (uint8_t)k;
    lmfq.cur_on = 1;
    lm_freq_key_draw(lmfq.key / 3, lmfq.key % 3);
}

static void lm_freq_draw(void)
{
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    hh_end();
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    lm_draw_top(true);
    lm_text(6, 16, "FREQUENCY", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_text_r(314, 16, "ENTER Hz", LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 3; c++)
            lm_freq_key_draw(r, c);
    lm_freq_draw_display();
}

static void lm_freq_open(void)
{
    memset(&lmfq, 0, sizeof(lmfq));
    snprintf(lmfq.msg, sizeof(lmfq.msg), "Enter frequency in Hz (e.g. 14074000)");
    lm.screen = LM_SCREEN_FREQ;
    lm_freq_draw();
}

/* activate one keypad key (shared by touch and the encoder cursor) */
static void lm_freq_activate(int r, int c, bool long_press, bool flash)
{
    const uint16_t kx = (uint16_t)(LMFQ_X0 + c * LMFQ_XS);
    const uint16_t ky = (uint16_t)(LMFQ_Y0 + r * LMFQ_YS);
    const char* lab = lm_freq_key_label(r, c);
    lmfq.msg_err = 0;
    if (r == 3 && c == 0) {                         /* DEL (long = clear all) */
        if (long_press) lmfq.len = 0;
        else if (lmfq.len > 0) lmfq.len--;
        snprintf(lmfq.msg, sizeof(lmfq.msg), "%s", "Enter frequency in Hz (e.g. 14074000)");
        lm_freq_draw_display();
        if (flash) lm_tap_flash(kx, ky, LMFQ_W, LMFQ_H, lab, HH_F_SMALL);
        return;
    }
    if (r == 3 && c == 2) {                         /* OK */
        const uint32_t f = lm_freq_value();
        if (lmfq.len == 0 || f < 100000u || f > 60000000u) {
            snprintf(lmfq.msg, sizeof(lmfq.msg), "%s", "OUT OF RANGE: 0.100 - 60.000 MHz");
            lmfq.msg_err = 1;
            lm_freq_draw_display();
            if (flash) lm_tap_flash(kx, ky, LMFQ_W, LMFQ_H, lab, HH_F_SMALL);
            return;
        }
        const BandInfo* b = RadioManagement_GetBand(f);
        if (b != NULL && !RadioManagement_IsGenericBand(b) && b->band_mode < MAX_BANDS &&
            b->band_mode != ts.band->band_mode) {
            UiDriver_SelectBand((uint8_t)b->band_mode);
        }
        /* CW RX-offset modes show the signal frequency = VFO +/- sidetone (hh_display_freq):
           compensate the VFO so the frequency typed is exactly what the screen shows
           (14010.000, not 14010.600) */
        df.tune_new = hh_cw_dial_for_display(f);
        lm_band_close();
        return;
    }
    if (lab[0] >= '0' && lab[0] <= '9' && lmfq.len < 9) {
        lmfq.dig[lmfq.len++] = lab[0];
        snprintf(lmfq.msg, sizeof(lmfq.msg), "%s", "Enter frequency in Hz (e.g. 14074000)");
        lm_freq_draw_display();
    }
    if (flash) lm_tap_flash(kx, ky, LMFQ_W, LMFQ_H, lab, HH_F_SMALL);
}

static void lm_freq_touch(int px, int py, bool long_press)
{
    if (py < 31) { lm_band_close(); return; }       /* tap the header = cancel back to the main screen */
    if (py < LMFQ_Y0 || py >= LMFQ_Y0 + 4 * LMFQ_YS) return;
    {
        const int c0 = (px - LMFQ_X0) / LMFQ_XS;
        if (px < LMFQ_X0 || c0 < 0 || c0 > 2) return;
        if ((px - LMFQ_X0) % LMFQ_XS >= LMFQ_W) return;
    }
    const int r = (py - LMFQ_Y0) / LMFQ_YS;
    const int c = (px - LMFQ_X0) / LMFQ_XS;
    if ((py - LMFQ_Y0) % LMFQ_YS >= LMFQ_H) return;
    lm_freq_activate(r, c, long_press, true);
}

/* main-loop service for encoder detents collected in the audio ISR */
static void lm_freq_tick(void)
{
    if (!lmfq.dirty) return;
    lmfq.dirty = 0;
    const int steps = lmfq.pend_steps;
    lmfq.pend_steps = 0;
    if (steps != 0) lm_freq_cursor_move(steps);
}

/* encoder press: first press shows the cursor, short = activate the key under the cursor,
   long on DEL = clear all, long elsewhere = cancel/back to the main screen */
static bool lm_freq_encoder_press(bool long_press)
{
    if (!lmfq.cur_on) {
        lmfq.cur_on = 1;
        lm_freq_key_draw(lmfq.key / 3, lmfq.key % 3);
        return true;
    }
    const int r = (int)lmfq.key / 3;
    const int c = (int)lmfq.key % 3;
    if (long_press && !(r == 3 && c == 0)) {
        lm_band_close();
        return true;
    }
    lm_freq_activate(r, c, long_press, true);
    return true;
}


static void lm_button_action(int i, bool long_press)
{
    if (i < 0 || i >= (int)lm_btn_cur_n) return;
    switch (lm_btn_cur_act[i]) {
    case LM_BA_MENU:    /* v176: on-screen MENU pill = physical F1: tap opens/closes the tile menu,
                           long press opens/closes the MENU 2 popup (same as F1 long) */
        if (long_press) lm_m2_open();
        else UiModern_ToggleTileMenu();
        break;
    case LM_BA_FT8:     /* v137: start/stop the FT8/FT4 decoder on the main screen */
        lm_ft8main_toggle();
        break;
    case LM_BA_FT8PROTO:    /* FT8 <-> FT4 (restarts the decoder; list cleared, like the page) */
        if (lmfm.on) {
            Ft8_RxSetProtocol(Ft8_RxIsFt4() ? 0u : 1u);
            lmfm.wf_sig = 0xFFFFFFFFu;
            lmfm.tab_sig[0] = 0;
            lm_ft8main_force();
            lm_draw_buttons(false);
        }
        break;
    case LM_BA_HOLDCLR:     /* tap = clear the decode list; long press = HOLD (freeze the table) */
        if (long_press) {
            lmfm.hold = (uint8_t)(lmfm.hold ? 0 : 1);
            if (!lmfm.hold) lm_ft8main_force();
        } else {
            Ft8_RxClear();
            lmfm.hold = 0;
            lm_ft8main_force();
        }
        lm_draw_buttons(false);
        break;
    case LM_BA_FT8MAP:      /* full FT8 page, map view (receivers keeps running) */
        lm_ft8main_open_page(true);
        break;
    case LM_BA_FT8MI:       /* MY INFO editor, returns to the main screen when done */
        lm_ft8main_open_myinfo();
        break;
    case LM_BA_FT8LOG:      /* full FT8 page, list/log view */
        lm_ft8main_open_page(false);
        break;
    case LM_BA_FT8EXIT:     /* v139: leave the main-screen FT8 view (stop the decoder, normal
                               spectrum/waterfall back, the row returns to the single "FT8" pill) */
        lm_ft8main_toggle();
        break;
    /* v141: SSB row - popups like the encoder popup (same card, adjusted with any encoder or
       the VFO knob). BW = filter window; NB = noise blanker (on/off + level); NR = noise
       reduction (on/off + strength); MIC-COMP = both rows: mic gain + compressor level. The
       pill of the open popup is lit; tapping the same pill again closes it. */
    case LM_BA_SPAN:    /* v149: SPAN pill = the Touch menu SPAN setting (sd.magnify, formerly
                           Spectrum Magnify): tap cycles 48k -> 24k -> 12k -> 6k -> 3k -> 1.5k -> 48k
                           with the same engine setup as the menu/touch zoom (new zoom filters +
                           spectrum re-init), long press = back to the full 48 kHz span */
        if (long_press) {
            if (sd.magnify != MAGNIFY_MIN) {
                sd.magnify = MAGNIFY_MIN;
                UiDriver_SpectrumChangeLayoutParameters();
                ts.menu_var_changed = 1;
            }
        } else {
            sd.magnify = (uint8_t)(((uint16_t)sd.magnify + 1u) % (uint16_t)MAGNIFY_NUM);
            UiDriver_SpectrumChangeLayoutParameters();
            ts.menu_var_changed = 1;
        }
        lm_draw_buttons(false);
        break;
    case LM_BA_BW:
        lm_win_open(LM_WIN_BW);
        lm_draw_buttons(false);
        break;
    case LM_BA_NB:
        /* v144: the pill switches the noise blanker ON/OFF directly and opens its popup
           showing the new state (level still adjustable with the encoders / VFO knob) */
        lm_nb_toggle();
        lm_win_open(LM_WIN_NB);
        lm_draw_buttons(false);
        break;
    case LM_BA_NR:
        /* v144: the pill switches noise reduction ON/OFF directly and opens its popup */
        lm_nr_toggle();
        lm_win_open(LM_WIN_NR);
        lm_draw_buttons(false);
        break;
    case LM_BA_MICOMP:
        lm_win_open(LM_WIN_MIC);
        lm_draw_buttons(false);
        break;
    case LM_BA_CWTUNE:  /* CW TUNE / SNAP: zero-beat snap, same as the classic F2 key.
                           v157: the pill is a toggle now - while the snap is armed (pill lit)
                           a second tap cancels it; without a CW pulse the armed snap used to
                           stay lit forever (operator: "il apas o data si ramane cuplat ...
                           apas inca odata sa se dezactiveze") */
        if (sc.snap) {
            UiDriver_CancelSnap();
        } else {
            UiDriver_TriggerSnap();
        }
        lm_draw_buttons(false);
        break;
    case LM_BA_CWDEC:   /* v132: CW decoder on/off (the CW DECODE panel appears in place of the
                           waterfall box); v176: the pill left the CW row - the toggle moved into
                           MENU 2 (LM_M2_CWDEC), the case stays for completeness */
        lm_cwdec_toggle();
        lm_draw_buttons(false);
        break;
    case LM_BA_SPLIT:
        UiDriver_SetSplitMode(!is_splitmode());
        lm_refresh_periodic();
        break;
    case LM_BA_VFO:
        UiAction_ToggleVfoAB();
        lm_refresh_periodic();
        break;
    case LM_BA_CWMSG:
        lm_cwmsg_open();
        break;
    case LM_BA_TUNE:    /* tune carrier on/off (same as F5). v176: starting asks first (START /
                           CANCEL popup, see UiModern_ConfirmTune); stopping is immediate */
        UiDriver_ToggleTuneMode();
        lm_refresh_periodic();
        break;
    default:
        break;
    }
}

/* --------------------------------------------------------------- periodic */

static void lm_draw_all(void)
{
    const lm_cols_t* C = lm_cols_main();
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, C->bg);
    hh_end();
    lm.top_sig[0] = 0;
    lm.dbm_sig[0] = 0;
    lm.clock_sig[0] = 0;
    lm.freq_sig[0] = 0;
    lm.mode_sig[0] = 0;
    lm.meter_bar_sig[0] = 0;
    lm.meter_txt_sig[0] = 0;
    lm.meter_lab_seen = 0;
    lm.meter_bar_valid = 0;
    lm.ruler_sig[0] = 0;
    lm.dec_shown[0] = 0;
    lm.dec_show_seen = 0xFF;
    lm.freq_n_seen = 0xFF;
    lm.freq_sp_seen = 0xFF;
    lm.freq_vfo_seen = 0xFF;
    lm.freq_tx_seen = 0xFF;
    lm.rit_seen = 0x7FFF;
    lm.pill_w_seen = 0xFFFF;
    lm.meter_tx_seen = 0xFF;
    lm.underline_x = 0xFFFF;
    lm.freq_chars[0] = 0;
    lm.band_seen[0] = 0;
    lm_btn_row_sig[0] = 0;
    memset(lm.btn_seen, 0xFF, sizeof(lm.btn_seen));
    lm_draw_top(true);
    lm_panel_static();
    lm_draw_panel(true);
    lm_draw_freq_area();
    lm_draw_middle_force();
    lm_draw_buttons(true);
}

static void lm_refresh_periodic(void)
{
    /* an overlay (encoder popup, BW/DSP window, SWR sweep) covers the spectrum area: only the
       rows above and below it keep refreshing; the middle is repainted when it closes */
    if (lm_overlay_active()) {
        lm_draw_top(false);
        lm_draw_freq_area();
        if (lm.screen == LM_SCREEN_MAIN && !is_splitmode()) lm_draw_mode_pill();
        lm_draw_dsp_tag(false);         /* title band stays visible above the popup/window */
        lm_draw_step_tag(false);
        lm_draw_panel(false);
        lm_draw_buttons(false);
        return;
    }
    if (lmfm.on && ts.dmod_mode == DEMOD_CW) {
        /* v137: FT8 is USB - leaving the SSB modes stops the main-screen decoder */
        lmfm.on = 0;
        lmfm.hold = 0;
        lmfm.tab_sig[0] = 0;
        Ft8_RxStop();
        lm_draw_middle_force();
        lm_btn_row_sig[0] = 0;          /* pill row back to the CW set */
    }
    if (!lmfm.on) {
        /* v137: with the main-screen FT8 view on, the spectrum area belongs to the FT8 view
           (lm_ft8main_draw) - only the title tags and the chrome below are refreshed here */
        uint8_t view = hh_view_code();
        if (view != lm.view_seen) {
            lm.view_seen = view;
            UiSpectrum_Init();
            lm.scope_sig = 0;
            lm.wf_line_seen = 0xFFFFFFFFu;
            lm.ruler_sig[0] = 0;
            lm_draw_middle_force();
        }
    }
    if (!lmfm.on) {
        if (hh_touch_calibrated()) lm_draw_ruler(false);
        lm_draw_scope_dbm(false);
    }
    lm_draw_dsp_tag(false);
    lm_draw_step_tag(false);

    if (!lmfm.on) {
        /* decoder state: 0 off, 1 thin strip, 2 CW DECODE panel (v131). The panel is expanded
           again whenever the CW decoder is switched off or left, so it starts expanded */
        if (ts.dmod_mode != DEMOD_CW || !ts.cw_decoder_enable) lm_cwdec_collapsed = 0;
        const uint8_t dst = lm_dec_state();
        if (dst != lm.dec_show_seen) {
            lm_draw_middle_force();
        } else if (dst == 2) {
            char sig[160];
            lm_cwdec_sig(sig, sizeof(sig));
            if (strcmp(sig, lm.dec_shown) != 0) {
                snprintf(lm.dec_shown, sizeof(lm.dec_shown), "%s", sig);
                lm_specgeom_t g;
                lm_spec_geom(&g);
                uint16_t py0, ph0;
                lm_cwdec_rect(&g, &py0, &ph0);
                lm_cwdec_refresh(py0, ph0);     /* v141: partial repaint only (no panel flicker) */
            }
        } else if (dst == 1) {
            char txt[64];
            bool show;
            lm_decoder_text(txt, sizeof(txt), &show);
            if (strcmp(txt, lm.dec_shown) != 0) {
                lm_specgeom_t g;
                lm_spec_geom(&g);
                if (lm_dec_overlay_mode(&g)) lm_draw_waterfall_dec_line(g.wfall_y, g.wfall_h);
                else lm_draw_decoder(lm_decoder_y(&g), false);
            }
        }
    }

    lm_draw_top(false);
    lm_draw_freq_area();
    if (lm.screen == LM_SCREEN_MAIN && !is_splitmode()) lm_draw_mode_pill();
    lm_draw_panel(false);
    lm_draw_buttons(false);
}

/* ------------------------------------------------------------ touch / encoder */

void UiModern_HandleTouch(int16_t hr_x, int16_t hr_y, bool long_press)
{
    if (!UiModern_IsActive()) return;
    const int px = (int)hr_x, py = (int)hr_y;
    if (px < 0 || py < 0 || px >= LM_W || py >= LM_H) return;

    /* v139: FT8/FT4 frequency chooser overlay opened from the FT8 main view (tap on the
       frequency row): the list owns the touch; closing/applying it repaints the main screen */
    if (lm.screen == LM_SCREEN_MAIN && lm_fsel_busy()) {
        if (lm_fsel_touch(px, py)) lm_fsel_redraw_owner();
        return;
    }
    /* main-screen overlays (v131): SWR sweep / BW / DSP window own the touch while they are up */
    if (lm.screen == LM_SCREEN_MAIN && lm_overlay_touch(px, py, long_press)) return;

    if (lm.screen == LM_SCREEN_BAND) {
        lm_band_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_MODE) {
        lm_mode_page_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_MENU) {
        lm_menu_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_FT8) {
        lm_ft8_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_MYINFO) {
        lm_myinfo_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_COLORS) {
        lm_colors_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_SSTV) {
        lm_sstv_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_WSPR) {
        lm_wspr_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_WSPRRX) {
        lm_wrx_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_CWMSG) {
        lm_cwmsg_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_BCAST) {
        lm_bc_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_RTTY) {
        lm_rtty_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_NAVTEX) {
        lm_navtex_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_CWBEACON) {
        lm_cwb_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_IBP) {
        lm_ibp_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_HFDL) {
        lm_hfdl_touch(px, py, long_press);
        return;
    }
    if (lm.screen == LM_SCREEN_FREQ) {
        lm_freq_touch(px, py, long_press);
        return;
    }

    /* bottom touch buttons */
    if (py >= (int)lm_btn_y()) {
        if (py >= (int)lm_btn_y() + (int)lm_btn_h()) return;
        if (lm_bcast_listening()) {
            /* STOP LISTEN pill: back to the HAM band/frequency/mode from before the broadcast */
            if (px >= 64 && px < 256) {
                const uint16_t by = lm_btn_y(), bh = lm_btn_h();
                lm_bc_stop_listen();
                lm_draw_all();
                lm_tap_flash(64, by, 192, bh, "STOP LISTEN", HH_F_SMALL);
            }
            return;
        }
        lm_btn_layout();
        for (int i = 0; i < (int)lm_btn_cur_n; i++) {
            if (px >= (int)lm_btn_x[i] && px < (int)lm_btn_x[i] + (int)lm_btn_wd(i)) {
                lm_button_action(i, long_press);
                if (lm.active && lm.screen == LM_SCREEN_MAIN) {
                    lm_tap_flash(lm_btn_x[i], lm_btn_y(), lm_btn_wd(i), lm_btn_h(), lm_btn_cur_lab[i], HH_F_SMALL);
                }
                return;
            }
        }
        return;
    }
    /* status bar: PWR value opens the v154 TX power chooser popup (5/4/3/2/1/0.5/0.2/0.1 W);
       antenna/band opens the band chooser; the BCN indicator (while the CW beacon is armed)
       reopens the CW BEACON page */
    if (py < LM_PANEL_Y) {
        if (lm_style_blue()) {
            if (cwb.armed && px >= 96 && px < 126) {
                lm_cwb_open();
                return;
            }
            if (px >= 31 && px < 95) {
                lm_pwr_open();
            }
            return;
        }
        if (px >= 122 && px < 178) {
            lm_pwr_open();
            return;
        }
        if (px >= 178 && px < 222) {
            lm_band_open();
            return;
        }
        return;
    }
    /* S/Po meter panel: tap cycles the meter view (S-meter -> ALC -> AUD) */
    if (py < LM_FREQ_Y) {
        if (!long_press) lm_meter_next_view();
        return;
    }

    /* frequency block: the frequency row 42..67 ends right above the title band (69) - the old
       chip rows 69..99 are gone since v131 */
    if (py >= LM_FREQ_Y && py < (int)lm_title_y()) {
        /* v139: FT8 main view on: a tap on the frequency number opens the FT8 / FT4 frequency
           list (the mode pill at the right end keeps its own tap zone) */
        if (lmfm.on && !long_press && px < LM_PILL_HIT_X0) {
            lm_ft8main_fsel_open();
            return;
        }
        /* mode pill (right end of the frequency row): tap = mode chooser page, long press =
           next applicable mode directly */
        if (!is_splitmode() && px >= LM_PILL_HIT_X0) {
            if (long_press) lm_mode_cycle();
            else lm_mode_page_open();
            return;
        }
        if (long_press) {
            UiDriver_SetSplitMode(!is_splitmode());
            lm_draw_freq_area();
            return;
        }
        if (is_splitmode()) {
            /* v152: split is one line - left half (RX A/B) = band chooser, right half (TX) = swap VFO */
            if (px >= LM_W / 2) UiAction_ToggleVfoAB();
            else lm_band_open();
            lm_draw_freq_area();
            return;
        }
        lm_band_open();
        return;
    }
    /* title band: display only */
    if (py >= (int)lm_title_y() && py < (int)lm_spec_y()) return;
    /* v137: main-screen FT8 view: the spectrum area belongs to the decoder - taps there are
       swallowed (no tap-to-tune over the decode table); the bottom pills stay active */
    if (lmfm.on && py >= (int)lm_spec_y() && py < (int)lm_spec_bottom()) return;
    /* CW DECODE panel (v131): a tap on the panel collapses it to the old thin decoder strip;
       a tap on that strip expands the panel again (DEMOD_DIGI keeps the strip) */
    if (ts.dmod_mode == DEMOD_CW && (ts.cw_decoder_enable != 0) && !UiHandheld_3DModeActive() && !long_press) {
        lm_specgeom_t g;
        lm_spec_geom(&g);
        if (lm_cwdec_panel_on()) {
            uint16_t py0, ph0;
            lm_cwdec_rect(&g, &py0, &ph0);
            if (px >= 4 && px < LM_W - 4 && py >= (int)py0 && py < (int)(py0 + ph0)) {
                lm_cwdec_collapsed = 1;
                lm_draw_middle_force();
                return;
            }
        } else if (lm_cwdec_collapsed) {
            const uint16_t sy0 = g.wf_on ? (uint16_t)(g.wfall_y + g.wfall_h - LM_DEC_H)
                                         : (uint16_t)(g.scope_y + g.scope_h - LM_DEC_H);
            if (py >= (int)sy0 && py < (int)(sy0 + LM_DEC_H)) {
                lm_cwdec_collapsed = 0;
                lm_draw_middle_force();
                return;
            }
        }
    }
    /* spectrum / waterfall / ruler area: tap a signal to tune directly to that frequency
       (the display is centred on the tuning line, so x -> offset = (x - centre) * Hz/pixel);
       v181: in CW a LONG PRESS on the scope / waterfall toggles the CW decoder on/off (operator:
       "la modul cw ... daca tin apasat pe scope sau waterfall sa se activeze cw decoderul") */
    if (py >= (int)lm_spec_y() && py < (int)lm_spec_bottom()) {
        if (long_press) {
            if (ts.dmod_mode == DEMOD_CW) {
                lm_cwdec_toggle();
                lm_draw_middle_force();     /* CW DECODE panel appears / disappears */
            }
            return;
        }
        if (ts.txrx_mode == TRX_MODE_RX && sd.hz_per_pixel > 0.0f) {
            const float32_t dx = (float32_t)px - ((float32_t)LM_W / 2.0f - 0.5f);
            int32_t tgt = (int32_t)df.tune_new + (int32_t)lroundf(dx * sd.hz_per_pixel);
            tgt = ((tgt + 5) / 10) * 10;
            if (tgt < 100000L) tgt = 100000L;
            if (tgt > 60000000L) tgt = 60000000L;
            df.tune_new = (uint32_t)tgt;
            lm_draw_freq_area();
        }
        return;
    }
}



/* =====================================================================================
 **   Shared frequency chooser overlay (tap the frequency in the header of the decoder
 **   pages: FT8/FT4, SSTV, RTTY DWD, NAVTEX, HFDL). A scrollable list of frequencies
 **   with names (one page of 10 rows), the current frequency highlighted; tapping a
 **   row calls the page's apply callback (tune / switch mode / reset decoder) and
 **   closes the overlay. PREV/NEXT page through the list, BACK closes. The items are
 **   generated on the fly by the page's get callback (no RAM table).
 ** ===================================================================================== */
/* modern card list: 6 rounded cards (8x12 bold text) per page; y 36..196, buttons 201..235 */
#define LM_FSEL_ROWS     6
#define LM_FSEL_ROW_Y0   36
#define LM_FSEL_ROW_H    27     /* 25 px card + 2 px gap */
#define LM_FSEL_CARD_H   25
#define LM_FSEL_CARD_R   6
#define LM_FSEL_ROW_X    4
#define LM_FSEL_ROW_W    312
#define LM_FSEL_TXT_X    10     /* text inset from the card left edge */
#define LM_FSEL_TXT_MAX  36     /* 36 chars x 8 px = 288 px inside the 312 px card */
#define LM_FSEL_BTN_Y    201
#define LM_FSEL_BTN_H    34
#define LM_FSEL_BTN_NUM  3
static const uint8_t lm_fsel_btn_w[LM_FSEL_BTN_NUM] = { 96, 96, 98 };
static const char* const lm_fsel_btn_lab[LM_FSEL_BTN_NUM] = { "PREV", "NEXT", "BACK" };

typedef void (*lm_fsel_get_t)(int idx, char* text, size_t n, uint32_t* freq, uint8_t* arg, uint8_t* arg2);

static struct {
    uint8_t  active;
    uint8_t  page;
    uint16_t count;
    uint8_t  screen;
    uint8_t  cursor_on;         /* encoder cursor visible on a row */
    uint8_t  need_clear;        /* overlay just opened: clear the content area once */
    uint8_t  btn_valid;         /* bottom buttons already drawn for this overlay */
    uint8_t  dirty;             /* encoder moved cursor in ISR: redraw in main loop */
    int16_t  pend_steps;        /* accumulated encoder detents from the audio ISR */
    uint16_t cursor;            /* row index under the encoder cursor */
    char     title[24];
    lm_fsel_get_t get;
    void   (*apply)(uint8_t arg, uint8_t arg2);
} fsel;

static bool lm_fsel_busy(void)
{
    return fsel.active != 0;
}

static uint16_t lm_fsel_btn_x(int i)
{
    uint16_t total = 0;
    for (int k = 0; k < LM_FSEL_BTN_NUM; k++) total = (uint16_t)(total + lm_fsel_btn_w[k]);
    total = (uint16_t)(total + 4 * (LM_FSEL_BTN_NUM - 1));
    uint16_t x = (uint16_t)((LM_W - total) / 2);
    for (int k = 0; k < i; k++) x = (uint16_t)(x + lm_fsel_btn_w[k] + 4);
    return x;
}

static void lm_fsel_draw(void);

static void lm_fsel_open(uint8_t screen, const char* title, int count, lm_fsel_get_t get,
                         void (*apply)(uint8_t, uint8_t))
{
    fsel.active = 1;
    fsel.page = 0;
    fsel.cursor_on = 0;
    fsel.need_clear = 1;
    fsel.btn_valid = 0;
    fsel.dirty = 0;
    fsel.pend_steps = 0;
    fsel.cursor = 0;
    fsel.count = (uint16_t)((count < 0) ? 0 : count);
    fsel.screen = screen;
    fsel.get = get;
    fsel.apply = apply;
    snprintf(fsel.title, sizeof(fsel.title), "%s", (title != NULL) ? title : "");
}

static int lm_fsel_pages(void)
{
    int p = ((int)fsel.count + LM_FSEL_ROWS - 1) / LM_FSEL_ROWS;
    return (p < 1) ? 1 : p;
}

/* encoder cursor on the list: first turn shows it on the current frequency (or on the first
   row of the page), further turns move it through all entries (pages follow the cursor) */
static void lm_fsel_cursor_init(void)
{
    fsel.cursor_on = 1;
    if (fsel.count == 0) { fsel.cursor = 0; return; }
    int start = -1;
    for (int i = 0; i < (int)fsel.count; i++) {
        char text[48] = "";
        uint32_t freq = 0;
        uint8_t arg = 0, arg2 = 0;
        if (fsel.get != NULL) fsel.get(i, text, sizeof(text), &freq, &arg, &arg2);
        if (freq != 0 && df.tune_new == freq) { start = i; break; }
    }
    if (start < 0) start = (int)fsel.page * LM_FSEL_ROWS;
    if (start >= (int)fsel.count) start = 0;
    fsel.cursor = (uint16_t)start;
    fsel.page = (uint8_t)(fsel.cursor / LM_FSEL_ROWS);     /* cursor row may be on a later page */
}

/* clip a list line to the card text width (".." when cut) so 8x12 text never runs over the border */
static void lm_fsel_fit(char* out, size_t n, const char* in, int maxch)
{
    if (n == 0) return;
    out[0] = 0;
    if (in == NULL) return;
    const int l = (int)strlen(in);
    if (l <= maxch) { snprintf(out, n, "%s", in); return; }
    int keep = (maxch > 2) ? maxch - 2 : maxch;
    if (keep > (int)n - 3) keep = (int)n - 3;
    if (keep < 0) keep = 0;
    if (keep > 0) memcpy(out, in, (size_t)keep);
    out[keep] = 0;
    if (maxch > 2) { out[keep] = '.'; out[keep + 1] = '.'; out[keep + 2] = 0; }
}

/* card colours: normal card / amber = current frequency / amber outline = encoder cursor */
static void lm_fsel_colors(bool cur, bool sel, uint16_t* fill, uint16_t* brd, uint16_t* fg)
{
    *fill = cur ? LM_COL_VALUE : LM_COL_CARD;
    *brd = cur ? LM_COL_VALUE : LM_COL_CARDBRD;
    *fg = cur ? LM_COL_BG : LM_COL_TEXT;
    if (sel) {
        *fill = LM_COL_TRACK;
        *brd = LM_COL_VALUE;
        *fg = cur ? LM_COL_VALUE : LM_COL_TEXT;
    }
}

/* one pixel row (j = 0..LM_FSEL_CARD_H-1) of a rounded list card placed at x0 in row[]:
   1 px border, fill, and 8x12 bold text vertically centred */
static void lm_fsel_card_row(uint16_t* row, int rw, int x0, int j, const char* text,
                             uint16_t brd, uint16_t fill, uint16_t fg)
{
    lm_row_pill(row, rw, x0, 0, LM_FSEL_ROW_W, LM_FSEL_CARD_H, LM_FSEL_CARD_R, j, brd, fill, LM_COL_BG);
    const int ty = (LM_FSEL_CARD_H - 12) / 2;
    if (j >= ty && j < ty + 12) {
        lm_row_text_font(row, rw, x0 + LM_FSEL_TXT_X, ty, j, text, fg, fill, HH_F_SMALL);
    }
}

/* one list card composed row by row and written in ONE bulk window */
static void lm_fsel_draw_row(int idx, int r, bool sel)
{
    const uint16_t y = (uint16_t)(LM_FSEL_ROW_Y0 + r * LM_FSEL_ROW_H);
    if (y + LM_FSEL_CARD_H > LM_H) return;
    const bool valid = (idx >= 0 && idx < (int)fsel.count && fsel.get != NULL);
    char text[48] = "", fit[48] = "";
    uint32_t freq = 0;
    uint8_t arg = 0, arg2 = 0;
    if (valid) fsel.get(idx, text, sizeof(text), &freq, &arg, &arg2);
    const bool cur = valid && (freq != 0 && df.tune_new == freq);
    uint16_t fill, brd, fg;
    lm_fsel_colors(cur, sel, &fill, &brd, &fg);
    lm_fsel_fit(fit, sizeof(fit), text, LM_FSEL_TXT_MAX);
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(LM_FSEL_ROW_X, LM_FSEL_ROW_W, y, LM_FSEL_CARD_H);
    for (int j = 0; j < LM_FSEL_CARD_H; j++) {
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < LM_FSEL_ROW_W; k++) row[k] = LM_COL_BG;
        if (valid) lm_fsel_card_row(row, LM_FSEL_ROW_W, 0, j, fit, brd, fill, fg);
        UiLcdHy28_BulkPixel_PutBuffer(row, LM_FSEL_ROW_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* page counter in the title bar: amber pill "page/pages" at the right */
static void lm_fsel_draw_counter(void)
{
    const int pages = lm_fsel_pages();
    char pg[16];
    snprintf(pg, sizeof(pg), "%u/%u", (unsigned)(fsel.page + 1), (unsigned)pages);
    const uint16_t px = 270, pw = 44, py = 15, ph = 14;
    lm_round_panel(px, py, pw, ph, 7, LM_COL_VALUE, LM_COL_VALUE, LM_COL_TITLE);
    lm_text_c(px, (uint16_t)(py + (ph - 8) / 2), pw, pg, LM_COL_BG, LM_COL_VALUE, HH_F_TINY);
}

/* whole page of list cards composed row by row in ONE bulk window (page changes / full draws):
   no clear-then-redraw sequence -> no flicker when paging through the frequency list */
static void lm_fsel_draw_rows_all(void)
{
    const int total_h = (LM_FSEL_ROWS - 1) * LM_FSEL_ROW_H + LM_FSEL_CARD_H;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, LM_FSEL_ROW_Y0, (uint16_t)total_h);
    for (int r = 0; r < LM_FSEL_ROWS; r++) {
        const int idx = (int)fsel.page * LM_FSEL_ROWS + r;
        const bool valid = (idx >= 0 && idx < (int)fsel.count && fsel.get != NULL);
        char text[48] = "", fit[48] = "";
        uint32_t freq = 0;
        uint8_t arg = 0, arg2 = 0;
        if (valid) fsel.get(idx, text, sizeof(text), &freq, &arg, &arg2);
        const bool cur = valid && (freq != 0 && df.tune_new == freq);
        const bool sel = (valid && fsel.cursor_on && idx == (int)fsel.cursor);
        uint16_t fill, brd, fg;
        lm_fsel_colors(cur, sel, &fill, &brd, &fg);
        lm_fsel_fit(fit, sizeof(fit), text, LM_FSEL_TXT_MAX);
        const int nrows = (r == LM_FSEL_ROWS - 1) ? LM_FSEL_CARD_H : LM_FSEL_ROW_H;
        for (int cj = 0; cj < nrows; cj++) {
            uint16_t* row = lm_rowbuf;
            for (int k = 0; k < LM_W; k++) row[k] = LM_COL_BG;
            if (valid && cj < LM_FSEL_CARD_H) {
                lm_fsel_card_row(row, LM_W, LM_FSEL_ROW_X, cj, fit, brd, fill, fg);
            }
            UiLcdHy28_BulkPixel_PutBuffer(row, LM_W);
        }
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

static void lm_fsel_draw_buttons(void)
{
    const int pages = lm_fsel_pages();
    const uint16_t ty = (uint16_t)(LM_FSEL_BTN_Y + (LM_FSEL_BTN_H - 12) / 2);
    for (int i = 0; i < LM_FSEL_BTN_NUM; i++) {
        const uint16_t x = lm_fsel_btn_x(i), w = lm_fsel_btn_w[i];
        const bool dis = (i < 2 && pages <= 1);
        const uint16_t fg = dis ? LM_COL_DIMTXT : LM_COL_BTNTXT;
        lm_round_panel(x, LM_FSEL_BTN_Y, w, LM_FSEL_BTN_H, 6, LM_COL_BTNBRD, LM_COL_BTN, LM_COL_BG);
        lm_text_c(x, ty, w, lm_fsel_btn_lab[i], fg, LM_COL_BTN, HH_F_SMALL);
    }
}

static void lm_fsel_cursor_move(int dir)
{
    if (!fsel.cursor_on) {
        const uint8_t old_page = fsel.page;
        lm_fsel_cursor_init();
        if (fsel.page != old_page) {
            lm_fsel_draw();                     /* cursor landed on another page */
        } else {
            lm_fsel_draw_row((int)fsel.cursor, (int)fsel.cursor - (int)fsel.page * LM_FSEL_ROWS, true);
        }
        return;
    }
    if (fsel.count == 0) return;
    const int old_idx = (int)fsel.cursor;
    const uint8_t old_page = fsel.page;
    int ni = old_idx + ((dir > 0) ? 1 : -1);
    if (ni < 0) ni = (int)fsel.count - 1;
    if (ni >= (int)fsel.count) ni = 0;
    fsel.cursor = (uint16_t)ni;
    fsel.page = (uint8_t)(fsel.cursor / LM_FSEL_ROWS);
    if (fsel.page != old_page) {
        lm_fsel_draw();                         /* new page: rows + counter (atomic, no full clear) */
    } else {
        if (old_idx != ni) lm_fsel_draw_row(old_idx, old_idx - (int)old_page * LM_FSEL_ROWS, false);
        lm_fsel_draw_row(ni, ni - (int)fsel.page * LM_FSEL_ROWS, true);
    }
}

/* main-loop service for encoder detents collected in the audio ISR (UiModern_FselEncoderStep):
   the first detent only places the cursor (like lm_fsel_cursor_move), the rest move it; the
   list is redrawn ONCE here in main-loop context (never from the ISR) */
static void lm_fsel_cursor_advance(int steps)
{
    if (!fsel.active) return;
    if (!fsel.cursor_on) {
        lm_fsel_cursor_init();
        if (steps > 0) steps--;
        else if (steps < 0) steps++;
    }
    if (steps != 0 && fsel.count != 0) {
        int n = (int)fsel.cursor + steps;
        const int c = (int)fsel.count;
        n %= c;
        if (n < 0) n += c;
        fsel.cursor = (uint16_t)n;
        fsel.page = (uint8_t)(fsel.cursor / LM_FSEL_ROWS);
    }
    lm_fsel_draw();
}

static void lm_fsel_draw(void)
{
    if (!fsel.active) return;
    const int pages = lm_fsel_pages();
    if ((int)fsel.page >= pages) fsel.page = (uint8_t)(pages - 1);
    if (fsel.need_clear) {
        fsel.need_clear = 0;
        hh_begin();
        lm_fill(0, 13, LM_W, LM_H - 13, LM_COL_BG);
        lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
        lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
        lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
        hh_end();
        lm_text(6, 16, fsel.title, LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    }
    lm_fsel_draw_counter();
    lm_fsel_draw_rows_all();
    if (!fsel.btn_valid) {
        fsel.btn_valid = 1;
        lm_fsel_draw_buttons();
    }
}

/* returns 1 when the overlay was closed or a row was applied (caller redraws its page),
   0 when the touch was consumed inside the overlay (page flip) */
static int lm_fsel_touch(int px, int py)
{
    if (!fsel.active) return 0;
    if (py >= LM_FSEL_BTN_Y && py < LM_FSEL_BTN_Y + LM_FSEL_BTN_H) {
        for (int i = 0; i < LM_FSEL_BTN_NUM; i++) {
            const int x = (int)lm_fsel_btn_x(i);
            if (px >= x && px < x + (int)lm_fsel_btn_w[i]) {
                if (i == 0) {
                    if (fsel.page > 0) fsel.page--;
                    fsel.cursor_on = 0;
                    lm_fsel_draw();
                    lm_tap_flash((uint16_t)x, LM_FSEL_BTN_Y, lm_fsel_btn_w[i], LM_FSEL_BTN_H, lm_fsel_btn_lab[i], HH_F_SMALL);
                    return 0;
                } else if (i == 1) {
                    const int pages = lm_fsel_pages();
                    if ((int)fsel.page + 1 < pages) fsel.page++;
                    fsel.cursor_on = 0;
                    lm_fsel_draw();
                    lm_tap_flash((uint16_t)x, LM_FSEL_BTN_Y, lm_fsel_btn_w[i], LM_FSEL_BTN_H, lm_fsel_btn_lab[i], HH_F_SMALL);
                    return 0;
                } else {
                    fsel.active = 0;
                    return 1;
                }
            }
        }
        return 0;
    }
    if (py >= LM_FSEL_ROW_Y0 && py < LM_FSEL_ROW_Y0 + (LM_FSEL_ROWS - 1) * LM_FSEL_ROW_H + LM_FSEL_CARD_H) {
        const int dy = py - LM_FSEL_ROW_Y0;
        const int r = dy / LM_FSEL_ROW_H;
        if (r < LM_FSEL_ROWS && (dy % LM_FSEL_ROW_H) < LM_FSEL_CARD_H) {
            const int idx = (int)fsel.page * LM_FSEL_ROWS + r;
            if (idx >= 0 && idx < (int)fsel.count && fsel.get != NULL) {
                char text[48] = "";
                uint32_t freq = 0;
                uint8_t arg = 0, arg2 = 0;
                fsel.get(idx, text, sizeof(text), &freq, &arg, &arg2);
                fsel.active = 0;
                if (fsel.apply != NULL) fsel.apply(arg, arg2);
                return 1;
            }
        }
        return 0;
    }
    if (py < 31) {
        fsel.active = 0;
        return 1;
    }
    return 0;
}

/* =====================================================================================
 **   FT8 / FT4 DECODER page (LM_SCREEN_FT8): receives FT8/FT4 on the current USB
 **   frequency and lists the decoded messages (flag, SNR, audio frequency, text,
 **   country, distance). Two views: LIST (band waterfall + decode table) and MAP
 **   (world map with azimuth lines from my grid + decode list on the right), like the
 **   RadioPulse Mini display. Tapping a decode opens the station card (flag, call,
 **   country, grid, distance, azimuth, SNR, audio frequency, DT, message). Tapping the
 **   frequency in the header opens the list of all FT8/FT4 band frequencies (choosing
 **   an FT4 entry switches the protocol and band). No synchronised clock needed: the
 **   slot window is free running and locks itself to the stations heard (ft8_rx.c).
 **   MY INFO page = my callsign + Maidenhead grid (distance / azimuth).
 ** ===================================================================================== */

/* ---- layout: v98 page (status card, decode list, 5 buttons, MAP view) with the v100
   mini spectrum + waterfall box (scrolling spectrum trace + waterfall, new palette) ---- */
#define LM_FT8_ST_Y         33
#define LM_FT8_ST_H         24
/* mini spectrum + waterfall box: outer 4..315, y 58..102 (45 px) */
#define LM_FT8_BOX_X        4
#define LM_FT8_BOX_Y        58
#define LM_FT8_BOX_W        312
#define LM_FT8_BOX_H        45
#define LM_FT8_SPEC_X       5
#define LM_FT8_SPEC_Y       59
#define LM_FT8_SPEC_W       310
#define LM_FT8_SPEC_H       24      /* rows 59..82: plot 16 px + 8 px labels */
#define LM_FT8_WF_X         5
#define LM_FT8_WF_Y         83
#define LM_FT8_WF_W         310
#define LM_FT8_WF_H         19      /* rows 83..101 */
#define LM_FT8_MSG_Y        105     /* decode list region 105..195 */
#define LM_FT8_MSG_H        91
#define LM_FT8_ROW_Y0       110
#define LM_FT8_ROW_STEP     12
#define LM_FT8_BTN_Y        199
#define LM_FT8_BTN_H        35
#define LM_FT8_BTN_NUM      5
#define LM_FT8_MSG_ROWS     7
#define LM_FT8_MAP_X        4
#define LM_FT8_MAP_Y        68
#define LM_FT8_MAP_W        214
#define LM_FT8_MAP_H        122
#define LM_FT8_ML_X         220
#define LM_FT8_ML_Y         58
#define LM_FT8_ML_W         96
#define LM_FT8_ML_ROW_Y0    70
#define LM_FT8_ML_ROW_STEP  10
#define LM_FT8_ML_ROWS      12
#define LM_MAP_SEA          HH_RGB565(6, 16, 30)
#define LM_MAP_LAND         HH_RGB565(22, 48, 76)
#define LM_MAP_COAST        HH_RGB565(58, 104, 138)


static const uint8_t lm_ft8_btn_w_list[LM_FT8_BTN_NUM] = { 46, 52, 54, 64, 80 };
static const uint8_t lm_ft8_btn_w_map[LM_FT8_BTN_NUM]  = { 46, 52, 64, 64, 80 };

static struct {
    uint32_t last_tick;
    char     bar_sig[32];
    char     freq_sig[32];
    char     msg_sig[32];
    char     map_sig[32];
    uint32_t wf_sig;
    uint8_t  map_view;
    uint8_t  zoom;
    uint8_t  sel_valid;
    ft8_msg_t sel;
} lmf;

/* fixed FT8 band strip palette: indigo -> violet -> magenta -> orange -> yellow (as in the
   reference photo; independent of the big waterfall palette setting) */
static uint16_t lm_ft8_pal[64];
static bool     lm_ft8_pal_ready;

static void lm_ft8_pal_init(void)
{
    if (lm_ft8_pal_ready) return;
    lm_ft8_pal_ready = true;
    const uint16_t c0 = HH_RGB565(18, 8, 44);       /* near black indigo */
    const uint16_t c1 = HH_RGB565(64, 20, 110);     /* deep violet */
    const uint16_t c2 = HH_RGB565(150, 36, 142);    /* magenta / purple */
    const uint16_t c3 = HH_RGB565(246, 118, 48);    /* orange */
    const uint16_t c4 = HH_RGB565(255, 236, 110);   /* bright yellow */
    for (int i = 0; i < 64; i++) {
        const int t = i * 256 / 63;                 /* 0..256 */
        uint16_t col;
        if (t < 64) col = hh_lerp565(c0, c1, t * 4);
        else if (t < 141) col = hh_lerp565(c1, c2, (t - 64) * 256 / 77);
        else if (t < 205) col = hh_lerp565(c2, c3, (t - 141) * 256 / 64);
        else col = hh_lerp565(c3, c4, (t - 205) * 256 / 51);
        lm_ft8_pal[i] = col;
    }
}

/* ---------------------------------------------------------- my call / grid */
/* Main storage: the normal config variables EEPROM_MYINFO_0..11 (ids 779..790, ts.modern_myinfo),
   i.e. the same save/load path as every other setting (persists on power off / F1 long).
   The old direct records below are only read as a fallback (settings saved by older versions)
   and written as an extra backup:
   - serial EEPROM at 0x2A00 (I2C config radios)
   - flash config vars 767..778 (FLASH config radios) */
#define LM_MYINFO_EE_ADDR    0x2A00u
#define LM_MYINFO_FLASH_ID   767u
#define LM_MYINFO_FLASH_VARS 12u         /* sizeof(lm_myinfo_rec_t) / 2 */

static const uint16_t lm_myinfo_cfg_ids[12] = {
    EEPROM_MYINFO_0, EEPROM_MYINFO_1, EEPROM_MYINFO_2, EEPROM_MYINFO_3,
    EEPROM_MYINFO_4, EEPROM_MYINFO_5, EEPROM_MYINFO_6, EEPROM_MYINFO_7,
    EEPROM_MYINFO_8, EEPROM_MYINFO_9, EEPROM_MYINFO_10, EEPROM_MYINFO_11
};

typedef struct {
    uint32_t magic;
    char     call[12];
    char     grid[8];
} lm_myinfo_rec_t;

static struct {
    bool loaded;
    char call[12];
    char grid[8];
} lm_my;

static struct {
    char    call[12];
    char    grid[8];
    uint8_t target;         /* 0 = callsign, 1 = grid */
    char    err[24];
} mie;

static uint8_t lm_mi_back;   /* page the MY INFO editor returns to: 0 = FT8, 1 = WSPR TX */

static bool lm_myinfo_read_flash(lm_myinfo_rec_t* rec)
{
    uint8_t b[sizeof(lm_myinfo_rec_t)];
    for (uint16_t i = 0; i < LM_MYINFO_FLASH_VARS; i++) {
        uint16_t v = 0xFFFF;
        if (Flash_ReadVariable((uint16_t)(LM_MYINFO_FLASH_ID + i), &v) != 0) return false;
        b[i * 2] = (uint8_t)(v & 0xFFu);
        b[i * 2 + 1] = (uint8_t)((v >> 8) & 0xFFu);
    }
    memcpy(rec, b, sizeof(*rec));
    return (rec->magic == 0x4654494Du);
}

static bool lm_myinfo_write_flash(const lm_myinfo_rec_t* rec)
{
    uint8_t b[sizeof(lm_myinfo_rec_t)];
    memcpy(b, rec, sizeof(*rec));
    /* invalidate the magic first, write the payload, then write the magic back: a power cut
       mid-write leaves no valid record instead of a half updated one */
    if (Flash_UpdateVariable(LM_MYINFO_FLASH_ID, 0xFFFFu) != HAL_OK) return false;
    if (Flash_UpdateVariable((uint16_t)(LM_MYINFO_FLASH_ID + 1u), 0xFFFFu) != HAL_OK) return false;
    for (uint16_t i = 2; i < LM_MYINFO_FLASH_VARS; i++) {
        uint16_t v = (uint16_t)(b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
        if (Flash_UpdateVariable((uint16_t)(LM_MYINFO_FLASH_ID + i), v) != HAL_OK) return false;
    }
    for (uint16_t i = 0; i < 2; i++) {
        uint16_t v = (uint16_t)(b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
        if (Flash_UpdateVariable((uint16_t)(LM_MYINFO_FLASH_ID + i), v) != HAL_OK) return false;
    }
    return true;
}

static void lm_myinfo_to_cfg(const lm_myinfo_rec_t* rec)
{
    uint8_t b[sizeof(lm_myinfo_rec_t)];
    memcpy(b, rec, sizeof(b));
    for (int i = 0; i < 12; i++) ts.modern_myinfo[i] = (uint16_t)(b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
}

static bool lm_myinfo_from_cfg(lm_myinfo_rec_t* rec)
{
    uint8_t b[sizeof(lm_myinfo_rec_t)];
    for (int i = 0; i < 12; i++) {
        const uint16_t v = ts.modern_myinfo[i];
        b[i * 2] = (uint8_t)(v & 0xFFu);
        b[i * 2 + 1] = (uint8_t)((v >> 8) & 0xFFu);
    }
    memcpy(rec, b, sizeof(*rec));
    return (rec->magic == 0x4654494Du);
}

static void lm_myinfo_load(void)
{
    if (lm_my.loaded) return;
    lm_my.loaded = true;
    /* no built-in callsign: the operator sets MY CALL / GRID in the MY INFO page */
    lm_my.call[0] = 0;
    lm_my.grid[0] = 0;
    lm_myinfo_rec_t rec;
    bool ok = lm_myinfo_from_cfg(&rec);          /* main storage: normal config variables */
    if (!ok && hh_log_detect_mode() == HH_LOG_MODE_EEPROM) {
        /* old direct serial EEPROM record (fallback + migration into the config variables) */
        ok = hh_ser_read(LM_MYINFO_EE_ADDR, &rec, (uint16_t)sizeof(rec)) && (rec.magic == 0x4654494Du);
        if (ok) lm_myinfo_to_cfg(&rec);
    }
    if (!ok && ts.ee_init_stat == HAL_OK) {
        /* old direct flash record 767..778 (fallback + migration) */
        ok = lm_myinfo_read_flash(&rec);
        if (ok) lm_myinfo_to_cfg(&rec);
    }
    if (ok) {
        rec.call[sizeof(rec.call) - 1] = 0;
        rec.grid[sizeof(rec.grid) - 1] = 0;
        snprintf(lm_my.call, sizeof(lm_my.call), "%s", rec.call);
        snprintf(lm_my.grid, sizeof(lm_my.grid), "%s", rec.grid);
    }
}

/* v161: operator callsign for the HUD boot / power-off screens (NULL -> nothing shown) */
static const char* hud_callsign(void)
{
    lm_myinfo_load();
    return (lm_my.call[0] != 0) ? lm_my.call : NULL;
}

static void lm_myinfo_store(void)
{
    lm_myinfo_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic = 0x4654494Du;
    snprintf(rec.call, sizeof(rec.call), "%s", lm_my.call);
    snprintf(rec.grid, sizeof(rec.grid), "%s", lm_my.grid);
    /* main storage: the normal config variables (saved with all other settings on power off);
       write them right now as well so a sudden power loss does not lose the edit */
    lm_myinfo_to_cfg(&rec);
    if (ts.configstore_in_use == CONFIGSTORE_IN_USE_FLASH || ts.configstore_in_use == CONFIGSTORE_IN_USE_I2C) {
        for (int i = 0; i < 12; i++) {
            ConfigStorage_WriteVariable(lm_myinfo_cfg_ids[i], ts.modern_myinfo[i]);
        }
    }
    /* old direct backup records (kept for compatibility) */
    bool saved = false;
    if (hh_log_detect_mode() == HH_LOG_MODE_EEPROM) {
        saved = hh_ser_write(LM_MYINFO_EE_ADDR, &rec, (uint16_t)sizeof(rec));
    }
    if (!saved && ts.ee_init_stat == HAL_OK) {
        lm_myinfo_write_flash(&rec);
    }
}

uint32_t UiModern_Ft8NowMs(void)
{
    return UiSwClock_GetUtcMs();
}

bool UiModern_Ft8Active(void)
{
    /* also true while the MY INFO editor is open over the FT8 page: the receiver keeps
       running (audio tap + slot task) while the operator types call/grid; v137: also true
       while the FT8 decoder runs on the MAIN screen (lmfm.on) */
    return lm.active && (lm.screen == LM_SCREEN_FT8 || lm.screen == LM_SCREEN_MYINFO ||
                         (lm.screen == LM_SCREEN_MAIN && lmfm.on));
}

/* standard FT8 / FT4 dial frequency table (all bands) */
static const struct { const char* name; uint32_t ft8; uint32_t ft4; } lm_ft8_bands[] = {
    { "160m", 1840000u, 1840000u }, { "80m", 3573000u, 3575000u }, { "60m", 5357000u, 5357000u },
    { "40m", 7074000u, 7047000u }, { "30m", 10136000u, 10140000u }, { "20m", 14074000u, 14080000u },
    { "17m", 18100000u, 18104000u }, { "15m", 21074000u, 21140000u }, { "12m", 24915000u, 24915000u },
    { "10m", 28074000u, 28180000u }, { "6m", 50313000u, 50318000u }, { "2m", 144174000u, 144174000u },
    { "70cm", 432174000u, 432174000u },
};
#define LM_FT8_BAND_N ((int)(sizeof(lm_ft8_bands) / sizeof(lm_ft8_bands[0])))

/* standard FT8 / FT4 dial frequency for the current band (0 = unknown band) */
static uint32_t lm_ft8_dial_freq(void)
{
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    if (b == NULL || b->name == NULL) return 0;
    const bool ft4 = Ft8_RxIsFt4() != 0;
    for (int i = 0; i < LM_FT8_BAND_N; i++) {
        if (strcmp(b->name, lm_ft8_bands[i].name) == 0) return ft4 ? lm_ft8_bands[i].ft4 : lm_ft8_bands[i].ft8;
    }
    return 0;
}

/* frequency + band at the right of the FT8/FT4 title band (kept live while tuning): the whole
   title band is composed row by row and written in ONE bulk window so nothing flickers */
static void lm_ft8_draw_header_freq(bool force)
{
    char fs[16], bname[10], txt[32], fld[32];
    hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    snprintf(bname, sizeof(bname), "%s", (b != NULL && b->name != NULL) ? b->name : "");
    snprintf(txt, sizeof(txt), "%s %s", fs, bname);
    if (!force && strcmp(txt, lmf.freq_sig) == 0) return;
    snprintf(lmf.freq_sig, sizeof(lmf.freq_sig), "%s", txt);
    lm_pad_field(fld, sizeof(fld), txt, 14);
    lm_text((uint16_t)(314 - 14 * 8), 16, fld, LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);
}

/* button labels: list view = BACK CLEAR TUNE MY INFO FT8/FT4; map view = BACK CLEAR ZOOM MY INFO LIST */
static const char* lm_ft8_btn_label(int i)
{
    if (!lmf.map_view) {
        if (i == 0) return "BACK";
        if (i == 1) return "CLEAR";
        if (i == 2) return Ft8_RxIsFt4() ? "FT4" : "FT8";
        if (i == 3) return "MY INFO";
        return "MAP";
    }
    if (i == 0) return "BACK";
    if (i == 1) return "CLEAR";
    if (i == 2) return (lmf.zoom == 0) ? "ZOOM 1x" : ((lmf.zoom == 1) ? "ZOOM 2x" : "ZOOM 4x");
    if (i == 3) return "MY INFO";
    return "LIST";
}

static void lm_ft8_buttons_draw(void)
{
    const uint8_t* bw = lmf.map_view ? lm_ft8_btn_w_map : lm_ft8_btn_w_list;
    int x = lmf.map_view ? 1 : 6;
    const uint16_t y = LM_FT8_BTN_Y, h = LM_FT8_BTN_H;
    const uint16_t ty = (uint16_t)(y + (h - 12) / 2);
    for (int i = 0; i < LM_FT8_BTN_NUM; i++) {
        const uint16_t w = bw[i];
        uint16_t brd = LM_COL_BTNBRD, txt = LM_COL_BTNTXT;
        if (i == 2 && !lmf.map_view && Ft8_RxIsFt4()) { brd = LM_COL_VALUE; txt = LM_COL_VALUE; }
        if (i == 4 && !lmf.map_view) { brd = LM_COL_CYAN; txt = LM_COL_CYAN; }
        if (i == 4 && lmf.map_view) { brd = LM_COL_CYAN; txt = LM_COL_CYAN; }
        lm_round_panel((uint16_t)x, y, w, h, 5, brd, LM_COL_BTN, LM_COL_BG);
        lm_text_c((uint16_t)x, ty, w, lm_ft8_btn_label(i), txt, LM_COL_BTN, HH_F_SMALL);
        x += (int)w + 3;
    }
}

/* static parts of the FT8 page: title band frame, separators, slot bar frame, info labels,
   spectrum box (list view) or map frames (map view) */
static void lm_ft8_static(void)
{
    lm_myinfo_load();
    hh_begin();
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    lm_round_rect(4, LM_FT8_ST_Y, 312, LM_FT8_ST_H, 5, LM_COL_CARDBRD);
    lm_round_rect(5, (uint16_t)(LM_FT8_ST_Y + 1), 310, (uint16_t)(LM_FT8_ST_H - 2), 4, LM_COL_CARD);
    if (!lmf.map_view) {
        lm_round_rect(LM_FT8_BOX_X, LM_FT8_BOX_Y, LM_FT8_BOX_W, LM_FT8_BOX_H, 4, LM_COL_CARDBRD);
        lm_fill((uint16_t)(LM_FT8_BOX_X + 1), (uint16_t)(LM_FT8_BOX_Y + 1), (uint16_t)(LM_FT8_BOX_W - 2), (uint16_t)(LM_FT8_BOX_H - 2), LM_COL_SPECBG);
        lm_round_rect(4, LM_FT8_MSG_Y, 312, LM_FT8_MSG_H, 4, LM_COL_CARDBRD);
        lm_round_rect(5, (uint16_t)(LM_FT8_MSG_Y + 1), 310, (uint16_t)(LM_FT8_MSG_H - 2), 3, LM_COL_SPECBG);
    } else {
        lm_round_rect(2, 66, 218, 126, 4, LM_COL_CARDBRD);
        lm_round_rect(218, 56, 100, 136, 4, LM_COL_CARDBRD);
        lm_round_rect(219, 57, 98, 134, 3, LM_COL_SPECBG);
    }
    hh_end();
    lm_text(6, 16, Ft8_RxIsFt4() ? "FT4 DECODER" : "FT8 DECODER", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_text(8, 40, "SLOT", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    if (lmf.map_view) {
        char cap[48];
        if (Ft8_LocValid(lm_my.grid)) snprintf(cap, sizeof(cap), "MAP: AZIMUTH (MY %.6s)", lm_my.grid);
        else snprintf(cap, sizeof(cap), "%s", "MAP: AZIMUTH (set MY INFO grid)");
        lm_text(6, 58, cap, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
        lm_text(224, 59, "DECODES", LM_COL_VALUE, LM_COL_SPECBG, HH_F_TINY);
    }
    lm_ft8_draw_header_freq(true);
    lm_ft8_buttons_draw();
}

/* slot progress bar + remaining seconds + state pill (LOCKED / SEARCH / NO AUDIO) */
static void lm_ft8_draw_status(bool force)
{
    ft8_status_t st;
    Ft8_RxStatus(&st);
    const int slot_ms = (int)Ft8_RxSlotMs();
    const int slot_s = (slot_ms / 1000 > 0) ? (slot_ms / 1000) : 15;
    int rem = (slot_ms - (int)st.ms_in_slot + 999) / 1000;
    if (rem > slot_s) rem = slot_s;
    if (rem < 0) rem = 0;
    const char* state = (!st.synced_audio) ? "NO AUDIO!" : (st.sync_state ? "LOCKED" : "SEARCHING");
    uint16_t state_col = (!st.synced_audio) ? LM_COL_ORANGE : (st.sync_state ? LM_COL_GREEN : LM_COL_VALUE);
    char bsig[32];
    snprintf(bsig, sizeof(bsig), "%u|%u|%s", (unsigned)(st.ms_in_slot / 100u), (unsigned)rem, state);
    if (force || strcmp(bsig, lmf.bar_sig) != 0) {
        snprintf(lmf.bar_sig, sizeof(lmf.bar_sig), "%s", bsig);
        const int fill = (int)((uint32_t)st.ms_in_slot * 28u / (uint32_t)slot_ms);
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite(44, 168, 39, 8);
        for (int j = 0; j < 8; j++) {
            for (int k = 0; k < 168; k++) {
                const int seg = k / 6;
                const int within = k % 6;
                lm_rowbuf[k] = (seg >= 28 || within >= 5) ? LM_COL_CARD
                                                          : ((seg < fill) ? LM_COL_VALUE : LM_COL_TRACK);
            }
            UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 168);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
        char t3[8], stf[16];
        snprintf(t3, sizeof(t3), "%2ds", rem);
        lm_text(216, 40, t3, LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
        lm_pad_field(stf, sizeof(stf), state, 9);
        lm_text(250, 40, stf, state_col, LM_COL_CARD, HH_F_TINY);
    }
}

/* mini spectrum trace + band waterfall of the current slot (inside the box, rows 69..111) */
static uint8_t lm_ft8_spec_a[LM_FT8_SPEC_W];    /* amplitude 0..255 per column */
static uint8_t lm_ft8_spec_h[LM_FT8_SPEC_W];    /* trace height (px) in the plot area */

static void lm_ft8_draw_wf(bool force)
{
    const uint32_t sig = Ft8_RxWfSig();
    if (!force && sig == lmf.wf_sig) return;
    lmf.wf_sig = sig;
    lm_ft8_pal_init();
    const int w = LM_FT8_SPEC_W;
    const int sh = LM_FT8_SPEC_H;               /* 24 rows: plot 16 px + labels 8 px */
    const int ph = sh - 8;                      /* 16 px plot area */
    Ft8_RxSpectrum(lm_ft8_spec_a, w, 8);
    for (int x = 0; x < w; x++) {
        int h = ((int)lm_ft8_spec_a[x] * (ph - 1)) / 255;
        if (h < 0) h = 0;
        if (h > ph - 1) h = ph - 1;
        lm_ft8_spec_h[x] = (uint8_t)h;
    }
    static const uint16_t hz[5] = { 500, 1000, 1500, 2000, 2500 };
    static const char* const hl[5] = { "500Hz", "1000Hz", "1500Hz", "2000Hz", "2500Hz" };
    const uint16_t body = lm_blend565(LM_COL_CYAN, LM_COL_SPECBG, 2);
    const sFONT* tiny = UiLcdHy28_Font(HH_F_TINY);
    /* spectrum: one bulk window (labels and grid baked into the rows -> no flicker) */
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(LM_FT8_SPEC_X, (uint16_t)w, LM_FT8_SPEC_Y, (uint16_t)sh);
    for (int j = 0; j < sh; j++) {
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < w; k++) row[k] = LM_COL_SPECBG;
        if (j < ph) {
            for (int i = 0; i < 5; i++) {
                const int gx = (int)(((uint32_t)(hz[i] - 200u) * (uint32_t)w) / 2600u);
                if (gx >= 0 && gx < w) row[gx] = LM_COL_GRID;
            }
            for (int k = 0; k < w; k++) {
                const int top = (ph - 1) - (int)lm_ft8_spec_h[k];
                if (j >= top) {
                    const uint8_t a = lm_ft8_spec_a[k];
                    if (a == 0) row[k] = LM_COL_SPECBG;
                    else if (j == top) row[k] = ((int)lm_ft8_spec_h[k] * 5 >= ph * 3) ? LM_COL_VALUE : LM_COL_CYAN;
                    else if (j == ph - 1) row[k] = LM_COL_CYAN;
                    else row[k] = body;
                }
            }
        } else if (tiny != NULL) {
            const int jr = j - ph;
            for (int i = 0; i < 5; i++) {
                const int gx = (int)(((uint32_t)(hz[i] - 200u) * (uint32_t)w) / 2600u);
                const int tw = (int)strlen(hl[i]) * 7 + 1;
                int lx = gx - tw / 2;
                if (lx < 2) lx = 2;
                if (lx + tw > w - 2) lx = w - 2 - tw;
                lm_rowbuf_text(row, lx, jr, hl[i], LM_COL_LABEL, LM_COL_SPECBG, tiny);
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
    /* band waterfall below the spectrum: one bulk window */
    {
        const int wz = LM_FT8_WF_W, rows = LM_FT8_WF_H;
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite(LM_FT8_WF_X, (uint16_t)wz, LM_FT8_WF_Y, (uint16_t)rows);
        for (int j = 0; j < rows; j++) {
            Ft8_RxRenderWfRow(lm_rowbuf, wz, j, rows, lm_ft8_pal);
            UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)wz);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
    }
}

/* ------------------------------------------------ helpers: callsigns, grids, flags */
static void lm_ft8_token_call(const char* text, char* out, size_t n)
{
    out[0] = 0;
    if (text == 0) return;
    const char* p = text;
    while (*p) {
        while (*p == ' ') p++;
        const char* s = p;
        while (*p && *p != ' ') p++;
        int len = (int)(p - s);
        if (len < 4 || len > 11) continue;
        bool has_digit = false, has_alpha = false, bad = false;
        char tmp[12];
        for (int i = 0; i < len; i++) {
            char c = s[i];
            if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
            if (c >= '0' && c <= '9') has_digit = true;
            else if (c >= 'A' && c <= 'Z') has_alpha = true;
            else if (c != '/') { bad = true; break; }
            tmp[i] = c;
        }
        if (bad || !has_digit || !has_alpha) continue;
        tmp[len] = 0;
        if (Ft8_LocValid(tmp)) continue;            /* a locator, not a call */
        if (strcmp(tmp, "RR73") == 0 || strcmp(tmp, "RRR") == 0 || strcmp(tmp, "73") == 0) continue;
        snprintf(out, n, "%s", tmp);
        return;
    }
}

static uint8_t lm_ft8_token_grid(const char* text, char* out, size_t n)
{
    if (text == 0) return 0;
    const char* p = text;
    while (*p) {
        while (*p == ' ') p++;
        const char* s = p;
        while (*p && *p != ' ') p++;
        int len = (int)(p - s);
        if (len != 4 && len != 6) continue;
        char tmp[8];
        if (len >= (int)sizeof(tmp)) continue;
        memcpy(tmp, s, (size_t)len);
        tmp[len] = 0;
        if (Ft8_LocValid(tmp)) {
            Ft8_LocNormalize(tmp);
            snprintf(out, n, "%s", tmp);
            return 1;
        }
    }
    return 0;
}

#define LM_GRID_CACHE 12
static struct { char call[12]; char grid[8]; } lm_grid_cache[LM_GRID_CACHE];
static uint8_t lm_grid_cache_n;

static void lm_grid_cache_put(const char* call, const char* grid)
{
    if (call == 0 || !call[0] || grid == 0 || !grid[0] || !Ft8_LocValid(grid)) return;
    for (int i = 0; i < (int)lm_grid_cache_n; i++) {
        if (strcmp(lm_grid_cache[i].call, call) == 0) {
            snprintf(lm_grid_cache[i].grid, sizeof(lm_grid_cache[i].grid), "%s", grid);
            return;
        }
    }
    int idx;
    if (lm_grid_cache_n < LM_GRID_CACHE) idx = lm_grid_cache_n++;
    else { idx = 0; memmove(&lm_grid_cache[0], &lm_grid_cache[1], sizeof(lm_grid_cache[0]) * (LM_GRID_CACHE - 1)); idx = LM_GRID_CACHE - 1; }
    snprintf(lm_grid_cache[idx].call, sizeof(lm_grid_cache[idx].call), "%s", call);
    snprintf(lm_grid_cache[idx].grid, sizeof(lm_grid_cache[idx].grid), "%s", grid);
}

static const char* lm_grid_cache_get(const char* call)
{
    if (call == 0 || !call[0]) return 0;
    for (int i = 0; i < (int)lm_grid_cache_n; i++) {
        if (strcmp(lm_grid_cache[i].call, call) == 0) return lm_grid_cache[i].grid;
    }
    return 0;
}

/* blend a colour towards bg: level 0 = bg, 256 = unchanged (used to fade older FT8 decodes) */
static uint16_t lm_fade565(uint16_t c, uint16_t bg, int level)
{
    if (level >= 256) return c;
    if (level <= 0) return bg;
    return hh_lerp565(bg, c, level);
}

static void lm_ft8_flag_draw(const uint16_t* px, uint16_t x, uint16_t y, uint16_t bg, int fade)
{
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, FT8_FLAG_W, y, FT8_FLAG_H);
    for (int r = 0; r < FT8_FLAG_H; r++) {
        if (px != 0) {
            for (int c = 0; c < FT8_FLAG_W; c++) lm_rowbuf[c] = lm_fade565(px[r * FT8_FLAG_W + c], bg, fade);
        } else {
            for (int c = 0; c < FT8_FLAG_W; c++) lm_rowbuf[c] = bg;
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, FT8_FLAG_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* 3x scaled flag for the station card (48 x 33) */
static void lm_ft8_flag_big(const uint16_t* px, uint16_t x, uint16_t y, uint16_t bg)
{
    if (px == 0) return;
    const int w = FT8_FLAG_W * 3, h = FT8_FLAG_H * 3;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, (uint16_t)w, y, (uint16_t)h);
    for (int r = 0; r < h; r++) {
        const int sr = r / 3;
        for (int c = 0; c < w; c++) {
            const uint16_t v = px[sr * FT8_FLAG_W + (c / 3)];
            lm_rowbuf[c] = (v != 0) ? v : bg;
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* true when the message text contains the standalone token "CQ" (CQ highlights in green) */
static bool lm_ft8_is_cq(const char* t)
{
    if (t == NULL) return false;
    for (const char* p = t; *p; p++) {
        if ((p == t || p[-1] == ' ') && p[0] == 'C' && p[1] == 'Q' && (p[2] == ' ' || p[2] == 0)) return true;
    }
    return false;
}

/* resolve callsign + grid of a decoded message (message itself, grid cache, or tokens) */
static void lm_ft8_resolve(const ft8_msg_t* m, char* call, size_t nc, char* grid, size_t ng)
{
    call[0] = 0;
    grid[0] = 0;
    if (m->call[0]) snprintf(call, nc, "%s", m->call);
    else lm_ft8_token_call(m->text, call, nc);
    if (Ft8_LocValid(m->grid)) {
        snprintf(grid, ng, "%s", m->grid);
        Ft8_LocNormalize(grid);
        lm_grid_cache_put(call, grid);
    } else if (call[0] && lm_grid_cache_get(call) != 0) {
        snprintf(grid, ng, "%s", lm_grid_cache_get(call));
    } else if (lm_ft8_token_grid(m->text, grid, ng)) {
        lm_grid_cache_put(call, grid);
    }
}

/* decoded message list: 6 rows in 8x12 bold text. Per row: up to two country flags (one per
   callsign in the message, a single flag when both are the same country), SNR (right aligned at
   62), audio frequency (right aligned at 94), message text (from 98), country ISO (right aligned
   at 250) and distance (right aligned at 314). Newest slot bright, older slots faded, CQ green. */
static void lm_ft8_draw_messages(bool force)
{
    lm_myinfo_load();
    const int total = Ft8_RxHistoryCount();
    const int n = (total > LM_FT8_MSG_ROWS) ? LM_FT8_MSG_ROWS : total;
    uint32_t hs = 0x1234567u ^ (uint32_t)n;
    ft8_msg_t m0;
    uint16_t top_slot = 0;
    if (Ft8_RxHistoryAt(0, &m0)) top_slot = m0.slot;
    for (int i = 0; i < n; i++) {
        ft8_msg_t m;
        if (!Ft8_RxHistoryAt(i, &m)) break;
        hs = hs * 33u + (uint32_t)(uint16_t)m.snr + ((uint32_t)m.freq << 8);
        hs = hs * 37u + (uint32_t)m.slot;
        for (const char* p = m.text; *p; p++) hs = hs * 31u + (uint8_t)*p;
        for (const char* p = m.call; *p; p++) hs = hs * 29u + (uint8_t)*p;
        for (const char* p = m.grid; *p; p++) hs = hs * 31u + (uint8_t)*p;
    }
    for (const char* p = lm_my.grid; *p; p++) hs = hs * 29u + (uint8_t)*p;
    for (const char* p = lm_my.call; *p; p++) hs = hs * 27u + (uint8_t)*p;
    char msig[32];
    snprintf(msig, sizeof(msig), "%d|%08lx", n, (unsigned long)hs);
    if (!force && strcmp(msig, lmf.msg_sig) == 0) return;
    snprintf(lmf.msg_sig, sizeof(lmf.msg_sig), "%s", msig);

    hh_begin();
    lm_fill(6, (uint16_t)(LM_FT8_MSG_Y + 3), 308, (uint16_t)(LM_FT8_MSG_H - 5), LM_COL_SPECBG);
    hh_end();
    if (n == 0) {
        lm_text_c(6, (uint16_t)(LM_FT8_MSG_Y + 28), 308, "Listening for FT8 signals...", LM_COL_DIMTXT, LM_COL_SPECBG, HH_F_TINY);
        if (!Ft8_LocValid(lm_my.grid)) {
            lm_text_c(6, (uint16_t)(LM_FT8_MSG_Y + 46), 308, "Set MY CALL / GRID in MY INFO",
                      LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
        }
        return;
    }
    const bool my_grid_ok = Ft8_LocValid(lm_my.grid) != 0;
    for (int i = 0; i < n; i++) {
        ft8_msg_t m;
        if (!Ft8_RxHistoryAt(i, &m)) break;
        const uint16_t row = (uint16_t)(LM_FT8_ROW_Y0 + i * LM_FT8_ROW_STEP);
        const uint16_t age = (uint16_t)(top_slot - m.slot);
        const int fade = (age == 0) ? 256 : ((age == 1) ? 184 : 112);
        char call[12], grid[8];
        lm_ft8_resolve(&m, call, sizeof(call), grid, sizeof(grid));
        const char* iso = call[0] ? Ft8_CountryIso(call) : 0;
        const uint16_t* flag = iso ? Ft8_FlagForIso(iso) : 0;
        uint16_t km = 0;
        const bool has_dist = my_grid_ok && grid[0] && Ft8_LocDistKm(lm_my.grid, grid, &km);

        lm_ft8_flag_draw(flag, 6, row, LM_COL_SPECBG, fade);
        char sb[8], fb[8];
        snprintf(sb, sizeof(sb), "%4d", (int)m.snr);
        snprintf(fb, sizeof(fb), "%4u", (unsigned)m.freq);
        const uint16_t scol = lm_fade565((m.snr >= 0) ? LM_COL_GREEN : ((m.snr >= -12) ? LM_COL_VALUE : LM_COL_LABEL), LM_COL_SPECBG, fade);
        lm_text(24, (uint16_t)(row + 2), sb, scol, LM_COL_SPECBG, HH_F_TINY);
        lm_text(52, (uint16_t)(row + 2), fb, lm_fade565(LM_COL_CYAN, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
        {
            char txt[36];
            snprintf(txt, sizeof(txt), "%.22s", m.text);
            const uint16_t tcol = lm_ft8_is_cq(m.text) ? LM_COL_GREEN : LM_COL_TEXT;
            lm_text(86, (uint16_t)(row + 2), txt, lm_fade565(tcol, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
        }
        {
            char dist[20];
            dist[0] = 0;
            if (has_dist) {
                if (km >= 10000u) snprintf(dist, sizeof(dist), "%u km", (unsigned)km);
                else if (iso != 0) snprintf(dist, sizeof(dist), "%s %u km", iso, (unsigned)km);
                else snprintf(dist, sizeof(dist), "%u km", (unsigned)km);
            } else if (iso != 0) {
                snprintf(dist, sizeof(dist), "%s -- km", iso);
            }
            if (dist[0]) {
                lm_text_r(314, (uint16_t)(row + 2), dist, lm_fade565(LM_COL_LABEL, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
            }
        }
    }
}

/* ---------------------------------------------------------------- MAP view */
/* world map with azimuth lines from my grid, station dots and a decode list on the right */
static void lm_ft8_draw_map(bool force)
{
    lm_myinfo_load();
    const int nh = Ft8_RxHistoryCount();
    const int z = (lmf.zoom == 0) ? 1 : ((lmf.zoom == 1) ? 2 : 4);
    char mygrid[8];
    snprintf(mygrid, sizeof(mygrid), "%s", lm_my.grid);
    /* hash: history content + zoom + my grid */
    uint32_t hs = 0x5A5A1234u ^ (uint32_t)z;
    for (const char* p = mygrid; *p; p++) hs = hs * 31u + (uint8_t)*p;
    for (int i = 0; i < nh && i < LM_FT8_ML_ROWS; i++) {
        ft8_msg_t m;
        if (!Ft8_RxHistoryAt(i, &m)) break;
        hs = hs * 33u + (uint32_t)(uint16_t)m.snr + ((uint32_t)m.freq << 8);
        for (const char* p = m.text; *p; p++) hs = hs * 31u + (uint8_t)*p;
        for (const char* p = m.call; *p; p++) hs = hs * 29u + (uint8_t)*p;
    }
    char msig[32];
    snprintf(msig, sizeof(msig), "%d|%08lx", nh, (unsigned long)hs);
    if (!force && strcmp(msig, lmf.map_sig) == 0) return;
    snprintf(lmf.map_sig, sizeof(lmf.map_sig), "%s", msig);

    float mylat = 0.0f, mylon = 0.0f;
    const bool have_my = Ft8_LocValid(lm_my.grid) && Ft8_LocLatLon(lm_my.grid, &mylat, &mylon);
    /* zoom 1x: whole world centred on 0/0; zoomed: centred on my locator */
    const bool center_my = have_my && (z > 1);
    const float cxf = center_my ? ((mylon + 180.0f) * 320.0f / 360.0f) : 160.0f;
    const float cyf = center_my ? ((90.0f - mylat) * 128.0f / 150.0f) : 64.0f;
    const int w = LM_FT8_MAP_W, h = LM_FT8_MAP_H, x0 = LM_FT8_MAP_X, y0 = LM_FT8_MAP_Y;

    /* station spots (up to 8) from the decode history */
    struct { int16_t x, y; int8_t snr; char call[11]; } sp[8];
    int nsp = 0;
    for (int i = 0; i < nh && nsp < 8; i++) {
        ft8_msg_t m;
        if (!Ft8_RxHistoryAt(i, &m)) break;
        char call[12], grid[8];
        lm_ft8_resolve(&m, call, sizeof(call), grid, sizeof(grid));
        float la, lo;
        if (!grid[0] || !Ft8_LocLatLon(grid, &la, &lo)) continue;
        const float mx = (lo + 180.0f) * 320.0f / 360.0f;
        const float my = (90.0f - la) * 128.0f / 150.0f;
        const int sx = x0 + w / 2 + (int)lroundf((mx - cxf) * (float)z * (float)w / 320.0f);
        const int sy = y0 + h / 2 + (int)lroundf((my - cyf) * (float)z * (float)h / 128.0f);
        if (sx < x0 + 3 || sx > x0 + w - 4 || sy < y0 + 3 || sy > y0 + h - 4) continue;
        bool dup = false;
        for (int k = 0; k < nsp; k++) if (strcmp(sp[k].call, call) == 0) { dup = true; break; }
        if (dup) continue;
        sp[nsp].x = (int16_t)sx;
        sp[nsp].y = (int16_t)sy;
        sp[nsp].snr = (int8_t)((m.snr < -30) ? -30 : m.snr);
        snprintf(sp[nsp].call, sizeof(sp[nsp].call), "%s", call);
        nsp++;
    }
    int hx = -1000, hy = -1000;
    if (have_my) {
        const float mx = (mylon + 180.0f) * 320.0f / 360.0f;
        const float my = (90.0f - mylat) * 128.0f / 150.0f;
        hx = x0 + w / 2 + (int)lroundf((mx - cxf) * (float)z * (float)w / 320.0f);
        hy = y0 + h / 2 + (int)lroundf((my - cyf) * (float)z * (float)h / 128.0f);
    }

    /* render the map + lines + dots in ONE bulk window */
    const int32_t step_x = (int32_t)(((320 << 16) / (w * z)));
    const int32_t step_y = (int32_t)(((128 << 16) / (h * z)));
    const int32_t start_x = (int32_t)(cxf * 65536.0f) - (int32_t)(w / 2) * step_x;
    const int32_t start_y = (int32_t)(cyf * 65536.0f) - (int32_t)(h / 2) * step_y;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x0, (uint16_t)w, (uint16_t)y0, (uint16_t)h);
    for (int j = 0; j < h; j++) {
        uint16_t* row = lm_rowbuf;
        const int ysrc = (int)((start_y + (int32_t)j * step_y) >> 16);
        const uint8_t* mrow = (ysrc >= 0 && ysrc < 128) ? ft8_mapLand[ysrc] : 0;
        const uint8_t* mup = (ysrc > 0 && ysrc <= 128) ? ft8_mapLand[ysrc - 1] : 0;
        const uint8_t* mdn = (ysrc >= 0 && ysrc < 127) ? ft8_mapLand[ysrc + 1] : 0;
        int32_t xq = start_x;
        for (int x = 0; x < w; x++, xq += step_x) {
            const int sx = (int)(xq >> 16);
            uint16_t c = LM_MAP_SEA;
            if (mrow != 0 && sx >= 0 && sx < 320) {
                const uint8_t mask = (uint8_t)(0x80u >> (sx & 7));
                if (mrow[sx >> 3] & mask) {
                    const bool land_l = (sx > 0) && ((mrow[(sx - 1) >> 3] & (uint8_t)(0x80u >> ((sx - 1) & 7))) != 0);
                    const bool land_r = (sx < 319) && ((mrow[(sx + 1) >> 3] & (uint8_t)(0x80u >> ((sx + 1) & 7))) != 0);
                    const bool land_u = (mup != 0) && ((mup[sx >> 3] & mask) != 0);
                    const bool land_d = (mdn != 0) && ((mdn[sx >> 3] & mask) != 0);
                    c = (land_l && land_r && land_u && land_d) ? LM_MAP_LAND : LM_MAP_COAST;
                }
            }
            row[x] = c;
        }
        const int sy_disp = y0 + j;
        /* azimuth lines from my grid to the stations */
        if (have_my) {
            for (int k = 0; k < nsp; k++) {
                const int sy = sp[k].y;
                if ((hy < sy && sy_disp >= hy && sy_disp <= sy) || (hy > sy && sy_disp <= hy && sy_disp >= sy)) {
                    if (hy != sy) {
                        const int xl = hx + (int)(((int32_t)(sp[k].x - hx) * (sy_disp - hy)) / (sy - hy));
                        const int xi = xl - x0;
                        if (xi >= 0 && xi < w) row[xi] = LM_COL_VALUE;
                        if (xi + 1 >= 0 && xi + 1 < w) row[xi + 1] = lm_fade565(LM_COL_VALUE, LM_MAP_SEA, 150);
                    }
                }
            }
        }
        /* station dots */
        for (int k = 0; k < nsp; k++) {
            if (sy_disp >= sp[k].y - 1 && sy_disp <= sp[k].y + 1) {
                const int half = (sy_disp == sp[k].y) ? 2 : 1;
                for (int dx = -half; dx <= half; dx++) {
                    const int xi = (int)sp[k].x - x0 + dx;
                    if (xi >= 0 && xi < w) row[xi] = (sp[k].snr >= -10) ? LM_COL_CYAN : LM_COL_VALUE;
                }
            }
        }
        /* my position dot */
        if (have_my && sy_disp >= hy - 2 && sy_disp <= hy + 2) {
            const int half = (sy_disp >= hy - 1 && sy_disp <= hy + 1) ? 2 : 1;
            for (int dx = -half; dx <= half; dx++) {
                const int xi = hx - x0 + dx;
                if (xi >= 0 && xi < w) row[xi] = LM_COL_GREEN;
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();

    /* call labels of the strongest stations (no overlapping labels) */
    {
        uint8_t order[8];
        for (int i = 0; i < nsp; i++) order[i] = (uint8_t)i;
        for (int a = 1; a < nsp; a++) {
            for (int b = a; b > 0 && sp[order[b]].snr > sp[order[b - 1]].snr; b--) {
                uint8_t t = order[b]; order[b] = order[b - 1]; order[b - 1] = t;
            }
        }
        struct { int x, y, w; } used[5];
        int nu = 0;
        for (int k = 0; k < nsp && nu < 5; k++) {
            const int i = order[k];
            if (!sp[i].call[0]) continue;
            const int tw = (int)lm_text_w(sp[i].call, HH_F_TINY);
            int lx = (int)sp[i].x + 4;
            if (lx + tw > x0 + w - 2) lx = (int)sp[i].x - 4 - tw;
            int ly = (int)sp[i].y - 8;
            if (ly < y0 + 2) ly = (int)sp[i].y + 4;
            if (lx < x0 + 2) lx = x0 + 2;
            bool clash = false;
            for (int u = 0; u < nu && !clash; u++) {
                if (lx < used[u].x + used[u].w + 2 && lx + tw + 2 > used[u].x &&
                    ly < used[u].y + 9 && ly + 9 > used[u].y) clash = true;
            }
            if (clash) continue;
            used[nu].x = lx; used[nu].y = ly; used[nu].w = tw; nu++;
            lm_text((uint16_t)lx, (uint16_t)ly, sp[i].call, LM_COL_TEXT, LM_MAP_SEA, HH_F_TINY);
        }
    }

    /* right panel: decode list */
    hh_begin();
    lm_fill(224, 68, 88, 117, LM_COL_SPECBG);
    hh_end();
    if (nh == 0) {
        lm_text(224, 80, "no spots", LM_COL_DIMTXT, LM_COL_SPECBG, HH_F_TINY);
    } else {
        for (int i = 0; i < LM_FT8_ML_ROWS && i < nh; i++) {
            ft8_msg_t m;
            if (!Ft8_RxHistoryAt(i, &m)) break;
            char call[12], grid[8];
            lm_ft8_resolve(&m, call, sizeof(call), grid, sizeof(grid));
            char ln[24];
            snprintf(ln, sizeof(ln), "%-6.6s %+3d", call[0] ? call : "???", (int)m.snr);
            uint16_t col = lm_ft8_is_cq(m.text) ? LM_COL_GREEN : ((m.snr >= -10) ? LM_COL_TEXT : LM_COL_LABEL);
            lm_text(224, (uint16_t)(LM_FT8_ML_ROW_Y0 + i * LM_FT8_ML_ROW_STEP), ln, col, LM_COL_SPECBG, HH_F_TINY);
        }
    }
}

/* ---------------------------------------------------------------- station card */
static void lm_ft8_card_draw(void)
{
    if (!lmf.sel_valid) return;
    const ft8_msg_t* m = &lmf.sel;
    char call[12], grid[8];
    lm_ft8_resolve(m, call, sizeof(call), grid, sizeof(grid));
    const char* iso = call[0] ? Ft8_CountryIso(call) : 0;
    const char* cname = iso ? Ft8_CountryName(iso) : 0;
    const uint16_t* flag = iso ? Ft8_FlagForIso(iso) : 0;

    lm_round_panel(4, 32, 312, 160, 6, LM_COL_VALUE, LM_COL_CARD, LM_COL_BG);
    if (flag != 0) lm_ft8_flag_big(flag, 12, 40, LM_COL_CARD);
    else lm_round_rect(12, 40, 48, 33, 2, LM_COL_CARDBRD);
    {
        char cb[16];
        snprintf(cb, sizeof(cb), "%.11s", call[0] ? call : "<none>");
        lm_text(68, 38, cb, LM_COL_TEXT, LM_COL_CARD, HH_F_BIG);
    }
    {
        char nb[40];
        snprintf(nb, sizeof(nb), "%.29s", cname ? cname : (iso ? iso : "Country unknown"));
        lm_text(68, 64, nb, LM_COL_VALUE, LM_COL_CARD, HH_F_SMALL);
    }
    /* grid / distance / azimuth */
    {
        char ln[48];
        uint16_t km = 0, az = 0;
        const bool have_d = (lm_my.grid[0] && grid[0] && Ft8_LocDistBearing(lm_my.grid, grid, &km, &az));
        if (grid[0] && have_d) snprintf(ln, sizeof(ln), "Grid %-6s %u km   az %u", grid, (unsigned)km, (unsigned)az);
        else if (grid[0]) snprintf(ln, sizeof(ln), "Grid %s", grid);
        else snprintf(ln, sizeof(ln), "Grid unknown");
        lm_text(14, 88, ln, LM_COL_TEXT, LM_COL_CARD, HH_F_SMALL);
    }
    {
        char ln[48];
        const int dt10 = (int)lroundf(m->dt * 10.0f);
        const int dta = (dt10 < 0) ? -dt10 : dt10;
        snprintf(ln, sizeof(ln), "SNR %+d dB   %u Hz   DT %s%d.%d s", (int)m->snr, (unsigned)m->freq,
                 (dt10 < 0) ? "-" : "+", dta / 10, dta % 10);
        lm_text(14, 104, ln, LM_COL_LABEL, LM_COL_CARD, HH_F_SMALL);
    }
    {
        uint8_t h = 0, mi = 0, s = 0;
        UiSwClock_GetUtc(0, 0, 0, &h, &mi, &s);
        char ln[32];
        snprintf(ln, sizeof(ln), "%02u:%02u:%02u UTC   %s", (unsigned)h, (unsigned)mi, (unsigned)s,
                 Ft8_RxIsFt4() ? "FT4" : "FT8");
        lm_text(14, 121, ln, LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    }
    {
        char txt[40];
        snprintf(txt, sizeof(txt), "%.36s", m->text);
        lm_text(14, 134, txt, LM_COL_TEXT, LM_COL_CARD, HH_F_SMALL);
    }
    hh_begin();
    lm_fill(14, 150, 292, 1, LM_COL_SEP);
    hh_end();
    lm_text_c(14, 164, 292, "Tap anywhere to close", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
}

static void lm_ft8_draw_all(void)
{
    lmf.last_tick = ts.sysclock;
    lmf.bar_sig[0] = 0;
    lmf.freq_sig[0] = 0;
    lmf.msg_sig[0] = 0;
    lmf.map_sig[0] = 0;
    lmf.wf_sig = 0xFFFFFFFFu;
    lmf.sel_valid = 0;
    lm.top_sig[0] = 0;
    lm.dbm_sig[0] = 0;
    lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_ft8_static();
    lm_ft8_draw_status(true);
    if (!lmf.map_view) {
        lm_ft8_draw_wf(true);
        lm_ft8_draw_messages(true);
    } else {
        lm_ft8_draw_map(true);
    }
}

/* Decoder pages need the widest standard USB audio window (200..2900 Hz) at the 12 kHz
   decimated rate: the 2.9 kHz / 12 kHz SSB filter path. Always select it while a decoder page
   is open - not only when the decimation rate is wrong: with unset/odd SSB filter memories the
   mode switch could land on a narrow 12 kHz path (e.g. 1.4k/2.3k), which cuts the upper part of
   the FT8/FT4 audio band (signals above the filter edge are neither heard nor decoded). The
   user's SSB filter memory is saved/restored by lm_dec_save_ham()/lm_dec_restore_ham(). */
static void lm_ft8_force_usb_12k(void)
{
    if (ts.dmod_mode != DEMOD_USB) {
        UiDriver_SetDemodMode(DEMOD_USB);
    }
    int pick = -1, fallback = -1;
    for (int i = 0; i < AUDIO_FILTER_PATH_NUM; i++) {
        const FilterPathDescriptor* f = &FilterPathInfo[i];
        if ((f->mode & (1u << FILTER_MODE_SSB)) == 0) continue;
        if (f->sample_rate_dec != RX_DECIMATION_RATE_12KHZ) continue;
        if (f->id == AUDIO_OFF) continue;
        if (f->id == AUDIO_2P9KHZ) { pick = i; break; }
        if (fallback < 0) fallback = i;
    }
    if (pick < 0) pick = fallback;
    if (pick >= 0 && (ts.filters_p == NULL || ts.filter_path != (uint8_t)pick)) {
        ts.filter_path_mem[FILTER_MODE_SSB][0] = (uint8_t)pick;
        AudioDriver_SetProcessingChain(DEMOD_USB, false);
    }
}

/* Decoder pages (FT8/FT4, SSTV, WSPR TX/RX, RTTY DWD, ...) retune the radio to their own
   frequencies and switch to USB + 12 kHz filter while open. Like the BROADCAST page they must
   not change the HAM station state: the frequency, demod mode and SSB filter memory are saved
   when the first decoder page is opened and put back when it is closed. */
static struct {
    uint8_t  valid;
    uint8_t  dmod;
    uint8_t  ssb_filt;
    uint8_t  band_mode;
    uint8_t  vfo;
    uint8_t  aux;
    uint32_t freq;
} lm_dec;
static void lm_dec_save_ham(void)
{
    if (lm_dec.valid) return;               /* keep the state from before the first decoder page */
    lm_dec.valid = 1;
    lm_dec.freq = df.tune_new;
    lm_dec.dmod = ts.dmod_mode;
    lm_dec.ssb_filt = ts.filter_path_mem[FILTER_MODE_SSB][0];
    lm_dec.band_mode = (ts.band != NULL) ? ts.band->band_mode : 0;
    lm_dec.vfo = (uint8_t)get_active_vfo();
    lm_dec.aux = UiDriver_IsAuxTuning();
}
static void lm_dec_restore_ham(void)
{
    if (!lm_dec.valid) return;
    lm_dec.valid = 0;
    if (ts.txrx_mode == TRX_MODE_TX) return;
    df.tune_new = lm_dec.freq;
    ts.filter_path_mem[FILTER_MODE_SSB][0] = lm_dec.ssb_filt;
    if (!lm_dec.aux) {
        if (lm_dec.band_mode < MAX_BANDS) {
            vfo[(vfo_name_t)lm_dec.vfo].band[lm_dec.band_mode].dial_value = lm_dec.freq;
            vfo[(vfo_name_t)lm_dec.vfo].band[lm_dec.band_mode].decod_mode = lm_dec.dmod;
            ts.band = RadioManagement_GetBandInfo(lm_dec.band_mode);
        }
    }
    UiDriver_SetAuxTuning(lm_dec.aux);
    if (ts.dmod_mode != lm_dec.dmod) UiDriver_SetDemodMode(lm_dec.dmod);
    else AudioDriver_SetProcessingChain(ts.dmod_mode, false);
}

static void lm_ft8_open(void)
{
    /* v137: opened from the main-screen FT8 view (MAP / LOG pills): the receiver is already
       running in USB+12k - keep it and the decode list, do not save/restore the HAM state */
    if (!(lmfm.on && Ft8_RxActive())) {
        lm_dec_save_ham();
        Ft8_RxStart();
        lm_ft8_force_usb_12k();
    }
    lm.screen = LM_SCREEN_FT8;
    lmf.map_view = 0;
    lmf.zoom = 0;
    lmf.sel_valid = 0;
    lm_ft8_draw_all();
}

static void lm_ft8_close(void)
{
    if (lmfm.on) {
        /* v137: opened from the main-screen FT8 view: back to the main screen, the main-screen
           FT8 decoder keeps running (no stop, no HAM restore) */
        lmf.map_view = 0;
        lmf.zoom = 0;
        lmf.sel_valid = 0;
        lm.screen = LM_SCREEN_MAIN;
        lm.last_tick = ts.sysclock;
        lm.last_spec_tick = ts.sysclock;
        lm.view_seen = hh_view_code();
        lm.scope_sig = lm_scope_sig();
        lm.wf_line_seen = 0xFFFFFFFFu;
        lm.ruler_sig[0] = 0;
        lm_draw_all();
        return;
    }
    Ft8_RxStop();
    lm_dec_restore_ham();                   /* back to the HAM frequency/mode/filter from before */
    lm_return_to_menu();
}


/* ---------------------------------------------------------- MY INFO editor */
/* fields + touch keyboard: rows "1234567890", "QWERTYUIOP", "ASDFGHJKL/", "ZXCVBNM" + DEL CLR OK */
static const char* const lm_kb_rows[3] = { "1234567890", "QWERTYUIOP", "ASDFGHJKL/" };
#define LM_KB_X0     1
#define LM_KB_YW     30
#define LM_KB_XS     32
#define LM_KB_W      30
#define LM_KB_H      26
#define LM_KB_Y0     96
#define LM_MI_CALL_Y 32
#define LM_MI_GRID_Y 58
#define LM_MI_FH     24

static void lm_myinfo_field(uint16_t y, const char* label, const char* value, bool active)
{
    lm_round_panel(6, y, 308, LM_MI_FH, 4, active ? LM_COL_VALUE : LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    lm_text(12, (uint16_t)(y + 8), label, active ? LM_COL_VALUE : LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    char v[16];
    snprintf(v, sizeof(v), "%s%s", value, active ? "_" : "");
    lm_text(58, (uint16_t)(y + 6), v, LM_COL_TEXT, LM_COL_CARD, HH_F_SMALL);
}

static void lm_myinfo_fields_draw(void)
{
    lm_myinfo_field(LM_MI_CALL_Y, "CALL:", mie.call, mie.target == 0);
    lm_myinfo_field(LM_MI_GRID_Y, "GRID:", mie.grid, mie.target == 1);
    char hint[48];
    if (mie.err[0]) snprintf(hint, sizeof(hint), "%-44s", mie.err);
    else snprintf(hint, sizeof(hint), "%-44s", "Tap a field, type with the keys, OK = save");
    lm_text(6, 85, hint, mie.err[0] ? LM_COL_ORANGE : LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
}

static void lm_myinfo_key_label(uint8_t col, uint8_t row, char* label, size_t n)
{
    if (label == NULL || n == 0) return;
    label[0] = 0;
    if (row < 3) {
        label[0] = lm_kb_rows[row][col];
        label[1] = 0;
    } else if (col < 7) {
        label[0] = "ZXCVBNM"[col];
        label[1] = 0;
    } else if (col == 7) {
        snprintf(label, n, "DEL");
    } else if (col == 8) {
        snprintf(label, n, "CLR");
    } else {
        snprintf(label, n, "OK");
    }
}

static void lm_myinfo_key_draw(uint8_t col, uint8_t row)
{
    char label[4] = { 0, 0, 0, 0 };
    uint16_t fill = LM_COL_BTN, brd = LM_COL_BTNBRD, txt = LM_COL_BTNTXT;
    lm_myinfo_key_label(col, row, label, sizeof(label));
    if (row == 3 && col == 9) {
        fill = LM_COL_OK; brd = LM_COL_GREEN; txt = LM_COL_TEXT;
    }
    const uint16_t x = (uint16_t)(LM_KB_X0 + col * LM_KB_XS);
    const uint16_t y = (uint16_t)(LM_KB_Y0 + row * LM_KB_YW);
    lm_round_panel(x, y, LM_KB_W, LM_KB_H, 3, brd, fill, LM_COL_BG);
    lm_text_c(x, (uint16_t)(y + (LM_KB_H - 12) / 2), LM_KB_W, label, txt, fill, HH_F_SMALL);
}

static void lm_myinfo_draw(void)
{
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    hh_end();
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    lm_draw_top(true);
    lm_text(6, 16, "MY INFO", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_text_r(314, 16, "FT8", LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);
    lm_myinfo_fields_draw();
    for (uint8_t r = 0; r < 4; r++)
        for (uint8_t c = 0; c < 10; c++)
            lm_myinfo_key_draw(c, r);
}

static void lm_myinfo_open(void)
{
    lm_myinfo_load();
    snprintf(mie.call, sizeof(mie.call), "%s", lm_my.call);
    snprintf(mie.grid, sizeof(mie.grid), "%s", lm_my.grid);
    mie.target = 0;
    mie.err[0] = 0;
    lm.screen = LM_SCREEN_MYINFO;
    lm_myinfo_draw();
}

/* leave the MY INFO editor: back to the FT8 decoder page, to the WSPR TX page, or (v137,
   lm_mi_back == 2) to the main screen with the main-screen FT8 decoder still on */
static void lm_myinfo_return(void)
{
    if (lm_mi_back == 1) {
        lm.screen = LM_SCREEN_WSPR;
        lm_wspr_draw_all();
    } else if (lm_mi_back == 2 && lmfm.on) {
        lm.screen = LM_SCREEN_MAIN;
        lm.last_tick = ts.sysclock;
        lm.last_spec_tick = ts.sysclock;
        lm.view_seen = hh_view_code();
        lm.scope_sig = lm_scope_sig();
        lm.wf_line_seen = 0xFFFFFFFFu;
        lm.ruler_sig[0] = 0;
        lm_draw_all();
    } else {
        lm.screen = LM_SCREEN_FT8;
        lm_ft8_draw_all();
    }
}

static bool lm_myinfo_is_loc_char(char c)
{
    return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
}

static void lm_myinfo_touch(int px, int py, bool long_press)
{
    (void)long_press;
    if (py >= 13 && py < 31 && px < 110) {          /* tap the title = cancel, back to the previous page without saving */
        lm_myinfo_return();
        return;
    }
    if (py >= LM_MI_CALL_Y && py < LM_MI_CALL_Y + LM_MI_FH) { mie.target = 0; mie.err[0] = 0; lm_myinfo_fields_draw(); return; }
    if (py >= LM_MI_GRID_Y && py < LM_MI_GRID_Y + LM_MI_FH) { mie.target = 1; mie.err[0] = 0; lm_myinfo_fields_draw(); return; }
    if (py < LM_KB_Y0 || py >= LM_KB_Y0 + 4 * LM_KB_YW) return;
    const int row = (py - LM_KB_Y0) / LM_KB_YW;
    const int col = (px - LM_KB_X0) / LM_KB_XS;
    if (px < LM_KB_X0 || col < 0 || col >= 10) return;
    const int rem = (px - LM_KB_X0) % LM_KB_XS;
    const int ry = (py - LM_KB_Y0) % LM_KB_YW;
    if (rem >= LM_KB_W || ry >= LM_KB_H) return;

    const uint16_t kx = (uint16_t)(LM_KB_X0 + col * LM_KB_XS);
    const uint16_t ky = (uint16_t)(LM_KB_Y0 + row * LM_KB_YW);
    char klab[4];
    lm_myinfo_key_label((uint8_t)col, (uint8_t)row, klab, sizeof(klab));
    char* dst = (mie.target == 0) ? mie.call : mie.grid;
    const size_t maxlen = (mie.target == 0) ? (sizeof(mie.call) - 1) : (sizeof(mie.grid) - 1);
    mie.err[0] = 0;
    if (row < 3 || col < 7) {
        const char ch = (row < 3) ? lm_kb_rows[row][col] : "ZXCVBNM"[col];
        if (lm_myinfo_is_loc_char(ch) || (mie.target == 0 && ch == '/')) {
            size_t l = strlen(dst);
            if (l < maxlen) { dst[l] = ch; dst[l + 1] = 0; }
        }
        lm_myinfo_fields_draw();
        lm_tap_flash(kx, ky, LM_KB_W, LM_KB_H, klab, HH_F_SMALL);
    } else if (col == 7) {                      /* DEL */
        size_t l = strlen(dst);
        if (l > 0) dst[l - 1] = 0;
        lm_myinfo_fields_draw();
        lm_tap_flash(kx, ky, LM_KB_W, LM_KB_H, klab, HH_F_SMALL);
    } else if (col == 8) {                      /* CLR */
        dst[0] = 0;
        lm_myinfo_fields_draw();
        lm_tap_flash(kx, ky, LM_KB_W, LM_KB_H, klab, HH_F_SMALL);
    } else {                                    /* OK: save */
        char g[8], c[12];
        snprintf(g, sizeof(g), "%s", mie.grid);
        snprintf(c, sizeof(c), "%s", mie.call);
        if (g[0] && !Ft8_LocValid(g)) {
            snprintf(mie.err, sizeof(mie.err), "GRID invalid (e.g. FN42 or FN42qd)");
            lm_myinfo_fields_draw();
            lm_tap_flash(kx, ky, LM_KB_W, LM_KB_H, klab, HH_F_SMALL);
            return;
        }
        if (g[0]) Ft8_LocNormalize(g);
        snprintf(lm_my.call, sizeof(lm_my.call), "%s", c);
        snprintf(lm_my.grid, sizeof(lm_my.grid), "%s", g);
        lm_myinfo_store();
        lm_myinfo_return();
    }
}

/* frequency chooser: all FT8 / FT4 band frequencies (choosing an FT4 entry switches the
   protocol and the band) */
static void lm_ft8_fs_get(int idx, char* text, size_t n, uint32_t* freq, uint8_t* arg, uint8_t* arg2)
{
    const int b = idx / 2;
    const int ft4 = idx & 1;
    if (b < 0 || b >= LM_FT8_BAND_N) return;
    const uint32_t f = ft4 ? lm_ft8_bands[b].ft4 : lm_ft8_bands[b].ft8;
    char fs[16];
    hh_fmt_freq_dots(f, fs, sizeof(fs));
    snprintf(text, n, "%-4s %-3s %s USB", lm_ft8_bands[b].name, ft4 ? "FT4" : "FT8", fs);
    *freq = f;
    *arg = (uint8_t)b;
    *arg2 = (uint8_t)ft4;
}

static void lm_ft8_fs_apply(uint8_t arg, uint8_t arg2)
{
    if (arg >= (uint8_t)LM_FT8_BAND_N) return;
    const bool ft4 = (arg2 != 0);
    if ((Ft8_RxIsFt4() != 0) != ft4) Ft8_RxSetProtocol(ft4 ? 1u : 0u);
    for (int i = 0; i < MAX_BANDS; i++) {
        if (bandInfo[i] != NULL && bandInfo[i]->name != NULL &&
            strcmp(bandInfo[i]->name, lm_ft8_bands[arg].name) == 0) {
            if (ts.band != NULL && bandInfo[i]->band_mode != ts.band->band_mode) {
                UiDriver_SelectBand((uint8_t)bandInfo[i]->band_mode);
            }
            break;
        }
    }
    df.tune_new = ft4 ? lm_ft8_bands[arg].ft4 : lm_ft8_bands[arg].ft8;
    lm_ft8_force_usb_12k();
}

static void lm_ft8_open_fsel(void)
{
    lm_fsel_open(LM_SCREEN_FT8, "FT8 / FT4 FREQUENCIES", LM_FT8_BAND_N * 2, lm_ft8_fs_get, lm_ft8_fs_apply);
    lm_fsel_draw();
}

/* v139: the same FT8 / FT4 frequency list opened from the main-screen FT8 view (tap on the
   frequency row); the owner redraw of the overlay returns to the main screen (lmfm.on) */
static void lm_ft8main_fsel_open(void)
{
    lm_fsel_open(LM_SCREEN_MAIN, "FT8 / FT4 FREQUENCIES", LM_FT8_BAND_N * 2, lm_ft8_fs_get, lm_ft8_fs_apply);
    lm_fsel_draw();
}

static void lm_ft8_select(const ft8_msg_t* m)
{
    lmf.sel = *m;
    lmf.sel_valid = 1;
    lm_ft8_card_draw();
}

static void lm_ft8_touch(int px, int py, bool long_press)
{
    if (fsel.active) {
        if (lm_fsel_touch(px, py)) lm_ft8_draw_all();
        return;
    }
    if (lmf.sel_valid) {
        lmf.sel_valid = 0;
        lm_ft8_draw_all();
        return;
    }
    if (long_press) return;
    /* tap the frequency in the header: FT8 / FT4 frequency list */
    if (py >= 13 && py < 31 && px >= 170) {
        lm_ft8_open_fsel();
        return;
    }
    if (py >= LM_FT8_BTN_Y && py < LM_FT8_BTN_Y + LM_FT8_BTN_H) {
        const uint8_t* bw = lmf.map_view ? lm_ft8_btn_w_map : lm_ft8_btn_w_list;
        int x = lmf.map_view ? 1 : 6;
        for (int i = 0; i < LM_FT8_BTN_NUM; i++) {
            if (px >= x && px < x + (int)bw[i]) {
                if (!lmf.map_view) {
                    switch (i) {
                    case 0: lm_ft8_close(); return;
                    case 1: Ft8_RxClear(); lm_ft8_draw_all(); break;
                    case 2: Ft8_RxSetProtocol(Ft8_RxIsFt4() ? 0u : 1u); lm_ft8_draw_all(); break;
                    case 3: lm_mi_back = 0; lm_myinfo_open(); return;
                    default: lmf.map_view = 1; lmf.zoom = 0; lm_ft8_draw_all(); break;
                    }
                } else {
                    switch (i) {
                    case 0: lm_ft8_close(); return;
                    case 1: Ft8_RxClear(); lm_ft8_draw_all(); break;
                    case 2: lmf.zoom = (uint8_t)((lmf.zoom + 1) % 3); lm_ft8_draw_all(); break;
                    case 3: lm_mi_back = 0; lm_myinfo_open(); return;
                    default: lmf.map_view = 0; lmf.zoom = 0; lm_ft8_draw_all(); break;
                    }
                }
                if (i == 1 || i == 2 || i == 4) {
                    /* button geometry and label may have changed (LIST <-> MAP): flash the
                       pressed button at its NEW position/size so the restore repaints exactly
                       the same rectangle (no stale amber residue beside the button) */
                    const uint8_t* nbw = lmf.map_view ? lm_ft8_btn_w_map : lm_ft8_btn_w_list;
                    int nx = lmf.map_view ? 1 : 6;
                    for (int k = 0; k < i; k++) nx += (int)nbw[k] + 3;
                    char lab_buf[12];
                    snprintf(lab_buf, sizeof(lab_buf), "%s", lm_ft8_btn_label(i));
                    lm_tap_flash((uint16_t)nx, LM_FT8_BTN_Y, nbw[i], LM_FT8_BTN_H, lab_buf, HH_F_SMALL);
                }
                return;
            }
            x += (int)bw[i] + 3;
        }
        return;
    }
    /* tap a decode line: open the station info card */
    if (!lmf.map_view) {
        if (py >= LM_FT8_ROW_Y0 && py < LM_FT8_ROW_Y0 + LM_FT8_MSG_ROWS * LM_FT8_ROW_STEP) {
            const int row = (py - LM_FT8_ROW_Y0) / LM_FT8_ROW_STEP;
            const int ry = (py - LM_FT8_ROW_Y0) % LM_FT8_ROW_STEP;
            if (ry < 11) {
                ft8_msg_t m;
                if (Ft8_RxHistoryAt(row, &m)) lm_ft8_select(&m);
            }
        }
    } else {
        if (px >= LM_FT8_ML_X && py >= LM_FT8_ML_ROW_Y0 &&
            py < LM_FT8_ML_ROW_Y0 + LM_FT8_ML_ROWS * LM_FT8_ML_ROW_STEP) {
            const int row = (py - LM_FT8_ML_ROW_Y0) / LM_FT8_ML_ROW_STEP;
            ft8_msg_t m;
            if (Ft8_RxHistoryAt(row, &m)) lm_ft8_select(&m);
        }
    }
}

/* FT8/FT4 receiver service shared by the FT8 page and the MY INFO editor (RX only) */
static void lm_ftx_rx_service(void)
{
    if (!Ft8_RxActive()) return;
    Ft8_RxTask(UiModern_Ft8NowMs());
    {
        const int32_t fx = Ft8_RxTakeClockFixMs();
        if (fx != 0) UiSwClock_AdjustMs(fx);
    }
}

static void lm_ft8_tick(void)
{
    lm_ftx_rx_service();
    uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lmf.last_tick) < 4U) return;     /* ~40 ms refresh for the status/progress */
    lmf.last_tick = now;
    lm_draw_top(false);
    if (fsel.active || lmf.sel_valid) return;
    lm_ft8_draw_header_freq(false);
    lm_ft8_draw_status(false);
    if (!lmf.map_view) {
        lm_ft8_draw_wf(false);
        lm_ft8_draw_messages(false);
    } else {
        lm_ft8_draw_map(false);
    }
}

/* =====================================================================================
 **   FT8 / FT4 ON THE MAIN SCREEN (v137): enabled by the "FT8" pill of the non-CW bottom
 **   row; the spectrum area (81..210) shows the FT8 view like the reference photo:
 **     y 81..100   audio spectrum 0..2.5 kHz (Ft8_RxSpectrum) with grid lines
 **     y 101..124  waterfall (24 rows, Ft8_RxRenderWfRow) in the SAME blue palette as the
 **                 main waterfall (v139, like the photo); the scale labels (0.5k .. 2.5k)
 **                 are overlaid transparently on its bottom 8 rows
 **     y 125..132  table header: UTC dB DT Freq Message
 **     y 134..207  7 decode rows: country flag, UTC (slot start from the slot clock),
 **                 dB, DT, Freq, message text (CQ green, newest bright, older faded)
 **   Bottom pills: FT8/FT4 | HOLD/CLR | MAP | MY INFO | LOG (the FT8 page buttons).
 **   v139: tapping the frequency number opens the FT8 / FT4 frequency list (fsel overlay).
 ** ===================================================================================== */
#define LM_FM_SPEC_H    20
#define LM_FM_SPEC_Y    (lm_spec_y())                  /* 81 */
#define LM_FM_WF_Y      (LM_FM_SPEC_Y + LM_FM_SPEC_H)  /* 101: waterfall right under the spectrum */
#define LM_FM_WF_H      24                             /* includes the 8 label rows at the bottom */
#define LM_FM_HDR_Y     (LM_FM_WF_Y + LM_FM_WF_H)      /* 125 */
#define LM_FM_ROW_Y0    (LM_FM_HDR_Y + 9)              /* 134 */
#define LM_FM_ROW_STEP  11
#define LM_FM_ROWS      7

/* UTC HH:MM:SS of the start of FT8 slot 'slot' (slot clock: ms = slot * slot_ms - offset) */
static void lm_ft8_slot_hms(uint16_t slot, char* out, size_t n)
{
    ft8_status_t st;
    Ft8_RxStatus(&st);
    int64_t t = (int64_t)slot * (int64_t)Ft8_RxSlotMs() - (int64_t)st.offset_ms;
    const int64_t day = 86400000LL;
    t %= day;
    if (t < 0) t += day;
    const uint32_t s = (uint32_t)(t / 1000LL) % 86400u;
    snprintf(out, n, "%02u:%02u:%02u", (unsigned)(s / 3600u), (unsigned)((s / 60u) % 60u), (unsigned)(s % 60u));
}

static uint32_t lm_ft8main_table_hash(int n)
{
    uint32_t hs = 0x1234567u ^ (uint32_t)n;
    for (int i = 0; i < n; i++) {
        ft8_msg_t m;
        if (!Ft8_RxHistoryAt(i, &m)) break;
        hs = hs * 33u + (uint32_t)(uint16_t)m.snr + ((uint32_t)m.freq << 8);
        hs = hs * 37u + (uint32_t)m.slot;
        for (const char* p = m.text; *p; p++) hs = hs * 31u + (uint8_t)*p;
        for (const char* p = m.call; *p; p++) hs = hs * 29u + (uint8_t)*p;
        for (const char* p = m.grid; *p; p++) hs = hs * 31u + (uint8_t)*p;
    }
    for (const char* p = lm_my.grid; *p; p++) hs = hs * 29u + (uint8_t)*p;
    for (const char* p = lm_my.call; *p; p++) hs = hs * 27u + (uint8_t)*p;
    return hs;
}

/* transparent text over a row buffer: only the glyph pixels are written, the rest of the row
   (the waterfall) shows through between the characters - used for the audio scale labels
   overlaid on the bottom of the FT8 main waterfall, like in the reference photo */
static void lm_rowbuf_text_over(uint16_t* row, int x0, int j, const char* s, uint16_t fg, const sFONT* cf)
{
    if (row == NULL || s == NULL || cf == NULL || cf->table == NULL || cf->BitCount != 1) return;
    if (cf->Width > 8 || j < 0 || j >= (int)cf->Height) return;
    const uint8_t* ch = (const uint8_t*)cf->table;
    const int adv = (cf->Width == 8 && cf->Height == 8) ? 7 : (int)cf->Width;
    for (int i = 0; s[i] != 0; i++) {
        unsigned char sym = (unsigned char)s[i];
        if (sym < 0x20U || sym >= (unsigned)cf->maxCode) sym = ' ';
        const uint8_t bits = ch[(uint32_t)(sym - 32U) * (uint32_t)cf->Height + (uint32_t)j];
        const int gx = x0 + i * adv;
        for (int c = 0; c < (int)cf->Width; c++) {
            const int x = gx + c;
            if (x >= 0 && x < LM_W && ((bits >> (7 - c)) & 1U)) row[x] = fg;
        }
    }
}

/* audio spectrum (20 px) + waterfall (24 rows, the scale labels overlaid on its bottom 8 rows)
   of the FT8 main view.
   v139: the waterfall uses the blue weak-signal palette (black -> blue -> cyan -> yellow ->
   white, like the photo), not the indigo/violet palette of the FT8 page; the audio spectrum
   plot is drawn like the main scope (grid + trace colour by height from the current scope
   palette + body fill).
   v141/v142: the FT8 waterfall is NOT tied to the Display > Wfall Colours scheme (the main
   screen waterfall follows that menu): it always uses the weak DX ramp, and the colour index
   is relative to the slot noise floor (Ft8_RxRenderWfRowRel / Ft8_RxWfNoise) so the noise
   floor sits in dark blue and the signals stand out cyan/yellow/white - the absolute mapping
   put typical RX noise around index 40-50 = a yellow waterfall instead of the blue photo. */
static void lm_ft8main_spec_wf(void)
{
    const lm_pal_t* pal = lm_palette_get();
    const int w = LM_FT8_SPEC_W;          /* 310, x = 5..314 (same buffers as the page) */
    const int x0 = 5;
    const int ph = LM_FM_SPEC_H;
    Ft8_RxSpectrum(lm_ft8_spec_a, w, 8);
    for (int x = 0; x < w; x++) {
        int h = ((int)lm_ft8_spec_a[x] * (ph - 1)) / 255;
        if (h < 0) h = 0;
        if (h > ph - 1) h = ph - 1;
        lm_ft8_spec_h[x] = (uint8_t)h;
    }
    static const uint16_t hz[5] = { 500, 1000, 1500, 2000, 2500 };
    static const char* const hl[5] = { "0.5k", "1.0k", "1.5k", "2.0k", "2.5k" };
    const sFONT* tiny = UiLcdHy28_Font(HH_F_TINY);
    /* ---- spectrum plot: main-scope look (dark background, grid, trace by height, body fill) */
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x0, (uint16_t)w, (uint16_t)LM_FM_SPEC_Y, (uint16_t)ph);
    for (int j = 0; j < ph; j++) {
        uint16_t* row = lm_rowbuf;
        const uint16_t fill = pal->weak ? 0 : lm_scope_body_col(pal, j, ph);
        bool hgrid = false;
        for (int k = 1; k < 6; k++) {                  /* horizontal grid lines, like the main scope */
            const int gy = (ph * k) / 6;
            if (gy > 0 && gy < ph && gy == j) hgrid = true;
        }
        for (int k = 0; k < w; k++) row[k] = hgrid ? pal->grid : pal->bg;
        for (int i = 0; i < 5; i++) {
            const int gx = (int)(((uint32_t)(hz[i] - 200u) * (uint32_t)w) / 2600u);
            if (gx >= 0 && gx < w) row[gx] = pal->grid;
        }
        for (int k = 0; k < w; k++) {
            const int h = (int)lm_ft8_spec_h[k];
            const int top = (ph - 1) - h;
            if (h > 0 && j >= top) {
                const uint16_t col = lm_scope_trace_col(pal, (h * 100) / ph);
                if (j == top) row[k] = col;
                else if (pal->weak) row[k] = hh_lerp565(pal->bodybase, col, pal->body_k ? pal->body_k : 120);
                else row[k] = fill;
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
    /* ---- waterfall: fixed weak DX blue ramp (like the photo, independent of Wfall Colours),
            levels relative to the slot noise floor; labels over its bottom rows */
    {
        const int wz = w, rows = LM_FM_WF_H;
        const int lab0 = rows - 8;                 /* the 8 label rows at the bottom */
        const uint16_t* wfp = UiSpectrum_WaterfallPalette(WFALL_WEAK_DX);
        const int noise = Ft8_RxWfNoise();         /* slot noise floor (median), -1 = empty */
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x0, (uint16_t)wz, (uint16_t)LM_FM_WF_Y, (uint16_t)rows);
        for (int j = 0; j < rows; j++) {
            Ft8_RxRenderWfRowRel(lm_rowbuf, wz, j, rows, wfp, noise);
            if (j >= lab0 && tiny != NULL) {
                const int jr = j - lab0;
                for (int i = 0; i < 5; i++) {
                    const int gx = (int)(((uint32_t)(hz[i] - 200u) * (uint32_t)wz) / 2600u);
                    const int tw = (int)strlen(hl[i]) * 7 + 1;
                    int lx = gx - tw / 2;
                    if (lx < 6) lx = 6;
                    if (lx + tw > wz - 2) lx = wz - 2 - tw;
                    lm_rowbuf_text_over(lm_rowbuf, lx, jr, hl[i], LM_COL_TEXT, tiny);
                }
            }
            UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)wz);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
    }
}

/* decode table: header + up to 7 rows (flag, UTC, dB, DT, Freq, message); redraws only when the
   content hash changed (or force); the caller handles lmfm.hold */
static void lm_ft8main_table(bool force)
{
    lm_myinfo_load();
    const int total = Ft8_RxHistoryCount();
    const int n = (total > LM_FM_ROWS) ? LM_FM_ROWS : total;
    char sig[40];
    snprintf(sig, sizeof(sig), "%d|%08lx", n, (unsigned long)lm_ft8main_table_hash(n));
    if (!force && strcmp(sig, lmfm.tab_sig) == 0) return;
    snprintf(lmfm.tab_sig, sizeof(lmfm.tab_sig), "%s", sig);
    hh_begin();
    lm_fill(0, (uint16_t)LM_FM_HDR_Y, LM_W, (uint16_t)(lm_spec_bottom() - LM_FM_HDR_Y + 1), LM_COL_SPECBG);
    hh_end();
    /* v142: column layout like the reference photo (UTC | dB | DT | Freq | ~ | Message): the
       old layout put DT (right 129), Freq (right 160) and Message (x 164) only a few pixels
       apart and negative DT values even touched dB. Now: dB right 101, DT right 136,
       Freq right 176, "~" separator at 180, Message at 192 (18 chars = 126 px -> ends 318);
       the header labels are centred over their value columns, "Message" over the message area */
    lm_text_c(20, (uint16_t)LM_FM_HDR_Y, 56, "UTC", LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
    lm_text_c(80, (uint16_t)LM_FM_HDR_Y, 21, "dB", LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
    lm_text_c(115, (uint16_t)LM_FM_HDR_Y, 21, "DT", LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
    lm_text_c(148, (uint16_t)LM_FM_HDR_Y, 28, "Freq", LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
    lm_text_c(192, (uint16_t)LM_FM_HDR_Y, 126, "Message", LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
    if (n == 0) {
        ft8_status_t st;
        Ft8_RxStatus(&st);
        const char* msg = st.synced_audio ? "Listening for FT8 signals..." : "NO AUDIO - USB + 12 kHz filter?";
        lm_text_c(0, (uint16_t)(LM_FM_ROW_Y0 + 40), LM_W, msg, LM_COL_DIMTXT, LM_COL_SPECBG, HH_F_TINY);
        return;
    }
    ft8_msg_t m0;
    uint16_t top_slot = 0;
    if (Ft8_RxHistoryAt(0, &m0)) top_slot = m0.slot;
    for (int i = 0; i < n; i++) {
        ft8_msg_t m;
        if (!Ft8_RxHistoryAt(i, &m)) break;
        const uint16_t row = (uint16_t)(LM_FM_ROW_Y0 + i * LM_FM_ROW_STEP);
        const uint16_t age = (uint16_t)(top_slot - m.slot);
        const int fade = (age == 0) ? 256 : ((age == 1) ? 184 : 112);
        char call[12], grid[8];
        lm_ft8_resolve(&m, call, sizeof(call), grid, sizeof(grid));
        const char* iso = call[0] ? Ft8_CountryIso(call) : 0;
        const uint16_t* flag = iso ? Ft8_FlagForIso(iso) : 0;
        lm_ft8_flag_draw(flag, 2, row, LM_COL_SPECBG, fade);
        char hms[12];
        lm_ft8_slot_hms(m.slot, hms, sizeof(hms));
        lm_text(20, (uint16_t)(row + 1), hms, lm_fade565(LM_COL_TEXT, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
        char sb[8];
        snprintf(sb, sizeof(sb), "%3d", (int)m.snr);
        const uint16_t scol = lm_fade565((m.snr >= 0) ? LM_COL_GREEN : ((m.snr >= -12) ? LM_COL_VALUE : LM_COL_LABEL), LM_COL_SPECBG, fade);
        lm_text_r(101, (uint16_t)(row + 1), sb, scol, LM_COL_SPECBG, HH_F_TINY);
        char dtb[8];
        snprintf(dtb, sizeof(dtb), "%.1f", (double)m.dt);
        lm_text_r(136, (uint16_t)(row + 1), dtb, lm_fade565(LM_COL_CYAN, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
        char fb[8];
        snprintf(fb, sizeof(fb), "%4u", (unsigned)m.freq);
        lm_text_r(176, (uint16_t)(row + 1), fb, lm_fade565(LM_COL_CYAN, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
        lm_text(180, (uint16_t)(row + 1), "~", lm_fade565(LM_COL_LABEL, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
        char txt[36];
        snprintf(txt, sizeof(txt), "%.18s", m.text);
        const uint16_t tcol = lm_ft8_is_cq(m.text) ? LM_COL_GREEN : LM_COL_TEXT;
        lm_text(192, (uint16_t)(row + 1), txt, lm_fade565(tcol, LM_COL_SPECBG, fade), LM_COL_SPECBG, HH_F_TINY);
    }
}

/* full repaint of the FT8 main area (after overlays / page return / toggles) */
static void lm_ft8main_force(void)
{
    if (!lmfm.on) return;
    lm_ft8main_spec_wf();
    lmfm.wf_sig = Ft8_RxWfSig();
    lm_ft8main_table(true);
}

/* live update: redraw what changed (spectrum/waterfall when the slot waterfall signature
   changed, table when the decode list changed; the table is frozen while HOLD is on) */
static void lm_ft8main_draw(void)
{
    if (!lmfm.on) return;
    if (lm_overlay_active()) return;
    if (fsel.active) return;                   /* v139: FT8/FT4 frequency list overlay on top */
    if (!Ft8_RxActive()) {                     /* another page stopped the receiver: restart it */
        Ft8_RxStart();
        lm_ft8_force_usb_12k();
        lmfm.wf_sig = 0xFFFFFFFFu;
        lmfm.tab_sig[0] = 0;
    }
    const uint32_t ws = Ft8_RxWfSig();
    if (ws != lmfm.wf_sig) {
        lmfm.wf_sig = ws;
        lm_ft8main_spec_wf();
    }
    if (!lmfm.hold) lm_ft8main_table(false);
}

/* start / stop the main-screen FT8 decoder ("FT8" pill in the non-CW row) */
static void lm_ft8main_toggle(void)
{
    if (lmfm.on) {
        lmfm.on = 0;
        lmfm.hold = 0;
        lmfm.tab_sig[0] = 0;
        Ft8_RxStop();
        lm_draw_middle_force();
        lm_draw_buttons(false);
        return;
    }
    if (ts.dmod_mode == DEMOD_CW) return;      /* FT8 is USB; the pill only exists in the non-CW row */
    if (ts.tune) return;
    if (ts.dmod_mode != DEMOD_USB) UiDriver_SetDemodMode(DEMOD_USB);
    lmf.sel_valid = 0;
    lmfm.on = 1;
    lmfm.hold = 0;
    lmfm.wf_sig = 0xFFFFFFFFu;
    lmfm.tab_sig[0] = 0;
    Ft8_RxStart();
    lm_ft8_force_usb_12k();
    lm_draw_middle_force();
    lm_draw_buttons(false);
}

/* MAP / LOG pills: open the full FT8 page (map or list view); the receiver is already running */
static void lm_ft8main_open_page(bool map)
{
    lm_ft8_open();
    lmf.map_view = map ? 1 : 0;
    lmf.zoom = 0;
    lm_ft8_draw_all();
}

/* MY INFO pill: the editor returns to the main screen when done (lm_mi_back = 2) */
static void lm_ft8main_open_myinfo(void)
{
    lm_mi_back = 2;
    lm_myinfo_open();
}

/* =====================================================================================
 **   TILE MENU (like Icom IC-7300 / Yaesu FT-710): touch tile grid over the classic menu
 **   tree. Level 0 = the top-level categories as tiles; tapping a category opens its
 **   entries as tiles (12 per page, PREV/NEXT); tapping an entry opens an overlay card
 **   with the current value and big - / DEF / + / OK buttons (the encoder also adjusts).
 **   Values and changes go through the classic menu handlers (UiMenu_Tile* API in
 **   ui_menu.c), so every setting behaves exactly like in the classic list menu.
 ** ===================================================================================== */

#define LM_MENU_COLS        3
#define LM_MENU_ROWS        4
#define LM_MENU_TW          100         /* v181: 3 x 100 + 2 x 4 = 308 px inside the 316 px card */
#define LM_MENU_TH          38
#define LM_MENU_X0          6           /* v181: centred 4 px inside the card (x 6..313) */
#define LM_MENU_Y0          38          /* v181: rows 38 / 79 / 120 / 161, last tile ends y 199 */
#define LM_MENU_GAP         3
#define LM_MENU_XGAP        4
#define LM_MENU_PPG         12          /* tiles per page */
#define LM_MENU_MAXD        4
/* v181: MENU 2 look - one rounded card (border cardbrd, fill card) with a dark title strip and
   an amber title holds the tile grid, exactly like the MENU 2 popup; the bottom buttons keep
   their row below the card */
#define LM_MENU_CARD_X      2
#define LM_MENU_CARD_Y      13
#define LM_MENU_CARD_W      316
#define LM_MENU_CARD_H      190         /* y 13..202 (the last tile row ends at y 199) */

#define LM_MB_Y             204
#define LM_MB_H             28
#define LM_MB_X0            8
#define LM_MB_GAP           3
#define LM_MB_NUM           4
static const uint8_t lm_mb_w[LM_MB_NUM] = { 70, 72, 72, 81 };   /* BACK PREV NEXT EXIT: full width 304 px */
static const char* const lm_mb_lab[LM_MB_NUM] = { "BACK", "PREV", "NEXT", "EXIT" };

/* 12x12 category icons ('#' = pixel); index 10 = FT8 decoder tile, index 11 = colours tile,
   index 12 = SSTV decoder tile, index 13 = BROADCAST (SWL) tile, index 14 = RTTY DWD tile */
#define LM_CAT_ICONS 15
static const char* const lm_cat_icon[LM_CAT_ICONS][12] = {
    { "............", ".........#..", "#########.#.", ".........#..", "............",
      "......#.....", "#######.#.#.", "......#.....", "............", "...#........",
      "###########.", "...#........" },                                              /* sliders */
    { "....####....", ".#.#....#.#.", "..########..", ".#..####..#.", ".#.#....#.#.",
      "..##.##.##..", "..##.##.##..", ".#.#....#.#.", ".#..####..#.", "..########..",
      ".#.#....#.#.", "....####...." },                                              /* gear */
    { "############", "#..........#", "#..######..#", "#..#....#..#", "#..#....#..#",
      "#..######..#", "#..........#", "############", "....####....", "............",
      "...######...", "............" },                                              /* monitor */
    { "............", "............", ".....##.....", ".....##.....", "....####....",
      "...######...", "............", "###########.", "............", "...####.....",
      "..#....#....", "...####....." },                                              /* key */
    { "############", ".##########.", "..########..", "...######...", "....####....",
      ".....##.....", ".....##.....", ".....##.....", ".....##.....", ".....##.....",
      ".....##.....", "............" },                                              /* filter */
    { "......####..", ".....####...", "....####....", "...####.....", "..########..",
      "......####..", ".....####...", "....####....", "...####.....", "..####......",
      ".####.......", "..##........" },                                              /* lightning */
    { ".....##.....", "...#....#...", "..#......#..", ".#...##...#.", ".#...##...#.",
      ".#...##...#.", ".#...##...#.", "..#......#..", "...#....#...", ".....##.....",
      "............", "............" },                                              /* touch target */
    { "....####....", "............", "...######...", ".....##.....", ".....##.....",
      ".....##.....", ".....##.....", ".....##.....", "...######...", "............",
      "............", "............" },                                              /* info i */
    { "...#..#.....", ".#..##..#...", "..######....", ".#.#..#.#...", "##.#..#.##..",
      "##.#..#.##..", ".#.#..#.#...", "..######....", ".#...##...#.", ".#..#..#.#..",
      "....#..#....", "...#....#..." },                                              /* bug */
    { ".....##.....", ".....##.....", "....####....", "############", "..########..",
      "...######...", "...######...", "..###..###..", "..##....##..", ".##......##.",
      "............", "............" },                                              /* star */
    { "............", "...#........", "...#....#...", ".#.#....#...", ".#.#..#.#..#",
      ".#.#..#.#..#", ".#.#..#.#..#", "##.#..#.#..##", "##.#..#.#..##", "##.##.#.#..##",
      "##.##.#.#..##", "############" },                                            /* FT8 spectrum */
    { ".#####..####", "#.....#.#..#", "#.....#.#..#", "#.....#.#..#", "#.....#.####",
      ".#####......", "............", ".#####..####", "#.....#.#..#", "#.....#.#..#",
      "#.....#.#..#", ".#####..####" },                                            /* colour swatches */
    { "############", "#..........#", "#...#......#", "#..###.....#", "#..#.#.....#",
      "#..........#", "#....##....#", "#...#.##...#", "#..#..###..#", "#.#...####.#",
      "#....#####.#", "############" },                                            /* picture (SSTV) */
    { ".....##.....", "...#.##.#...", "..#..##..#..", ".#...##...#.", ".....##.....",
      ".....##.....", ".....##.....", "....####....", "...######...", "..########..",
      "............", "............" },                                            /* broadcast antenna */
    { "............", "..#########.", "..#.......#.", "..#.#.#.#.#.", "..#.......#.",
      "..#.#.#.#.#.", "..#.......#.", "..#.#.#.#.#.", "..#.......#.", "..#########.",
      "............", "............" },                                            /* RTTY text */
};

typedef struct {
    uint8_t cat;                        /* category index on the top page */
    uint8_t depth;                      /* 0 = categories, 1.. = items of group stack[depth-1] */
    uint8_t stack[LM_MENU_MAXD];        /* menu group ids */
    uint16_t page;                      /* tile page inside the group */
    uint8_t detail;                     /* detail overlay open (MENU_INFO entries) */
    uint8_t sel_active;                 /* item tile selected inline: amber tile + encoder changes its value */
    uint16_t sel;                       /* selected item index (in the group) */
    uint8_t sel_kind;                   /* MENU_ITEM / MENU_INFO */
    uint8_t cursor;                     /* encoder cursor visible on the tile lmm.sel (FT-710 style) */
    uint8_t style_seen;                 /* ts.modern_ui_style the page was drawn with */
    char    title[28];                  /* current group title */
    char    val_edit[32];               /* value shown in the detail overlay */
} lm_menu_t;

static lm_menu_t lmm;
static uint32_t lmm_clock_tick;         /* last live refresh of the selected clock tile */

/* short tile titles of the top-level categories (full classic labels are used in the header) */
static const char* const lm_cat_title[10] = {
    "Standard", "Config", "Display", "CW", "Filters", "PA", "Touch", "System", "Debug", "Credits"
};

static uint16_t lm_menu_gid(void)
{
    return (lmm.depth > 0) ? lmm.stack[lmm.depth - 1] : 0;
}

static uint16_t lm_menu_count(void)
{
    /* page 1: categories + COLOURS + SSTV; page 2: FT8/FT4 + WSPR TX + WSPR RX + CW MSG + BROADCAST
       + RTTY DWD + NAVTEX + CW BEACON + IBP + HFDL + TUNE + TX ON/OFF + SWR SWEEP */
    if (lmm.depth == 0) return (uint16_t)(UiMenu_TileGroupCount() + 15u);
    return UiMenu_TileChildCount(lm_menu_gid());
}

static uint16_t lm_menu_pages(void)
{
    uint16_t c = lm_menu_count();
    uint16_t p = (uint16_t)((c + LM_MENU_PPG - 1) / LM_MENU_PPG);
    return (p == 0) ? 1 : p;
}

/* copy at most maxch chars, appending ".." when the source is longer */
static void lm_cut_copy(char* dst, size_t nd, const char* src, int maxch)
{
    if (nd == 0) return;
    int l = (src != NULL) ? (int)strlen(src) : 0;
    if (l <= maxch) {
        snprintf(dst, nd, "%s", (src != NULL) ? src : "");
        return;
    }
    if (maxch <= 2) { l = maxch; snprintf(dst, nd, "%.*s", l, src); return; }
    snprintf(dst, nd, "%.*s..", maxch - 2, src);
}

/* wrap a label into two lines of at most maxch chars each (word boundary when possible).
   Only the LAST line gets ".." when the text still does not fit. */
static void lm_wrap2(const char* src, char* l1, size_t n1, char* l2, size_t n2, int maxch)
{
    if (n1 == 0 || n2 == 0) return;
    l1[0] = 0; l2[0] = 0;
    if (src == NULL || maxch < 1) return;
    int len = (int)strlen(src);
    if (len <= maxch) { snprintf(l1, n1, "%s", src); return; }
    /* prefer a word boundary (space) inside the first line */
    int cut = 0;
    for (int i = maxch; i > 0; i--) {
        if (src[i] == ' ') { cut = i; break; }
    }
    if (cut <= 0) {
        /* single long word: hard cut the first line, no dots here */
        snprintf(l1, n1, "%.*s", maxch, src);
        const char* rest = src + maxch;
        if ((int)strlen(rest) > maxch) lm_cut_copy(l2, n2, rest, maxch);
        else snprintf(l2, n2, "%s", rest);
        return;
    }
    snprintf(l1, n1, "%.*s", cut, src);
    int start = cut;
    while (src[start] == ' ') start++;
    const char* rest = src + start;
    if ((int)strlen(rest) > maxch) lm_cut_copy(l2, n2, rest, maxch);   /* appends ".." */
    else snprintf(l2, n2, "%s", rest);
}

static void lm_icon12(const char* const rows[12], uint16_t x, uint16_t y, uint16_t fg, uint16_t bg)
{
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(x, 12, y, 12);
    for (uint16_t r = 0; r < 12; r++) {
        for (uint16_t c = 0; c < 12; c++) lm_rowbuf[c] = (rows[r][c] == '#') ? fg : bg;
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 12);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* tile grid geometry */
static void lm_menu_tile_rect(uint16_t k, uint16_t* x, uint16_t* y)
{
    int col = (int)(k % LM_MENU_COLS);
    int row = (int)(k / LM_MENU_COLS);
    *x = (uint16_t)(LM_MENU_X0 + col * (LM_MENU_TW + LM_MENU_XGAP));
    *y = (uint16_t)(LM_MENU_Y0 + row * (LM_MENU_TH + LM_MENU_GAP));
}

/* wide 102 x 38 tile: category = icon + title in the 8x12 font + sub line; item = two 8x8 label
   lines (13 chars each) over a separator and the value line (13 chars) */
#define LM_MENU_TXT_CH  12              /* chars per line on an item tile (8x12 font, 8 px advance) */
#define LM_MENU_SUB_CH  10              /* chars on the category sub line (x+22 .. tile edge) */

/* palette of the tile menu: the same palette as the main screen (dark slate-navy by default),
   so the menu integrates with the selected main-screen style */
static const lm_cols_t* lm_menu_cols(void)
{
    return lm_cols_style();
}

/* 100 x 38 tile, v181: the MENU 2 cell look - rounded 4 px cell filled with the button colour
   (border btnbrd), tiny cyan label lines over an amber 8x12 value; selected states like
   MENU 2: 1 = encoder cursor (track fill, amber outline, amber label, white value),
   2 = value-edit (solid amber, dark text). Category tiles: icon + 8x12 title + tiny sub line.
   The background behind the tiles is the menu card (C->card), not the screen bg. */
static void lm_menu_tile(uint16_t x, uint16_t y, const char* l1, const char* l2,
                         const char* val, int icon, uint8_t selected)
{
    const lm_cols_t* C = lm_menu_cols();
    const uint16_t tbg = (selected == 2) ? C->value : ((selected == 1) ? C->track : C->btn);
    const uint16_t tfg = (selected == 2) ? C->bg : ((selected == 1) ? C->value : C->text);
    const uint16_t lfg = (selected == 2) ? C->bg : ((selected == 1) ? C->value : C->label);
    uint16_t tvf = (selected == 2) ? C->bg : ((selected == 1) ? C->text : C->value);
    const uint16_t tbrd = (selected >= 1) ? C->value : C->btnbrd;
    if (selected != 2 && val != NULL && (strcmp(val, "n/a") == 0 || strcmp(val, "--") == 0)) tvf = C->dimtxt;
    lm_round_panel(x, y, LM_MENU_TW, LM_MENU_TH, 4, tbrd, tbg, C->card);
    if (icon >= 0 && icon < LM_CAT_ICONS) {
        lm_icon12(lm_cat_icon[icon], (uint16_t)(x + 4), (uint16_t)(y + 13),
                  (selected == 1) ? C->value : C->cyan, tbg);
        lm_text((uint16_t)(x + 19), (uint16_t)(y + 7), l1, tfg, tbg, HH_F_SMALL);
        char sub[20];
        const char* sv = l2[0] ? l2 : val;
        if (sv != NULL && sv[0]) {
            lm_cut_copy(sub, sizeof(sub), sv, LM_MENU_SUB_CH);
            lm_text((uint16_t)(x + 19), (uint16_t)(y + 23), sub, lfg, tbg, HH_F_TINY);
        }
        return;
    }
    if (l2[0]) {
        lm_text_c(x, (uint16_t)(y + 4), LM_MENU_TW, l1, lfg, tbg, HH_F_TINY);
        lm_text_c(x, (uint16_t)(y + 13), LM_MENU_TW, l2, lfg, tbg, HH_F_TINY);
        if (val != NULL && val[0]) {
            char v[20];
            lm_cut_copy(v, sizeof(v), val, 12);
            lm_text_c(x, (uint16_t)(y + 24), LM_MENU_TW, v, tvf, tbg, HH_F_SMALL);
        }
    } else {
        lm_text_c(x, (uint16_t)(y + ((val != NULL && val[0]) ? 7 : 15)), LM_MENU_TW, l1, lfg, tbg, HH_F_TINY);
        if (val != NULL && val[0]) {
            char v[20];
            lm_cut_copy(v, sizeof(v), val, 12);
            lm_text_c(x, (uint16_t)(y + 21), LM_MENU_TW, v, tvf, tbg, HH_F_SMALL);
        }
    }
}

/* draw (or redraw) a single item tile with its current label/value and selection state */
static uint16_t lm_menu_prepare(uint16_t* pages_out);
static void lm_menu_draw(void);
static void lm_menu_buttons_draw(void);
/* draw (or redraw) a single tile by its global index (works on every page, categories and
   extra tiles included) - needed by the encoder cursor on the top-level page too */
static uint16_t lm_menu_prepare(uint16_t* pages_out);
static void lm_menu_redraw_tile(uint16_t idx);
static void lm_menu_item_redraw(uint16_t idx)
{
    lm_menu_redraw_tile(idx);
}

/* live refresh of the selected tile when it is a clock (UTC) setting: the seconds keep
   running on the amber tile while the operator watches the clock and turns the encoder */
static void lm_menu_tick(void)
{
    /* a tile that toggles the main screen style changes the menu palette as well: redraw the
       whole page in the new colours instead of leaving a mix of old and new tiles */
    if (lmm.style_seen != (uint8_t)(ts.modern_ui_style ? 1u : 0u)) {
        lmm.style_seen = (uint8_t)(ts.modern_ui_style ? 1u : 0u);
        lm_menu_draw();
    }
    if (lmm.depth == 0 || !lmm.sel_active) return;
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lmm_clock_tick) < 25u) return;
    lmm_clock_tick = now;
    const uint16_t gid = lm_menu_gid();
    const uint16_t num = UiMenu_TileChildNumber(gid, lmm.sel);
    switch (num) {
    case MENU_CLOCK_SEC:
    case MENU_CLOCK_MIN:
    case MENU_CLOCK_HOUR:
    case MENU_CLOCK_DAY:
    case MENU_CLOCK_MONTH:
    case MENU_CLOCK_YEAR:
        lm_menu_item_redraw(lmm.sel);
        break;
    default:
        break;
    }
}

/* bottom button row: BACK, PREV, NEXT, EXIT - full width, pill shaped */
enum { LM_MB_BACK = 0, LM_MB_PREV, LM_MB_NEXT, LM_MB_EXIT, LM_MB_NUMB };

static uint16_t lm_mb_x(int i)
{
    uint16_t x = LM_MB_X0;
    for (int k = 0; k < i; k++) x = (uint16_t)(x + lm_mb_w[k] + LM_MB_GAP);
    return x;
}

static void lm_menu_button(int i, bool enabled)
{
    const lm_cols_t* C = lm_menu_cols();
    const uint16_t x = lm_mb_x(i);
    const uint16_t y = LM_MB_Y, h = LM_MB_H, w = lm_mb_w[i];
    const char* const* lab = lm_mb_lab;
    const uint16_t brd = enabled ? C->btnbrd : C->sep;
    const uint16_t txt = enabled ? C->btntxt : C->dimtxt;
    const uint8_t rad = 6;              /* v181: rounded card buttons like the MENU 2 / chooser cards */
    lm_round_panel(x, y, w, h, rad, brd, C->btn, C->bg);
    lm_text_c(x, (uint16_t)(y + (h - 12) / 2), w, lab[i], txt, C->btn, HH_F_SMALL);
}

/* redraw the bottom button row only (used after a tap flash is restored) */
static void lm_menu_buttons_draw(void)
{
    const uint16_t pages = lm_menu_pages();
    lm_menu_button(LM_MB_BACK, true);
    lm_menu_button(LM_MB_PREV, lmm.page > 0);
    lm_menu_button(LM_MB_NEXT, (lmm.page + 1) < pages);
    lm_menu_button(LM_MB_EXIT, true);
}

/* detail overlay geometry */
#define LM_MD_X     12
#define LM_MD_Y     34
#define LM_MD_W     296
#define LM_MD_H     170
#define LM_MD_BMIN_X (LM_MD_X + 16)
#define LM_MD_BMID_X (LM_MD_X + 108)
#define LM_MD_BPLU_X (LM_MD_X + 200)
#define LM_MD_BW    80
#define LM_MD_BY    (LM_MD_Y + 76)
#define LM_MD_BH    36
#define LM_MD_OK_X  (LM_MD_X + 80)
#define LM_MD_OK_Y  (LM_MD_Y + 122)
#define LM_MD_OK_W  136
#define LM_MD_OK_H  36

/* the value box of the detail card: redrawn ALONE when the value changes (one bulk window for
   the box + the centred text), so stepping through values in the tile menu does not flicker */
static void lm_menu_detail_value_draw(void)
{
    const lm_cols_t* C = lm_menu_cols();
    const uint16_t vx = (uint16_t)(LM_MD_X + 12), vy = (uint16_t)(LM_MD_Y + 30);
    const uint16_t vw = (uint16_t)(LM_MD_W - 24), vh = 38;
    lm_round_panel(vx, vy, vw, vh, 4, C->sep, C->bg, C->card);
    const int len = (int)strlen(lmm.val_edit);
    if (len <= (int)((vw - 8) / 8)) {
        lm_text_c(vx, (uint16_t)(vy + (vh - 12) / 2), vw, lmm.val_edit, C->value, C->bg, HH_F_SMALL);
    } else {
        char v1[40], v2[40];
        lm_wrap2(lmm.val_edit, v1, sizeof(v1), v2, sizeof(v2), (int)((vw - 8) / 7));
        lm_text_c(vx, (uint16_t)(vy + 6), vw, v1, C->value, C->bg, HH_F_TINY);
        if (v2[0]) lm_text_c(vx, (uint16_t)(vy + 18), vw, v2, C->value, C->bg, HH_F_TINY);
    }
}

/* detail card drawn OVER the tile grid (the card itself is one bulk window; the tiles under it
   are covered, nothing is cleared first) */
static void lm_menu_detail_draw(void)
{
    const lm_cols_t* C = lm_menu_cols();
    const uint16_t gid = lm_menu_gid();
    const char* label = UiMenu_TileChildLabel(gid, lmm.sel);
    char l1[24], l2[24];
    lm_wrap2(label, l1, sizeof(l1), l2, sizeof(l2), 34);

    lm_round_panel(LM_MD_X, LM_MD_Y, LM_MD_W, LM_MD_H, 6, C->value, C->card, C->bg);
    lm_text_c(LM_MD_X, (uint16_t)(LM_MD_Y + 7), LM_MD_W, l1, C->text, C->card, HH_F_TINY);
    if (l2[0]) lm_text_c(LM_MD_X, (uint16_t)(LM_MD_Y + 17), LM_MD_W, l2, C->text, C->card, HH_F_TINY);

    lm_menu_detail_value_draw();

    const bool editable = (lmm.sel_kind == MENU_ITEM);
    if (editable) {
        static const char* const bl[3] = { "-", "DEF", "+" };
        const uint16_t bx[3] = { LM_MD_BMIN_X, LM_MD_BMID_X, LM_MD_BPLU_X };
        for (int i = 0; i < 3; i++) {
            lm_round_panel(bx[i], LM_MD_BY, LM_MD_BW, LM_MD_BH, 5, C->btnbrd, C->btn, C->card);
            lm_text_c(bx[i], (uint16_t)(LM_MD_BY + (LM_MD_BH - 12) / 2), LM_MD_BW, bl[i], C->btntxt, C->btn, HH_F_SMALL);
        }
    }
    lm_round_panel(LM_MD_OK_X, LM_MD_OK_Y, LM_MD_OK_W, LM_MD_OK_H, 5, C->green, C->ok, C->card);
    lm_text_c(LM_MD_OK_X, (uint16_t)(LM_MD_OK_Y + (LM_MD_OK_H - 12) / 2), LM_MD_OK_W, "OK", C->text, C->ok, HH_F_SMALL);
}

static void lm_menu_page_indicator(uint16_t pages)
{
    const lm_cols_t* C = lm_menu_cols();
    char pg[12], fld[8];
    if (1) return;                          /* the page pill sits in the title band */
    if (pages > 1) snprintf(pg, sizeof(pg), "%u/%u", (unsigned)(lmm.page + 1), (unsigned)pages);
    else pg[0] = 0;
    lm_pad_field(fld, sizeof(fld), pg, 5);
    lm_text(6, 32, fld, C->label, C->bg, HH_F_TINY);       /* fixed 5-char field above the grid */
}

static void lm_menu_header_draw(uint16_t count)
{
    const lm_cols_t* C = lm_menu_cols();
    const uint16_t pages = lm_menu_pages();
    (void)count;
    /* v181: MENU 2 look - one rounded card (border cardbrd, fill card) holds the whole menu;
       its dark title strip carries the amber centred title (like "MENU 2" in the popup) and
       the rounded page pill on the right */
    hh_begin();
    lm_round_panel(LM_MENU_CARD_X, LM_MENU_CARD_Y, LM_MENU_CARD_W, LM_MENU_CARD_H, 7, C->cardbrd, C->card, C->bg);
    lm_fill((uint16_t)(LM_MENU_CARD_X + 4), (uint16_t)(LM_MENU_CARD_Y + 3), (uint16_t)(LM_MENU_CARD_W - 8), 14, C->title);
    hh_end();
    {
        char t[40], tc[36];
        if (lmm.depth == 0) snprintf(t, sizeof(t), "%s", "Configuration Menu");
        else snprintf(t, sizeof(t), "%s", lmm.title);
        lm_cut_copy(tc, sizeof(tc), t, 20);     /* 20 chars = 160 px, centred: clears the page pill */
        lm_text_c(LM_MENU_CARD_X, (uint16_t)(LM_MENU_CARD_Y + 4), LM_MENU_CARD_W, tc, C->value, C->title, HH_F_SMALL);
    }
    {
        char pg[16];
        snprintf(pg, sizeof(pg), "%u/%u", (unsigned)(lmm.page + 1), (unsigned)pages);
        const uint16_t pw = (uint16_t)((int)strlen(pg) * 7 + 12);
        const uint16_t px = (uint16_t)(LM_MENU_CARD_X + LM_MENU_CARD_W - 6 - pw);
        const uint16_t py = (uint16_t)(LM_MENU_CARD_Y + 3);
        lm_round_panel(px, py, pw, 14, 7, C->cardbrd, C->card, C->title);
        lm_text_c(px, (uint16_t)(py + 3), pw, pg, C->value, C->card, HH_F_TINY);
    }
}

static uint16_t lm_menu_prepare(uint16_t* pages_out)
{
    uint16_t count = lm_menu_count();
    uint16_t pages = lm_menu_pages();
    if (lmm.page >= pages) lmm.page = (uint16_t)(pages - 1);
    if (lmm.depth > 0 && count == 0) {
        lmm.depth--;
        count = lm_menu_count();
        pages = lm_menu_pages();
        lmm.page = 0;
    }
    if (pages_out != 0) *pages_out = pages;
    return count;
}

/* the tile grid only: clears just the grid band (one bulk fill) and draws the tiles of the
   current page. Used on page/group changes and when closing the detail card. */
/* draw one tile of the current page (idx is the global tile index) */
static void lm_menu_draw_one_tile(uint16_t k, uint16_t idx)
{
    uint16_t x, y;
    lm_menu_tile_rect(k, &x, &y);
    const uint8_t csel = (uint8_t)((lmm.cursor && lmm.sel == idx) ? 1u : 0u);
    char l1[24], l2[24], val[24];
    val[0] = 0;
    const char* label = "";
    int icon = -1;
    if (lmm.depth == 0) {
        if (idx >= UiMenu_TileGroupCount()) {
            const uint16_t extra = (uint16_t)(idx - UiMenu_TileGroupCount());
            if (extra == 0) {
                /* page 1: scope / waterfall colour presets + custom colours */
                lm_menu_tile(x, y, "COLOURS", "SCOPE / WF", NULL, 11, csel);
            } else if (extra == 1) {
                /* page 1: SSTV decoder page */
                lm_menu_tile(x, y, "SSTV", "DECODER", NULL, 12, csel);
            } else if (extra == 2) {
                /* page 2: FT8 / FT4 decoder page (with the other decoders) */
                lm_menu_tile(x, y, "FT8/FT4", "DECODER", NULL, 10, csel);
            } else if (extra == 3) {
                /* page 2: WSPR transmitter page */
                lm_menu_tile(x, y, "WSPR", "TX", NULL, 10, csel);
            } else if (extra == 4) {
                /* page 2: WSPR receiver page */
                lm_menu_tile(x, y, "WSPR", "RX", NULL, 10, csel);
            } else if (extra == 5) {
                /* page 2: CW keyer messages page */
                lm_menu_tile(x, y, "CW MSG", "KEYER", NULL, 3, csel);
            } else if (extra == 6) {
                /* page 2: broadcast (MW / SW) listening page */
                lm_menu_tile(x, y, "BROADCAST", "SWL RADIO", NULL, 13, csel);
            } else if (extra == 7) {
                /* page 2: RTTY weather (DWD) decoder page */
                lm_menu_tile(x, y, "RTTY DWD", "WEATHER", NULL, 14, csel);
            } else if (extra == 8) {
                /* page 2: NAVTEX (SITOR-B) maritime weather / safety messages page */
                lm_menu_tile(x, y, "NAVTEX", "518/490", NULL, 14, csel);
            } else if (extra == 9) {
                /* page 2: CW beacon (VVV DE <call> <grid> ...) automatic transmit page */
                lm_menu_tile(x, y, "CW BEACON", "VVV AUTO", NULL, 3, csel);
            } else if (extra == 10) {
                /* page 2: International Beacon Project monitor / tuning page */
                lm_menu_tile(x, y, "IBP", "BEACONS", NULL, 13, csel);
            } else if (extra == 11) {
                /* page 2: HFDL aviation datalink decoder page */
                lm_menu_tile(x, y, "HFDL", "AERO DATA", NULL, 13, csel);
            } else if (extra == 12) {
                /* page 2: TUNE carrier pill (moved from the main screen buttons) */
                const bool on = (ts.tune != 0);
                lm_menu_tile(x, y, "TUNE", on ? "ON" : "OFF", NULL, 0, on ? 2 : csel);
            } else if (extra == 13) {
                /* page 2: TX ON / TX OFF pill (TX disable / practice mode) */
                const bool dis = RadioManagement_IsTxDisabled();
                lm_menu_tile(x, y, dis ? "TX OFF" : "TX ON", dis ? "DISABLED" : "ENABLED",
                             NULL, 0, dis ? 2 : csel);
            } else {
                /* page 2: SWR SWEEP - 17 point antenna SWR survey across +/-80 kHz (v131, v140: 10 kHz step) */
                lm_menu_tile(x, y, "SWR SWEEP", "17 POINTS", NULL, 0, csel);
            }
            return;
        }
        label = (idx < 10) ? lm_cat_title[idx] : UiMenu_TileGroupLabel(idx);
        snprintf(l1, sizeof(l1), "%s", label);
        char extra[16];
        uint16_t cc = UiMenu_TileChildCount(UiMenu_TileGroupId(idx));
        snprintf(extra, sizeof(extra), "%u items", (unsigned)cc);
        icon = (int)idx;        /* category icon */
        lm_menu_tile(x, y, l1, "", extra, icon, csel);
    } else {
        const uint16_t gid = lm_menu_gid();
        label = UiMenu_TileChildLabel(gid, idx);
        lm_wrap2(label, l1, sizeof(l1), l2, sizeof(l2), LM_MENU_TXT_CH);
        if (l1[0] == 0) snprintf(l1, sizeof(l1), "%s", (label != NULL) ? label : "");
        UiMenu_TileChildValue(gid, (uint16_t)idx, val, sizeof(val));
        const uint8_t st = (lmm.sel_active && lmm.sel == idx) ? 2 : csel;
        lm_menu_tile(x, y, l1, l2, val, -1, st);
    }
}

/* redraw a single tile by its index on the current page */
static void lm_menu_redraw_tile(uint16_t idx)
{
    uint16_t pages = 1;
    const uint16_t count = lm_menu_prepare(&pages);
    if (idx >= count) return;
    if (idx < lmm.page * LM_MENU_PPG || idx >= (uint16_t)(lmm.page * LM_MENU_PPG + LM_MENU_PPG)) return;
    lm_menu_draw_one_tile((uint16_t)(idx - lmm.page * LM_MENU_PPG), idx);
}

/* the tile grid only: clears just the grid band (one bulk fill) and draws the tiles of the
   current page. Used on page/group changes and when closing the detail card. */
static void lm_menu_draw_tiles(void)
{
    const lm_cols_t* C = lm_menu_cols();
    uint16_t pages = 1;
    const uint16_t count = lm_menu_prepare(&pages);
    /* v181: clear the grid band to the card fill (not the screen bg), inside the card borders */
    hh_begin();
    lm_fill((uint16_t)(LM_MENU_CARD_X + 2), 32, (uint16_t)(LM_MENU_CARD_W - 4), (uint16_t)(LM_MB_Y - 3 - 32), C->card);
    hh_end();
    lm_menu_page_indicator(pages);
    for (uint16_t k = 0; k < LM_MENU_PPG; k++) {
        uint16_t idx = (uint16_t)(lmm.page * LM_MENU_PPG + k);
        if (idx >= count) break;
        lm_menu_draw_one_tile(k, idx);
    }
}

/* header + tiles + bottom buttons (no screen clear, no top bar: those do not change while
   navigating the menu, so they are left alone -> no full screen flash on every tap) */
static void lm_menu_draw_page(void)
{
    uint16_t pages = 1;
    const uint16_t count = lm_menu_prepare(&pages);
    lm_menu_header_draw(count);
    lm_menu_draw_tiles();
    lm_menu_buttons_draw();
}

/* full draw of the menu screen (only when the menu is opened from the main screen) */
static void lm_menu_draw(void)
{
    const lm_cols_t* C = lm_menu_cols();
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, C->bg);
    hh_end();
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    lm_draw_top(true);
    lm_menu_draw_page();
}

static void lm_menu_detail_refresh(void)
{
    UiMenu_TileChildValue(lm_menu_gid(), lmm.sel, lmm.val_edit, sizeof(lmm.val_edit));
}

static void lm_menu_open(void)
{
    if (lm.screen != LM_SCREEN_MAIN) return;
    lm_overlay_reset();                 /* v131: drop any main-screen popup before the tile menu */
    memset(&lmm, 0, sizeof(lmm));
    lmm.depth = 0;
    lmm.page = 0;
    lmm.style_seen = (uint8_t)(ts.modern_ui_style ? 1u : 0u);
    lm.screen = LM_SCREEN_MENU;
    lm_menu_draw();
}

/* back from a decoder / extra page to the tile menu, on the page holding its tile
   (so the operator does not fall out to the main screen on every BACK) */
static void lm_return_to_menu(void)
{
    lmm.depth = 0;
    lmm.sel_active = 0;
    lmm.cursor = 0;
    lmm.detail = 0;
    lmm.title[0] = 0;
    if (lmm.page > 1) lmm.page = 1;
    lm.screen = LM_SCREEN_MENU;
    lm.top_sig[0] = 0;
    lm.dbm_sig[0] = 0;
    lm.clock_sig[0] = 0;
    lm_menu_draw();
}

static void lm_menu_close(void)
{
    lm.screen = LM_SCREEN_MAIN;
    lm.last_tick = ts.sysclock;
    lm.last_spec_tick = ts.sysclock;
    lm.view_seen = hh_view_code();
    lm.scope_sig = lm_scope_sig();
    lm.wf_line_seen = 0xFFFFFFFFu;
    lm.ruler_sig[0] = 0;
    lm_draw_all();
}

static void lm_menu_enter_group(uint16_t idx)
{
    if (lmm.depth == 0) {
        uint16_t gid = UiMenu_TileGroupId(idx);
        lmm.stack[0] = (uint8_t)gid;
        lmm.depth = 1;
        const char* lab = UiMenu_TileGroupLabel(idx);
        snprintf(lmm.title, sizeof(lmm.title), "%s", (lab != NULL) ? lab : "");
        lmm.page = 0;
        lmm.sel_active = 0;
        lmm.cursor = 0;
        lmm.detail = 0;
        lm_menu_draw_page();
        return;
    }
    uint8_t kind = UiMenu_TileChildKind(lm_menu_gid(), idx);
    if (kind == (uint8_t)MENU_GROUP) {
        if (lmm.depth < LM_MENU_MAXD) {
            const char* lab = UiMenu_TileChildLabel(lm_menu_gid(), idx);
            uint16_t num = UiMenu_TileChildNumber(lm_menu_gid(), idx);
            snprintf(lmm.title, sizeof(lmm.title), "%s", (lab != NULL) ? lab : "");
            lmm.stack[lmm.depth] = (uint8_t)num;
            lmm.depth++;
            lmm.page = 0;
            lmm.sel_active = 0;
            lmm.cursor = 0;
            lmm.detail = 0;
            lm_menu_draw_page();
        }
        return;
    }
    if (kind == (uint8_t)MENU_ITEM) {
        /* inline selection instead of the old popup card: the tapped tile lights up amber and
           the encoder changes its value right on the tile (tap the tile again to deselect) */
        const uint16_t prev = lmm.sel;
        const uint8_t had = lmm.sel_active;
        lmm.detail = 0;
        lmm.sel = idx;
        lmm.sel_kind = kind;
        lmm.sel_active = 1;
        if (had && prev != idx) lm_menu_item_redraw(prev);
        lm_menu_item_redraw(idx);
        return;
    }
    if (kind == (uint8_t)MENU_INFO) {
        lmm.sel = idx;
        lmm.sel_kind = kind;
        lmm.sel_active = 0;
        lmm.detail = 1;
        lm_menu_detail_refresh();
        lm_menu_detail_draw();
    }
}

static void lm_menu_detail_change(int dir)
{
    if (lmm.sel_kind != (uint8_t)MENU_ITEM) return;
    UiMenu_TileChildChange(lm_menu_gid(), lmm.sel, dir);
    lm_menu_detail_refresh();
    lm_menu_detail_value_draw();
}

static void lm_menu_detail_default(void)
{
    if (lmm.sel_kind != (uint8_t)MENU_ITEM) return;
    UiMenu_TileChildDefault(lm_menu_gid(), lmm.sel);
    lm_menu_detail_refresh();
    lm_menu_detail_value_draw();
}

/* activate the tile idx of the current page: opens an extra page (FT8, SSTV, ...), enters a
   group, toggles the value-edit state of an item tile or opens an info card. Used by touch and
   by the encoder confirm button. */
static void lm_menu_tile_activate(uint16_t idx)
{
    if (lmm.depth == 0 && idx >= UiMenu_TileGroupCount()) {
        lmm.cursor = 0;
        const uint16_t extra = (uint16_t)(idx - UiMenu_TileGroupCount());
        lmm.page = (extra >= 2) ? 1 : 0;        /* page to return to from the opened page */
        if (extra == 0) lm_colors_open();
        else if (extra == 1) lm_sstv_open();
        else if (extra == 2) lm_ft8_open();
        else if (extra == 3) lm_wspr_open();
        else if (extra == 4) lm_wrx_open();
        else if (extra == 5) lm_cwmsg_open();
        else if (extra == 6) lm_bc_open();
        else if (extra == 7) lm_rtty_open();
        else if (extra == 8) lm_navtex_open();
        else if (extra == 9) lm_cwb_open();
        else if (extra == 10) lm_ibp_open();
        else if (extra == 11) lm_hfdl_open();
        else if (extra == 12) {
            UiDriver_ToggleTuneMode();
            /* v176: stopping keeps the tile menu; starting closes it and shows the START/CANCEL
               confirmation popup on the main screen (UiModern_ConfirmTune) */
            if (lm.screen == LM_SCREEN_MENU) lm_menu_redraw_tile(idx);
        } else if (extra == 13) {
            UiDriver_ToggleTxDisable();
            lm_menu_redraw_tile(idx);
        } else {
            /* SWR SWEEP: leave the tile menu and show the START/CANCEL warning on the main
               screen (v181: same confirmation as TUNE before the sweep transmits) */
            lm_menu_close();
            lm_conf_open_sweep();
        }
        return;
    }
    if (lmm.depth > 0 && UiMenu_TileChildKind(lm_menu_gid(), idx) == (uint8_t)MENU_ITEM &&
        lmm.sel_active && lmm.sel == idx) {
        lmm.sel_active = 0;             /* confirm: leave the value-edit state, cursor stays */
        lm_menu_item_redraw(idx);
        return;
    }
    lmm.cursor = 0;
    lm_menu_enter_group(idx);
}

/* move the encoder cursor to tile idx (moves across pages automatically) */
static void lm_menu_cursor_set(uint16_t idx)
{
    const uint16_t count = lm_menu_count();
    if (count == 0) return;
    if (idx >= count) idx = (uint16_t)(count - 1);
    const uint16_t old = lmm.sel;
    const uint8_t had = lmm.cursor;
    const uint16_t oldpage = lmm.page;
    lmm.sel = idx;
    lmm.sel_kind = (lmm.depth == 0) ? 0 : UiMenu_TileChildKind(lm_menu_gid(), idx);
    lmm.sel_active = 0;
    lmm.cursor = 1;
    lmm.page = (uint16_t)(idx / LM_MENU_PPG);
    if (lmm.page != oldpage) {
        lm_menu_draw_page();
    } else if (had && old != idx) {
        lm_menu_redraw_tile(old);
        lm_menu_redraw_tile(idx);
    } else {
        lm_menu_redraw_tile(idx);
    }
}

static bool lm_in_rect(int px, int py, int x, int y, int w, int h)
{
    return px >= x && px < x + w && py >= y && py < y + h;
}

static void lm_menu_touch(int px, int py, bool long_press)
{
    (void)long_press;
    if (lmm.detail) {
        if (lm_in_rect(px, py, LM_MD_BMIN_X, LM_MD_BY, LM_MD_BW, LM_MD_BH)) {
            lm_menu_detail_change(-1);
            lm_tap_flash(LM_MD_BMIN_X, LM_MD_BY, LM_MD_BW, LM_MD_BH, "-", HH_F_SMALL);
            return;
        }
        if (lm_in_rect(px, py, LM_MD_BMID_X, LM_MD_BY, LM_MD_BW, LM_MD_BH)) {
            lm_menu_detail_default();
            lm_tap_flash(LM_MD_BMID_X, LM_MD_BY, LM_MD_BW, LM_MD_BH, "DEF", HH_F_SMALL);
            return;
        }
        if (lm_in_rect(px, py, LM_MD_BPLU_X, LM_MD_BY, LM_MD_BW, LM_MD_BH)) {
            lm_menu_detail_change(+1);
            lm_tap_flash(LM_MD_BPLU_X, LM_MD_BY, LM_MD_BW, LM_MD_BH, "+", HH_F_SMALL);
            return;
        }
        if (lm_in_rect(px, py, LM_MD_OK_X, LM_MD_OK_Y, LM_MD_OK_W, LM_MD_OK_H)) {
            lmm.detail = 0;
            lm_menu_draw_page();            /* v181: card + tiles + buttons (detail card reached the card edge) */
            return;
        }
        /* value box short tap = +1 as well (quick toggle for ON/OFF items) */
        if (lm_in_rect(px, py, LM_MD_X + 12, LM_MD_Y + 30, LM_MD_W - 24, 38)) { lm_menu_detail_change(+1); return; }
        if (!lm_in_rect(px, py, LM_MD_X, LM_MD_Y, LM_MD_W, LM_MD_H)) {
            lmm.detail = 0;
            lm_menu_draw_page();            /* v181: card + tiles + buttons */
        }
        return;
    }
    /* bottom buttons */
    if (py >= LM_MB_Y && py < LM_MB_Y + LM_MB_H) {
        for (int i = 0; i < LM_MB_NUMB; i++) {
            const int bx = (int)lm_mb_x(i);
            if (px >= bx && px < bx + (int)lm_mb_w[i]) {
                switch (i) {
                case LM_MB_BACK:
                    if (lmm.depth > 0) {
                        lmm.depth--;
                        lmm.page = 0;
                        lmm.sel_active = 0;
                        lmm.cursor = 0;
                        lmm.detail = 0;
                        if (lmm.depth > 0) {
                            /* recompute the title of the parent group from the category list */
                            uint16_t gi;
                            snprintf(lmm.title, sizeof(lmm.title), "%s", "MENU");
                            for (gi = 0; gi < UiMenu_TileGroupCount(); gi++) {
                                if (UiMenu_TileGroupId(gi) == lmm.stack[lmm.depth - 1]) {
                                    snprintf(lmm.title, sizeof(lmm.title), "%s", UiMenu_TileGroupLabel(gi));
                                    break;
                                }
                            }
                        }
                        lm_menu_draw_page();
                        lm_tap_flash(lm_mb_x(i), LM_MB_Y, lm_mb_w[i], LM_MB_H, lm_mb_lab[i], HH_F_SMALL);
                    } else {
                        lm_menu_close();
                    }
                    break;
                case LM_MB_PREV:
                    if (lmm.page > 0) {
                        lmm.page--; lmm.sel_active = 0; lmm.cursor = 0; lm_menu_draw_page();
                        lm_tap_flash(lm_mb_x(i), LM_MB_Y, lm_mb_w[i], LM_MB_H, lm_mb_lab[i], HH_F_SMALL);
                    }
                    break;
                case LM_MB_NEXT:
                    if ((lmm.page + 1) < lm_menu_pages()) {
                        lmm.page++; lmm.sel_active = 0; lmm.cursor = 0; lm_menu_draw_page();
                        lm_tap_flash(lm_mb_x(i), LM_MB_Y, lm_mb_w[i], LM_MB_H, lm_mb_lab[i], HH_F_SMALL);
                    }
                    break;
                case LM_MB_EXIT:
                default:
                    lm_menu_close();
                    break;
                }
                return;
            }
        }
        return;
    }
    /* tiles */
    uint16_t count = lm_menu_count();
    for (uint16_t k = 0; k < LM_MENU_PPG; k++) {
        uint16_t idx = (uint16_t)(lmm.page * LM_MENU_PPG + k);
        if (idx >= count) break;
        uint16_t x, y;
        lm_menu_tile_rect(k, &x, &y);
        if (px >= (int)x && px < (int)x + LM_MENU_TW && py >= (int)y && py < (int)y + LM_MENU_TH) {
            lmm.cursor = 0;
            lm_menu_tile_activate(idx);
            return;
        }
    }
}

/* =====================================================================================
 **   COLOURS page (LM_SCREEN_COLORS): the look of the modern scope (22.12: "ramanem la o
 **   culoare de waterfall si doar la scope sa avem mai multe optiuni de culori" - the
 **   waterfall ramp is selected by Display > Wfall Colours, see lm_palette_get). Opened from
 **   the "COLOURS" tile on the tile-menu home.
 **   Top: a synthetic scope sample drawn with the real drawing maths (trace colour + grid
 **   colour + passband tint + centre line colour, so every pick is visible at once).
 **   Below (v150): the 17 scope colour chips (GREEN, BLUE, RED, YELLOW, MAGENTA, WHITE, CYAN,
 **   ORANGE, LIME, PINK, RAINBOW, TEAL, VIOLET, GOLD, MINT, FIRE, ICE) as a grid of 6 + 6 + 5
 **   chips (48 x 24 px), the GRID colour row and the CENTRE line colour row (AUTO + 10 colour
 **   swatches each, shared lm_misc_rgb list). Values: ts.modern_scope_col (config id 916),
 **   ts.modern_grid_col (918), ts.modern_line_col (919), all saved with the settings.
 **   DEFAULTS = RAINBOW scope, AUTO grid, AUTO centre line.
 ** ===================================================================================== */
#define LM_CO_PV_Y      33      /* scope sample preview: 308 x 38 */
#define LM_CO_PV_H      38
#define LM_CO_SC_Y0     74      /* scope colour chips: 6 columns, 3 rows (6 + 6 + 5), 48 x 24 */
#define LM_CO_SC_H      24
#define LM_CO_SC_COLS   6
#define LM_CO_SC_X0     6
#define LM_CO_SC_W      48
#define LM_CO_SC_XSTEP  52
#define LM_CO_SC_YGAP   3
#define LM_CO_GR_Y      156     /* GRID colour row: AUTO + 10 swatches, 20 px high */
#define LM_CO_LN_Y      181     /* CENTRE line colour row: AUTO + 10 swatches, 20 px high */
#define LM_CO_MISC_H    20
#define LM_CO_AUTO_W    31
#define LM_CO_MISC_W    24
#define LM_CO_MISC_STEP 25
#define LM_CO_LINE_W    22
#define LM_CO_LINE_STEP 23

static uint8_t lmc_cur_on;                  /* encoder cursor visible on the page */
static uint8_t lmc_cur;                     /* encoder cursor position in the ring below */
/* encoder cursor ring in visual order: 17 scope colour chips, 11 GRID options (AUTO + 10),
   11 CENTRE line options (AUTO + 10), BACK, DEFAULTS */
#define LMC_CUR_SC0     0
#define LMC_CUR_GRID0   LM_SCOPECOL_COUNT
#define LMC_CUR_LINE0   (LMC_CUR_GRID0 + LM_MISCCOL_COUNT + 1)
#define LMC_CUR_BACK    (LMC_CUR_LINE0 + LM_MISCCOL_COUNT + 1)
#define LMC_CUR_DEF     (LMC_CUR_BACK + 1)
#define LMC_CUR_COUNT   (LMC_CUR_DEF + 1)
static int16_t lmc_pend_steps;              /* VFO encoder detents (audio ISR) -> applied in tick */

/* preview (v150): synthetic scope sample (308 x 38 at y=33) drawn with exactly the colours and
   patterns lm_draw_scope uses - vertical grid (x % 40, every 2nd), horizontal grid rows
   (H*k/6), tinted passband box, the trace in the chosen colour and the centre line in the
   chosen LINE colour - so scope / GRID / CENTRE picks are all visible at once */
static void lm_colors_preview(const lm_pal_t* p)
{
    const int W = 308, H = LM_CO_PV_H;
    /* v158: the preview follows the active scope look (Scope Light): the operator changed the
       GRID colour while Scope Light was on and nothing happened - Scope Light draws NO grid
       lines by design (v154), so the preview now shows the same gridless light scope as the
       main screen and the GRID row only shows its effect in normal scope mode */
    const bool light = lm_scope_light();
    uint8_t hs[308];
    for (int x = 0; x < W; x++) {
        int hpx = (H / 2) + (int)((float)(H * 2 / 5) * sinf((float)x * 0.061f) * sinf((float)x * 0.017f + 0.7f)
                                  + (float)(H / 5) * sinf((float)x * 0.21f + 1.3f));
        if (hpx < 0) hpx = 0;
        if (hpx > H) hpx = H;
        hs[x] = (uint8_t)hpx;
    }
    uint8_t hgrid[64];
    memset(hgrid, 0, sizeof(hgrid));
    if (H <= (int)sizeof(hgrid)) {
        for (int k = 1; k < 6; k++) {
            const int gy = (H * k) / 6;
            if (gy > 0 && gy < H) hgrid[gy] = 1;
        }
    }
    const uint16_t light_col = light ? (p->light_key ? p->key : lm_scope_trace_col(p, 100)) : 0;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(6, (uint16_t)W, LM_CO_PV_Y, (uint16_t)H);
    for (int j = 0; j < H; j++) {
        const uint16_t fill = p->weak ? 0 : lm_scope_body_col(p, j, H);
        for (int x = 0; x < W; x++) {
            const int hpx = (int)hs[x];
            uint16_t c;
            if (light) {
                c = (x >= 120 && x <= 200) ? ((x == 120 || x == 200) ? p->passedge : p->passbg) : p->bg;
                const int yc = (hpx > 0) ? (H - hpx) : (H - 1);
                const int hp = (x > 0) ? (int)hs[x - 1] : hpx;
                const int yp = (hp > 0) ? (H - hp) : (H - 1);
                const int y0 = (yp < yc) ? yp : yc;
                const int y1 = (yp < yc) ? yc : yp;
                const int yt = (y0 > 0) ? (y0 - 1) : 0;
                if (j >= yt && j <= y1) c = light_col;
            } else {
                if (j < (int)sizeof(hgrid) && hgrid[j]) c = p->grid;
                else if (((x % 40) == 0) && x != 0 && (x % 80) != 0) c = p->grid;
                else if (x >= 120 && x <= 200) c = (x == 120 || x == 200) ? p->passedge : p->passbg;
                else c = p->bg;
                if (j >= H - hpx) {
                    const int t = (hpx * 100) / H;
                    const uint16_t col = lm_scope_trace_col(p, t);
                    if (j == H - hpx) c = col;
                    else if (p->trace2 && j == H - hpx + 1) c = hh_lerp565(p->bodybase, col, 205);
                    else c = p->weak ? hh_lerp565(p->bodybase, col, p->body_k ? p->body_k : 120) : fill;
                }
            }
            if ((x == 153 || x == 154) && j >= 1) c = p->mark;
            lm_rowbuf[x] = c;
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, (uint32_t)W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* ---- per-item drawing helpers (also used by the encoder cursor, which repaints just the
        two items it leaves and enters instead of the whole page) ---- */
static void lm_colors_draw_swatch(int i)
{
    const int col = i % LM_CO_SC_COLS, row = i / LM_CO_SC_COLS;
    const uint16_t x = (uint16_t)(LM_CO_SC_X0 + col * LM_CO_SC_XSTEP);
    const uint16_t y = (uint16_t)(LM_CO_SC_Y0 + row * (LM_CO_SC_H + LM_CO_SC_YGAP));
    const bool sel = ((int)ts.modern_scope_col == i);
    const bool cur = (lmc_cur_on && lmc_cur == (uint8_t)(LMC_CUR_SC0 + i));
    const int gi = lm_scope_grad_idx((uint8_t)i);
    uint16_t cc;
    if (i == LM_SCOPE_RAINBOW) {
        cc = lm_rainbow_at(150);
    } else {
        const uint8_t* c = lm_scope_rgb[i];
        cc = HH_RGB565(c[0], c[1], c[2]);
    }
    lm_round_panel(x, y, LM_CO_SC_W, LM_CO_SC_H, 4,
                   cur ? LM_COL_TEXT : (sel ? LM_COL_VALUE : LM_COL_SEP), cc, LM_COL_BG);
    if (i == LM_SCOPE_RAINBOW) {
        /* the rainbow chip: the ramp itself across the inner 44 x 20 px */
        static const uint8_t at[5] = { 48, 102, 150, 196, 240 };
        const uint16_t iw = LM_CO_SC_W - 4, ih = LM_CO_SC_H - 4;
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite((uint16_t)(x + 2), iw, (uint16_t)(y + 2), ih);
        for (int j = 0; j < (int)ih; j++) {
            for (int k = 0; k < (int)iw; k++) lm_rowbuf[k] = lm_rainbow_at(at[(k * 5) / (int)iw]);
            UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, iw);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
    } else if (gi >= 0) {
        /* v150: gradient chips (LIME / FIRE / ICE); v170: every non-rainbow chip shows its
           weak-signal trace gradient, bottom (lo) -> top (hi): the colour -> white ramp */
        const lm_grad_t* gr = &lm_grad_presets[gi];
        const uint16_t iw = LM_CO_SC_W - 4, ih = LM_CO_SC_H - 4;
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite((uint16_t)(x + 2), iw, (uint16_t)(y + 2), ih);
        for (int j = 0; j < (int)ih; j++) {
            const int t = (((int)ih - 1 - j) * 100) / ((int)ih - 1);
            const uint16_t c = lm_grad_trace_col(gr, t);
            for (int k = 0; k < (int)iw; k++) lm_rowbuf[k] = c;
            UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, iw);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
    }
}

/* v150: geometry of a GRID / CENTRE line colour chip: which 0 = GRID row, 1 = CENTRE line row;
   idx 0 = AUTO (text chip), 1..LM_MISCCOL_COUNT = lm_misc_rgb swatches */
static void lm_colors_misc_rect(int which, int idx, uint16_t* x, uint16_t* y, uint16_t* w)
{
    *y = (uint16_t)(which == 0 ? LM_CO_GR_Y : LM_CO_LN_Y);
    if (idx == 0) {
        *x = (uint16_t)(which == 0 ? 32 : 46);
        *w = (uint16_t)LM_CO_AUTO_W;
    } else if (which == 0) {
        *x = (uint16_t)(64 + (idx - 1) * LM_CO_MISC_STEP);
        *w = (uint16_t)LM_CO_MISC_W;
    } else {
        *x = (uint16_t)(79 + (idx - 1) * LM_CO_LINE_STEP);
        *w = (uint16_t)LM_CO_LINE_W;
    }
}

static void lm_colors_draw_misc(int which, int idx)
{
    uint16_t x, y, w;
    lm_colors_misc_rect(which, idx, &x, &y, &w);
    const uint8_t selval = (which == 0) ? ts.modern_grid_col : ts.modern_line_col;
    const bool sel = ((int)selval == idx);
    const uint8_t base = (uint8_t)((which == 0) ? LMC_CUR_GRID0 : LMC_CUR_LINE0);
    const bool cur = (lmc_cur_on && lmc_cur == (uint8_t)(base + idx));
    const uint16_t brd = cur ? LM_COL_TEXT : (sel ? LM_COL_VALUE : LM_COL_SEP);
    if (idx == 0) {
        lm_round_panel(x, y, w, LM_CO_MISC_H, 4, brd, LM_COL_BTN, LM_COL_BG);
        lm_text_c(x, (uint16_t)(y + (LM_CO_MISC_H - 8) / 2), w, "AUTO", LM_COL_BTNTXT, LM_COL_BTN, HH_F_TINY);
    } else {
        const uint8_t* c = lm_misc_rgb[idx - 1];
        lm_round_panel(x, y, w, LM_CO_MISC_H, 4, brd, HH_RGB565(c[0], c[1], c[2]), LM_COL_BG);
    }
}

/* v150: the waterfall scheme note is no longer shown on this page (no room: the GRID and
   CENTRE rows take its place); the waterfall follows Display > Wfall Colours, which also
   shows the active scheme in the tile menu. */

static void lm_colors_draw_buttons(void)
{
    const bool cb = (lmc_cur_on && lmc_cur == LMC_CUR_BACK);
    const bool cd = (lmc_cur_on && lmc_cur == LMC_CUR_DEF);
    lm_round_panel(20, 204, 120, 30, 5, cb ? LM_COL_VALUE : LM_COL_BTNBRD, cb ? LM_COL_TRACK : LM_COL_BTN, LM_COL_BG);
    lm_text_c(20, (uint16_t)(204 + (30 - 12) / 2), 120, "BACK", LM_COL_BTNTXT, cb ? LM_COL_TRACK : LM_COL_BTN, HH_F_SMALL);
    lm_round_panel(180, 204, 120, 30, 5, cd ? LM_COL_VALUE : LM_COL_BTNBRD, cd ? LM_COL_TRACK : LM_COL_BTN, LM_COL_BG);
    lm_text_c(180, (uint16_t)(204 + (30 - 12) / 2), 120, "DEFAULTS", LM_COL_BTNTXT, cd ? LM_COL_TRACK : LM_COL_BTN, HH_F_SMALL);
}

static void lm_colors_draw(void)
{
    const lm_pal_t* p = lm_palette_get();
    uint8_t sc = ts.modern_scope_col;
    if (sc >= LM_SCOPECOL_COUNT) sc = LM_SCOPE_RAINBOW;
    hh_begin();
    lm_fill(0, 13, LM_W, LM_H - 13, LM_COL_BG);
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    hh_end();
    lm_text(6, 16, "COLOURS", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_text_r(314, 16, lm_scopecol_name[sc], LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);

    lm_colors_preview(p);
    for (int i = 0; i < LM_SCOPECOL_COUNT; i++) lm_colors_draw_swatch(i);     /* scope colours, 6 + 6 + 5 */
    lm_text(2, (uint16_t)(LM_CO_GR_Y + (LM_CO_MISC_H - 8) / 2), "GRID", LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    for (int i = 0; i <= LM_MISCCOL_COUNT; i++) lm_colors_draw_misc(0, i);
    lm_text(2, (uint16_t)(LM_CO_LN_Y + (LM_CO_MISC_H - 8) / 2), "CENTRE", LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    for (int i = 0; i <= LM_MISCCOL_COUNT; i++) lm_colors_draw_misc(1, i);
    lm_colors_draw_buttons();
}

static void lm_colors_open(void)
{
    if (lm.screen != LM_SCREEN_MENU) return;
    lm.screen = LM_SCREEN_COLORS;
    lmc_cur_on = 0;
    uint8_t sc = ts.modern_scope_col;
    if (sc >= LM_SCOPECOL_COUNT) sc = LM_SCOPE_RAINBOW;
    lmc_cur = sc;
    lmc_pend_steps = 0;
    lm_colors_draw();
}

static void lm_colors_set_sc(int i)
{
    if (i < 0 || i >= LM_SCOPECOL_COUNT) return;
    ts.modern_scope_col = (uint8_t)i;
    ts.menu_var_changed = 1;
    lmc_cur_on = 0;
    lm_colors_draw();
}

/* v150: GRID (which = 0) / CENTRE line (which = 1) colour: 0 = AUTO, 1..LM_MISCCOL_COUNT swatch */
static void lm_colors_set_misc(int which, int idx)
{
    if (idx < 0 || idx > LM_MISCCOL_COUNT) return;
    if (which == 0) ts.modern_grid_col = (uint8_t)idx;
    else ts.modern_line_col = (uint8_t)idx;
    ts.menu_var_changed = 1;
    lmc_cur_on = 0;
    lm_colors_draw();
}

static void lm_colors_touch(int px, int py, bool long_press)
{
    if (long_press) return;
    /* scope colour chips (6 columns, 3 rows: 6 + 6 + 5) */
    if (py >= LM_CO_SC_Y0 && py < LM_CO_SC_Y0 + 3 * (LM_CO_SC_H + LM_CO_SC_YGAP) - LM_CO_SC_YGAP) {
        const int row = (py - LM_CO_SC_Y0) / (LM_CO_SC_H + LM_CO_SC_YGAP);
        const int col = (px - LM_CO_SC_X0) / LM_CO_SC_XSTEP;
        if (px >= LM_CO_SC_X0 && col >= 0 && col < LM_CO_SC_COLS) {
            const int x0 = LM_CO_SC_X0 + col * LM_CO_SC_XSTEP;
            const int y0 = LM_CO_SC_Y0 + row * (LM_CO_SC_H + LM_CO_SC_YGAP);
            if (px < x0 + LM_CO_SC_W && py >= y0 && py < y0 + LM_CO_SC_H) {
                const int i = row * LM_CO_SC_COLS + col;
                if (i < LM_SCOPECOL_COUNT) lm_colors_set_sc(i);     /* row 3 col 6 = empty */
            }
        }
        return;
    }
    /* GRID / CENTRE line colour rows (AUTO + 10 swatches each) */
    for (int which = 0; which < 2; which++) {
        const int y0 = (which == 0) ? LM_CO_GR_Y : LM_CO_LN_Y;
        if (py >= y0 && py < y0 + LM_CO_MISC_H) {
            for (int i = 0; i <= LM_MISCCOL_COUNT; i++) {
                uint16_t x, y, w;
                lm_colors_misc_rect(which, i, &x, &y, &w);
                if (px >= (int)x && px < (int)x + (int)w) { lm_colors_set_misc(which, i); return; }
            }
            return;
        }
    }
    /* bottom buttons */
    if (py >= 204 && py < 234) {
        if (px >= 20 && px < 140) {
            /* full menu redraw (lm_return_to_menu): this page had wider BACK / DEFAULTS buttons,
               the partial page redraw would leave their edges visible around the button row */
            lm_return_to_menu();
            return;
        }
        if (px >= 180 && px < 300) {
            ts.modern_scope_col = LM_SCOPE_RAINBOW;
            ts.modern_grid_col = 0;                 /* v150: AUTO grid */
            ts.modern_line_col = 0;                 /* v150: AUTO centre line */
            ts.modern_wf_pal = 8;                  /* legacy field: the fixed weak waterfall ramp */
            ts.menu_var_changed = 1;
            lmc_cur_on = 0;
            lm_colors_draw();
            return;
        }
    }
}

/* ---- encoder / click control of the COLOURS page (same model as the tile menu:
        turn = move the amber cursor, short click = activate, long click = BACK) ---- */
static void lm_colors_cursor_paint(uint8_t pos)
{
    if (pos < LMC_CUR_GRID0) lm_colors_draw_swatch((int)(pos - LMC_CUR_SC0));
    else if (pos < LMC_CUR_LINE0) lm_colors_draw_misc(0, (int)(pos - LMC_CUR_GRID0));
    else if (pos < LMC_CUR_BACK) lm_colors_draw_misc(1, (int)(pos - LMC_CUR_LINE0));
    else lm_colors_draw_buttons();
}

static void lm_colors_cursor_show(void)
{
    lmc_cur_on = 1;
    uint8_t sc = ts.modern_scope_col;
    if (sc >= LM_SCOPECOL_COUNT) sc = LM_SCOPE_RAINBOW;
    lmc_cur = (uint8_t)(LMC_CUR_SC0 + sc);
    lm_colors_cursor_paint(lmc_cur);
}

static void lm_colors_cursor_step(int dir)
{
    if (!lmc_cur_on) {
        lm_colors_cursor_show();        /* first detent: cursor appears on the active scope colour */
        return;
    }
    const uint8_t old = lmc_cur;
    int ni = (int)old + ((dir < 0) ? -1 : 1);
    if (ni < 0) ni = LMC_CUR_COUNT - 1;
    if (ni >= LMC_CUR_COUNT) ni = 0;
    lmc_cur = (uint8_t)ni;
    if (old != lmc_cur) {
        lm_colors_cursor_paint(old);
        lm_colors_cursor_paint(lmc_cur);
    }
}

static bool lm_colors_encoder_press(bool long_press)
{
    if (long_press) {
        lm_return_to_menu();
        return true;
    }
    if (!lmc_cur_on) {
        lm_colors_cursor_show();
        return true;
    }
    if (lmc_cur < LMC_CUR_GRID0) {
        lm_colors_set_sc((int)(lmc_cur - LMC_CUR_SC0));   /* scope colour chip */
        return true;
    }
    if (lmc_cur < LMC_CUR_LINE0) {
        lm_colors_set_misc(0, (int)(lmc_cur - LMC_CUR_GRID0));   /* GRID option (AUTO / swatch) */
        return true;
    }
    if (lmc_cur < LMC_CUR_BACK) {
        lm_colors_set_misc(1, (int)(lmc_cur - LMC_CUR_LINE0));   /* CENTRE line option */
        return true;
    }
    if (lmc_cur == LMC_CUR_BACK) {
        lm_return_to_menu();
        return true;
    }
    /* DEFAULTS */
    ts.modern_scope_col = LM_SCOPE_RAINBOW;
    ts.modern_grid_col = 0;
    ts.modern_line_col = 0;
    ts.modern_wf_pal = 8;                           /* legacy field: the fixed weak waterfall ramp */
    ts.menu_var_changed = 1;
    lm_colors_draw();
    return true;
}

/* frequency (VFO) encoder rotation while the COLOURS page is open: the frequency encoder is
   polled from the audio ISR, so only the detents are collected here and UiModern_Tick applies
   them in the main loop (same deferral as the frequency chooser list) */
bool UiModern_ColorsEncoderStep(int8_t dir)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_COLORS) return false;
    if (dir != 0) lmc_pend_steps += dir;
    return true;
}

/* =====================================================================================
 **   SSTV DECODER page (LM_SCREEN_SSTV): receives SSTV on the current SSB audio (12 kHz
 **   decimated path, same tap as FT8) and paints the picture live, line by line, into the
 **   LCD picture area (no image buffer in RAM). Mode comes automatically from the VIS
 **   header (Martin M1/M2, Scottie S1/S2/DX, Robot 36, PD120) or is chosen by hand (tap
 **   the status text in the header) to tune in mid-picture. Decoder in drivers/sstv/sstv_rx.c
 **   (port of the RadioPulse Mini SSTV decoder). Opened from the tile menu "SSTV" tile.
 ** ===================================================================================== */
#define LM_SSTV_HDR_Y      13
#define LM_SSTV_IMG_Y      32
#define LM_SSTV_IMG_H      (LM_H - LM_SSTV_IMG_Y)       /* 208 rows */
#define LM_SSTV_BACK_X     252
#define LM_SSTV_BACK_Y     15
#define LM_SSTV_BACK_W     62
#define LM_SSTV_BACK_H     15
#define LM_SSTV_MODE_X0    42
#define LM_SSTV_MODE_X1    154
#define LM_SSTV_FREQ_X     158
#define LM_SSTV_BAND_X     224

static struct {
    uint32_t last_tick;
    char     st_sig[48];
    char     freq_sig[28];
    char     band_seen[8];      /* band name the page is currently following (auto-tune on band change) */
} lms;

/* standard SSTV calling frequencies (usb = 1 -> USB, 0 -> LSB: picture polarity) */
static const struct { const char* name; uint32_t freq; uint8_t usb; } lm_sstv_tab[] = {
    { "80m", 3730000u, 0 }, { "40m", 7171000u, 0 }, { "30m", 10132000u, 1 }, { "20m", 14230000u, 1 },
    { "17m", 18160000u, 1 }, { "15m", 21340000u, 1 }, { "12m", 24930000u, 1 }, { "10m", 28680000u, 1 },
    { "6m", 50680000u, 1 },
};
#define LM_SSTV_TAB_N ((int)(sizeof(lm_sstv_tab) / sizeof(lm_sstv_tab[0])))

/* short mode names so the header status fits beside the frequency */
static const char* lm_sstv_short_mode(int idx)
{
    static const char* const sh[] = { "M1", "M2", "S1", "S2", "SDX", "R36", "PD120" };
    if (idx < 0 || idx >= (int)(sizeof(sh) / sizeof(sh[0]))) return "SSTV";
    return sh[idx];
}

static void lm_sstv_status_text(char* out, size_t n)
{
    sstv_status_t st;
    Sstv_RxStatus(&st);
    if (!st.audio_ok) {
        snprintf(out, n, "NO AUDIO! 12k");
    } else if (st.state == 2 && st.mode != 0xFF) {
        snprintf(out, n, "%s %u/%u", lm_sstv_short_mode(st.mode), (unsigned)st.line, (unsigned)st.total);
    } else if (st.state == 3) {
        snprintf(out, n, "reading VIS...");
    } else if (st.manual >= 0) {
        snprintf(out, n, "%s wait sync", lm_sstv_short_mode(st.manual));
    } else {
        snprintf(out, n, "AUTO wait VIS");
    }
}

/* frequency + band in the header (so the operator knows the band while decoding) */
static void lm_sstv_draw_freq(bool force)
{
    char fs[16], bname[10], txt[32], fld[16], sig[28];
    hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    snprintf(bname, sizeof(bname), "%s", (b != NULL && b->name != NULL) ? b->name : "");
    snprintf(txt, sizeof(txt), "%s %s", fs, bname);
    snprintf(sig, sizeof(sig), "%s", txt);
    if (!force && strcmp(sig, lms.freq_sig) == 0) return;
    snprintf(lms.freq_sig, sizeof(lms.freq_sig), "%s", sig);
    lm_pad_field(fld, sizeof(fld), fs, 9);
    lm_text(LM_SSTV_FREQ_X, 19, fld, LM_COL_VALUE, LM_COL_TITLE, HH_F_TINY);
    char bf[8];
    lm_pad_field(bf, sizeof(bf), bname, 4);
    lm_text(LM_SSTV_BAND_X, 19, bf, LM_COL_LABEL, LM_COL_TITLE, HH_F_TINY);
}

static void lm_sstv_static(void)
{
    hh_begin();
    lm_fill(0, LM_SSTV_HDR_Y, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, LM_SSTV_HDR_Y, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    lm_fill(0, 31, LM_W, (uint16_t)(LM_H - 31), LM_COL_SPECBG);
    hh_end();
    lm_text(6, 16, "SSTV", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_round_panel(LM_SSTV_BACK_X, LM_SSTV_BACK_Y, LM_SSTV_BACK_W, LM_SSTV_BACK_H, 4,
                   LM_COL_BTNBRD, LM_COL_BTN, LM_COL_TITLE);
    lm_text_c(LM_SSTV_BACK_X, (uint16_t)(LM_SSTV_BACK_Y + (LM_SSTV_BACK_H - 8) / 2), LM_SSTV_BACK_W,
              "BACK", LM_COL_BTNTXT, LM_COL_BTN, HH_F_TINY);
    lm_sstv_draw_freq(true);
}

/* hooks called by the SSTV decoder (main loop context, while this page is open) */
void Sstv_UiPictureStart(void)
{
    if (!UiModern_SstvActive() || fsel.active) return;
    hh_begin();
    lm_fill(0, LM_SSTV_IMG_Y, LM_W, LM_SSTV_IMG_H, LM_COL_SPECBG);
    hh_end();
}

void Sstv_UiLine(int line, int total, const uint16_t* px, int w)
{
    if (!UiModern_SstvActive() || fsel.active || px == 0 || total <= 0 || w <= 0 || line < 0 || line >= total) return;
    const int y = LM_SSTV_IMG_Y + (line * LM_SSTV_IMG_H) / total;
    if (y < LM_SSTV_IMG_Y || y >= LM_H) return;
    if (line + 1 < total) {
        const int yn = LM_SSTV_IMG_Y + ((line + 1) * LM_SSTV_IMG_H) / total;
        if (yn == y) return;            /* the next line maps to the same LCD row and overwrites this one */
    }
    const int ww = (w > LM_W) ? LM_W : w;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(0, (uint16_t)ww, (uint16_t)y, 1);
    UiLcdHy28_BulkPixel_PutBuffer((uint16_t*)px, (uint32_t)ww);
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

/* make sure the 12 kHz decimated audio path is active WITHOUT changing the sideband (LSB/USB
   sets the picture polarity); for USB/LSB pick a 12 kHz SSB filter (2.9 kHz if available) */
static void lm_sstv_ensure_12k(void)
{
    /* the decoder tap needs the 12 kHz decimated audio path; a narrow SSB filter (<= 3.2 kHz) is
       preferred so the SSTV tones 1100..2300 Hz pass cleanly and no wide-filter DSP NR can run */
    if (ts.filters_p != NULL && ts.filters_p->sample_rate_dec == RX_DECIMATION_RATE_12KHZ &&
        FilterInfo[ts.filters_p->id].width <= 3200u) return;
    if (ts.dmod_mode != DEMOD_USB && ts.dmod_mode != DEMOD_LSB) return;
    const int fm = AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode);
    int pick = -1;
    for (int i = 0; i < AUDIO_FILTER_PATH_NUM; i++) {
        const FilterPathDescriptor* f = &FilterPathInfo[i];
        if ((f->mode & (1u << fm)) == 0) continue;
        if (f->sample_rate_dec != RX_DECIMATION_RATE_12KHZ) continue;
        if (f->id == AUDIO_OFF) continue;
        if (f->id == AUDIO_2P9KHZ) { pick = i; break; }
        if (pick < 0) pick = i;
    }
    if (pick >= 0) {
        ts.filter_path_mem[fm][0] = (uint8_t)pick;
        AudioDriver_SetProcessingChain(ts.dmod_mode, false);
    }
}

static uint32_t lm_sstv_band_freq(int* usb);

static void lm_sstv_tick(void)
{
    /* band switched while this page is open (BAND keys): follow the SSTV calling frequency of
       the new band (only for the bands that have one - 80/40/30/20/17/15/12/10/6 m; on the
       other bands the frequency set by the band change is left alone) */
    {
        const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
        const char* bname = (b != NULL && b->name != NULL) ? b->name : "";
        if (strcmp(bname, lms.band_seen) != 0) {
            snprintf(lms.band_seen, sizeof(lms.band_seen), "%s", bname);
            if (ts.txrx_mode != TRX_MODE_TX) {
                int usb = 1;
                const uint32_t f = lm_sstv_band_freq(&usb);
                if (f != 0) {
                    df.tune_new = f;
                    const uint8_t want = usb ? DEMOD_USB : DEMOD_LSB;
                    if (ts.dmod_mode != want) UiDriver_SetDemodMode(want);
                    lm_sstv_ensure_12k();
                    Sstv_RxStart();             /* restart hunting on the new band's SSTV frequency */
                    lms.st_sig[0] = 0;
                    lms.last_tick = 0;
                    lm_sstv_draw_freq(true);
                }
            }
        }
    }
    Sstv_RxTask();
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lms.last_tick) < 10U) return;      /* 100 ms status/top-bar refresh */
    lms.last_tick = now;
    lm_draw_top(false);
    if (fsel.active) return;
    lm_sstv_draw_freq(false);
    char txt[48], fld[24];
    lm_sstv_status_text(txt, sizeof(txt));
    if (strcmp(txt, lms.st_sig) != 0) {
        snprintf(lms.st_sig, sizeof(lms.st_sig), "%s", txt);
        sstv_status_t st;
        Sstv_RxStatus(&st);
        uint16_t col = LM_COL_LABEL;
        if (!st.audio_ok) col = LM_COL_ORANGE;
        else if (st.state == 2) col = LM_COL_TEXT;
        else if (st.state == 3 || st.manual >= 0) col = LM_COL_VALUE;
        lm_pad_field(fld, sizeof(fld), txt, 16);
        lm_text(LM_SSTV_MODE_X0, 19, fld, col, LM_COL_TITLE, HH_F_TINY);
    }
}

/* standard SSTV calling frequency for the current band (0 = none): returning to the main
   screen the radio stays tuned there; usb = 1 -> USB, 0 -> LSB (sets the picture polarity) */
static uint32_t lm_sstv_band_freq(int* usb)
{
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    if (b == NULL || b->name == NULL) return 0;
    for (int i = 0; i < LM_SSTV_TAB_N; i++) {
        if (strcmp(b->name, lm_sstv_tab[i].name) == 0) {
            if (usb != NULL) *usb = lm_sstv_tab[i].usb ? 1 : 0;
            return lm_sstv_tab[i].freq;
        }
    }
    return 0;
}

static void lm_sstv_fs_apply(uint8_t arg, uint8_t arg2)
{
    (void)arg2;
    if (arg >= (uint8_t)LM_SSTV_TAB_N) return;
    const uint32_t old_freq = df.tune_new;
    const uint8_t old_mode = ts.dmod_mode;
    const uint8_t old_band = (ts.band != NULL) ? ts.band->band_mode : 0xFF;
    const char* bn = lm_sstv_tab[arg].name;
    for (int i = 0; i < MAX_BANDS; i++) {
        if (bandInfo[i] != NULL && bandInfo[i]->name != NULL && strcmp(bandInfo[i]->name, bn) == 0) {
            if (ts.band != NULL && bandInfo[i]->band_mode != ts.band->band_mode) {
                UiDriver_SelectBand((uint8_t)bandInfo[i]->band_mode);
            }
            break;
        }
    }
    df.tune_new = lm_sstv_tab[arg].freq;
    const uint8_t want = lm_sstv_tab[arg].usb ? DEMOD_USB : DEMOD_LSB;
    if (ts.dmod_mode != want) UiDriver_SetDemodMode(want);
    lm_sstv_ensure_12k();
    /* picking the frequency we are already on must not restart the decoder (it would throw
       away a picture being received); only a real frequency/mode/band change restarts hunting */
    const uint8_t new_band = (ts.band != NULL) ? ts.band->band_mode : old_band;
    if (old_freq != lm_sstv_tab[arg].freq || old_mode != want || old_band != new_band) Sstv_RxStart();
    snprintf(lms.band_seen, sizeof(lms.band_seen), "%s", bn);
    lms.st_sig[0] = 0;
    lms.freq_sig[0] = 0;
    lms.last_tick = 0;
}

static void lm_sstv_fs_get(int idx, char* text, size_t n, uint32_t* freq, uint8_t* arg, uint8_t* arg2)
{
    if (idx < 0 || idx >= LM_SSTV_TAB_N) return;
    const uint32_t f = lm_sstv_tab[idx].freq;
    snprintf(text, n, "%s  %lu.%03lu MHz  %s  SSTV", lm_sstv_tab[idx].name,
             (unsigned long)(f / 1000000u), (unsigned long)((f % 1000000u) / 1000u),
             lm_sstv_tab[idx].usb ? "USB" : "LSB");
    *freq = f;
    *arg = (uint8_t)idx;
    *arg2 = 0;
}

static void lm_sstv_open_fsel(void)
{
    lm_fsel_open(LM_SCREEN_SSTV, "SSTV FREQUENCIES", LM_SSTV_TAB_N, lm_sstv_fs_get, lm_sstv_fs_apply);
    lm_fsel_draw();
}

static void lm_sstv_open(void)
{
    lm_dec_save_ham();
    /* RX only page using the shared decoder scratch buffer: make sure the other decoders are
       stopped before the SSTV decoder takes it over */
    Ft8_RxStop();
    WsprRxStop();
    /* entering the SSTV page tunes directly to the SSTV calling frequency of the current band
       (with the matching sideband: LSB on 80/40 m, USB on the higher bands) */
    if (ts.txrx_mode != TRX_MODE_TX) {
        int usb = 1;
        const uint32_t f = lm_sstv_band_freq(&usb);
        if (f != 0) {
            df.tune_new = f;
            const uint8_t want = usb ? DEMOD_USB : DEMOD_LSB;
            if (ts.dmod_mode != want) UiDriver_SetDemodMode(want);
        }
    }
    lm.screen = LM_SCREEN_SSTV;
    lm_sstv_ensure_12k();       /* narrow SSB filter on the 12 kHz decimated audio path (decoder tap) */
    Sstv_RxStart();
    {
        const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
        snprintf(lms.band_seen, sizeof(lms.band_seen), "%s", (b != NULL && b->name != NULL) ? b->name : "");
    }
    lms.last_tick = 0;
    lms.st_sig[0] = 0;
    lms.freq_sig[0] = 0;
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_sstv_static();
    lm_sstv_tick();
}

static void lm_sstv_touch(int px, int py, bool long_press)
{
    if (fsel.active) {
        if (lm_fsel_touch(px, py)) {
            lm_sstv_static();
            lms.freq_sig[0] = 0;
            lms.st_sig[0] = 0;
            lms.last_tick = 0;
            lm_sstv_tick();
        }
        return;
    }
    if (long_press) return;
    if (py >= LM_SSTV_HDR_Y && py < 31) {
        if (px >= LM_SSTV_BACK_X - 2) {                     /* BACK */
            Sstv_RxStop();
            lm_ft8_close();
            return;
        }
        if (px >= LM_SSTV_FREQ_X - 4 && px < LM_SSTV_BACK_X - 2) {
            /* do not open the frequency list in the middle of a picture (decoding/VIS):
               the overlay would cover the image being drawn line by line and closing it
               wiped the received picture - the decode appeared lost */
            sstv_status_t st;
            Sstv_RxStatus(&st);
            if (st.state == 2 || st.state == 3) return;
            lm_sstv_open_fsel();
            return;
        }
        if (px >= LM_SSTV_MODE_X0 - 4 && px < LM_SSTV_MODE_X1) {
            /* cycle AUTO -> Martin M1 -> ... -> PD120 -> AUTO */
            sstv_status_t st;
            Sstv_RxStatus(&st);
            int idx = (st.manual < 0) ? 0 : (int)st.manual + 1;
            if (idx >= Sstv_ModeCount()) idx = -1;
            Sstv_SetMode(idx);
            Sstv_UiPictureStart();          /* clear the picture for the new mode / auto */
            lms.last_tick = 0;
            lms.st_sig[0] = 0;
            return;
        }
    }
}

bool UiModern_SstvActive(void)
{
    return lm.active && lm.screen == LM_SCREEN_SSTV;
}

/* =====================================================================================
 **   WSPR TX page (LM_SCREEN_WSPR): transmits "callsign locator dBm" (callsign and
 **   locator come from MY INFO, dBm is picked with the dBm button) in USB on the WSPR
 **   dial frequency of the current band. READY = automatic TX at every UTC slot minute
 **   + 1.0 s for 110.6 s (162 symbols of 0.683 s, 4-FSK 1.4648 Hz, audio 1500 Hz); TX
 **   NOW sends one frame immediately for tests. The measured SWR is shown all the time
 **   (live during transmission, with green/amber/red colouring). Encoder + modulator +
 **   slot scheduler are in drivers/wspr/wspr_tx.c; the audio runs through the normal
 **   USB SSB TX path (radio PWR level sets the output power, reported dBm is the
 **   operator's claim). Opened from the "WSPR TX" tile in the tile menu.
 ** ===================================================================================== */
#define LM_WSPR_CARD_Y     32
#define LM_WSPR_CARD_H     52
#define LM_WSPR_BTN_Y      199
#define LM_WSPR_BTN_H      35
#define LM_WSPR_BTN_NUM    6
#define LM_WSPR_BTN_X0     1
#define LM_WSPR_BTN_GAP    2

/* the dBm button (3) must hold the longest label "24dBm 0.25W" = 78 px in the 8x8 font
   ("27dBm 0.5W"/"20dBm 0.1W" = 71 px, "37dBm 5W" = 57 px), so it gets the room taken from
   BACK/TUNE (29 px labels) and TX ON/TX NOW (43 px labels) */
static const uint8_t lm_wspr_btn_w[LM_WSPR_BTN_NUM] = { 36, 36, 56, 84, 48, 48 };
/* dBm choices with their approximate power in watts (what the operator selects and reports) */
static const struct { uint8_t dbm; const char* w; } lm_wspr_dbms[] = {
    { 37, "5W" }, { 36, "4W" }, { 35, "3W" }, { 33, "2W" }, { 30, "1W" },
    { 27, "0.5W" }, { 24, "0.25W" }, { 23, "0.2W" }, { 20, "0.1W" },   /* v154: 23 dBm = 0.2 W */
};
#define LM_WSPR_DBM_N ((int)(sizeof(lm_wspr_dbms) / sizeof(lm_wspr_dbms[0])))
#define LM_WSPR_DBM_DEF 0                      /* 37 dBm = 5 W */

static struct {
    uint32_t last_tick;
    uint8_t  inited;
    uint8_t  dbm_idx;
    uint8_t  dbm_manual;      /* 1 = dBm chosen by hand (kept until the radio PWR changes) */
    uint8_t  pwr_seen_valid;
    int32_t  pwr_seen;        /* ts.power (mW, 0 = FULL) the reported dBm was synced to */
    char     hdr_sig[64];
    char     f_sig[24];
    char     mode_sig[16];
    char     dbm_sig[64];
    char     next_sig[24];
    char     msg_sig[64];
    char     mode_line_sig[64];
    char     state_sig[64];
    char     bar_sig[48];
    char     swr_sig[32];
    char     pwr_sig[48];
    char     warn_sig[64];
    char     line_help_sig[64];
    char     setp_sig[24];
    char     btn_sig[LM_WSPR_BTN_NUM][24];
    char     msg_sync_sig[40];
} lmw;

/* standard WSPR dial frequencies (USB, signal centred at +1500 Hz); also the entries of the
   WSPR TX frequency list */
static const struct { const char* name; uint32_t freq; } lm_wspr_tab[] = {
    { "160m", 1836600u }, { "80m", 3568600u }, { "60m", 5287200u }, { "40m", 7038600u },
    { "30m", 10138700u }, { "20m", 14095600u }, { "17m", 18104600u }, { "15m", 21094600u },
    { "12m", 24924600u }, { "10m", 28124600u }, { "6m", 50293000u }, { "2m", 144489000u },
};
#define LM_WSPR_TAB_N ((int)(sizeof(lm_wspr_tab) / sizeof(lm_wspr_tab[0])))

static uint32_t lm_wspr_dial_freq(void)
{
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    if (b == NULL || b->name == NULL) return 0;
    for (int i = 0; i < LM_WSPR_TAB_N; i++) {
        if (strcmp(b->name, lm_wspr_tab[i].name) == 0) return lm_wspr_tab[i].freq;
    }
    return 0;
}

/* WSPR is an SSB (USB) mode: make sure the radio is in USB when in RX */
static void lm_wspr_force_usb(void)
{
    if (ts.txrx_mode == TRX_MODE_TX) return;
    if (ts.dmod_mode != DEMOD_USB) UiDriver_SetDemodMode(DEMOD_USB);
}

static void lm_wspr_sync_msg(void)
{
    char ms[40];
    snprintf(ms, sizeof(ms), "%s|%s|%u", lm_my.call, lm_my.grid, (unsigned)lm_wspr_dbms[lmw.dbm_idx].dbm);
    if (strcmp(ms, lmw.msg_sync_sig) == 0) return;
    snprintf(lmw.msg_sync_sig, sizeof(lmw.msg_sync_sig), "%s", ms);
    WsprTx_SetMessage(lm_my.call, lm_my.grid, lm_wspr_dbms[lmw.dbm_idx].dbm);
}

/* reported dBm matching the radio PWR level: FULL/5W -> 37 dBm (5W), 2W -> 33 dBm,
   1W -> 30 dBm, 0.5W -> 27 dBm. (The dBm button only sets the power CLAIMED in the WSPR
   message; the real output power is the radio PWR level.) */
static uint8_t lm_wspr_dbm_for_power(void)
{
    uint32_t mw = 0;
    if (ts.power_level < mchf_power_levelsInfo.count) mw = mchf_power_levelsInfo.levels[ts.power_level].mW;
    /* v154: indices follow the lm_wspr_dbms[] table (dBm 37, 36, 35, 33, 30, 27, 24, 23, 20) */
    if (mw == 0u || mw >= 4500u) return 0u;     /* FULL or 5 W -> 37 dBm / 5W */
    if (mw >= 3500u) return 1u;                 /* 4 W -> 36 dBm / 4W */
    if (mw >= 2500u) return 2u;                 /* 3 W -> 35 dBm / 3W */
    if (mw >= 1800u) return 3u;                 /* 2 W -> 33 dBm / 2W */
    if (mw >= 900u) return 4u;                  /* 1 W -> 30 dBm / 1W */
    if (mw >= 400u) return 5u;                  /* 0.5 W -> 27 dBm / 0.5W */
    if (mw >= 220u) return 6u;                  /* 0.25 W -> 24 dBm / 0.25W */
    if (mw >= 150u) return 7u;                  /* 0.2 W -> 23 dBm / 0.2W */
    return 8u;                                  /* 0.1 W -> 20 dBm / 0.1W */
}

/* state-only follow (no drawing): used when the page is opened, before the full redraw */
static void lm_wspr_power_apply_state(void)
{
    const int32_t p = ts.power;
    if (lmw.pwr_seen_valid && p == lmw.pwr_seen) return;
    lmw.pwr_seen_valid = 1;
    lmw.pwr_seen = p;
    lmw.dbm_idx = lm_wspr_dbm_for_power();
    lmw.dbm_manual = 0;
    lmw.msg_sync_sig[0] = 0;                    /* force WsprTx_SetMessage */
}

static void lm_wspr_btn_label(int i, char* out, size_t n)
{
    switch (i) {
    case 0: snprintf(out, n, "BACK"); break;
    case 1: snprintf(out, n, "TUNE"); break;
    case 2: snprintf(out, n, "MY INFO"); break;
    case 3: snprintf(out, n, "%udBm %s", (unsigned)lm_wspr_dbms[lmw.dbm_idx].dbm, lm_wspr_dbms[lmw.dbm_idx].w); break;
    case 4: {
        wspr_tx_status_t st;
        WsprTx_Status(&st);
        snprintf(out, n, "%s", st.armed ? "TX OFF" : "TX ON");
        break;
    }
    default: snprintf(out, n, "TX NOW"); break;
    }
}

static void lm_wspr_draw_button(int i, bool force)
{
    char lab[16];
    lm_wspr_btn_label(i, lab, sizeof(lab));
    wspr_tx_status_t st;
    WsprTx_Status(&st);
    /* TX ON is solid yellow while the transmitter is armed (pressed/on); all other states
       stay normal (TUNE keeps its cyan accent, TX NOW uses the amber tap flash) */
    const uint8_t style = (i == 4 && st.armed) ? 2u : 0u;
    const uint8_t man = (i == 3 && lmw.dbm_manual) ? 1u : 0u;
    char sig[24];
    snprintf(sig, sizeof(sig), "%s|%u|%u", lab, (unsigned)style, (unsigned)man);
    if (!force && strcmp(sig, lmw.btn_sig[i]) == 0) return;
    snprintf(lmw.btn_sig[i], sizeof(lmw.btn_sig[i]), "%s", sig);
    int x = LM_WSPR_BTN_X0;
    for (int k = 0; k < i; k++) x += (int)lm_wspr_btn_w[k] + LM_WSPR_BTN_GAP;
    const uint16_t w = lm_wspr_btn_w[i];
    uint16_t brd = LM_COL_BTNBRD, fill = LM_COL_BTN, fg = LM_COL_BTNTXT;
    if (style == 1) { brd = LM_COL_GREEN; fill = LM_COL_OK; fg = LM_COL_TEXT; }
    else if (style == 2) { brd = LM_COL_VALUE; fill = LM_COL_VALUE; fg = LM_COL_BG; }
    else if (style == 3) { brd = LM_COL_RED; fill = LM_COL_BTN; fg = LM_COL_RED; }
    else if (i == 1) { brd = LM_COL_CYAN; fg = LM_COL_CYAN; }
    else if (man) { brd = LM_COL_CYAN; fg = LM_COL_CYAN; }   /* manual dBm override */
    lm_round_panel((uint16_t)x, LM_WSPR_BTN_Y, w, LM_WSPR_BTN_H, 5, brd, fill, LM_COL_BG);
    lm_text_c((uint16_t)x, (uint16_t)(LM_WSPR_BTN_Y + (LM_WSPR_BTN_H - 8) / 2), w, lab, fg, fill, HH_F_TINY);
}

/* ------------------------------------------------ dynamic fields */
static void lm_wspr_draw_hdr(bool force)
{
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    char bname[12];
    snprintf(bname, sizeof(bname), "%s", (b != NULL && b->name != NULL) ? b->name : "---");
    uint32_t wf = lm_wspr_dial_freq();
    if (wf == 0) wf = hh_display_freq();
    char fs[16], txt[48], fld[48], sig[56];
    hh_fmt_freq_dots(wf, fs, sizeof(fs));
    snprintf(txt, sizeof(txt), "%s Band (%s MHz)", bname, fs);
    snprintf(sig, sizeof(sig), "%s", txt);
    if (!force && strcmp(sig, lmw.hdr_sig) == 0) return;
    snprintf(lmw.hdr_sig, sizeof(lmw.hdr_sig), "%s", sig);
    lm_pad_field(fld, sizeof(fld), txt, 34);
    lm_text_r(314, 18, fld, LM_COL_LABEL, LM_COL_TITLE, HH_F_TINY);
}

static void lm_wspr_draw_card(bool force)
{
    /* big frequency */
    {
        char fs[16], ff[16];
        hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
        lm_pad_field(ff, sizeof(ff), fs, 10);
        if (force || strcmp(ff, lmw.f_sig) != 0) {
            snprintf(lmw.f_sig, sizeof(lmw.f_sig), "%s", ff);
            lm_text(8, 46, ff, LM_COL_TEXT, LM_COL_CARD, HH_F_BIG);
        }
    }
    /* mode */
    {
        const bool usb = (ts.dmod_mode == DEMOD_USB);
        char mf[8], sig[16];
        lm_pad_field(mf, sizeof(mf), usb ? "USB" : "!USB", 4);
        snprintf(sig, sizeof(sig), "%s|%d", mf, usb ? 1 : 0);
        if (force || strcmp(sig, lmw.mode_sig) != 0) {
            snprintf(lmw.mode_sig, sizeof(lmw.mode_sig), "%s", sig);
            lm_text(174, 58, mf, usb ? LM_COL_GREEN : LM_COL_ORANGE, LM_COL_CARD, HH_F_TINY);
        }
    }
    /* reported power */
    {
        char t[24], f[16], t2[40], f2[36];
        snprintf(t, sizeof(t), "%u dBm / %s", (unsigned)lm_wspr_dbms[lmw.dbm_idx].dbm, lm_wspr_dbms[lmw.dbm_idx].w);
        lm_pad_field(f, sizeof(f), t, 14);      /* "24 dBm / 0.25W" = 14 chars (112 px, bold 8x12) */
        snprintf(t2, sizeof(t2), "SET %u dBm / %s %s", (unsigned)lm_wspr_dbms[lmw.dbm_idx].dbm, lm_wspr_dbms[lmw.dbm_idx].w,
                 lmw.dbm_manual ? "(MANUAL)" : "(follows PWR)");
        lm_pad_field(f2, sizeof(f2), t2, 34);   /* "SET 24 dBm / 0.25W (follows PWR)" = 32 chars (225 px) */
        char dsig[80];
        snprintf(dsig, sizeof(dsig), "%s|%s", f, f2);
        if (force || strcmp(dsig, lmw.dbm_sig) != 0) {
            snprintf(lmw.dbm_sig, sizeof(lmw.dbm_sig), "%s", dsig);
            /* x=200 instead of 206 so the 112 px widest field ends at 311, inside the card (inner 5..314) */
            lm_text(200, 35, f, LM_COL_VALUE, LM_COL_CARD, HH_F_SMALL);
            lm_text(8, 159, f2, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
        }
    }
    /* next TX slot time + period */
    {
        uint8_t h = 0, m = 0, s = 0;
        UiSwClock_GetUtc(0, 0, 0, &h, &m, &s);
        const int period = (int)WsprTx_GetPeriod();
        int delta = 0;
        while ((((int)m + delta) % period) != 0 || (delta == 0 && s >= 1)) delta++;
        if (delta > 600) delta = 600;
        const int tot = (int)m + delta;
        const int h2 = ((int)h + tot / 60) % 24;
        const int m2 = tot % 60;
        char t[24], tf[16], tf2[8], sig[56];
        snprintf(t, sizeof(t), "%02d:%02d:00", h2, m2);
        lm_pad_field(tf, sizeof(tf), t, 8);
        snprintf(tf2, sizeof(tf2), "(%d min cycle)", period);
        snprintf(sig, sizeof(sig), "%s|%s", tf, tf2);
        if (force || strcmp(sig, lmw.next_sig) != 0) {
            snprintf(lmw.next_sig, sizeof(lmw.next_sig), "%s", sig);
            lm_text(206, 62, tf, LM_COL_VALUE, LM_COL_CARD, HH_F_SMALL);
            char cf[24];
            lm_pad_field(cf, sizeof(cf), tf2, 14);
            lm_text(206, 75, cf, LM_COL_DIMTXT, LM_COL_CARD, HH_F_TINY);
        }
    }
    /* TX MESSAGE line */
    {
        wspr_tx_status_t st;
        WsprTx_Status(&st);
        char msg[56], fld[56], sig[80];
        if (st.valid) snprintf(msg, sizeof(msg), "%s %s %u", lm_my.call, lm_my.grid, (unsigned)lm_wspr_dbms[lmw.dbm_idx].dbm);
        else snprintf(msg, sizeof(msg), "Set MY CALL / GRID in MY INFO");
        snprintf(sig, sizeof(sig), "%d|%s", st.valid ? 1 : 0, msg);
        if (force || strcmp(sig, lmw.msg_sig) != 0) {
            snprintf(lmw.msg_sig, sizeof(lmw.msg_sig), "%s", sig);
            if (st.valid) {
                lm_pad_field(fld, sizeof(fld), msg, 27);
                lm_text(94, 88, fld, LM_COL_VALUE, LM_COL_BG, HH_F_SMALL);
            } else {
                lm_pad_field(fld, sizeof(fld), msg, 31);
                lm_text(94, 90, fld, LM_COL_ORANGE, LM_COL_BG, HH_F_TINY);
            }
        }
    }
}

static void lm_wspr_draw_status(bool force)
{
    (void)force;
    lm_myinfo_load();
    wspr_tx_status_t st;
    WsprTx_Status(&st);
    /* static MODE line (only drawn once through the signature) */
    {
        char line[56], fld[56];
        snprintf(line, sizeof(line), "%s", "MODE: 4-FSK  SHIFT: 1.46 Hz  AUDIO: 1500 Hz");
        lm_pad_field(fld, sizeof(fld), line, 44);
        if (strcmp(fld, lmw.mode_line_sig) != 0) {
            snprintf(lmw.mode_line_sig, sizeof(lmw.mode_line_sig), "%s", fld);
            lm_text(6, 103, fld, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
        }
    }
    /* TX STATE line: IDLE / READY (was ARMED) / START / TX / DONE */
    {
        char sv[40], sf[32], sig[48];
        uint16_t scol = LM_COL_LABEL;
        switch (st.state) {
        case WSPR_TX_ST_WAIT: {
            const uint32_t s = (st.to_next_ms + 999u) / 1000u;
            snprintf(sv, sizeof(sv), "Ready  next %02u:%02u", (unsigned)(s / 60u), (unsigned)(s % 60u));
            scol = LM_COL_GREEN;
            break;
        }
        case WSPR_TX_ST_STARTING:
            snprintf(sv, sizeof(sv), "STARTING...");
            scol = LM_COL_VALUE;
            break;
        case WSPR_TX_ST_TX:
            snprintf(sv, sizeof(sv), "%sTX %u.%us  TONE %03u/162", st.test ? "TEST " : "",
                     (unsigned)(st.tx_ms / 1000u), (unsigned)((st.tx_ms % 1000u) / 100u), (unsigned)st.tone_idx);
            scol = LM_COL_RED;
            break;
        case WSPR_TX_ST_ENDING:
            snprintf(sv, sizeof(sv), "DONE");
            scol = LM_COL_GREEN;
            break;
        default:
            snprintf(sv, sizeof(sv), "OFF");
            scol = LM_COL_LABEL;
            break;
        }
        snprintf(sig, sizeof(sig), "%u|%s", (unsigned)scol, sv);
        if (strcmp(sig, lmw.state_sig) != 0) {
            snprintf(lmw.state_sig, sizeof(lmw.state_sig), "%s", sig);
            lm_text(82, 116, "                    ", LM_COL_BG, LM_COL_BG, HH_F_SMALL);
            lm_pad_field(sf, sizeof(sf), sv, 22);
            lm_text(82, 116, sf, scol, LM_COL_BG, HH_F_SMALL);
        }
    }
    /* progress bar: slot / TX progress (28 segments, 7 px each = 196 px) */
    {
        int fill = 0;
        uint16_t bcol = LM_COL_VALUE;
        if (st.state == WSPR_TX_ST_WAIT) {
            const uint32_t period_ms = (uint32_t)WsprTx_GetPeriod() * 60000u;
            uint32_t el = (period_ms > st.to_next_ms) ? (period_ms - st.to_next_ms) : 0u;
            fill = (int)((el * 28u) / period_ms);
            if (fill > 28) fill = 28;
            bcol = LM_COL_GREEN;
        } else if (st.state == WSPR_TX_ST_TX) {
            fill = (int)(((uint32_t)st.tx_ms * 28u) / WSPR_TX_TOTAL_MS);
            if (fill > 28) fill = 28;
            bcol = LM_COL_RED;
        } else if (st.state == WSPR_TX_ST_ENDING) {
            fill = 28;
            bcol = LM_COL_GREEN;
        }
        char bsig[24];
        snprintf(bsig, sizeof(bsig), "%d|%u", fill, (unsigned)bcol);
        if (strcmp(bsig, lmw.bar_sig) != 0) {
            snprintf(lmw.bar_sig, sizeof(lmw.bar_sig), "%s", bsig);
            hh_begin();
            UiLcdHy28_BulkPixel_OpenWrite(8, 196, 144, 9);
            for (int j = 0; j < 9; j++) {
                for (int k = 0; k < 196; k++) {
                    const int seg = k / 7;
                    const int within = k % 7;
                    lm_rowbuf[k] = (within >= 6) ? LM_COL_BG : ((seg < fill) ? bcol : LM_COL_TRACK);
                }
                UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 196);
            }
            UiLcdHy28_BulkPixel_CloseWrite();
            hh_end();
        }
    }
    /* live SWR + measured power (bar + reading right of it) */
    {
        const bool tx = (ts.txrx_mode == TRX_MODE_TX);
        float pwr = swrm.fwd_pwr;
        if (!(pwr >= 0.0f)) pwr = 0.0f;
        char swrt[8], pwrt[16];
        uint16_t swr_col = LM_COL_DIMTXT;
        if (tx) {
            float swr = swrm.vswr;
            if (pwr > 0.05f && swr >= 1.0f) {
                unsigned s10 = (unsigned)(swr * 10.0f + 0.5f);
                if (s10 < 10u) s10 = 10u;
                if (s10 > 99u) snprintf(swrt, sizeof(swrt), ">9");
                else snprintf(swrt, sizeof(swrt), "%u.%u", s10 / 10u, s10 % 10u);
                swr_col = (swr <= 1.5f) ? LM_COL_GREEN : ((swr <= 2.5f) ? LM_COL_VALUE : LM_COL_RED);
            } else {
                snprintf(swrt, sizeof(swrt), "--");
                swr_col = LM_COL_LABEL;
            }
            unsigned p10 = (unsigned)(pwr * 10.0f + 0.5f);
            snprintf(pwrt, sizeof(pwrt), "PWR %u.%uW", p10 / 10u, p10 % 10u);
        } else {
            snprintf(swrt, sizeof(swrt), "--");
            snprintf(pwrt, sizeof(pwrt), "PWR --");
        }
        char fs[8], sf[8], sig[40];
        snprintf(fs, sizeof(fs), "%4s", swrt);
        lm_pad_field(sf, sizeof(sf), fs, 4);
        snprintf(sig, sizeof(sig), "%s|%u", sf, (unsigned)swr_col);
        if (strcmp(sig, lmw.swr_sig) != 0) {
            snprintf(lmw.swr_sig, sizeof(lmw.swr_sig), "%s", sig);
            lm_text(238, 140, sf, swr_col, LM_COL_BG, HH_F_SMALL);
        }
        char pf[24], sig2[32];
        lm_pad_field(pf, sizeof(pf), pwrt, 16);
        snprintf(sig2, sizeof(sig2), "%s|%u", pf, tx ? 1u : 0u);
        if (strcmp(sig2, lmw.pwr_sig) != 0) {
            snprintf(lmw.pwr_sig, sizeof(lmw.pwr_sig), "%s", sig2);
            lm_text_r(314, 159, pwrt, tx ? LM_COL_VALUE : LM_COL_DIMTXT, LM_COL_BG, HH_F_TINY);
        }
    }
    /* warning line */
    {
        char w[64], fld[56];
        w[0] = 0;
        if (ts.dmod_mode != DEMOD_USB) snprintf(w, sizeof(w), "Select USB to transmit (tap TUNE)");
        else if (!st.valid) snprintf(w, sizeof(w), "Set MY CALL / GRID in MY INFO");
        else snprintf(w, sizeof(w), "dBm follows PWR: tap=manual, hold=auto");
        lm_pad_field(fld, sizeof(fld), w, 44);
        if (strcmp(fld, lmw.warn_sig) != 0) {
            snprintf(lmw.warn_sig, sizeof(lmw.warn_sig), "%s", fld);
            lm_text(6, 173, fld, LM_COL_ORANGE, LM_COL_BG, HH_F_TINY);
        }
    }
    {
        char pl[64];
        snprintf(pl, sizeof(pl), "Tap TX ON = schedule  TX NOW = test frame");
        if (strcmp(pl, lmw.line_help_sig) != 0) {
            snprintf(lmw.line_help_sig, sizeof(lmw.line_help_sig), "%s", pl);
            lm_text(6, 131, "Tap TX ON = schedule  TX NOW = test frame", LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
        }
    }
}

/* frequency chooser: WSPR dial frequencies of every band - the same overlay as the other
   decoder pages (FT8/FT4, SSTV, RTTY, NAVTEX, HFDL): tap a row, or move the encoder cursor and
   press the encoder, to pick one; long press on the encoder / BACK closes. Picking a row does
   exactly what the TUNE button does (switch band, tune to its WSPR dial frequency, select USB);
   the WSPR TX scheduler state (armed / period / message / an ongoing transmission) is NOT
   touched - WsprTx_Tick keeps running while the list is open. */
static void lm_wspr_fs_apply(uint8_t arg, uint8_t arg2)
{
    (void)arg2;
    if (arg >= (uint8_t)LM_WSPR_TAB_N) return;
    const char* bn = lm_wspr_tab[arg].name;
    for (int i = 0; i < MAX_BANDS; i++) {
        if (bandInfo[i] != NULL && bandInfo[i]->name != NULL && strcmp(bandInfo[i]->name, bn) == 0) {
            if (ts.band != NULL && bandInfo[i]->band_mode != ts.band->band_mode) {
                UiDriver_SelectBand((uint8_t)bandInfo[i]->band_mode);
            }
            break;
        }
    }
    df.tune_new = lm_wspr_tab[arg].freq;
    lm_wspr_force_usb();
    lmw.hdr_sig[0] = 0; lmw.f_sig[0] = 0; lmw.mode_sig[0] = 0; lmw.warn_sig[0] = 0;
}

static void lm_wspr_fs_get(int idx, char* text, size_t n, uint32_t* freq, uint8_t* arg, uint8_t* arg2)
{
    if (idx < 0 || idx >= LM_WSPR_TAB_N) return;
    const uint32_t f = lm_wspr_tab[idx].freq;
    char fs[16];
    hh_fmt_freq_dots(f, fs, sizeof(fs));
    snprintf(text, n, "%-4s WSPR %s USB", lm_wspr_tab[idx].name, fs);
    *freq = f;
    *arg = (uint8_t)idx;
    *arg2 = 0;
}

static void lm_wspr_open_fsel(void)
{
    lm_fsel_open(LM_SCREEN_WSPR, "WSPR FREQUENCIES", LM_WSPR_TAB_N, lm_wspr_fs_get, lm_wspr_fs_apply);
    lm_fsel_draw();
}

/* apply a dBm choice (manual = 1 when picked with the dBm button) and refresh its fields */
static void lm_wspr_set_dbm(uint8_t idx, uint8_t manual)
{
    lmw.dbm_idx = idx;
    lmw.dbm_manual = manual;
    lmw.msg_sync_sig[0] = 0;
    lm_wspr_sync_msg();
    lm_wspr_draw_button(3, true);
    lm_wspr_draw_card(true);
    lm_wspr_draw_status(true);
}

/* page tick: when the radio PWR level changes the reported dBm follows it; a manual dBm choice
   (dBm button) is kept only while the radio PWR stays unchanged, so a mismatch between the
   real output power and the power claimed in the WSPR message cannot reappear silently */
static void lm_wspr_power_follow(void)
{
    if (lmw.pwr_seen_valid && ts.power == lmw.pwr_seen) return;
    lm_wspr_power_apply_state();
    lm_wspr_set_dbm(lmw.dbm_idx, 0);
}

/* long-press on the dBm button: back to following the radio PWR level */
static void lm_wspr_dbm_auto(void)
{
    lmw.pwr_seen_valid = 1;
    lmw.pwr_seen = ts.power;
    lm_wspr_set_dbm(lm_wspr_dbm_for_power(), 0);
}

static void lm_wspr_static(void)
{
    lm_myinfo_load();
    hh_begin();
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    lm_round_rect(4, LM_WSPR_CARD_Y, 312, LM_WSPR_CARD_H, 5, LM_COL_CARDBRD);
    lm_round_rect(5, (uint16_t)(LM_WSPR_CARD_Y + 1), 310, (uint16_t)(LM_WSPR_CARD_H - 2), 4, LM_COL_CARD);
    hh_end();
    lm_text(6, 16, "WSPR TX", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_text(174, 44, "MHz", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    lm_text(206, 52, "NEXT TX", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    lm_text(6, 88, "TX MESSAGE:", LM_COL_LABEL, LM_COL_BG, HH_F_SMALL);
    lm_text(6, 116, "TX STATE:", LM_COL_LABEL, LM_COL_BG, HH_F_SMALL);
    lm_text(212, 141, "SWR", LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    for (int i = 0; i < LM_WSPR_BTN_NUM; i++) lm_wspr_draw_button(i, true);
}

static void lm_wspr_draw_all(void)
{
    lmw.last_tick = ts.sysclock;
    lmw.hdr_sig[0] = 0;
    lmw.f_sig[0] = 0;
    lmw.mode_sig[0] = 0;
    lmw.dbm_sig[0] = 0;
    lmw.next_sig[0] = 0;
    lmw.msg_sig[0] = 0;
    lmw.mode_line_sig[0] = 0;
    lmw.state_sig[0] = 0;
    lmw.bar_sig[0] = 0;
    lmw.swr_sig[0] = 0;
    lmw.pwr_sig[0] = 0;
    lmw.warn_sig[0] = 0;
    lmw.msg_sync_sig[0] = 0;
    lmw.line_help_sig[0] = 0;
    lmw.setp_sig[0] = 0;
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_wspr_sync_msg();
    lm_wspr_static();
    lm_wspr_draw_hdr(true);
    lm_wspr_draw_card(true);
    lm_wspr_draw_status(true);
}

static void lm_wspr_close(void)
{
    WsprTx_Abort();
    lm_ft8_close();
}

static void lm_wspr_open(void)
{
    lm_dec_save_ham();
    lm_myinfo_load();
    if (!lmw.inited) {
        lmw.inited = 1;
        lmw.dbm_idx = LM_WSPR_DBM_DEF;
    }
    lm_wspr_power_apply_state();            /* reported dBm = radio PWR (manual kept if PWR unchanged) */
    if (ts.txrx_mode != TRX_MODE_TX) {
        const uint32_t f = lm_wspr_dial_freq();
        if (f != 0) df.tune_new = f;
        lm_wspr_force_usb();
    }
    WsprTx_Abort();
    lm.screen = LM_SCREEN_WSPR;
    lm_wspr_draw_all();
}

static void lm_wspr_bump_dbm(int dir)
{
    int idx = (int)lmw.dbm_idx + dir;
    if (idx < 0) idx = LM_WSPR_DBM_N - 1;
    if (idx >= LM_WSPR_DBM_N) idx = 0;
    lm_wspr_set_dbm((uint8_t)idx, 1);       /* manual override (e.g. 36 dBm / 4W on a 5W level) */
}

static void lm_wspr_touch(int px, int py, bool long_press)
{
    if (fsel.active) {
        if (lm_fsel_touch(px, py)) lm_wspr_draw_all();
        return;
    }
    /* tap on the right side of the frequency card: toggle 10 minutes <-> every even minute (2 min) */
    if (!long_press && px >= 204 && py >= LM_WSPR_CARD_Y && py < LM_WSPR_CARD_Y + LM_WSPR_CARD_H) {
        WsprTx_SetPeriod((WsprTx_GetPeriod() == 10u) ? 2u : 10u);
        lmw.next_sig[0] = 0;
        lm_wspr_draw_card(true);
        return;
    }
    /* tap on the frequency (big frequency in the card, left of the NEXT TX side, or the
       band + WSPR frequency text in the title bar): WSPR frequency list of every band */
    if (!long_press && ((py >= LM_WSPR_CARD_Y && py < LM_WSPR_CARD_Y + LM_WSPR_CARD_H) ||
                        (py >= 13 && py < 31 && px >= 140))) {
        lm_wspr_open_fsel();
        return;
    }
    if (py < LM_WSPR_BTN_Y || py >= LM_WSPR_BTN_Y + LM_WSPR_BTN_H) return;
    int x = LM_WSPR_BTN_X0;
    for (int i = 0; i < LM_WSPR_BTN_NUM; i++) {
        if (px >= x && px < x + (int)lm_wspr_btn_w[i]) {
            if (long_press) {
                if (i == 3) lm_wspr_dbm_auto();     /* back to following the radio PWR */
                return;
            }
            switch (i) {
            case 0: lm_wspr_close(); break;
            case 1: {
                const uint32_t f = lm_wspr_dial_freq();
                if (f != 0) df.tune_new = f;
                lm_wspr_force_usb();
                lmw.hdr_sig[0] = 0; lmw.f_sig[0] = 0; lmw.mode_sig[0] = 0; lmw.warn_sig[0] = 0;
                lm_wspr_draw_hdr(true);
                lm_wspr_draw_card(true);
                lm_wspr_draw_status(true);
                break;
            }
            case 2: lm_mi_back = 1; lm_myinfo_open(); break;
            case 3: lm_wspr_bump_dbm(+1); break;
            case 4: {
                wspr_tx_status_t st;
                WsprTx_Status(&st);
                lm_wspr_sync_msg();
                if (st.armed) {
                    WsprTx_Abort();
                } else {
                    lm_wspr_force_usb();
                    WsprTx_SetArmed(1);
                }
                lm_wspr_draw_button(4, true);
                lm_wspr_draw_status(true);
                break;
            }
            default: /* TX NOW */
                lm_wspr_sync_msg();
                lm_wspr_force_usb();
                WsprTx_StartNow();
                lm_wspr_draw_button(4, true);
                lm_wspr_draw_status(true);
                break;
            }
            if (i == 1 || i == 3 || i == 4 || i == 5) {
                char lab[16];
                lm_wspr_btn_label(i, lab, sizeof(lab));
                lm_tap_flash((uint16_t)x, LM_WSPR_BTN_Y, lm_wspr_btn_w[i], LM_WSPR_BTN_H, lab, HH_F_TINY);
            }
            return;
        }
        x += (int)lm_wspr_btn_w[i] + LM_WSPR_BTN_GAP;
    }
}

static void lm_wspr_tick(void)
{
    lm_myinfo_load();
    lm_wspr_power_follow();
    lm_wspr_sync_msg();
    WsprTx_Tick();
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lmw.last_tick) < 4U) return;      /* ~40 ms status refresh */
    lmw.last_tick = now;
    lm_draw_top(false);
    if (fsel.active) return;                /* frequency list overlay on top: keep the page frozen */
    lm_wspr_draw_button(4, false);
    lm_wspr_draw_hdr(false);
    lm_wspr_draw_card(false);
    lm_wspr_draw_status(false);
}

/* =====================================================================================
 **   WSPR RX page (LM_SCREEN_WSPRRX): receives WSPR on the current USB frequency (the
 **   standard WSPR audio window 1400..1600 Hz around 1500 Hz) and lists the stations heard
 **   in the last even-minute slot: call, grid, dBm, SNR, audio frequency and time offset.
 **   Decoder in drivers/wspr/wspr_rx.c (port of the RadioPulse WsprRx core); the capture
 **   starts 0.5 s before each even UTC minute and runs 113 s, then the slot is decoded.
 **   Opened from the "WSPR RX" tile in the tile menu; DIAL sets the WSPR frequency of the
 **   band, USB and the 12 kHz filter.
 ** ===================================================================================== */
/* =====================================================================================
 **   WSPR RX page (LM_SCREEN_WSPRRX): receives WSPR on the current USB frequency (the
 **   standard WSPR audio window 1400..1600 Hz around 1500 Hz). All decoded stations are
 **   kept in a cumulative log (newest first, pages of 6 in the table, full list via LOG)
 **   with call, grid, dBm, SNR, audio frequency and time offset. Decoder in
 **   drivers/wspr/wspr_rx.c (port of the RadioPulse WsprRx core); the capture starts at
 **   each even UTC minute and runs 113 s, then the slot is decoded. Opened from the
 **   "WSPR RX" tile in the tile menu; TUNE sets the WSPR frequency of the band, USB and
 **   the 12 kHz filter.
 ** ===================================================================================== */
#define LM_WRX_HDR_Y      13
#define LM_WRX_CARD_Y     44
#define LM_WRX_CARD_H     48
#define LM_WRX_INFO_Y     96
#define LM_WRX_LIST_Y     106
#define LM_WRX_LIST_H     78
#define LM_WRX_ROWS       6
#define LM_WRX_ROW_Y0     122
#define LM_WRX_ROW_STEP   10
#define LM_WRX_PROG_Y     187
#define LM_WRX_BTN_Y      199
#define LM_WRX_BTN_H      35
#define LM_WRX_BTN_NUM    5
#define LM_WRX_BTN_X0     3
#define LM_WRX_BTN_GAP    3
#define LM_WRX_LOG_ROWS   13
#define LM_WRX_LOG_BTN_Y  199
#define LM_WRX_LOG_BTN_H  35
#define LM_WRX_LOG_BTN_NUM 3
static const uint8_t lm_wrx_btn_w[LM_WRX_BTN_NUM] = { 52, 52, 60, 52, 86 };
static const uint8_t lm_wrx_log_btn_w[LM_WRX_LOG_BTN_NUM] = { 70, 70, 90 };
static const char* const lm_wrx_log_btn_lab[LM_WRX_LOG_BTN_NUM] = { "PREV", "NEXT", "BACK" };

static struct {
    uint32_t last_tick;
    char     hdr_sig[24];
    char     sub_sig[64];
    char     f_sig[24];
    char     mode_sig[16];
    char     next_sig[24];
    char     info_sig[80];
    char     prog_sig[64];
    uint32_t msg_hash;
    char     lv_sig[24];
    uint8_t  page;
    uint8_t  logview;
    uint8_t  logpage;
    uint8_t  settings;
    uint8_t  clockfix;
} wrxu;

static uint16_t lm_wrx_btn_x(int i)
{
    uint16_t x = LM_WRX_BTN_X0;
    for (int k = 0; k < i; k++) x = (uint16_t)(x + lm_wrx_btn_w[k] + LM_WRX_BTN_GAP);
    return x;
}

static uint16_t lm_wrx_log_btn_x(int i)
{
    uint16_t x = 41;
    for (int k = 0; k < i; k++) x = (uint16_t)(x + lm_wrx_log_btn_w[k] + 4);
    return x;
}

static void lm_wrx_center(char* dst, size_t nd, int width, const char* src)
{
    int l = (src != NULL) ? (int)strlen(src) : 0;
    if (l > width) l = width;
    int pad = (width - l) / 2;
    int i = 0;
    for (; i < pad; i++) dst[i] = ' ';
    for (int k = 0; k < l; k++) dst[i++] = src[k];
    int end = (width < (int)nd - 1) ? width : (int)nd - 1;
    for (; i < end; i++) dst[i] = ' ';
    dst[end] = 0;
}

/* frequency chooser: WSPR dial frequencies of every band (same overlay + same entries as the
   WSPR TX page: lm_wspr_tab[]). Picking a row does exactly what the TUNE button does here
   (switch band, tune to its WSPR dial frequency, USB + 12 kHz filter for the decoder tap);
   the WSPR RX decoder / log is left untouched and keeps running while the list is open. */
static void lm_wrx_fs_apply(uint8_t arg, uint8_t arg2)
{
    (void)arg2;
    if (arg >= (uint8_t)LM_WSPR_TAB_N) return;
    const char* bn = lm_wspr_tab[arg].name;
    for (int i = 0; i < MAX_BANDS; i++) {
        if (bandInfo[i] != NULL && bandInfo[i]->name != NULL && strcmp(bandInfo[i]->name, bn) == 0) {
            if (ts.band != NULL && bandInfo[i]->band_mode != ts.band->band_mode) {
                UiDriver_SelectBand((uint8_t)bandInfo[i]->band_mode);
            }
            break;
        }
    }
    df.tune_new = lm_wspr_tab[arg].freq;
    lm_ft8_force_usb_12k();
    wrxu.hdr_sig[0] = 0; wrxu.sub_sig[0] = 0; wrxu.f_sig[0] = 0; wrxu.mode_sig[0] = 0; wrxu.info_sig[0] = 0;
    wrxu.last_tick = ts.sysclock - 10u;
}

static void lm_wrx_open_fsel(void)
{
    lm_fsel_open(LM_SCREEN_WSPRRX, "WSPR FREQUENCIES", LM_WSPR_TAB_N, lm_wspr_fs_get, lm_wrx_fs_apply);
    lm_fsel_draw();
}

static void lm_wrx_buttons_draw(void)
{
    static const char* const lab[LM_WRX_BTN_NUM] = { "BACK", "TUNE", "CLEAR", "LOG", "SETTINGS" };
    for (int i = 0; i < LM_WRX_BTN_NUM; i++) {
        const uint16_t x = lm_wrx_btn_x(i), w = lm_wrx_btn_w[i];
        uint16_t brd = LM_COL_BTNBRD, fill = LM_COL_BTN, fg = LM_COL_BTNTXT;
        if (i == 1) { brd = LM_COL_CYAN; fg = LM_COL_CYAN; }     /* TUNE accent like the reference */
        lm_round_panel(x, LM_WRX_BTN_Y, w, LM_WRX_BTN_H, 5, brd, fill, LM_COL_BG);
        lm_text_c(x, (uint16_t)(LM_WRX_BTN_Y + (LM_WRX_BTN_H - 8) / 2), w, lab[i], fg, fill, HH_F_TINY);
    }
}

static void lm_wrx_draw_hdr(bool force)
{
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    char bname[12];
    snprintf(bname, sizeof(bname), "%s", (b != NULL && b->name != NULL) ? b->name : "---");
    /* the band pill (title bar right) is only redrawn when the band changes; the sub line
       below the title is an opaque fixed field updated in place = no field refresh flicker */
    if (force || strcmp(bname, wrxu.hdr_sig) != 0) {
        snprintf(wrxu.hdr_sig, sizeof(wrxu.hdr_sig), "%s", bname);
        hh_begin();
        lm_fill(226, LM_WRX_HDR_Y, LM_W - 226, 18, LM_COL_TITLE);
        hh_end();
        char pill[12];
        snprintf(pill, sizeof(pill), "%s", bname);
        uint16_t pw = (uint16_t)(lm_text_w(pill, HH_F_TINY) + 14);
        if (pw < 40) pw = 40;
        if (pw > 92) pw = 92;
        const uint16_t px = (uint16_t)(314 - pw);
        lm_round_panel(px, 15, pw, 15, 7, LM_COL_CYAN, LM_COL_CARD, LM_COL_TITLE);
        lm_text_c(px, 18, pw, pill, LM_COL_CYAN, LM_COL_CARD, HH_F_TINY);
    }
    {
        uint32_t wf = lm_wspr_dial_freq();
        if (wf == 0) wf = hh_display_freq();
        char fs[16], sub[48], sig[64];
        hh_fmt_freq_dots(wf, fs, sizeof(fs));
        snprintf(sub, sizeof(sub), "%s Band (%s MHz)", bname, fs);
        snprintf(sig, sizeof(sig), "%s|%s", bname, fs);
        if (force || strcmp(sig, wrxu.sub_sig) != 0) {
            snprintf(wrxu.sub_sig, sizeof(wrxu.sub_sig), "%s", sig);
            char fld[56];
            lm_wrx_center(fld, sizeof(fld), 44, sub);
            lm_text(6, 33, fld, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
        }
    }
}

static void lm_wrx_draw_card(bool force)
{
    {
        char fs[16], ff[16];
        hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
        lm_pad_field(ff, sizeof(ff), fs, 10);
        if (force || strcmp(ff, wrxu.f_sig) != 0) {
            snprintf(wrxu.f_sig, sizeof(wrxu.f_sig), "%s", ff);
            lm_text(10, 56, ff, LM_COL_TEXT, LM_COL_CARD, HH_F_BIG);
        }
    }
    {
        const bool usb = (ts.dmod_mode == DEMOD_USB);
        char mf[8], sig[16];
        lm_pad_field(mf, sizeof(mf), usb ? "USB" : "!USB", 4);
        snprintf(sig, sizeof(sig), "%s|%d", mf, usb ? 1 : 0);
        if (force || strcmp(sig, wrxu.mode_sig) != 0) {
            snprintf(wrxu.mode_sig, sizeof(wrxu.mode_sig), "%s", sig);
            lm_text(174, 67, mf, usb ? LM_COL_GREEN : LM_COL_ORANGE, LM_COL_CARD, HH_F_TINY);
        }
    }
    {
        uint8_t h = 0, m = 0, s = 0;
        UiSwClock_GetUtc(0, 0, 0, &h, &m, &s);
        int m2 = (m & 1u) ? (int)m + 1 : (int)m + 2;
        int h2 = h;
        if (m2 >= 60) { m2 -= 60; h2 = (h2 + 1) % 24; }
        char t[12], tf[12];
        snprintf(t, sizeof(t), "%02d:%02d:00", h2, m2);
        lm_pad_field(tf, sizeof(tf), t, 8);
        if (force || strcmp(tf, wrxu.next_sig) != 0) {
            snprintf(wrxu.next_sig, sizeof(wrxu.next_sig), "%s", tf);
            lm_text(208, 60, tf, LM_COL_VALUE, LM_COL_CARD, HH_F_SMALL);
        }
    }
}

static void lm_wrx_draw_info(bool force)
{
    wspr_rx_status_t st;
    WsprRxStatus(&st);
    uint8_t h = 0, m = 0, s = 0;
    UiSwClock_GetUtc(0, 0, 0, &h, &m, &s);
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    const char* bname = (b != NULL && b->name != NULL) ? b->name : "";
    const char* usb = (ts.dmod_mode == DEMOD_USB) ? "USB" : "!USB";
    char line[80], fld[56], sig[96];
    uint16_t col = LM_COL_LABEL;
    if (!st.audio_ok) {
        snprintf(line, sizeof(line), "NO AUDIO! (USB + 12 kHz, tap TUNE)");
        col = LM_COL_ORANGE;
    } else if (st.state == 1) {
        snprintf(line, sizeof(line), "LISTENING  UTC %02u:%02u:%02u  %s %s",
                 (unsigned)h, (unsigned)m, (unsigned)s, bname, usb);
    } else if (st.state == 2) {
        snprintf(line, sizeof(line), "DECODING   UTC %02u:%02u:%02u  %s %s",
                 (unsigned)h, (unsigned)m, (unsigned)s, bname, usb);
        col = LM_COL_VALUE;
    } else if (st.have_result) {
        snprintf(line, sizeof(line), "LAST SLOT %02u: %u msg(s) UTC %02u:%02u:%02u %s %s",
                 (unsigned)st.slot_min, (unsigned)st.count, (unsigned)h, (unsigned)m, (unsigned)s, bname, usb);
        if (st.count != 0) col = LM_COL_GREEN;
    } else {
        snprintf(line, sizeof(line), "WAITING even UTC minute  UTC %02u:%02u:%02u  %s %s",
                 (unsigned)h, (unsigned)m, (unsigned)s, bname, usb);
    }
    snprintf(sig, sizeof(sig), "%u|%s", (unsigned)col, line);
    if (!force && strcmp(sig, wrxu.info_sig) == 0) return;
    snprintf(wrxu.info_sig, sizeof(wrxu.info_sig), "%s", sig);
    lm_pad_field(fld, sizeof(fld), line, 44);
    lm_text(6, LM_WRX_INFO_Y, fld, col, LM_COL_BG, HH_F_TINY);
}

static void lm_wrx_draw_msgs(bool force)
{
    const int n = WsprRxLogCount();
    int pages = (n + LM_WRX_ROWS - 1) / LM_WRX_ROWS;
    if (pages < 1) pages = 1;
    if (wrxu.page >= pages) wrxu.page = (uint8_t)(pages - 1);
    wspr_rx_msg_t tmp[LM_WRX_ROWS];
    uint32_t hash = 2166136261u ^ (uint32_t)n ^ ((uint32_t)wrxu.page << 24);
    for (int i = 0; i < LM_WRX_ROWS; i++) {
        if (WsprRxLogGet(wrxu.page * LM_WRX_ROWS + i, &tmp[i])) {
            for (const char* p = tmp[i].call; *p; p++) hash = (hash ^ (uint8_t)*p) * 16777619u;
            hash = (hash ^ (uint32_t)tmp[i].audio_hz ^ ((uint32_t)(uint8_t)tmp[i].snr << 8)
                         ^ ((uint32_t)(uint16_t)tmp[i].dt_ms << 16)) * 16777619u;
        } else {
            memset(&tmp[i], 0, sizeof(tmp[i]));
        }
    }
    if (!force && hash == wrxu.msg_hash) return;
    wrxu.msg_hash = hash;
    hh_begin();
    lm_fill(6, 120, 308, 62, LM_COL_SPECBG);
    hh_end();
    if (n == 0) {
        lm_text_c(6, (uint16_t)(LM_WRX_ROW_Y0 + 14), 308, "-- waiting next slot decode --",
                  LM_COL_DIMTXT, LM_COL_SPECBG, HH_F_TINY);
    } else {
        for (int i = 0; i < LM_WRX_ROWS; i++) {
            const int idx = wrxu.page * LM_WRX_ROWS + i;
            if (idx >= n) break;
            const wspr_rx_msg_t* m = &tmp[i];
            const uint16_t y = (uint16_t)(LM_WRX_ROW_Y0 + i * LM_WRX_ROW_STEP);
            char cb[10], rest[48];
            snprintf(cb, sizeof(cb), "%-6s", m->call);
            snprintf(rest, sizeof(rest), " %-4s %3u dBm %+3d dB %4u Hz %+5d ms",
                     (m->grid[0] != 0) ? m->grid : "----",
                     (unsigned)m->power_dbm, (int)m->snr, (unsigned)m->audio_hz, (int)m->dt_ms);
            lm_text(8, y, cb, (idx == 0) ? LM_COL_GREEN : LM_COL_TEXT, LM_COL_SPECBG, HH_F_TINY);
            lm_text(50, y, rest, LM_COL_TEXT, LM_COL_SPECBG, HH_F_TINY);
        }
    }
    {
        char pg[12], pf[8];
        if (pages > 1) snprintf(pg, sizeof(pg), "%u/%u", (unsigned)(wrxu.page + 1), (unsigned)pages);
        else pg[0] = 0;
        lm_pad_field(pf, sizeof(pf), pg, 4);
        lm_text_r(314, 110, pf, LM_COL_VALUE, LM_COL_SPECBG, HH_F_TINY);
    }
}

static void lm_wrx_draw_progress(bool force)
{
    wspr_rx_status_t st;
    WsprRxStatus(&st);
    const int logn = WsprRxLogCount();
    const char* stt = (st.state == 1) ? "Listening..." : (st.state == 2) ? "Decoding..." : "Waiting...";
    char left[48], lf[40], right[16];
    snprintf(left, sizeof(left), "Decoded %d / %s", logn, stt);
    /* actual capture length is 113 s (not the 120 s slot period): show elapsed/total
       against 113 s and keep 113/113 while decoding instead of jumping back to 0/120 */
    {
        const int cap_total = 113;
        int sec = 0;
        if (st.state == 1) sec = ((int)st.capture_pct * cap_total + 50) / 100;
        else if (st.state == 2) sec = cap_total;
        snprintf(right, sizeof(right), "%ds/%ds", sec, cap_total);
    }
    const int pct = (st.state == 1) ? (int)st.capture_pct : ((st.state == 2) ? 100 : 0);
    char sig[80];
    snprintf(sig, sizeof(sig), "%s|%d|%s|%u", left, pct, right, (unsigned)st.state);
    if (!force && strcmp(sig, wrxu.prog_sig) == 0) return;
    snprintf(wrxu.prog_sig, sizeof(wrxu.prog_sig), "%s", sig);
    lm_pad_field(lf, sizeof(lf), left, 26);
    lm_text(6, LM_WRX_PROG_Y, lf, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    {
        /* fixed 9-character field (x=251..314), right-aligned inside it: old leading digits
           ("11" from 118s/120s) were left on the LCD when the string got shorter and made the
           label read 110s/120s / 120s/120s; the opaque field now clears every old digit */
        char rf[16];
        snprintf(rf, sizeof(rf), "%9s", right);
        lm_text(251, LM_WRX_PROG_Y, rf, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    }
    {
        const int fill = (pct * 10) / 100;
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite(192, 60, LM_WRX_PROG_Y, 8);
        for (int j = 0; j < 8; j++) {
            for (int k = 0; k < 60; k++) {
                const int seg = k / 6;
                const int within = k % 6;
                lm_rowbuf[k] = (within >= 5) ? LM_COL_BG : ((seg < fill) ? LM_COL_VALUE : LM_COL_TRACK);
            }
            UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 60);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
    }
}

static void lm_wrx_draw_log(void)
{
    const int n = WsprRxLogCount();
    int pages = (n + LM_WRX_LOG_ROWS - 1) / LM_WRX_LOG_ROWS;
    if (pages < 1) pages = 1;
    if (wrxu.logpage >= pages) wrxu.logpage = (uint8_t)(pages - 1);
    char sig[24];
    snprintf(sig, sizeof(sig), "%d|%u", n, (unsigned)wrxu.logpage);
    if (strcmp(sig, wrxu.lv_sig) != 0) {
        snprintf(wrxu.lv_sig, sizeof(wrxu.lv_sig), "%s", sig);
        /* log page background streamed in ONE bulk window (no black clear flash when opening
           the log from the WSPR RX page) */
        const int h = LM_H - 13;
        hh_begin();
        UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, 13, (uint16_t)h);
        for (int j = 0; j < h; j++) {
            const int y = 13 + j;
            uint16_t base = LM_COL_BG;
            if (y == 13) base = LM_COL_CARDBRD;
            else if (y < 30) base = LM_COL_TITLE;
            else if (y == 30) base = LM_COL_RULBRD;
            uint16_t* row = lm_rowbuf;
            for (int k = 0; k < LM_W; k++) row[k] = base;
            lm_row_pill(row, LM_W, 4, 32, 312, 146, 4, y, LM_COL_CARDBRD, LM_COL_SPECBG, LM_COL_BG);
            UiLcdHy28_BulkPixel_PutBuffer(row, LM_W);
        }
        UiLcdHy28_BulkPixel_CloseWrite();
        hh_end();
        lm_text(6, 16, "WSPR RX LOG", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
        {
            char pg[16], pf[8];
            snprintf(pg, sizeof(pg), "%u/%u", (unsigned)(wrxu.logpage + 1), (unsigned)pages);
            lm_pad_field(pf, sizeof(pf), pg, 4);
            lm_text_r(314, 16, pf, LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);
        }
        lm_text(8, 36, "CALL   GRID  PWR    SNR   AUDIO     DT", LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
        if (n == 0) {
            lm_text_c(6, 100, 308, "No decodes yet", LM_COL_DIMTXT, LM_COL_SPECBG, HH_F_TINY);
        } else {
            for (int i = 0; i < LM_WRX_LOG_ROWS; i++) {
                const int idx = wrxu.logpage * LM_WRX_LOG_ROWS + i;
                if (idx >= n) break;
                wspr_rx_msg_t m;
                if (!WsprRxLogGet(idx, &m)) break;
                char row[64], fld[48];
                snprintf(row, sizeof(row), "%-6s %-4s %3u dBm %+3d dB %4u Hz %+5d ms",
                         m.call, (m.grid[0] != 0) ? m.grid : "----",
                         (unsigned)m.power_dbm, (int)m.snr, (unsigned)m.audio_hz, (int)m.dt_ms);
                lm_pad_field(fld, sizeof(fld), row, 43);
                lm_text(8, (uint16_t)(46 + i * 10), fld, LM_COL_TEXT, LM_COL_SPECBG, HH_F_TINY);
            }
        }
        for (int i = 0; i < LM_WRX_LOG_BTN_NUM; i++) {
            const uint16_t x = lm_wrx_log_btn_x(i), w = lm_wrx_log_btn_w[i];
            lm_round_panel(x, LM_WRX_LOG_BTN_Y, w, LM_WRX_LOG_BTN_H, 5, LM_COL_BTNBRD, LM_COL_BTN, LM_COL_BG);
            lm_text_c(x, (uint16_t)(LM_WRX_LOG_BTN_Y + (LM_WRX_LOG_BTN_H - 12) / 2), w,
                      lm_wrx_log_btn_lab[i], LM_COL_BTNTXT, LM_COL_BTN, HH_F_SMALL);
        }
    }
}

static void lm_wrx_draw_settings(void)
{
    hh_begin();
    lm_round_panel(20, 112, 280, 78, 6, LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    hh_end();
    lm_text(30, 118, "SETTINGS", LM_COL_VALUE, LM_COL_CARD, HH_F_SMALL);
    lm_text(30, 136, "UTC clock fix from DT", LM_COL_TEXT, LM_COL_CARD, HH_F_TINY);
    lm_text_r(292, 136, wrxu.clockfix ? "ON" : "OFF",
              wrxu.clockfix ? LM_COL_GREEN : LM_COL_LABEL, LM_COL_CARD, HH_F_SMALL);
    lm_text(30, 154, "Tap the line to toggle", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    lm_text(30, 168, "Tap outside to close", LM_COL_DIMTXT, LM_COL_CARD, HH_F_TINY);
}

/* static background of the WSPR RX page streamed row by row in ONE bulk LCD window (title bar,
   1 px rule, frequency card and decode list panels). Replaces the old whole-screen black clear
   followed by separate panel fills: coming back from LOG / SETTINGS or opening the page writes
   the final colours directly over the old content, so the screen does not flash black. */
static void lm_wrx_static(void)
{
    const int h = LM_H - LM_WRX_HDR_Y;
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(0, LM_W, LM_WRX_HDR_Y, (uint16_t)h);
    for (int j = 0; j < h; j++) {
        const int y = LM_WRX_HDR_Y + j;
        uint16_t base = LM_COL_BG;
        if (y == LM_WRX_HDR_Y) base = LM_COL_CARDBRD;
        else if (y < 30) base = LM_COL_TITLE;
        else if (y == 30) base = LM_COL_RULBRD;
        uint16_t* row = lm_rowbuf;
        for (int k = 0; k < LM_W; k++) row[k] = base;
        lm_row_pill(row, LM_W, 4, LM_WRX_CARD_Y, 312, LM_WRX_CARD_H, 5, y,
                    LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
        lm_row_pill(row, LM_W, 4, LM_WRX_LIST_Y, 312, LM_WRX_LIST_H, 4, y,
                    LM_COL_CARDBRD, LM_COL_SPECBG, LM_COL_BG);
        UiLcdHy28_BulkPixel_PutBuffer(row, LM_W);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
    lm_text(6, 16, "WSPR RX", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_text(174, 56, "MHz", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    lm_text(208, 50, "NEXT SLOT", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    lm_text(208, 76, "(2 min cycle)", LM_COL_DIMTXT, LM_COL_CARD, HH_F_TINY);
    lm_text(8, 110, "CALL   GRID  PWR    SNR   AUDIO     DT", LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
    lm_wrx_buttons_draw();
    lm_wrx_draw_hdr(true);
    lm_wrx_draw_card(true);
}

static void lm_wrx_redraw_all_ex(bool top_force)
{
    wrxu.last_tick = ts.sysclock;
    wrxu.hdr_sig[0] = 0;
    wrxu.sub_sig[0] = 0;
    wrxu.f_sig[0] = 0;
    wrxu.mode_sig[0] = 0;
    wrxu.next_sig[0] = 0;
    wrxu.info_sig[0] = 0;
    wrxu.prog_sig[0] = 0;
    wrxu.msg_hash = 0;
    wrxu.lv_sig[0] = 0;
    if (top_force) {
        lm.top_sig[0] = 0;
        lm.dbm_sig[0] = 0;
        lm.clock_sig[0] = 0;
        lm_draw_top(true);
    } else {
        lm_draw_top(false);
    }
    lm_wrx_static();
    lm_wrx_draw_info(true);
    lm_wrx_draw_msgs(true);
    lm_wrx_draw_progress(true);
}

static void lm_wrx_redraw_all(void)
{
    lm_wrx_redraw_all_ex(true);
}

/* back from the LOG view / SETTINGS popup: repaint the WSPR RX page without touching the top
   bar or clearing the screen black first (no refresh flicker) */
static void lm_wrx_restore_main(void)
{
    lm_wrx_redraw_all_ex(false);
}

static void lm_wrx_tick(void)
{
    WsprRxTask();
    {
        const int32_t fx = WsprRxTakeClockFixMs();
        if (fx != 0 && wrxu.clockfix) UiSwClock_AdjustMs(fx);
    }
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - wrxu.last_tick) < 10U) return;      /* 100 ms refresh */
    wrxu.last_tick = now;
    lm_draw_top(false);
    if (fsel.active) return;                /* frequency list overlay on top: keep the page frozen */
    if (wrxu.logview) { lm_wrx_draw_log(); return; }
    if (wrxu.settings) return;
    lm_wrx_draw_hdr(false);
    lm_wrx_draw_card(false);
    lm_wrx_draw_info(false);
    lm_wrx_draw_msgs(false);
    lm_wrx_draw_progress(false);
}

static void lm_wrx_close(void)
{
    WsprRxStop();
    lm_ft8_close();
}

static void lm_wrx_open(void)
{
    lm_dec_save_ham();
    lm_myinfo_load();
    if (ts.txrx_mode != TRX_MODE_TX) {
        const uint32_t f = lm_wspr_dial_freq();
        if (f != 0) df.tune_new = f;
        lm_ft8_force_usb_12k();
    }
    /* the WSPR receiver reuses the FT8/FT4 scratch buffers: make sure those decoders are
       stopped even if the page was reached from an unusual navigation path */
    Ft8_RxStop();
    Sstv_RxStop();
    WsprRxStart();
    lm.screen = LM_SCREEN_WSPRRX;
    wrxu.page = 0;
    wrxu.logview = 0;
    wrxu.logpage = 0;
    wrxu.settings = 0;
    wrxu.clockfix = 1;
    wrxu.lv_sig[0] = 0;
    lm_wrx_redraw_all();
    lm_wrx_tick();
}

static void lm_wrx_touch(int px, int py, bool long_press)
{
    if (fsel.active) {
        if (lm_fsel_touch(px, py)) {
            wrxu.last_tick = ts.sysclock - 10u;
            lm_wrx_redraw_all();
        }
        return;
    }
    if (wrxu.logview) {
        if (py >= LM_WRX_LOG_BTN_Y && py < LM_WRX_LOG_BTN_Y + LM_WRX_LOG_BTN_H) {
            for (int i = 0; i < LM_WRX_LOG_BTN_NUM; i++) {
                const int x = (int)lm_wrx_log_btn_x(i);
                if (px >= x && px < x + (int)lm_wrx_log_btn_w[i]) {
                    if (i == 0) {
                        const int n = WsprRxLogCount();
                        int pages = (n + LM_WRX_LOG_ROWS - 1) / LM_WRX_LOG_ROWS;
                        if (pages < 1) pages = 1;
                        wrxu.logpage = (uint8_t)((wrxu.logpage + pages - 1) % pages);
                        wrxu.lv_sig[0] = 0;
                        lm_wrx_draw_log();
                    } else if (i == 1) {
                        const int n = WsprRxLogCount();
                        int pages = (n + LM_WRX_LOG_ROWS - 1) / LM_WRX_LOG_ROWS;
                        if (pages < 1) pages = 1;
                        wrxu.logpage = (uint8_t)((wrxu.logpage + 1) % pages);
                        wrxu.lv_sig[0] = 0;
                        lm_wrx_draw_log();
                    } else {
                        wrxu.logview = 0;
                        lm_wrx_restore_main();
                        lm_wrx_tick();
                    }
                    return;
                }
            }
            return;
        }
        (void)long_press;
        return;
    }
    if (wrxu.settings) {
        if (px >= 26 && px < 294 && py >= 132 && py < 150) {
            wrxu.clockfix = (uint8_t)(wrxu.clockfix ? 0 : 1);
            lm_wrx_draw_settings();
        } else {
            wrxu.settings = 0;
            lm_wrx_restore_main();
            lm_wrx_tick();
        }
        return;
    }
    if (long_press) return;
    /* tap on the frequency (big frequency in the card, left of the NEXT SLOT side, or the
       band + WSPR frequency line under the title): WSPR frequency list of every band */
    if ((py >= LM_WRX_CARD_Y && py < LM_WRX_CARD_Y + LM_WRX_CARD_H && px < 204) ||
        (py >= 31 && py < LM_WRX_CARD_Y)) {
        lm_wrx_open_fsel();
        return;
    }
    if (py >= LM_WRX_BTN_Y && py < LM_WRX_BTN_Y + LM_WRX_BTN_H) {
        for (int i = 0; i < LM_WRX_BTN_NUM; i++) {
            const int x = (int)lm_wrx_btn_x(i);
            if (px >= x && px < x + (int)lm_wrx_btn_w[i]) {
                switch (i) {
                case 0: lm_wrx_close(); return;
                case 1: {
                    const uint32_t f = lm_wspr_dial_freq();
                    if (f != 0) df.tune_new = f;
                    lm_ft8_force_usb_12k();
                    /* incremental redraw only (header sub line, big frequency, mode badge, info
                       line): no full-screen refresh/flicker when TUNE is pressed */
                    wrxu.sub_sig[0] = 0; wrxu.f_sig[0] = 0; wrxu.mode_sig[0] = 0; wrxu.info_sig[0] = 0;
                    wrxu.last_tick = ts.sysclock - 10u;
                    lm_wrx_tick();
                    lm_tap_flash((uint16_t)x, LM_WRX_BTN_Y, lm_wrx_btn_w[i], LM_WRX_BTN_H, "TUNE", HH_F_TINY);
                    return;
                }
                case 2:
                    WsprRxClearLog();
                    wrxu.page = 0;
                    wrxu.msg_hash = 0;
                    wrxu.info_sig[0] = 0;
                    lm_wrx_draw_info(true);
                    lm_wrx_draw_msgs(true);
                    lm_wrx_draw_progress(true);
                    lm_tap_flash((uint16_t)x, LM_WRX_BTN_Y, lm_wrx_btn_w[i], LM_WRX_BTN_H, "CLEAR", HH_F_TINY);
                    return;
                case 3:
                    wrxu.logview = 1;
                    wrxu.logpage = 0;
                    wrxu.lv_sig[0] = 0;
                    lm_wrx_draw_log();
                    return;
                default:
                    wrxu.settings = 1;
                    lm_wrx_draw_settings();
                    return;
                }
            }
        }
        return;
    }
    /* tap the decode table: next page of the cumulative log */
    if (py >= 120 && py < LM_WRX_LIST_Y + LM_WRX_LIST_H) {
        const int n = WsprRxLogCount();
        int pages = (n + LM_WRX_ROWS - 1) / LM_WRX_ROWS;
        if (pages > 1) {
            wrxu.page = (uint8_t)((wrxu.page + 1) % pages);
            wrxu.msg_hash = 0;
            lm_wrx_draw_msgs(true);
        }
    }
}

bool UiModern_WsprRxActive(void)
{
    return lm.active && lm.screen == LM_SCREEN_WSPRRX;
}

/* =====================================================================================
 **   CW MESSAGES page (LM_SCREEN_CWMSG): 6 configurable CW keyer messages of the modern
 **   touch UI ("CQ CQ CQ DE <call> ..."). Stored in normal config variables
 **   ts.cw_msg_w[] (EEPROM ids 791..910, 2 chars per 16-bit word, CW_MSG_COUNT slots of
 **   CW_MSG_LEN bytes) - they persist across power off like every other setting.
 **   List: tap a message = send it with the CW keyer (digi TX buffer + PTT, the same path
 **   as the classic F1-F4 macros; iambic A/B or ultimatic keyer mode), tap another message
 **   while sending switches to it, STOP aborts; long press on a row (or EDIT) opens the
 **   editor with an on-screen keyboard (letters, digits, '/', '.', SPACE) + DEL/CLR/SAVE.
 **   Contest use (20.12): the header shows the tuned frequency; the small encoders move
 **   the amber selection over the 6 messages and a short encoder press sends the selected
 **   one (long press = BACK); the VFO encoder still tunes the radio.
 **   v182: repeat count per message; config words EEPROM ids 921..926 (ts.cw_msg_rep[]).
 **   v184: the repeat count is chosen at sending time with a popup, and ONLY for CQ messages
 **   (any message whose text contains "CQ", e.g. "CQ CQ POTA ...", "CQ SOTA ..."): tapping
 **   such a message opens the "CQ REPEAT" card (1x .. 10x + CANCEL); the chosen number is
 **   sent as repetitions and remembered per slot as the popup default (amber outline on the
 **   last used count). Messages WITHOUT "CQ" (TU, 73, exchange, ...) send immediately, once,
 **   no popup. The xN badge left the rows in v184 (text uses the full width again - up to 34
 **   chars in 8x12, longer messages up to 39 chars in the tiny font).
 **   Opened from the "CW MSG" tile in the tile menu.
 ** ===================================================================================== */
#define LM_CWMS_HDR_Y       13
/* v181: modern card list, same geometry/style as the shared frequency chooser (lm_fsel_*):
   6 rounded 312 x 25 px cards (y 36..195), number badge + 8x12 message text, bottom buttons
   201..235 */
#define LM_CWMS_ROW_Y0      36
#define LM_CWMS_ROW_H       25
#define LM_CWMS_ROW_GAP     2
#define LM_CWMS_CARD_X      4
#define LM_CWMS_CARD_W      312
#define LM_CWMS_CARD_R      6
#define LM_CWMS_NUM_X       10
#define LM_CWMS_NUM_W       19
#define LM_CWMS_NUM_H       17
#define LM_CWMS_TXT_X       34          /* message text: 34 chars x 8 = 272 px, ends x 306 (v184: badge gone) */
#define LM_CWMS_TXT_CH      34
/* v184: "CQ REPEAT" popup card (chosen at sending time, CQ messages only): 5 x 2 cells
   "1x".."10x" (56 x 30 px) like the MENU 2 cells + a CANCEL button under them */
#define LM_REP_W            310
#define LM_REP_TH           14
#define LM_REP_CW           56
#define LM_REP_CH           30
#define LM_REP_GAP          5
#define LM_REP_RGAP         5
#define LM_REP_PAD          5
#define LM_REP_COLS         5
#define LM_REP_ROWS         2
#define LM_REP_N            (LM_REP_COLS * LM_REP_ROWS)
#define LM_REP_BTN_W        96
#define LM_REP_BTN_H        26
#define LM_REP_H            (LM_REP_TH + 5 + LM_REP_ROWS * LM_REP_CH + (LM_REP_ROWS - 1) * LM_REP_RGAP + 5 + LM_REP_BTN_H + 6)   /* 121 */
#define LM_CWMS_BTN_Y       201
#define LM_CWMS_BTN_H       34
#define LM_CWMS_BTN_W       98
#define LM_CWMS_BTN_X0      9
#define LM_CWMS_EDIT_FY     32
#define LM_CWMS_EDIT_FH     26
#define LM_CWKB_Y0          72
#define LM_CWKB_YS          24          /* 5 rows (4 letter/digit + 1 punctuation) fit above the bottom buttons */
#define LM_CWKB_ROWS        5
#define LM_CWKB_X0          5
#define LM_CWKB_XS          31
#define LM_CWKB_W           29
#define LM_CWKB_H           22
/* punctuation row (row 4): 8 wider keys spanning the same full row width (5..314).
   All of these are in the CW keyer character table (cw_gen.c): ..--..  --..--  -....-  .--.-.
   .----.  .-..-.  ---...  -...-  (e.g. QRL? / QRZ? / CQ DE ...) */
#define LM_CWKB_P_ROW       4
#define LM_CWKB_P_N         8
#define LM_CWKB_P_W         36
#define LM_CWKB_P_XS        39
static const char lm_cwmsg_punct[LM_CWKB_P_N] = { '?', ',', '-', '@', '\'', '"', ':', '=' };
#define LM_CWMS_BOT_Y       201         /* v181: editor buttons aligned with the list buttons */
#define LM_CWMS_BOT_H       34
#define LM_CWMS_BOT_W       74
#define LM_CWMS_BOT_GAP     4
#define LM_CWMS_BOT_X0      6

static struct {
    uint8_t  sel;                /* selected row (border highlighted) */
    uint8_t  editing;            /* editor open */
    uint8_t  edit_slot;          /* slot being edited */
    uint8_t  tx_active;          /* we started a message transmission */
    uint8_t  playing;            /* slot being sent (0xFF = none) */
    uint8_t  rep_total;          /* v182: repetitions of the current send (ts.cw_msg_rep[slot]) */
    uint8_t  rep_left;           /* v182: repetitions still to send after the one on the air */
    uint8_t  rep_wait;           /* v182: 1 = in the RX gap between two repetitions */
    uint32_t rep_gap_tick;       /* v182: ts.sysclock when the gap started */
    uint8_t  rep_popup;          /* v184: CQ repeat selector popup open */
    uint8_t  rep_slot;           /* v184: slot whose popup is open */
    char     edit[CW_MSG_LEN];   /* editor buffer */
    char     status[40];         /* hint / error text */
    char     freq_sig[16];       /* last frequency drawn in the header */
    uint32_t last_tick;
} lmcw;

/* v182: message repeat count (operator: "sa avem si de cate ori sa repete un mesaj ... gen
   daca fac cq de yo5bdl k sa fie de 10 x transmis. selectabil 9 x 8 x 7 x 6x etc");
   v184: the count is chosen at sending time from the "CQ REPEAT" popup and only for CQ
   messages (text contains "CQ"); ts.cw_msg_rep[] (EEPROM ids 921..926) remembers the last
   chosen count per slot as the popup default (amber outline). When a message is played it
   is sent that many times with a short RX gap between repetitions (LM_CWMS_REP_GAP);
   STOP / another message / closing the page cancels the remaining repetitions. */
#define LM_CWMS_REP_GAP   450u      /* ms in RX between two repetitions */
static uint8_t lm_cwmsg_rep_get(uint8_t slot)
{
    if (slot >= CW_MSG_COUNT) return 1;
    const uint8_t r = ts.cw_msg_rep[slot];
    return (r >= 1u && r <= CW_MSG_REP_MAX) ? r : 1u;
}

static void lm_cwmsg_rep_set(uint8_t slot, uint8_t r)
{
    if (slot >= CW_MSG_COUNT) return;
    if (r < 1u) r = 1u;
    if (r > CW_MSG_REP_MAX) r = CW_MSG_REP_MAX;
    ts.cw_msg_rep[slot] = r;
    ts.menu_var_changed = 1;
    if (ts.configstore_in_use == CONFIGSTORE_IN_USE_FLASH || ts.configstore_in_use == CONFIGSTORE_IN_USE_I2C) {
        ConfigStorage_WriteVariable((uint16_t)(EEPROM_CWMSG_REP_0 + slot), (uint16_t)r);
    }
}

/* v184: is this a CQ message? (operator: "fa popup dar doar la mesajele cq cq pota cq sota...
   la cele ce nu contin cq sa nu fie asa"): case-insensitive "CQ" anywhere in the text */
static bool lm_cwmsg_is_cq(const char* txt)
{
    if (txt == NULL) return false;
    for (const char* p = txt; p[0] != 0 && p[1] != 0; p++) {
        char a = p[0], b = p[1];
        if (a >= 'a' && a <= 'z') a = (char)(a - 32);
        if (b >= 'a' && b <= 'z') b = (char)(b - 32);
        if (a == 'C' && b == 'Q') return true;
    }
    return false;
}

/* store one message slot into ts.cw_msg_w and write the config words immediately (so a
   sudden power loss does not lose the edit; the normal save at power off writes them too) */
static void lm_cwmsg_save_slot(uint8_t slot, const char* txt)
{
    if (slot >= CW_MSG_COUNT) return;
    uint8_t b[CW_MSG_LEN];
    memset(b, 0, sizeof(b));
    if (txt != NULL) {
        size_t l = strlen(txt);
        if (l > CW_MSG_LEN - 1) l = CW_MSG_LEN - 1;
        memcpy(b, txt, l);
    }
    const uint16_t base = (uint16_t)(slot * (CW_MSG_LEN / 2));
    for (uint16_t i = 0; i < CW_MSG_LEN / 2; i++) {
        uint16_t v = (uint16_t)(b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
        ts.cw_msg_w[base + i] = v;
        if (ts.configstore_in_use == CONFIGSTORE_IN_USE_FLASH || ts.configstore_in_use == CONFIGSTORE_IN_USE_I2C) {
            ConfigStorage_WriteVariable((uint16_t)(EEPROM_CWMSG_0 + base + i), v);
        }
    }
}

static void lm_cwmsg_read_slot(uint8_t slot, char* out, size_t n)
{
    if (n == 0) return;
    out[0] = 0;
    if (slot >= CW_MSG_COUNT) return;
    const uint16_t base = (uint16_t)(slot * (CW_MSG_LEN / 2));
    size_t o = 0;
    for (uint16_t i = 0; i < CW_MSG_LEN && o + 1 < n; i++) {
        char ch = (char)((ts.cw_msg_w[base + (i >> 1)] >> ((i & 1) * 8)) & 0xFFu);
        if (ch == 0) break;
        if ((unsigned char)ch < 0x20u || (unsigned char)ch > 0x7Eu) ch = ' ';
        out[o++] = ch;
    }
    out[o] = 0;
}

static void lm_cwmsg_stop(void)
{
    DigiModes_TxBufferReset();
    if (lmcw.tx_active && ts.txrx_mode == TRX_MODE_TX) {
        RadioManagement_Request_TxOff();
    }
    lmcw.tx_active = 0;
    lmcw.rep_left = 0;              /* v182: cancel the remaining repetitions */
    lmcw.rep_wait = 0;
}

/* send one CW text through the keyer path: put the characters into the keyer TX buffer and
   request TX (same path as UiAction_PlayKeyerBtnN of the classic F1-F4 macros; the CW keyer
   turns the buffer into CW). Returns 0 = TX started, 1 = empty text, 2 = straight keyer
   (no keyer buffer), 3 = TX disabled (practice mode). Shared by the CW MESSAGES page and the
   CW BEACON page. */
static uint8_t lm_cw_send_text(const char* txt)
{
    if (txt == NULL || txt[0] == 0) return 1;
    if (ts.cw_keyer_mode == CW_KEYER_MODE_STRAIGHT) return 2;
    if (RadioManagement_IsTxDisabled()) return 3;
    if (ts.dmod_mode != DEMOD_CW) {
        if (ts.txrx_mode == TRX_MODE_TX) RadioManagement_Request_TxOff();
        UiDriver_SetDemodMode(DEMOD_CW);        /* also resets the TX buffer and sets consumer CW */
    }
    DigiModes_TxBufferReset();
    DigiModes_Set_BufferConsumer(CW);
    for (const char* p = txt; *p != 0; p++) {
        DigiModes_TxBufferPutChar((uint8_t)*p, UI);
    }
    RadioManagement_Request_TxOn();
    return 0;
}

/* send one message of the CW MESSAGES page; v182: the slot's repeat count (1..10) arms the
   repetition state machine in lm_cwmsg_tick (the message is re-queued after each pass).
   v184: reps is passed explicitly by the caller: 1 for non-CQ messages, the count picked in
   the "CQ REPEAT" popup for CQ messages. */
static void lm_cwmsg_send(uint8_t slot, const char* txt, uint8_t reps)
{
    (void)slot;
    if (txt == NULL || txt[0] == 0) return;
    if (reps < 1u) reps = 1u;
    if (reps > CW_MSG_REP_MAX) reps = CW_MSG_REP_MAX;
    const uint8_t rc = lm_cw_send_text(txt);
    if (rc != 0) {
        snprintf(lmcw.status, sizeof(lmcw.status), "%s",
                 (rc == 2) ? "KEYER STRAIGHT" : ((rc == 3) ? "TX DISABLED" : ""));
        lmcw.tx_active = 0;
        lmcw.playing = 0xFF;
        lmcw.rep_left = 0;
        lmcw.rep_wait = 0;
        return;
    }
    lmcw.tx_active = 1;
    lmcw.rep_total = reps;
    lmcw.rep_left = (uint8_t)(reps - 1u);
    lmcw.rep_wait = 0;
    lmcw.status[0] = 0;
}

/* right side of the CW MESSAGES title bar (SENDING / SEND n/total / CW nWPM / error hint),
   padded to a fixed width so it can be updated in place over the title band without clearing
   it. v182: with repeats the sending state shows the repetition counter ("SEND 3/10") */
static void lm_cwmsg_draw_status(void)
{
    const lm_cols_t* C = lm_cols_main();
    char right[28];
    if (lmcw.status[0]) snprintf(right, sizeof(right), "%s", lmcw.status);
    else if (lmcw.tx_active) {
        if (lmcw.rep_total > 1u) {
            const unsigned cur = (unsigned)(lmcw.rep_total - lmcw.rep_left);
            snprintf(right, sizeof(right), "SEND %u/%u", cur, (unsigned)lmcw.rep_total);
        } else {
            snprintf(right, sizeof(right), "%s", "SENDING");
        }
    }
    else snprintf(right, sizeof(right), "CW %uWPM", (unsigned)(ts.cw_keyer_speed & 0xFF));
    char field[28];
    lm_pad_field(field, sizeof(field), right, 12);
    lm_text_r(314, 16, field, lmcw.status[0] ? C->orange : (lmcw.tx_active ? C->value : C->label),
              C->title, HH_F_SMALL);
}

/* frequency (the dial shown on the main screen, CW offset applied) in the free middle of the
   CW MESSAGES title band: 10 chars (8x12) at x=116, between the title (ends x=94) and the
   right-hand status field (12 chars from x=218) - redrawn only when it changes */
static void lm_cwmsg_draw_freq(void)
{
    const lm_cols_t* C = lm_cols_main();
    char fs[16];
    hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
    if (strcmp(fs, lmcw.freq_sig) == 0) return;
    snprintf(lmcw.freq_sig, sizeof(lmcw.freq_sig), "%s", fs);
    char field[16];
    lm_pad_field(field, sizeof(field), fs, 10);
    lm_text(116, 16, field, C->value, C->title, HH_F_SMALL);
}

static void lm_cwmsg_draw_header(void)
{
    const lm_cols_t* C = lm_cols_main();
    hh_begin();
    lm_fill(0, LM_CWMS_HDR_Y, LM_W, 18, C->title);
    lm_fill(0, LM_CWMS_HDR_Y, LM_W, 1, C->cardbrd);
    lm_fill(0, 31, LM_W, 1, C->rulbrd);
    lm_text(6, 16, "CW MESSAGES", C->btntxt, C->title, HH_F_SMALL);
    lm_cwmsg_draw_freq();
    lm_cwmsg_draw_status();
    hh_end();
}

/* one message row of the list. v181: modern card like the frequency chooser rows / MENU 2
   cells - rounded 312 x 25 card, amber number badge on the left, 8x12 message text clipped to
   34 chars (".."). States: normal = card fill / cardbrd border; selected (encoder / touch
   cursor) = track fill, amber outline, amber badge; sending = solid amber card with dark text
   and a dark number badge (the "lit pill" look); empty slot = dim "(empty)". Opaque redraw:
   used for the full page and for single-row updates (selection / sending changes). */
static void lm_cwmsg_draw_row(uint8_t i)
{
    if (i >= CW_MSG_COUNT) return;
    const lm_cols_t* C = lm_cols_main();
    const uint16_t y = (uint16_t)(LM_CWMS_ROW_Y0 + i * (LM_CWMS_ROW_H + LM_CWMS_ROW_GAP));
    char txt[CW_MSG_LEN + 2], fit[CW_MSG_LEN + 4];
    lm_cwmsg_read_slot(i, txt, sizeof(txt));
    lm_fsel_fit(fit, sizeof(fit), txt, LM_CWMS_TXT_CH);
    const bool is_send = lmcw.tx_active && lmcw.playing == i;
    const bool is_sel = (i == lmcw.sel);
    uint16_t fill, brd, tfg, nbg, nfg, nbrd;
    if (is_send) { fill = C->value; brd = C->value; tfg = C->bg; nbg = C->bg; nfg = C->value; nbrd = C->bg; }
    else if (is_sel) { fill = C->track; brd = C->value; tfg = C->text; nbg = C->value; nfg = C->bg; nbrd = C->value; }
    else { fill = C->card; brd = C->cardbrd; tfg = C->text; nbg = C->btn; nfg = C->label; nbrd = C->btnbrd; }
    lm_round_panel(LM_CWMS_CARD_X, y, LM_CWMS_CARD_W, LM_CWMS_ROW_H, LM_CWMS_CARD_R, brd, fill, C->bg);
    lm_round_panel(LM_CWMS_NUM_X, (uint16_t)(y + 4), LM_CWMS_NUM_W, LM_CWMS_NUM_H, 5, nbrd, nbg, fill);
    char num[4];
    snprintf(num, sizeof(num), "%u", (unsigned)(i + 1u));
    lm_text_c(LM_CWMS_NUM_X, (uint16_t)(y + 6), LM_CWMS_NUM_W, num, nfg, nbg, HH_F_SMALL);
    if (txt[0]) {
        /* v184: full width again (no badge) - up to 34 chars in the 8x12 font; longer messages
           (up to 39 chars, CW_MSG_LEN-1) are drawn in the 7 px tiny font so nothing is cut */
        if ((int)strlen(txt) <= LM_CWMS_TXT_CH) {
            lm_text(LM_CWMS_TXT_X, (uint16_t)(y + (LM_CWMS_ROW_H - 12) / 2), fit, tfg, fill, HH_F_SMALL);
        } else {
            char t39[CW_MSG_LEN + 4];
            lm_fsel_fit(t39, sizeof(t39), txt, CW_MSG_LEN - 1);
            lm_text(LM_CWMS_TXT_X, (uint16_t)(y + (LM_CWMS_ROW_H - 8) / 2), t39, tfg, fill, HH_F_TINY);
        }
    } else {
        lm_text(LM_CWMS_TXT_X, (uint16_t)(y + (LM_CWMS_ROW_H - 12) / 2), "(empty)",
                is_send ? C->bg : C->dimtxt, fill, HH_F_SMALL);
    }
}

/* one bottom button of the list (EDIT / STOP / BACK): rounded card buttons like the chooser /
   MENU 2 cards; STOP is lit solid amber while a message is being sent */
static void lm_cwmsg_draw_button(int i)
{
    const lm_cols_t* C = lm_cols_main();
    static const char* const bt[3] = { "EDIT", "STOP", "BACK" };
    if (i < 0 || i > 2) return;
    const uint16_t x = (uint16_t)(LM_CWMS_BTN_X0 + i * (LM_CWMS_BTN_W + 4));
    const bool lit = (i == 1) && lmcw.tx_active;
    lm_round_panel(x, LM_CWMS_BTN_Y, LM_CWMS_BTN_W, LM_CWMS_BTN_H, 6,
                   lit ? C->value : C->btnbrd, lit ? C->value : C->btn, C->bg);
    lm_text_c(x, (uint16_t)(LM_CWMS_BTN_Y + (LM_CWMS_BTN_H - 12) / 2), LM_CWMS_BTN_W, bt[i],
              lit ? C->bg : C->btntxt, lit ? C->value : C->btn, HH_F_SMALL);
}

/* move the encoder selection one row (dir +-1, wrap): redraws only the rows that changed */
static void lm_cwmsg_cursor_move(int dir)
{
    if (dir == 0) return;
    const uint8_t prev = lmcw.sel;
    int ns = (int)prev + ((dir > 0) ? 1 : -1);
    if (ns < 0) ns = CW_MSG_COUNT - 1;
    if (ns >= CW_MSG_COUNT) ns = 0;
    lmcw.sel = (uint8_t)ns;
    if (lmcw.sel != prev) {
        lm_cwmsg_draw_row(prev);
        lm_cwmsg_draw_row(lmcw.sel);
    }
}

/* full redraw of the CW MESSAGES list page */
static void lm_cwmsg_draw_list(void)
{
    const lm_cols_t* C = lm_cols_main();
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, C->bg);
    hh_end();
    lm_draw_top(true);
    lm_cwmsg_draw_header();
    for (uint8_t i = 0; i < CW_MSG_COUNT; i++) lm_cwmsg_draw_row(i);
    for (int i = 0; i < 3; i++) lm_cwmsg_draw_button(i);
}

/* ------------------------------------------------------------- CQ REPEAT popup (v184)

   Operator: "fa popup dar doar la mesajele cq cq pota cq sota... la cele ce nu contin cq sa
   nu fie asa". Tapping a CQ message (text containing "CQ", case-insensitive) opens this card
   over the list instead of transmitting: title "CQ REPEAT", 5 x 2 cells "1x".."10x" (the
   last used count for that slot is outlined amber) and a CANCEL button. Tapping a count
   remembers it for the slot (ts.cw_msg_rep, EEPROM 921..926), closes the card and sends the
   message that many times. CANCEL / tap outside the card / encoder button closes it without
   sending. Non-CQ messages never open the popup - they are sent immediately, once. */
static void lm_rep_popup_geom(uint16_t* cx, uint16_t* cy)
{
    *cx = (uint16_t)((LM_W - LM_REP_W) / 2);
    *cy = 56;                                   /* centred in the list area (32..200) */
}

static void lm_rep_cell_rect(uint8_t i, uint16_t* x, uint16_t* y)
{
    uint16_t cx, cy;
    lm_rep_popup_geom(&cx, &cy);
    const uint8_t r = (uint8_t)(i / LM_REP_COLS), c = (uint8_t)(i % LM_REP_COLS);
    *x = (uint16_t)(cx + LM_REP_PAD + c * (LM_REP_CW + LM_REP_GAP));
    *y = (uint16_t)(cy + LM_REP_TH + 5 + r * (LM_REP_CH + LM_REP_RGAP));
}

static void lm_rep_cancel_rect(uint16_t* x, uint16_t* y)
{
    uint16_t cx, cy;
    lm_rep_popup_geom(&cx, &cy);
    *x = (uint16_t)(cx + (LM_REP_W - LM_REP_BTN_W) / 2);
    *y = (uint16_t)(cy + LM_REP_TH + 5 + LM_REP_ROWS * LM_REP_CH + (LM_REP_ROWS - 1) * LM_REP_RGAP + 5);
}

static void lm_cwmsg_draw_rep_popup(void)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t cx, cy;
    lm_rep_popup_geom(&cx, &cy);
    hh_begin();
    lm_round_panel(cx, cy, LM_REP_W, LM_REP_H, 7, C->cardbrd, C->card, C->bg);
    lm_fill((uint16_t)(cx + 4), (uint16_t)(cy + 3), (uint16_t)(LM_REP_W - 8), LM_REP_TH, C->title);
    lm_text_c(cx, (uint16_t)(cy + 4), LM_REP_W, "CQ REPEAT", C->value, C->title, HH_F_SMALL);
    hh_end();
    const uint8_t cur = lm_cwmsg_rep_get(lmcw.rep_slot);
    for (uint8_t i = 0; i < LM_REP_N; i++) {
        uint16_t bx, by;
        lm_rep_cell_rect(i, &bx, &by);
        char lab[6];
        snprintf(lab, sizeof(lab), "%ux", (unsigned)(i + 1u));
        const bool sel = ((uint8_t)(i + 1u) == cur);        /* last used count for this slot */
        lm_round_panel(bx, by, LM_REP_CW, LM_REP_CH, 4,
                       sel ? C->value : C->btnbrd, sel ? C->track : C->btn, C->card);
        lm_text_c(bx, (uint16_t)(by + (LM_REP_CH - 12) / 2), LM_REP_CW, lab,
                  sel ? C->value : C->text, sel ? C->track : C->btn, HH_F_SMALL);
    }
    {
        uint16_t bx, by;
        lm_rep_cancel_rect(&bx, &by);
        lm_round_panel(bx, by, LM_REP_BTN_W, LM_REP_BTN_H, 6, C->btnbrd, C->btn, C->card);
        lm_text_c(bx, (uint16_t)(by + (LM_REP_BTN_H - 12) / 2), LM_REP_BTN_W, "CANCEL", C->btntxt, C->btn, HH_F_SMALL);
    }
}

static void lm_cwmsg_rep_open(uint8_t slot)
{
    char txt[CW_MSG_LEN + 2];
    lm_cwmsg_read_slot(slot, txt, sizeof(txt));
    if (txt[0] == 0) return;
    lmcw.rep_popup = 1;
    lmcw.rep_slot = slot;
    lm_cwmsg_draw_rep_popup();
}

/* close the popup without sending: the list under it is repainted fresh */
static void lm_cwmsg_rep_cancel(void)
{
    lmcw.rep_popup = 0;
    lm_cwmsg_draw_list();
}

/* a count was chosen: remember it for the slot, close the card, transmit the message that
   many times (the list is redrawn first so the card disappears cleanly) */
static void lm_cwmsg_rep_choose(uint8_t reps)
{
    const uint8_t slot = lmcw.rep_slot;
    lmcw.rep_popup = 0;
    lm_cwmsg_rep_set(slot, reps);
    lmcw.sel = slot;
    char txt[CW_MSG_LEN + 2];
    lm_cwmsg_read_slot(slot, txt, sizeof(txt));
    lm_cwmsg_draw_list();
    if (txt[0] == 0) return;
    lm_cwmsg_send(slot, txt, reps);
    lmcw.playing = lmcw.tx_active ? slot : 0xFF;
    lm_cwmsg_draw_status();
    lm_cwmsg_draw_row(slot);
    lm_cwmsg_draw_button(1);
}

/* touch while the CQ REPEAT popup is open: a count cell = choose, CANCEL or a tap outside the
   card = close without sending, the rest of the card = swallowed */
static void lm_cwmsg_rep_touch(int px, int py)
{
    uint16_t cx, cy;
    lm_rep_popup_geom(&cx, &cy);
    if (px < (int)cx || px >= (int)(cx + LM_REP_W) || py < (int)cy || py >= (int)(cy + LM_REP_H)) {
        lm_cwmsg_rep_cancel();
        return;
    }
    for (uint8_t i = 0; i < LM_REP_N; i++) {
        uint16_t bx, by;
        lm_rep_cell_rect(i, &bx, &by);
        if (px >= (int)bx && px < (int)(bx + LM_REP_CW) && py >= (int)by && py < (int)(by + LM_REP_CH)) {
            lm_cwmsg_rep_choose((uint8_t)(i + 1u));
            return;
        }
    }
    {
        uint16_t bx, by;
        lm_rep_cancel_rect(&bx, &by);
        if (px >= (int)bx && px < (int)(bx + LM_REP_BTN_W) && py >= (int)by && py < (int)(by + LM_REP_BTN_H)) {
            lm_cwmsg_rep_cancel();
            return;
        }
    }
}

/* ------------------------------------------------------------- CW message editor */
static void lm_cwmsg_edit_field(void)
{
    const lm_cols_t* C = lm_cols_main();
    lm_round_panel(6, LM_CWMS_EDIT_FY, 308, LM_CWMS_EDIT_FH, 6, C->value, C->card, C->bg);
    char show[CW_MSG_LEN + 4];
    snprintf(show, sizeof(show), "%s_", lmcw.edit);
    const size_t maxch = 40;
    const char* p = show;
    if (strlen(show) > maxch) p = show + (strlen(show) - maxch);
    char field[48];
    lm_pad_field(field, sizeof(field), p, (int)maxch);
    lm_text(12, (uint16_t)(LM_CWMS_EDIT_FY + 9), field, C->text, C->card, HH_F_TINY);
    /* spaces are made visible: a short amber underline in the character cell (so the operator
       can see that SPACE was entered, e.g. "CQ_DE_N0CALL" shows gaps that are real spaces) */
    {
        const int adv = (int)lm_adv(HH_F_TINY);
        const int nch = (int)strlen(p);
        for (int i = 0; i < nch && i < (int)maxch; i++) {
            if (p[i] == ' ') {
                const uint16_t sx = (uint16_t)(12 + i * adv + 1);
                hh_begin();
                lm_fill(sx, (uint16_t)(LM_CWMS_EDIT_FY + LM_CWMS_EDIT_FH - 4), (uint16_t)(adv - 2), 1, C->value);
                hh_end();
            }
        }
    }
}

static void lm_cwmsg_edit_hint(void)
{
    const lm_cols_t* C = lm_cols_main();
    char field[52];
    lm_pad_field(field, sizeof(field),
                 lmcw.status[0] ? lmcw.status : "Type message, SPACE = space, SAVE = store", 44);
    lm_text(6, 61, field, lmcw.status[0] ? C->orange : C->label, C->bg, HH_F_TINY);
}

/* v181: keyboard key - MENU 2 cell look: rounded 4 px key filled with the button colour,
   SAVE green (kind 1), CANCEL in the card colour (kind 2) */
static void lm_cwmsg_key(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const char* label, uint8_t kind)
{
    const lm_cols_t* C = lm_cols_main();
    uint16_t fill = C->btn, brd = C->btnbrd, txt = C->btntxt;
    if (kind == 1) { fill = C->ok; brd = C->green; txt = C->text; }
    else if (kind == 2) { fill = C->card; brd = C->cardbrd; txt = C->text; }
    lm_round_panel(x, y, w, h, 4, brd, fill, C->bg);
    lm_text_c(x, (uint16_t)(y + ((int)h - 12) / 2), w, label, txt, fill, HH_F_SMALL);
}

static void lm_cwmsg_edit_draw(void)
{
    const lm_cols_t* C = lm_cols_main();
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, C->bg);
    hh_end();
    lm_draw_top(true);
    hh_begin();
    lm_fill(0, LM_CWMS_HDR_Y, LM_W, 18, C->title);
    lm_fill(0, LM_CWMS_HDR_Y, LM_W, 1, C->cardbrd);
    lm_fill(0, 31, LM_W, 1, C->rulbrd);
    {
        char t[28];
        snprintf(t, sizeof(t), "EDIT MESSAGE %u", (unsigned)(lmcw.edit_slot + 1u));
        lm_text(6, 16, t, C->btntxt, C->title, HH_F_SMALL);
    }
    lm_text_r(314, 16, "CW", C->value, C->title, HH_F_SMALL);
    hh_end();
    lm_cwmsg_edit_field();
    lm_cwmsg_edit_hint();
    for (uint8_t r = 0; r < 4; r++) {
        for (uint8_t c = 0; c < 10; c++) {
            const uint16_t x = (uint16_t)(LM_CWKB_X0 + c * LM_CWKB_XS);
            const uint16_t y = (uint16_t)(LM_CWKB_Y0 + r * LM_CWKB_YS);
            if (r == 3 && (c == 7 || c == 8)) continue;         /* wide SPACE key */
            char label[2] = { 0, 0 };
            if (r < 3) label[0] = lm_kb_rows[r][c];
            else if (c < 7) label[0] = "ZXCVBNM"[c];
            else label[0] = '.';
            lm_cwmsg_key(x, y, LM_CWKB_W, LM_CWKB_H, label, 0);
        }
    }
    lm_cwmsg_key((uint16_t)(LM_CWKB_X0 + 7 * LM_CWKB_XS), (uint16_t)(LM_CWKB_Y0 + 3 * LM_CWKB_YS),
                 (uint16_t)(LM_CWKB_XS + LM_CWKB_W), LM_CWKB_H, "SPACE", 0);
    for (uint8_t c = 0; c < LM_CWKB_P_N; c++) {             /* punctuation row: ? , - @ ' " : = */
        char label[2] = { lm_cwmsg_punct[c], 0 };
        lm_cwmsg_key((uint16_t)(LM_CWKB_X0 + c * LM_CWKB_P_XS), (uint16_t)(LM_CWKB_Y0 + LM_CWKB_P_ROW * LM_CWKB_YS),
                     LM_CWKB_P_W, LM_CWKB_H, label, 0);
    }
    {
        static const char* const bl[4] = { "DEL", "CLR", "CANCEL", "SAVE" };
        for (int i = 0; i < 4; i++) {
            const uint16_t x = (uint16_t)(LM_CWMS_BOT_X0 + i * (LM_CWMS_BOT_W + LM_CWMS_BOT_GAP));
            lm_cwmsg_key(x, LM_CWMS_BOT_Y, LM_CWMS_BOT_W, LM_CWMS_BOT_H, bl[i], (i == 3) ? 1 : ((i == 2) ? 2 : 0));
        }
    }
}

/* repaint ONLY the keypad key that carried the tap highlight (normal state): the generic
   lm_tap_restore() fell back to lm_cwmsg_edit_draw() = full screen clear + redraw 30 ms
   after every tap, which made the whole screen flicker on every typed character */
static void lm_cwmsg_edit_key_restore(void)
{
    const int px = (int)lm_tap.x, py = (int)lm_tap.y;
    if (py < LM_CWKB_Y0 || py >= LM_CWKB_Y0 + LM_CWKB_ROWS * LM_CWKB_YS) return;
    if (px < LM_CWKB_X0) return;
    const int row = (py - LM_CWKB_Y0) / LM_CWKB_YS;
    if (row == LM_CWKB_P_ROW) {                                                     /* punctuation row */
        const int pcol = (px - LM_CWKB_X0) / LM_CWKB_P_XS;
        if (pcol < 0 || pcol >= LM_CWKB_P_N) return;
        char plabel[2] = { lm_cwmsg_punct[pcol], 0 };
        lm_cwmsg_key((uint16_t)(LM_CWKB_X0 + pcol * LM_CWKB_P_XS), (uint16_t)(LM_CWKB_Y0 + LM_CWKB_P_ROW * LM_CWKB_YS),
                     LM_CWKB_P_W, LM_CWKB_H, plabel, 0);
        return;
    }
    const int col = (px - LM_CWKB_X0) / LM_CWKB_XS;
    if (col < 0 || col >= 10) return;
    if (row == 3 && (col == 7 || col == 8)) {                                       /* wide SPACE */
        lm_cwmsg_key((uint16_t)(LM_CWKB_X0 + 7 * LM_CWKB_XS), (uint16_t)(LM_CWKB_Y0 + 3 * LM_CWKB_YS),
                     (uint16_t)(LM_CWKB_XS + LM_CWKB_W), LM_CWKB_H, "SPACE", 0);
        return;
    }
    char label[2] = { 0, 0 };
    if (row < 3) label[0] = lm_kb_rows[row][col];
    else if (col < 7) label[0] = "ZXCVBNM"[col];
    else label[0] = '.';
    lm_cwmsg_key((uint16_t)(LM_CWKB_X0 + col * LM_CWKB_XS), (uint16_t)(LM_CWKB_Y0 + row * LM_CWKB_YS),
                 LM_CWKB_W, LM_CWKB_H, label, 0);
}

/* repaint ONLY one bottom button (DEL / CLR / CANCEL / SAVE) of the editor */
static void lm_cwmsg_edit_bot_restore(void)
{
    const int idx = ((int)lm_tap.x - LM_CWMS_BOT_X0) / (LM_CWMS_BOT_W + LM_CWMS_BOT_GAP);
    if (idx < 0 || idx > 3) return;
    static const char* const bl[4] = { "DEL", "CLR", "CANCEL", "SAVE" };
    lm_cwmsg_key((uint16_t)(LM_CWMS_BOT_X0 + idx * (LM_CWMS_BOT_W + LM_CWMS_BOT_GAP)), LM_CWMS_BOT_Y,
                 LM_CWMS_BOT_W, LM_CWMS_BOT_H, bl[idx], (idx == 3) ? 1 : ((idx == 2) ? 2 : 0));
}

static void lm_cwmsg_edit_open(uint8_t slot)
{
    if (slot >= CW_MSG_COUNT) slot = 0;
    lm_tap.active = 0;              /* drop any pending tap highlight restore of the list */
    lm_cwmsg_read_slot(slot, lmcw.edit, sizeof(lmcw.edit));
    lmcw.edit_slot = slot;
    lmcw.editing = 1;
    lmcw.status[0] = 0;
    lm_cwmsg_edit_draw();
}

static void lm_cwmsg_edit_append(char ch)
{
    size_t l = strlen(lmcw.edit);
    if (l < CW_MSG_LEN - 1) {
        lmcw.edit[l] = ch;
        lmcw.edit[l + 1] = 0;
        lmcw.status[0] = 0;
    }
    lm_cwmsg_edit_field();
    lm_cwmsg_edit_hint();
}

static void lm_cwmsg_edit_touch(int px, int py)
{
    if (py >= LM_CWKB_Y0 && py < LM_CWKB_Y0 + LM_CWKB_ROWS * LM_CWKB_YS) {
        if (px < LM_CWKB_X0) return;
        const int row = (py - LM_CWKB_Y0) / LM_CWKB_YS;
        const int ry = (py - LM_CWKB_Y0) % LM_CWKB_YS;
        if (row == LM_CWKB_P_ROW) {                                                     /* punctuation row */
            const int pcol = (px - LM_CWKB_X0) / LM_CWKB_P_XS;
            const int prx = (px - LM_CWKB_X0) % LM_CWKB_P_XS;
            if (pcol < 0 || pcol >= LM_CWKB_P_N || prx >= LM_CWKB_P_W || ry >= LM_CWKB_H) return;
            char ch = lm_cwmsg_punct[pcol];
            char plab[2] = { ch, 0 };
            lm_cwmsg_edit_append(ch);
            lm_tap_flash((uint16_t)(LM_CWKB_X0 + pcol * LM_CWKB_P_XS), (uint16_t)(LM_CWKB_Y0 + LM_CWKB_P_ROW * LM_CWKB_YS),
                         LM_CWKB_P_W, LM_CWKB_H, plab, HH_F_SMALL);
            return;
        }
        const int col = (px - LM_CWKB_X0) / LM_CWKB_XS;
        const int rx = (px - LM_CWKB_X0) % LM_CWKB_XS;
        if (col < 0 || col >= 10 || rx >= LM_CWKB_W || ry >= LM_CWKB_H) return;
        if (row == 3 && (col == 7 || col == 8)) {                                       /* wide SPACE */
            lm_cwmsg_edit_append(' ');
            lm_tap_flash((uint16_t)(LM_CWKB_X0 + 7 * LM_CWKB_XS), (uint16_t)(LM_CWKB_Y0 + 3 * LM_CWKB_YS),
                         (uint16_t)(LM_CWKB_XS + LM_CWKB_W), LM_CWKB_H, "SPACE", HH_F_SMALL);
            return;
        }
        if (row == 3 && col == 9) {
            lm_cwmsg_edit_append('.');
            lm_tap_flash((uint16_t)(LM_CWKB_X0 + col * LM_CWKB_XS), (uint16_t)(LM_CWKB_Y0 + row * LM_CWKB_YS),
                         LM_CWKB_W, LM_CWKB_H, ".", HH_F_SMALL);
            return;
        }
        char ch = 0;
        if (row < 3) ch = lm_kb_rows[row][col];
        else ch = "ZXCVBNM"[col];
        if (ch != 0) {
            char lab[2] = { ch, 0 };
            lm_cwmsg_edit_append(ch);
            lm_tap_flash((uint16_t)(LM_CWKB_X0 + col * LM_CWKB_XS), (uint16_t)(LM_CWKB_Y0 + row * LM_CWKB_YS),
                         LM_CWKB_W, LM_CWKB_H, lab, HH_F_SMALL);
        }
        return;
    }
    if (py >= LM_CWMS_BOT_Y && py < LM_CWMS_BOT_Y + LM_CWMS_BOT_H) {
        const int idx = (px - LM_CWMS_BOT_X0) / (LM_CWMS_BOT_W + LM_CWMS_BOT_GAP);
        const int rx = (px - LM_CWMS_BOT_X0) % (LM_CWMS_BOT_W + LM_CWMS_BOT_GAP);
        if (idx < 0 || idx > 3 || rx >= LM_CWMS_BOT_W) return;
        {
            static const char* const bl[4] = { "DEL", "CLR", "CANCEL", "SAVE" };
            lm_tap_flash((uint16_t)(LM_CWMS_BOT_X0 + idx * (LM_CWMS_BOT_W + LM_CWMS_BOT_GAP)), LM_CWMS_BOT_Y,
                         LM_CWMS_BOT_W, LM_CWMS_BOT_H, bl[idx], HH_F_SMALL);
        }
        if (idx == 0) {                                 /* DEL */
            size_t l = strlen(lmcw.edit);
            if (l > 0) lmcw.edit[l - 1] = 0;
            lmcw.status[0] = 0;
            lm_cwmsg_edit_field();
            lm_cwmsg_edit_hint();
        } else if (idx == 1) {                          /* CLR */
            lmcw.edit[0] = 0;
            lmcw.status[0] = 0;
            lm_cwmsg_edit_field();
            lm_cwmsg_edit_hint();
        } else if (idx == 2) {                          /* CANCEL */
            lm_tap.active = 0;                          /* view change: no key restore on the list */
            lmcw.editing = 0;
            lmcw.status[0] = 0;
            lm_cwmsg_draw_list();
        } else {                                        /* SAVE */
            lm_cwmsg_save_slot(lmcw.edit_slot, lmcw.edit);
            lm_tap.active = 0;
            lmcw.editing = 0;
            lmcw.status[0] = 0;
            lm_cwmsg_draw_list();
        }
    }
}

static void lm_cwmsg_touch(int px, int py, bool long_press)
{
    if (lmcw.editing) {
        lm_cwmsg_edit_touch(px, py);
        return;
    }
    if (lmcw.rep_popup) {
        lm_cwmsg_rep_touch(px, py);     /* v184: CQ REPEAT popup owns the touch */
        return;
    }
    if (py >= LM_CWMS_ROW_Y0 && py < LM_CWMS_ROW_Y0 + CW_MSG_COUNT * (LM_CWMS_ROW_H + LM_CWMS_ROW_GAP)) {
        const int row = (py - LM_CWMS_ROW_Y0) / (LM_CWMS_ROW_H + LM_CWMS_ROW_GAP);
        const int iny = (py - LM_CWMS_ROW_Y0) % (LM_CWMS_ROW_H + LM_CWMS_ROW_GAP);
        if (row >= 0 && row < CW_MSG_COUNT && iny < LM_CWMS_ROW_H) {
            char txt[CW_MSG_LEN + 2];
            lm_cwmsg_read_slot((uint8_t)row, txt, sizeof(txt));
            const uint8_t prev_sel = lmcw.sel;
            const uint8_t prev_play = lmcw.playing;
            lmcw.sel = (uint8_t)row;
            if (long_press || txt[0] == 0) {
                lm_cwmsg_edit_open((uint8_t)row);
            } else if (lm_cwmsg_is_cq(txt)) {
                /* v184: CQ message -> ask how many repetitions first (CQ REPEAT popup) */
                lm_cwmsg_rep_open((uint8_t)row);
            } else {
                /* non-CQ message: send at once, a single time */
                lm_cwmsg_send((uint8_t)row, txt, 1);
                lmcw.playing = lmcw.tx_active ? (uint8_t)row : 0xFF;
                /* update only what changed (selection frame, sending row, header status, STOP
                   button) - no full-page clear + redraw = no flicker */
                lm_cwmsg_draw_status();
                lm_cwmsg_draw_row(prev_sel);
                if (prev_play < CW_MSG_COUNT && prev_play != prev_sel && prev_play != row) lm_cwmsg_draw_row(prev_play);
                lm_cwmsg_draw_row((uint8_t)row);
                lm_cwmsg_draw_button(1);
            }
            return;
        }
    }
    if (py >= LM_CWMS_BTN_Y && py < LM_CWMS_BTN_Y + LM_CWMS_BTN_H) {
        const int idx = (px - LM_CWMS_BTN_X0) / (LM_CWMS_BTN_W + 4);
        const int rx = (px - LM_CWMS_BTN_X0) % (LM_CWMS_BTN_W + 4);
        if (idx < 0 || idx > 2 || rx >= LM_CWMS_BTN_W) return;
        if (idx == 0) {
            lm_cwmsg_edit_open(lmcw.sel);
        } else if (idx == 1) {
            const uint8_t pl = lmcw.playing;
            lm_cwmsg_stop();
            lmcw.playing = 0xFF;
            lmcw.status[0] = 0;
            lm_cwmsg_draw_status();
            if (pl < CW_MSG_COUNT) lm_cwmsg_draw_row(pl);
            lm_cwmsg_draw_button(1);
            lm_tap_flash((uint16_t)(LM_CWMS_BTN_X0 + (LM_CWMS_BTN_W + 4)), LM_CWMS_BTN_Y,
                         LM_CWMS_BTN_W, LM_CWMS_BTN_H, "STOP", HH_F_SMALL);
        } else {
            lm_cwmsg_close();
        }
    }
}

/* encoder press on the CW MESSAGES list: short press sends the selected message (contest use),
   long press is BACK. An empty slot opens the editor instead (same as tapping an empty row).
   v184: while the CQ REPEAT popup is open any encoder press closes it (cancel); CQ messages
   open the popup instead of sending directly, non-CQ messages are sent once immediately. */
static void lm_cwmsg_encoder_press(bool long_press)
{
    if (lmcw.rep_popup) {
        lm_cwmsg_rep_cancel();
        return;
    }
    if (long_press) {
        lm_cwmsg_close();
        return;
    }
    const uint8_t row = lmcw.sel;
    char txt[CW_MSG_LEN + 2];
    lm_cwmsg_read_slot(row, txt, sizeof(txt));
    const uint8_t prev_play = lmcw.playing;
    if (txt[0] == 0) {
        lm_cwmsg_edit_open(row);
        return;
    }
    if (lm_cwmsg_is_cq(txt)) {
        lm_cwmsg_rep_open(row);
        return;
    }
    lm_cwmsg_send(row, txt, 1);
    lmcw.playing = lmcw.tx_active ? row : 0xFF;
    lm_cwmsg_draw_status();
    lm_cwmsg_draw_row(row);
    if (prev_play < CW_MSG_COUNT && prev_play != row) lm_cwmsg_draw_row(prev_play);
    lm_cwmsg_draw_button(1);
}

static void lm_cwmsg_tick(void)
{
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lmcw.last_tick) < 10U) return;
    lmcw.last_tick = now;
    lm_draw_top(false);             /* keep the top bar clock (HH:MM:SS) running on both views */
    if (lmcw.editing) return;
    lm_cwmsg_draw_freq();           /* the VFO encoder keeps tuning the radio: follow it */
    if (lmcw.tx_active && ts.txrx_mode != TRX_MODE_TX && !DigiModes_TxBufferHasData()) {
        /* the keyer has sent the whole message and the radio is back in RX.
           v182: when the slot repeats (rep_left > 0) wait LM_CWMS_REP_GAP in RX, then queue
           the same message again (status "SEND n/total" keeps running, row stays amber);
           when no repetitions are left update the sending row, the header status and the
           STOP button (no full-page flicker). */
        bool done = (lmcw.rep_left == 0);
        if (!done) {
            if (!lmcw.rep_wait) {
                lmcw.rep_wait = 1;
                lmcw.rep_gap_tick = ts.sysclock;
            } else if ((uint32_t)(ts.sysclock - lmcw.rep_gap_tick) >= LM_CWMS_REP_GAP) {
                char txt[CW_MSG_LEN + 2];
                lm_cwmsg_read_slot(lmcw.playing, txt, sizeof(txt));
                const uint8_t rc = lm_cw_send_text(txt);
                lmcw.rep_wait = 0;
                if (rc == 0) {
                    lmcw.rep_left--;                    /* next repetition on the air */
                    lm_cwmsg_draw_status();             /* SEND n/total counter */
                } else {
                    lmcw.rep_left = 0;
                    snprintf(lmcw.status, sizeof(lmcw.status), "%s",
                             (rc == 2) ? "KEYER STRAIGHT" : ((rc == 3) ? "TX DISABLED" : ""));
                    done = true;
                }
            }
        }
        if (done) {
            const uint8_t pl = lmcw.playing;
            lmcw.tx_active = 0;
            lmcw.playing = 0xFF;
            lmcw.rep_wait = 0;
            lmcw.rep_total = 0;
            if (lmcw.rep_popup) {
                /* v184: the CQ REPEAT card is open over the rows: repaint the list and the card
                   so the finished transmission does not draw over the popup */
                lm_cwmsg_draw_list();
                lm_cwmsg_draw_rep_popup();
            } else {
                lm_cwmsg_draw_status();
                if (pl < CW_MSG_COUNT) lm_cwmsg_draw_row(pl);
                lm_cwmsg_draw_button(1);
            }
        }
    }
}

static void lm_cwmsg_open(void)
{
    lm.screen = LM_SCREEN_CWMSG;
    lmcw.last_tick = ts.sysclock;
    lmcw.editing = 0;
    lmcw.tx_active = 0;
    lmcw.playing = 0xFF;
    lmcw.rep_total = 0;
    lmcw.rep_left = 0;
    lmcw.rep_wait = 0;
    lmcw.rep_popup = 0;
    lmcw.status[0] = 0;
    lmcw.sel = 0;
    lmcw.freq_sig[0] = 0;
    lm_cwmsg_draw_list();
}

static void lm_cwmsg_close(void)
{
    if (lmcw.tx_active) lm_cwmsg_stop();
    lmcw.editing = 0;
    lmcw.playing = 0xFF;
    lmcw.rep_total = 0;
    lmcw.rep_left = 0;
    lmcw.rep_wait = 0;
    lmcw.rep_popup = 0;
    lmcw.status[0] = 0;
    lm_menu_close();                /* BACK returns straight to the main screen */
}

/* =====================================================================================
 **   BROADCAST (SWL) page (LM_SCREEN_BCAST): listening to normal AM radio broadcasts on
 **   the medium wave (MW 875..1710 kHz - the synthesizer starts at about 0.875 MHz) and
 **   the short wave broadcast bands 90m .. 11m. Tapping a band tunes to the last frequency
 **   used in that band (or the band centre), switches to AM (or SAM sync) with a wide
 **   AM/SAM filter (default 5.0 kHz, cycled by FIL: 4.6 / 5.0 / 6.0 / 7.5 kHz), AGC slow or
 **   medium (AGC-S / AGC-M) and a 5 kHz tuning step (9 kHz on MW). While this page is open
 **   the transmitter is disabled ("RX ONLY", TX_DISABLE_USER) so PTT / CW keys cannot emit
 **   on broadcast bands; the bit is cleared again when leaving the page. Opened from the
 **   "BROADCAST" tile in the tile menu.
 ** ===================================================================================== */
#define LM_BC_N             14
typedef struct {
    const char* name;        /* short band label ("MW", "49m", ...) */
    const char* range;       /* range shown under the label (MHz, 9 chars) */
    uint32_t    low;         /* band limits in Hz */
    uint32_t    high;
    uint32_t    center;      /* default frequency when the band is tapped first */
    uint32_t    step;        /* tuning step in Hz */
} lm_bc_band_t;

static const lm_bc_band_t lm_bc_bands[LM_BC_N] = {
    { "MW",  "0.88-1.71",  880000u, 1710000u,  999000u, T_STEP_9KHZ },
    { "90m", "3.20-3.40", 3200000u, 3400000u, 3300000u, T_STEP_5KHZ },
    { "75m", "3.90-4.00", 3900000u, 4000000u, 3950000u, T_STEP_5KHZ },
    { "60m", "4.75-5.06", 4750000u, 5060000u, 4900000u, T_STEP_5KHZ },
    { "49m", "5.90-6.20", 5900000u, 6200000u, 6050000u, T_STEP_5KHZ },
    { "41m", "7.20-7.45", 7200000u, 7450000u, 7325000u, T_STEP_5KHZ },
    { "31m", "9.40-9.90", 9400000u, 9900000u, 9650000u, T_STEP_5KHZ },
    { "25m", "11.6-12.1", 11600000u, 12100000u, 11850000u, T_STEP_5KHZ },
    { "22m", "13.6-13.9", 13600000u, 13900000u, 13720000u, T_STEP_5KHZ },
    { "19m", "15.1-15.8", 15100000u, 15800000u, 15450000u, T_STEP_5KHZ },
    { "16m", "17.5-17.9", 17500000u, 17900000u, 17690000u, T_STEP_5KHZ },
    { "15m", "18.9-19.0", 18900000u, 19000000u, 18960000u, T_STEP_5KHZ },
    { "13m", "21.4-21.9", 21400000u, 21900000u, 21650000u, T_STEP_5KHZ },
    { "11m", "25.7-26.1", 25670000u, 26100000u, 25885000u, T_STEP_5KHZ },
};

/* filter presets selectable with the FIL button (AM/SAM paths exist for all four) */
static const uint16_t lm_bc_filts[4] = { AUDIO_4P6KHZ, AUDIO_5P0KHZ, AUDIO_6P0KHZ, AUDIO_7P5KHZ };
static const char* const lm_bc_filt_names[4] = { "4.6k", "5.0k", "6.0k", "7.5k" };

static struct {
    uint8_t  inited;
    uint8_t  sel;               /* band under the current VFO frequency (0xFF = none) */
    uint8_t  sam;               /* 0 = AM, 1 = SAM sync */
    uint8_t  filt_idx;          /* index in lm_bc_filts */
    uint8_t  agc_slow;          /* 1 = AGC-S, 0 = AGC-M */
    uint8_t  txdis_owned;       /* we set TX_DISABLE_USER: clear it when leaving the page */
    uint8_t  cursor_idx;        /* encoder cursor band (amber border, like the tile menu cursor) */
    uint8_t  cursor_on;         /* encoder cursor visible */
    uint8_t  exit_pending;      /* the VFO was moved to a HAM frequency: leave the page next tick */
    /* HAM state saved on entering the BROADCAST page and restored on leaving it: the broadcast
       bands are an independent allocation and never overwrite the HAM VFO / mode */
    uint8_t  saved_valid;
    uint8_t  saved_dmod;
    uint8_t  saved_agc_mode;
    uint8_t  saved_band_mode;
    uint8_t  saved_vfo;
    uint8_t  saved_aux;
    uint8_t  saved_am_filt;
    uint8_t  listen_active;     /* main screen listens on a broadcast tuning (aux): saved_* holds the
                                   HAM station put back by the STOP LISTEN pill */
    uint32_t saved_freq;
    uint32_t saved_step;
    uint32_t last_freq[LM_BC_N];
    uint32_t last_tick;
    char     hdr_sig[24];       /* parts of the page drawn incrementally (no full page redraw) */
    char     ctl_sig[64];
    int16_t  grid_cur;
    uint8_t  grid_cursor_on;
    uint8_t  grid_cursor_idx;
} lbc;

static int lm_bc_band_of(uint32_t f)
{
    for (int i = 0; i < LM_BC_N; i++) {
        if (f >= lm_bc_bands[i].low && f <= lm_bc_bands[i].high) return i;
    }
    return -1;
}

/* Confine the tuning to the allocated broadcast band - ONLY while the BROADCAST page is open.
   The broadcast bands are a separate allocation: outside this page the HAM VFO is never
   clamped or pulled into a broadcast band. Called from the main loop right before a changed
   df.tune_new is applied to the LO and from the page tick. A frequency change far outside the
   selected broadcast band while the page is open is a HAM band change (band keys): the page
   then exits at the next tick keeping that HAM frequency. */
void UiModern_ClampBroadcastFreq(void)
{
    if (ts.txrx_mode == TRX_MODE_TX) return;
    if (!lm.active || lm.screen != LM_SCREEN_BCAST) return;
    const int cur = lm_bc_band_of(df.tune_new);
    if (cur >= 0) {
        lbc.sel = (uint8_t)cur;
        return;
    }
    if (lbc.sel >= LM_BC_N) return;             /* no broadcast band chosen yet: leave the VFO alone */
    const lm_bc_band_t* b = &lm_bc_bands[lbc.sel];
    const uint32_t guard = 300000u;             /* VFO overshoot at the band edges (fast spin) */
    if (df.tune_new + guard >= b->low && df.tune_new <= b->high + guard) {
        if (df.tune_new < b->low) df.tune_new = b->low;
        else if (df.tune_new > b->high) df.tune_new = b->high;
    } else {
        lbc.exit_pending = 1;                   /* HAM band change: leave the broadcast page */
    }
}

/* AM/SAM filter path index for the given filter id (5.0k as fallback) */
static int lm_bc_filter_path(uint16_t id)
{
    const uint32_t mask = 1u << FILTER_MODE_AM;
    int fallback = -1;
    for (int i = 0; i < AUDIO_FILTER_PATH_NUM; i++) {
        const FilterPathDescriptor* fp = &FilterPathInfo[i];
        if ((fp->mode & mask) == 0) continue;
        if (fp->id == id) return i;
        if (fallback < 0 && fp->id == AUDIO_5P0KHZ) fallback = i;
    }
    return fallback;
}

/* apply the selected mode (AM / SAM), broadcast filter and AGC to the radio */
static void lm_bc_apply_audio(void)
{
    const bool sam_ok = RadioManagement_IsApplicableDemodMode(DEMOD_SAM);
    const uint8_t want = (lbc.sam && sam_ok) ? DEMOD_SAM : DEMOD_AM;
    const int pick = lm_bc_filter_path(lm_bc_filts[lbc.filt_idx]);
    if (pick >= 0) ts.filter_path_mem[FILTER_MODE_AM][0] = (uint8_t)pick;
    if (ts.dmod_mode != want) {
        UiDriver_SetDemodMode(want);            /* loads the filter memory we just set */
    } else {
        AudioDriver_SetProcessingChain(ts.dmod_mode, false);
    }
    const uint8_t agcm = lbc.agc_slow ? 2u : 3u;    /* 2 = SLOW, 3 = MED */
    if (agc_wdsp_conf.mode != agcm || agc_wdsp_conf.switch_mode) {
        agc_wdsp_conf.mode = agcm;
        agc_wdsp_conf.switch_mode = 1;
        AudioDriver_AgcWdsp_Set();
    }
}

static void lm_bc_apply_band(uint8_t idx)
{
    if (idx >= LM_BC_N || ts.txrx_mode == TRX_MODE_TX) return;
    const lm_bc_band_t* b = &lm_bc_bands[idx];
    uint32_t f = lbc.last_freq[idx];
    if (f < b->low || f > b->high) f = b->center;
    lm_bc_apply_audio();                        /* may adjust df.tune_new when leaving CW */
    UiDriver_SetTuningStepValue(b->step);
    df.tune_new = f;
    lbc.last_freq[idx] = f;
    lbc.sel = idx;
}

static void lm_bc_draw_header(void)
{
    char buf[24], field[28];
    const uint32_t f = df.tune_new;
    snprintf(buf, sizeof(buf), "%lu.%03lu kHz", (unsigned long)(f / 1000u), (unsigned long)(f % 1000u));
    snprintf(field, sizeof(field), "%14s", buf);
    hh_begin();
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 31, LM_W, 1, LM_COL_RULBRD);
    lm_text(6, 16, "BROADCAST", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_text((uint16_t)(LM_W - 6 - 14 * 8), 16, field, LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);
    hh_end();
}

static void lm_bc_draw_controls(void)
{
    const bool sam_ok = RadioManagement_IsApplicableDemodMode(DEMOD_SAM);
    char fil[16], agc[12];
    hh_begin();
    lm_fill(0, 34, LM_W, 24, LM_COL_BG);
    hh_end();
    for (int i = 0; i < 2; i++) {
        const uint16_t x = (i == 0) ? 6 : 52;
        const bool on = (i == 1) ? (lbc.sam && sam_ok) : (!lbc.sam || !sam_ok);
        const uint16_t fill = on ? LM_COL_VALUE : LM_COL_BTN;
        const uint16_t brd = on ? LM_COL_VALUE : LM_COL_BTNBRD;
        const uint16_t txt = on ? LM_COL_BG : ((i == 1 && !sam_ok) ? LM_COL_DIMTXT : LM_COL_BTNTXT);
        lm_round_panel(x, 34, 44, 24, 4, brd, fill, LM_COL_BG);
        lm_text_c(x, 40, 44, (i == 0) ? "AM" : "SAM", txt, fill, HH_F_SMALL);
    }
    snprintf(fil, sizeof(fil), "FIL %s", lm_bc_filt_names[lbc.filt_idx & 3u]);
    lm_round_panel(100, 34, 84, 24, 4, LM_COL_BTNBRD, LM_COL_BTN, LM_COL_BG);
    lm_text_c(100, 40, 84, fil, LM_COL_BTNTXT, LM_COL_BTN, HH_F_SMALL);
    snprintf(agc, sizeof(agc), "AGC-%c", lbc.agc_slow ? 'S' : 'M');
    lm_round_panel(188, 34, 62, 24, 4, LM_COL_BTNBRD, LM_COL_BTN, LM_COL_BG);
    lm_text_c(188, 40, 62, agc, LM_COL_BTNTXT, LM_COL_BTN, HH_F_SMALL);
    lm_round_panel(254, 34, 60, 24, 4, LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    lm_text_c(254, 42, 60, "RX ONLY", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
}

/* one band tile (whole cell redrawn in place: rounded panel + name + range) */
static void lm_bc_draw_cell(uint8_t i)
{
    if (i >= LM_BC_N) return;
    const int cur = lm_bc_band_of(df.tune_new);
    const uint16_t col = (uint16_t)(i % 4u), row = (uint16_t)(i / 4u);
    const uint16_t x = (uint16_t)(6 + col * 78);
    const uint16_t y = (uint16_t)(62 + row * 35);
    const bool sel = ((int)i == cur);
    const bool curs = (lbc.cursor_on && (int)i == (int)lbc.cursor_idx);
    lm_round_panel(x, y, 74, 32, 4, (sel || curs) ? LM_COL_VALUE : LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    lm_text_c(x, (uint16_t)(y + 3), 74, lm_bc_bands[i].name, sel ? LM_COL_VALUE : LM_COL_TEXT, LM_COL_CARD, HH_F_SMALL);
    lm_text_c(x, (uint16_t)(y + 19), 74, lm_bc_bands[i].range, LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
}

static void lm_bc_draw_grid(void)
{
    hh_begin();
    lm_fill(0, 60, LM_W, 142, LM_COL_BG);
    hh_end();
    for (uint8_t i = 0; i < LM_BC_N; i++) lm_bc_draw_cell(i);
}

/* OK pill button: confirm the selected broadcast band and go to the main screen listening on it */
#define LM_BC_OK_X          120
#define LM_BC_OK_Y          206
#define LM_BC_OK_W          192
#define LM_BC_OK_H          30
#define LM_BC_OK_LAB        "OK  LISTEN"
static void lm_bc_draw_bottom(void)
{
    lm_round_panel(9, 206, 98, 30, 5, LM_COL_BTNBRD, LM_COL_BTN, LM_COL_BG);
    lm_text_c(9, 215, 98, "BACK", LM_COL_BTNTXT, LM_COL_BTN, HH_F_SMALL);
    lm_round_panel(LM_BC_OK_X, LM_BC_OK_Y, LM_BC_OK_W, LM_BC_OK_H, 15, LM_COL_VALUE, LM_COL_VALUE, LM_COL_BG);
    lm_text_c(LM_BC_OK_X, (uint16_t)(LM_BC_OK_Y + (LM_BC_OK_H - 12) / 2), LM_BC_OK_W, LM_BC_OK_LAB,
              LM_COL_BG, LM_COL_VALUE, HH_F_SMALL);
}

/* invalidate all incremental-draw signatures (next lm_bc_refresh redraws everything) */
static void lm_bc_sigs_reset(void)
{
    lbc.hdr_sig[0] = 0;
    lbc.ctl_sig[0] = 0;
    lbc.grid_cur = -2;
    lbc.grid_cursor_on = 0xFF;
    lbc.grid_cursor_idx = 0xFF;
}

/* true while the main screen listens on a broadcast frequency chosen with OK LISTEN
   (auxiliary tuning active and the HAM station saved on page entry still valid) */
static bool lm_bcast_listening(void)
{
    return lbc.listen_active && UiDriver_IsAuxTuning();
}

/* STOP LISTEN: end the broadcast tuning on the main screen and put the HAM station saved on
   entering the BROADCAST page back (band, frequency, mode, step, AGC, AM filter memory). The
   broadcast frequency is never written into a HAM band memory: the saved band's VFO slot is
   repaired with the saved HAM values and the band pointer goes back to that band. */
static void lm_bc_stop_listen(void)
{
    if (ts.txrx_mode == TRX_MODE_TX) return;
    if (lbc.txdis_owned) {
        ts.tx_disable &= (uint8_t)(~TX_DISABLE_USER);
        lbc.txdis_owned = 0;
    }
    if (lbc.saved_valid) {
        if (!lbc.saved_aux && lbc.saved_band_mode < MAX_BANDS) {
            vfo[(vfo_name_t)lbc.saved_vfo].band[lbc.saved_band_mode].dial_value = lbc.saved_freq;
            vfo[(vfo_name_t)lbc.saved_vfo].band[lbc.saved_band_mode].decod_mode = lbc.saved_dmod;
        }
        if (lbc.saved_band_mode < MAX_BANDS) ts.band = RadioManagement_GetBandInfo(lbc.saved_band_mode);
        ts.filter_path_mem[FILTER_MODE_AM][0] = lbc.saved_am_filt;
        UiDriver_SetAuxTuning(lbc.saved_aux);
        df.tune_new = lbc.saved_freq;
        if (ts.dmod_mode != lbc.saved_dmod) {
            UiDriver_SetDemodMode(lbc.saved_dmod);
            df.tune_new = lbc.saved_freq;   /* the mode change may add/subtract the CW offset: keep the saved VFO */
        } else {
            AudioDriver_SetProcessingChain(ts.dmod_mode, false);
        }
        UiDriver_SetTuningStepValue(lbc.saved_step);
        if (lbc.saved_agc_mode != agc_wdsp_conf.mode) {
            agc_wdsp_conf.mode = lbc.saved_agc_mode;
            agc_wdsp_conf.switch_mode = 1;
            AudioDriver_AgcWdsp_Set();
        }
    } else {
        UiDriver_SetAuxTuning(0);
    }
    lbc.sel = 0xFF;
    lbc.exit_pending = 0;
    lbc.listen_active = 0;
    lbc.saved_valid = 0;
    lm_bc_sigs_reset();
}

/* a HAM band was picked in the band chooser while the main screen was listening on a
   broadcast tuning: picking the saved HAM band stops the broadcast and puts the HAM station
   back; any other band leaves the broadcast tuning (never saved into a band memory) and loads
   that band's HAM memory. Returns true when the pick was handled here. */
static bool lm_bcast_band_picked(uint8_t bm)
{
    if (!lbc.listen_active || !UiDriver_IsAuxTuning()) return false;
    if (bm == lbc.saved_band_mode) {
        lm_bc_stop_listen();
    } else {
        UiDriver_SelectBand(bm);
        lbc.listen_active = 0;
        lbc.saved_valid = 0;
        lbc.sel = 0xFF;
        lm_bc_sigs_reset();
    }
    return true;
}

/* incremental update of the BROADCAST page: only the header (frequency), the control row
   or the band cells whose highlight actually changed are redrawn - moving the encoder
   cursor over the grid touches just the old and the new cell (no full page flicker) */
static void lm_bc_refresh(bool force)
{
    const int cur = lm_bc_band_of(df.tune_new);
    char hs[24], cs[64];
    snprintf(hs, sizeof(hs), "%lu", (unsigned long)df.tune_new);
    snprintf(cs, sizeof(cs), "%u|%u|%u|%u|%u|%u", (unsigned)ts.dmod_mode, (unsigned)ts.filter_path,
             (unsigned)agc_wdsp_conf.mode, (unsigned)lbc.filt_idx, (unsigned)lbc.sam,
             RadioManagement_IsApplicableDemodMode(DEMOD_SAM) ? 1u : 0u);
    if (force || strcmp(hs, lbc.hdr_sig) != 0) {
        snprintf(lbc.hdr_sig, sizeof(lbc.hdr_sig), "%s", hs);
        lm_bc_draw_header();
    }
    if (force || strcmp(cs, lbc.ctl_sig) != 0) {
        snprintf(lbc.ctl_sig, sizeof(lbc.ctl_sig), "%s", cs);
        lm_bc_draw_controls();
    }
    const uint8_t g_on = lbc.cursor_on ? 1u : 0u;
    if (force || lbc.grid_cur < -1 || cur != lbc.grid_cur || g_on != lbc.grid_cursor_on ||
        (g_on && lbc.cursor_idx != lbc.grid_cursor_idx)) {
        if (force || lbc.grid_cur < -1) {
            lm_bc_draw_grid();
        } else {
            for (uint8_t i = 0; i < LM_BC_N; i++) {
                const bool osel = ((int)i == lbc.grid_cur);
                const bool ocur = (lbc.grid_cursor_on && i == lbc.grid_cursor_idx);
                const bool nsel = ((int)i == cur);
                const bool ncur = (g_on && i == lbc.cursor_idx);
                if (osel != nsel || ocur != ncur) lm_bc_draw_cell(i);
            }
        }
        lbc.grid_cur = (int16_t)cur;
        lbc.grid_cursor_on = g_on;
        lbc.grid_cursor_idx = lbc.cursor_idx;
    }
}

static void lm_bc_touch(int px, int py, bool long_press)
{
    (void)long_press;
    if (ts.txrx_mode == TRX_MODE_TX) return;
    if (py >= 206 && py < 236) {
        if (px >= 9 && px < 107) {
            lm_tap_flash(9, 206, 98, 30, "BACK", HH_F_SMALL);
            lm_bc_close();                  /* main screen, staying on the broadcast band tuned here */
            return;
        }
        if (px >= LM_BC_OK_X && px < LM_BC_OK_X + LM_BC_OK_W && py >= LM_BC_OK_Y && py < LM_BC_OK_Y + LM_BC_OK_H) {
            lm_tap_flash(LM_BC_OK_X, LM_BC_OK_Y, LM_BC_OK_W, LM_BC_OK_H, LM_BC_OK_LAB, HH_F_SMALL);
            lm_bc_close();                  /* OK: switch to the main screen on the listening band */
        }
        return;
    }
    if (py >= 34 && py < 58) {
        if (px >= 6 && px < 50) {                       /* AM */
            lbc.sam = 0;
            lm_bc_apply_audio();
            lm_bc_refresh(false);
            lm_tap_flash(6, 34, 44, 24, "AM", HH_F_SMALL);
        } else if (px >= 52 && px < 96) {               /* SAM */
            if (RadioManagement_IsApplicableDemodMode(DEMOD_SAM)) {
                lbc.sam = 1;
                lm_bc_apply_audio();
            }
            lm_bc_refresh(false);
            lm_tap_flash(52, 34, 44, 24, "SAM", HH_F_SMALL);
        } else if (px >= 100 && px < 184) {             /* FIL: cycle 4.6 / 5.0 / 6.0 / 7.5 kHz */
            char fil[16];
            lbc.filt_idx = (uint8_t)((lbc.filt_idx + 1u) & 3u);
            lm_bc_apply_audio();
            lm_bc_refresh(false);
            snprintf(fil, sizeof(fil), "FIL %s", lm_bc_filt_names[lbc.filt_idx & 3u]);
            lm_tap_flash(100, 34, 84, 24, fil, HH_F_SMALL);
        } else if (px >= 188 && px < 250) {             /* AGC slow / medium */
            char agc[12];
            lbc.agc_slow ^= 1u;
            lm_bc_apply_audio();
            lm_bc_refresh(false);
            snprintf(agc, sizeof(agc), "AGC-%c", lbc.agc_slow ? 'S' : 'M');
            lm_tap_flash(188, 34, 62, 24, agc, HH_F_SMALL);
        }
        return;
    }
    if (px < 6 || py < 62 || py >= 199) return;
    {
        const int row = (py - 62) / 35;
        const int ry = (py - 62) % 35;
        const int col = (px - 6) / 78;
        const int rx = (px - 6) % 78;
        if (row < 0 || row > 3 || ry >= 32 || col < 0 || col > 3 || rx >= 74) return;
        const int idx = row * 4 + col;
        if (idx < 0 || idx >= LM_BC_N) return;
        lm_bc_apply_band((uint8_t)idx);
        lbc.cursor_idx = (uint8_t)idx;
        lbc.cursor_on = 0;
        lm_bc_refresh(false);
    }
}

/* put the HAM station state saved at page entry back (the broadcast page never changes the
   HAM frequency/mode: restore_freq = 1 for the normal BACK path, 0 when the operator chose a
   new HAM band while the page was open - then only mode/step/AGC come back, the new band stays) */
static void lm_bc_restore_ham(bool restore_freq)
{
    if (ts.txrx_mode == TRX_MODE_TX || !lbc.saved_valid) return;
    ts.filter_path_mem[FILTER_MODE_AM][0] = lbc.saved_am_filt;
    if (restore_freq) df.tune_new = lbc.saved_freq;
    if (lbc.saved_dmod != ts.dmod_mode) UiDriver_SetDemodMode(lbc.saved_dmod);
    UiDriver_SetTuningStepValue(lbc.saved_step);
    if (lbc.saved_agc_mode != agc_wdsp_conf.mode) {
        agc_wdsp_conf.mode = lbc.saved_agc_mode;
        agc_wdsp_conf.switch_mode = 1;
        AudioDriver_AgcWdsp_Set();
    }
}

/* leave the page after a HAM band change was detected: keep the new HAM frequency, restore
   the HAM mode/step/AGC and return straight to the main screen */
static void lm_bc_exit_to_ham(void)
{
    if (lbc.txdis_owned) {
        ts.tx_disable &= (uint8_t)(~TX_DISABLE_USER);
        lbc.txdis_owned = 0;
    }
    /* the band switch saved the broadcast frequency/mode into the old HAM band slot: undo it */
    if (lbc.saved_valid && !lbc.saved_aux && lbc.saved_band_mode < MAX_BANDS) {
        vfo[(vfo_name_t)lbc.saved_vfo].band[lbc.saved_band_mode].dial_value = lbc.saved_freq;
        vfo[(vfo_name_t)lbc.saved_vfo].band[lbc.saved_band_mode].decod_mode = lbc.saved_dmod;
    }
    UiDriver_SetAuxTuning(0);
    lbc.sel = 0xFF;
    lbc.exit_pending = 0;
    lm_bc_restore_ham(false);
    lbc.listen_active = 0;
    lbc.saved_valid = 0;
    lm_bc_sigs_reset();
    lm_menu_close();
}

static void lm_bc_tick(void)
{
    if (lbc.exit_pending) { lm_bc_exit_to_ham(); return; }
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lbc.last_tick) < 10U) return;
    lbc.last_tick = now;
    lm_draw_top(false);
    /* tuning is confined to the broadcast band selected with the band tiles: the VFO knob
       stops at its edges (also clamped in the main loop before the LO is retuned) */
    UiModern_ClampBroadcastFreq();
    if (lbc.exit_pending) { lm_bc_exit_to_ham(); return; }
    const int cur = lm_bc_band_of(df.tune_new);
    if (cur >= 0) {
        lbc.last_freq[cur] = df.tune_new;
        lbc.sel = (uint8_t)cur;
    }
    lm_bc_refresh(false);
}

static void lm_bc_open(void)
{
    if (lm.screen != LM_SCREEN_MENU) return;
    if (!lbc.inited) {
        lbc.inited = 1;
        lbc.filt_idx = 1;               /* 5.0k */
        lbc.agc_slow = 1;               /* AGC-S */
        lbc.sam = 0;                    /* AM */
        memset(lbc.last_freq, 0, sizeof(lbc.last_freq));
    }
    /* remember the HAM station state: it is restored when the page is left or when STOP LISTEN
       ends the broadcast tuning on the main screen. Re-entering the page while already
       listening keeps the state saved the first time (the broadcast frequency must never be
       saved as the HAM station) */
    if (!lbc.listen_active) {
        lbc.saved_freq = df.tune_new;
        lbc.saved_dmod = ts.dmod_mode;
        lbc.saved_step = df.tuning_step;
        lbc.saved_agc_mode = agc_wdsp_conf.mode;
        lbc.saved_band_mode = (ts.band != NULL) ? ts.band->band_mode : 0;
        lbc.saved_vfo = (uint8_t)get_active_vfo();
        lbc.saved_aux = UiDriver_IsAuxTuning();
        lbc.saved_am_filt = ts.filter_path_mem[FILTER_MODE_AM][0];
        lbc.saved_valid = 1;
    }
    lbc.exit_pending = 0;
    if (!RadioManagement_IsTxDisabledBy(TX_DISABLE_USER)) {
        ts.tx_disable |= TX_DISABLE_USER;
        lbc.txdis_owned = 1;
    } else {
        lbc.txdis_owned = 0;
    }
    lbc.sel = 0xFF;
    lbc.cursor_on = 0;
    {
        const int cur0 = lm_bc_band_of(df.tune_new);
        lbc.cursor_idx = (cur0 >= 0) ? (uint8_t)cur0 : 0;
    }
    lbc.last_tick = ts.sysclock;
    lm_bc_sigs_reset();
    lm.screen = LM_SCREEN_BCAST;
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_bc_draw_bottom();
    lm_bc_refresh(true);
}

static void lm_bc_close(void)
{
    if (lbc.txdis_owned) {
        ts.tx_disable &= (uint8_t)(~TX_DISABLE_USER);
        lbc.txdis_owned = 0;
    }
    lbc.sel = 0xFF;
    lbc.exit_pending = 0;
    lm_bc_sigs_reset();
    /* BACK / OK LISTEN go straight to the main screen, staying on the broadcast band /
       frequency chosen here (AM/SAM listening continues on the main screen). The saved HAM
       station stays valid while listening: the STOP LISTEN pill on the main screen puts it
       back (band, frequency, mode, step, AGC). The main VFO now holds a broadcast tuning:
       mark it as auxiliary so a band change / VFO toggle / power-off never saves it into the
       HAM band memories. */
    lbc.listen_active = lbc.saved_valid ? 1u : 0u;
    UiDriver_SetAuxTuning(1);
    lm_menu_close();
}

/* =====================================================================================
 **   RTTY DWD (weather) page (LM_SCREEN_RTTY): decodes the DWD weather broadcasts   **
 **   (50 Bd, 450 Hz shift, no USOS) and ordinary RTTY (45.45 Bd, 170 Hz, USOS) on   **
 **   the current SSB audio, tapping the same 12 kHz decimated audio as the FT8 /    **
 **   SSTV / WSPR RX pages (decoder in drivers/rttydwd/rtty_dwd.c, ported from       **
 **   RadioPulse Mini). The tone pair is found automatically in the audio. Layout:   **
 **   amber frequency header (tap it for the DWD / band frequency list), mode and    **
 **   lock status line, amber terminal (FONT/SIZE toggles 8x8 / 8x12), footer with   **
 **   buffer / quality / carrier, buttons BACK TUNE DMD FONT/SIZE CLEAR.             **
 ** ===================================================================================== */
#define LM_RTTY_BTN_Y       199
#define LM_RTTY_BTN_H       35
#define LM_RTTY_BTN_NUM     5
#define LM_RTTY_BTN_X0      3
#define LM_RTTY_BTN_GAP     3
static const uint8_t lm_rtty_btn_w[LM_RTTY_BTN_NUM] = { 50, 50, 74, 74, 54 };

/* DWD weather RTTY broadcasts (50 Bd, 450 Hz shift, F1B). Dial = RF centre - 1.5 kHz so the
   FSK tone pair sits around 1.5 kHz in the USB audio (the decoder searches 250..2925 Hz):
   Program 1 (24 h): 4583 kHz DDK2, 7646 kHz DDH7, 10100.8 kHz DDK9, 11638 kHz DDK8
   Program 2 (05:30-22:00 UTC): 11039 kHz DDH9, 14467.3 kHz DDH8 */
static const uint32_t lm_rtty_dwd_freqs[] = {
    4581500u, 7644500u, 10099300u, 11037500u, 11636500u, 14465800u
};
#define LM_RTTY_DWD_N ((int)(sizeof(lm_rtty_dwd_freqs) / sizeof(lm_rtty_dwd_freqs[0])))
static const char* const lm_rtty_dwd_names[LM_RTTY_DWD_N] = {
    "DWD 4583.0 kHz DDK2   dial 4581.5", "DWD 7646.0 kHz DDH7   dial 7644.5",
    "DWD 10100.8 kHz DDK9  dial 10099.3", "DWD 11039.0 kHz DDH9  dial 11037.5",
    "DWD 11638.0 kHz DDK8  dial 11636.5", "DWD 14467.3 kHz DDH8  dial 14465.8",
};
/* amateur RTTY calling frequencies per band */
static const struct { const char* name; uint32_t freq; } lm_rtty_band_tab[] = {
    { "160m", 1838000u }, { "80m", 3585000u }, { "60m", 5357000u }, { "40m", 7043000u },
    { "30m", 10099300u }, { "20m", 14080000u }, { "17m", 18105000u }, { "15m", 21080000u },
    { "12m", 24920000u }, { "10m", 28080000u }, { "6m", 50313000u },
};
#define LM_RTTY_BAND_N ((int)(sizeof(lm_rtty_band_tab) / sizeof(lm_rtty_band_tab[0])))

static struct {
    uint32_t last_tick;
    uint8_t  mode;              /* RTTY_DWD_MODE_* (kept between page visits) */
    uint8_t  font_big;          /* 0 = 8x8 terminal (43 cols), 1 = 8x12 terminal (38 cols) */
    char     st_sig[64];
    char     freq_sig[28];
    char     foot_sig[64];
    uint8_t  txt_valid;
    uint8_t  pend;
    int16_t  pend_steps;
} lmr;

static uint16_t lm_rtty_btn_x(int i)
{
    uint16_t x = LM_RTTY_BTN_X0;
    for (int k = 0; k < i; k++) x = (uint16_t)(x + lm_rtty_btn_w[k] + LM_RTTY_BTN_GAP);
    return x;
}

static void lm_rtty_mode_label(char* out, size_t n)
{
    snprintf(out, n, "%s", (lmr.mode == RTTY_DWD_MODE_RTTY) ? "DMD 45/170" : "DMD 50/450");
}

static void lm_rtty_buttons_draw(void)
{
    char mlab[16];
    lm_rtty_mode_label(mlab, sizeof(mlab));
    for (int i = 0; i < LM_RTTY_BTN_NUM; i++) {
        const uint16_t x = lm_rtty_btn_x(i), w = lm_rtty_btn_w[i];
        const char* lab = (i == 0) ? "BACK" : (i == 1) ? "TUNE" : (i == 2) ? mlab : (i == 3) ? "FONT/SIZE" : "CLEAR";
        uint16_t brd = LM_COL_BTNBRD, fg = LM_COL_BTNTXT;
        if (i == 1) { brd = LM_COL_CYAN; fg = LM_COL_CYAN; }
        lm_round_panel(x, LM_RTTY_BTN_Y, w, LM_RTTY_BTN_H, 5, brd, LM_COL_BTN, LM_COL_BG);
        lm_text_c(x, (uint16_t)(LM_RTTY_BTN_Y + (LM_RTTY_BTN_H - 8) / 2), w, lab, fg, LM_COL_BTN, HH_F_TINY);
    }
}

static void lm_rtty_draw_freq(bool force)
{
    char fs[16], ff[16], sig[24];
    hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
    lm_pad_field(ff, sizeof(ff), fs, 10);
    if (!force && strcmp(ff, lmr.freq_sig) == 0) return;
    snprintf(lmr.freq_sig, sizeof(lmr.freq_sig), "%s", ff);
    lm_text(8, 15, ff, LM_COL_VALUE, LM_COL_BG, HH_F_BIG);
    (void)sig;
}

static void lm_rtty_draw_status(bool force)
{
    rtty_dwd_status_t st;
    RttyDwd_Status(&st);
    char left[48], right[12], sig[64], lf[40], rf[12];
    if (lmr.mode == RTTY_DWD_MODE_RTTY) {
        snprintf(left, sizeof(left), "MODE: RTTY 45Bd/170Hz TONE: %uHz", (unsigned)st.centre_hz);
    } else {
        snprintf(left, sizeof(left), "MODE: RTTY 50Bd/450Hz TONE: %uHz", (unsigned)st.centre_hz);
    }
    snprintf(right, sizeof(right), "%s", st.locked ? "LOCKED" : "SEARCH");
    snprintf(sig, sizeof(sig), "%u|%s|%s", st.locked ? 1u : 0u, left, right);
    if (!force && strcmp(sig, lmr.st_sig) == 0) return;
    snprintf(lmr.st_sig, sizeof(lmr.st_sig), "%s", sig);
    lm_pad_field(lf, sizeof(lf), left, 36);
    lm_pad_field(rf, sizeof(rf), right, 8);
    lm_text(6, 44, lf, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    lm_text(252, 44, rf, st.locked ? LM_COL_GREEN : LM_COL_ORANGE, LM_COL_BG, HH_F_TINY);
}

static void lm_rtty_draw_footer(bool force)
{
    rtty_dwd_status_t st;
    RttyDwd_Status(&st);
    char line[64], fld[56], sig[48];
    const uint8_t q = (st.level > 100) ? 100u : st.level;
    snprintf(line, sizeof(line), "BUF %u B   QUALITY %u%%   CARRIER %u Hz",
             (unsigned)RTTY_DWD_TEXT_MAX, (unsigned)q, (unsigned)st.centre_hz);
    snprintf(sig, sizeof(sig), "%s", line);
    if (!force && strcmp(sig, lmr.foot_sig) == 0) return;
    snprintf(lmr.foot_sig, sizeof(lmr.foot_sig), "%s", sig);
    lm_pad_field(fld, sizeof(fld), line, 44);
    lm_text(6, 189, fld, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
}

/* ---------------------------------------------------------------- terminal */
#define LM_RTTY_LINES_MAX   13
#define LM_RTTY_COLS_MAX    43
static uint8_t lm_term_rows = 9;
static uint8_t lm_term_cols = 43;
static uint8_t lm_term_font = HH_F_TINY;
static uint8_t lm_term_step = 10;
static uint16_t lm_term_y0 = 56;

static char lm_rtty_raw[RTTY_DWD_TEXT_MAX + 1];
static char lm_rtty_lines[LM_RTTY_LINES_MAX][LM_RTTY_COLS_MAX + 2];
static char lm_rtty_shown[LM_RTTY_LINES_MAX][LM_RTTY_COLS_MAX + 2];   /* what is on the LCD now (per row) */

/* Incremental terminal for the RTTY DWD and NAVTEX text boxes. The decoders expose a sliding
   ring of the last 480 characters; the page keeps its own line buffer and feeds only the
   characters decoded since the previous refresh (tracked by the decoder's total character
   counter); when the bottom line is full the buffer scrolls up one line. */
static struct {
    uint32_t seen;              /* decoder chars already fed (decoder total chars scale) */
    uint8_t  row;               /* current line (0..lm_term_rows-1) */
    uint8_t  len;               /* characters in the current line */
    uint8_t  valid;
} lm_term;

static void lm_term_reset(void)
{
    memset(lm_rtty_lines, 0, sizeof(lm_rtty_lines));
    lm_term.seen = 0;
    lm_term.row = 0;
    lm_term.len = 0;
    lm_term.valid = 1;
}

static void lm_term_newline(void)
{
    lm_term.len = 0;
    if (lm_term.row + 1u < lm_term_rows) {
        lm_term.row++;
        lm_rtty_lines[lm_term.row][0] = 0;
    } else {
        /* screen full: scroll up one line, the new line goes to the bottom row */
        memmove(lm_rtty_lines[0], lm_rtty_lines[1], (size_t)(lm_term_rows - 1u) * sizeof(lm_rtty_lines[0]));
        lm_term.row = (uint8_t)(lm_term_rows - 1u);
        memset(lm_rtty_lines[lm_term.row], 0, sizeof(lm_rtty_lines[0]));
    }
}

static void lm_term_put(char c)
{
    if (c == '\r') return;
    if (c == '\n') {
        if (lm_term.len > 0) lm_term_newline();
        return;
    }
    if ((unsigned char)c < 0x20u || (unsigned char)c > 0x7Eu) return;
    if (lm_term.len >= lm_term_cols) lm_term_newline();      /* wrap a line longer than the box */
    lm_rtty_lines[lm_term.row][lm_term.len++] = c;
    lm_rtty_lines[lm_term.row][lm_term.len] = 0;
}

/* raw = last strlen(raw) characters of the decoder ring, total = characters decoded since
   start/clear (decoder status .chars) */
static void lm_term_feed(const char* raw, uint32_t total)
{
    if (!lm_term.valid) lm_term_reset();
    if (total < lm_term.seen) lm_term_reset();          /* decoder cleared / restarted */
    const uint32_t raw_len = (uint32_t)strlen(raw);
    const uint32_t first = (total > raw_len) ? (total - raw_len) : 0u;
    if (lm_term.seen < first) lm_term.seen = first;     /* older chars left the ring: skip them */
    for (uint32_t i = lm_term.seen; i < total; i++) lm_term_put(raw[i - first]);
    lm_term.seen = total;
}

/* only the rows whose content changed are rewritten, each as a fixed padded opaque field */
static void lm_term_draw(bool force, uint16_t fg, uint16_t bg)
{
    for (int row = 0; row < (int)lm_term_rows; row++) {
        const char* src = (row < (int)lm_term_rows) ? lm_rtty_lines[row] : "";
        char fld[LM_RTTY_COLS_MAX + 2];
        if (!force && row < (int)lm_term_rows && strcmp(src, lm_rtty_shown[row]) == 0) continue;
        snprintf(lm_rtty_shown[row], sizeof(lm_rtty_shown[row]), "%s", src);
        lm_pad_field(fld, sizeof(fld), src, lm_term_cols);
        lm_text(8, (uint16_t)(lm_term_y0 + row * lm_term_step), fld, fg, bg, lm_term_font);
    }
}

static void lm_rtty_draw_text(bool force)
{
    if (lmr.font_big) {
        lm_term_rows = 10; lm_term_cols = 38; lm_term_font = HH_F_SMALL;
        lm_term_step = 13; lm_term_y0 = 55;
    } else {
        lm_term_rows = 13; lm_term_cols = 43; lm_term_font = HH_F_TINY;
        lm_term_step = 10; lm_term_y0 = 56;
    }
    if (force) {
        lm_term_reset();
        memset(lm_rtty_shown, 0, sizeof(lm_rtty_shown));
        hh_begin();
        lm_fill(6, 54, 308, 130, LM_COL_SPECBG);
        hh_end();
    }
    char* raw = lm_rtty_raw;
    RttyDwd_GetText(raw, RTTY_DWD_TEXT_MAX + 1);
    rtty_dwd_status_t st;
    RttyDwd_Status(&st);
    lm_term_feed(raw, st.chars);
    lm_term_draw(force, LM_COL_VALUE, LM_COL_SPECBG);
}

static void lm_rtty_draw_frame(void)
{
    hh_begin();
    lm_fill(0, 13, LM_W, 28, LM_COL_BG);
    lm_fill(0, 41, LM_W, 1, LM_COL_SEP);
    lm_round_rect(4, 52, 312, 134, 4, LM_COL_CARDBRD);
    lm_round_rect(5, 53, 310, 132, 3, LM_COL_SPECBG);
    hh_end();
    lm_text_r(314, 17, (lmr.mode == RTTY_DWD_MODE_RTTY) ? "RTTY" : "RTTY DWD",
              LM_COL_TEXT, LM_COL_BG, HH_F_SMALL);
}

static void lm_rtty_draw_all(void)
{
    lmr.last_tick = ts.sysclock;
    lmr.st_sig[0] = 0;
    lmr.freq_sig[0] = 0;
    lmr.foot_sig[0] = 0;
    lmr.txt_valid = 0;
    memset(lm_rtty_shown, 0, sizeof(lm_rtty_shown));
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_rtty_draw_frame();
    lm_text(172, 25, "kHz", LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    lm_rtty_draw_freq(true);
    lm_rtty_draw_status(true);
    lm_rtty_draw_text(true);
    lm_rtty_draw_footer(true);
    lm_rtty_buttons_draw();
}

/* redraw the whole page after the frequency chooser overlay was closed (keeps the terminal
   buffer unless the decoder was cleared by the apply callback) */
static void lm_rtty_redraw(void)
{
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_rtty_draw_frame();
    lm_text(172, 25, "kHz", LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    lm_rtty_draw_freq(true);
    lm_rtty_draw_status(true);
    lm_rtty_draw_footer(true);
    lm_rtty_buttons_draw();
    memset(lm_rtty_shown, 0, sizeof(lm_rtty_shown));
    lm_rtty_draw_text(false);
}

/* tune to one of the DWD weather frequencies (same USB + 12 kHz filter + decoder reset) */
static void lm_rtty_dwd_apply(uint32_t pick)
{
    df.tune_new = pick;
    lm_ft8_force_usb_12k();
    RttyDwd_Clear();
    lmr.txt_valid = 0;
    lmr.last_tick = ts.sysclock - 10u;      /* redraw on the next main-loop tick */
}

/* frequency chooser: DWD weather broadcasts + amateur RTTY band frequencies */
static void lm_rtty_fs_apply(uint8_t arg, uint8_t arg2)
{
    if (arg2 == 0u) {
        if (arg < LM_RTTY_DWD_N) {
            lmr.mode = RTTY_DWD_MODE_DWD;
            RttyDwd_SetMode(lmr.mode);
            lm_rtty_dwd_apply(lm_rtty_dwd_freqs[arg]);
        }
    } else {
        if (arg < LM_RTTY_BAND_N) {
            lmr.mode = RTTY_DWD_MODE_RTTY;
            RttyDwd_SetMode(lmr.mode);
            lm_rtty_dwd_apply(lm_rtty_band_tab[arg].freq);
        }
    }
}

static void lm_rtty_fs_get(int idx, char* text, size_t n, uint32_t* freq, uint8_t* arg, uint8_t* arg2)
{
    if (idx < 0) return;
    if (idx < LM_RTTY_DWD_N) {
        snprintf(text, n, "%s", lm_rtty_dwd_names[idx]);
        *freq = lm_rtty_dwd_freqs[idx];
        *arg = (uint8_t)idx;
        *arg2 = 0;
    } else if (idx < LM_RTTY_DWD_N + LM_RTTY_BAND_N) {
        const int k = idx - LM_RTTY_DWD_N;
        snprintf(text, n, "RTTY %s  %lu.%03lu kHz (dial)", lm_rtty_band_tab[k].name,
                 (unsigned long)(lm_rtty_band_tab[k].freq / 1000u), (unsigned long)(lm_rtty_band_tab[k].freq % 1000u));
        *freq = lm_rtty_band_tab[k].freq;
        *arg = (uint8_t)k;
        *arg2 = 1;
    }
}

static void lm_rtty_open_fsel(void)
{
    lm_fsel_open(LM_SCREEN_RTTY, "RTTY FREQUENCIES", LM_RTTY_DWD_N + LM_RTTY_BAND_N, lm_rtty_fs_get, lm_rtty_fs_apply);
    lm_fsel_draw();
}

/* move to the next (dir > 0) or previous (dir < 0) DWD weather frequency: only the weather
   RTTY broadcasts are selectable (ascending list, wrapping around). */
static void lm_rtty_dwd_step(int dir)
{
    const uint32_t cur = df.tune_new;
    int near = -1;
    for (int i = 0; i < LM_RTTY_DWD_N; i++) {
        if (cur > lm_rtty_dwd_freqs[i] - 2000u && cur < lm_rtty_dwd_freqs[i] + 2000u) { near = i; break; }
    }
    uint32_t pick;
    if (near >= 0) {
        int ni = (near + ((dir >= 0) ? 1 : -1) + LM_RTTY_DWD_N) % LM_RTTY_DWD_N;
        pick = lm_rtty_dwd_freqs[ni];
    } else if (dir >= 0) {
        pick = lm_rtty_dwd_freqs[0];
        for (int i = 0; i < LM_RTTY_DWD_N; i++) {
            if (cur < lm_rtty_dwd_freqs[i]) { pick = lm_rtty_dwd_freqs[i]; break; }
        }
    } else {
        pick = lm_rtty_dwd_freqs[LM_RTTY_DWD_N - 1];
        for (int i = LM_RTTY_DWD_N - 1; i >= 0; i--) {
            if (cur > lm_rtty_dwd_freqs[i]) { pick = lm_rtty_dwd_freqs[i]; break; }
        }
    }
    lm_rtty_dwd_apply(pick);
}

/* frequency encoder on the RTTY DWD page in weather (DWD) mode: steps through the DWD weather
   frequencies instead of free tuning (returns true when the turn was consumed) */
bool UiModern_RttyDwdEncoderStep(int8_t dir)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_RTTY || dir == 0) return false;
    if (lmr.mode != RTTY_DWD_MODE_DWD) return false;
    if (fsel.active) return false;
    /* audio ISR context: only collect the steps, lm_rtty_tick applies them and redraws the
       frequency in main-loop context (drawing from the audio ISR corrupted LCD windows and
       made the frequency digits trail/overlap) */
    lmr.pend_steps += dir;
    lmr.pend = 1;
    return true;
}

static void lm_rtty_tune_next(void)
{
    if (lmr.mode == RTTY_DWD_MODE_DWD) {
        lm_rtty_dwd_step(+1);
        return;
    }
    const uint32_t cur = df.tune_new;
    uint32_t pick = 0;
    {
        const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
        const char* bname = (b != NULL && b->name != NULL) ? b->name : "";
        for (unsigned i = 0; i < sizeof(lm_rtty_band_tab) / sizeof(lm_rtty_band_tab[0]); i++) {
            if (strcmp(bname, lm_rtty_band_tab[i].name) == 0) { pick = lm_rtty_band_tab[i].freq; break; }
        }
        if (pick == 0) {
            for (int i = 0; i < LM_RTTY_DWD_N; i++) {
                if (cur > lm_rtty_dwd_freqs[i] - 500u && cur < lm_rtty_dwd_freqs[i] + 500u) return;
            }
            pick = lm_rtty_dwd_freqs[0];
            for (int i = 0; i < LM_RTTY_DWD_N; i++) {
                if (cur < lm_rtty_dwd_freqs[i] + 500u) { pick = lm_rtty_dwd_freqs[i]; break; }
            }
        }
    }
    lm_rtty_dwd_apply(pick);
}

static void lm_rtty_tick(void)
{
    if (lmr.pend) {
        lmr.pend = 0;
        int s = lmr.pend_steps;
        lmr.pend_steps = 0;
        if (s > 30) s = 30;
        if (s < -30) s = -30;
        const int dir = (s >= 0) ? 1 : -1;
        const int n = (s >= 0) ? s : -s;
        for (int k = 0; k < n; k++) lm_rtty_dwd_step(dir);
        lmr.last_tick = ts.sysclock - 10u;
    }
    RttyDwd_Task();
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lmr.last_tick) < 10U) return;      /* 100 ms refresh */
    lmr.last_tick = now;
    lm_draw_top(false);
    if (fsel.active) return;
    lm_rtty_draw_freq(false);
    lm_rtty_draw_status(false);
    lm_rtty_draw_footer(false);
    lm_rtty_draw_text(false);
}

static void lm_rtty_open(void)
{
    if (lm.screen != LM_SCREEN_MENU) return;
    lm_dec_save_ham();
    if (ts.txrx_mode != TRX_MODE_TX) lm_ft8_force_usb_12k();
    lm.screen = LM_SCREEN_RTTY;
    RttyDwd_Start(lmr.mode);
    lm_rtty_draw_all();
}

static void lm_rtty_close(void)
{
    RttyDwd_Stop();
    lm_ft8_close();
}

static void lm_rtty_touch(int px, int py, bool long_press)
{
    if (fsel.active) {
        if (lm_fsel_touch(px, py)) lm_rtty_redraw();
        return;
    }
    if (long_press) return;
    if (py >= 13 && py < 41) {                  /* tap the big frequency: frequency list */
        lm_rtty_open_fsel();
        return;
    }
    if (py < LM_RTTY_BTN_Y || py >= LM_RTTY_BTN_Y + LM_RTTY_BTN_H) return;
    for (int i = 0; i < LM_RTTY_BTN_NUM; i++) {
        const int x = (int)lm_rtty_btn_x(i);
        if (px >= x && px < x + (int)lm_rtty_btn_w[i]) {
            switch (i) {
            case 0: lm_rtty_close(); return;
            case 1:
                lm_rtty_tune_next();
                lmr.freq_sig[0] = 0; lmr.st_sig[0] = 0; lmr.foot_sig[0] = 0;
                lm_rtty_draw_freq(true);
                lm_rtty_draw_status(true);
                lm_tap_flash((uint16_t)x, LM_RTTY_BTN_Y, lm_rtty_btn_w[i], LM_RTTY_BTN_H, "TUNE", HH_F_TINY);
                break;
            case 2: {
                char mlab[16];
                lmr.mode = (lmr.mode == RTTY_DWD_MODE_RTTY) ? RTTY_DWD_MODE_DWD : RTTY_DWD_MODE_RTTY;
                RttyDwd_SetMode(lmr.mode);
                lm_rtty_mode_label(mlab, sizeof(mlab));
                lm_rtty_buttons_draw();
                lm_rtty_draw_status(true);
                lm_tap_flash((uint16_t)x, LM_RTTY_BTN_Y, lm_rtty_btn_w[i], LM_RTTY_BTN_H, mlab, HH_F_TINY);
                break;
            }
            case 3:
                lmr.font_big = (uint8_t)(lmr.font_big ? 0 : 1);
                lm_rtty_draw_text(true);
                lm_tap_flash((uint16_t)x, LM_RTTY_BTN_Y, lm_rtty_btn_w[i], LM_RTTY_BTN_H, "FONT/SIZE", HH_F_TINY);
                break;
            default:
                RttyDwd_Clear();
                lmr.txt_valid = 0;
                lm_rtty_draw_text(true);
                lm_tap_flash((uint16_t)x, LM_RTTY_BTN_Y, lm_rtty_btn_w[i], LM_RTTY_BTN_H, "CLEAR", HH_F_TINY);
                break;
            }
            return;
        }
    }
}

bool UiModern_RttyActive(void)
{
    return lm.active && lm.screen == LM_SCREEN_RTTY;
}

/* =====================================================================================
 **   NAVTEX page (LM_SCREEN_NAVTEX): decodes the maritime NAVTEX broadcasts        **
 **   (SITOR-B / FEC, 100 Bd, 170 Hz shift, CCIR 476 4-of-7) on the current SSB     **
 **   audio, tapping the same 12 kHz decimated audio as the FT8 / SSTV / WSPR RX /  **
 **   RTTY pages (decoder in drivers/navtex/navtex.c). The tone pair is found       **
 **   automatically, the text scrolls in the black terminal box. Buttons: BACK,     **
 **   TUNE (next NAVTEX frequency), CLEAR; the frequency encoder steps through the  **
 **   same NAVTEX frequency list (only these are selectable).                       **
 ** ===================================================================================== */
#define LM_NAV_BTN_Y       197
#define LM_NAV_BTN_H       36
#define LM_NAV_BTN_NUM     3
#define LM_NAV_BTN_X0      28
#define LM_NAV_BTN_GAP     4
#define LM_NAV_LINES       9
#define LM_NAV_COLS        43
static const uint8_t lm_nav_btn_w[LM_NAV_BTN_NUM] = { 80, 84, 80 };
/* NAVTEX frequencies; dial = RF - 1.5 kHz so the FSK tones (+-85 Hz) sit around 1.5 kHz in
   the USB audio: 490 kHz (national language), 518 kHz (English international), 4209.5 kHz
   (tropical). Only these frequencies are selectable (TUNE button / frequency encoder). */
static const uint32_t lm_nav_freqs[] = { 488500u, 516500u, 4208000u };
#define LM_NAV_FREQ_N ((int)(sizeof(lm_nav_freqs) / sizeof(lm_nav_freqs[0])))

static struct {
    uint32_t last_tick;
    char     st_sig[64];
    char     freq_sig[28];
    uint32_t txt_hash;
    uint8_t  txt_valid;
    uint8_t  pend;
    int16_t  pend_steps;
} lmn;

static uint16_t lm_nav_btn_x(int i)
{
    uint16_t x = LM_NAV_BTN_X0;
    for (int k = 0; k < i; k++) x = (uint16_t)(x + lm_nav_btn_w[k] + LM_NAV_BTN_GAP);
    return x;
}

static void lm_nav_buttons_draw(void)
{
    for (int i = 0; i < LM_NAV_BTN_NUM; i++) {
        const uint16_t x = lm_nav_btn_x(i), w = lm_nav_btn_w[i];
        const char* lab = (i == 0) ? "BACK" : (i == 1) ? "TUNE" : "CLEAR";
        lm_round_panel(x, LM_NAV_BTN_Y, w, LM_NAV_BTN_H, 5, LM_COL_BTNBRD, LM_COL_BTN, LM_COL_BG);
        lm_text_c(x, (uint16_t)(LM_NAV_BTN_Y + (LM_NAV_BTN_H - 12) / 2), w, lab, LM_COL_BTNTXT, LM_COL_BTN, HH_F_SMALL);
    }
}

static void lm_nav_draw_freq(bool force)
{
    char fs[16], bname[10], txt[32], fld[32];
    hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    snprintf(bname, sizeof(bname), "%s", (b != NULL && b->name != NULL) ? b->name : "");
    snprintf(txt, sizeof(txt), "%s %s", fs, bname);
    if (!force && strcmp(txt, lmn.freq_sig) == 0) return;
    snprintf(lmn.freq_sig, sizeof(lmn.freq_sig), "%s", txt);
    lm_pad_field(fld, sizeof(fld), txt, 14);
    lm_text((uint16_t)(314 - 14 * 8), 16, fld, LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);
}

static void lm_nav_draw_status(bool force)
{
    navtex_status_t st;
    Navtex_Status(&st);
    char tail[40], line[64], fld[52], sig[64];
    if (st.locked) snprintf(tail, sizeof(tail), "tone %u Hz LOCKED%s", (unsigned)st.centre_hz, st.polarity ? " R" : "");
    else snprintf(tail, sizeof(tail), "tone %u Hz  searching", (unsigned)st.centre_hz);
    snprintf(line, sizeof(line), "%s  %s", "100 Bd 170 Hz  SITOR-B", tail);
    snprintf(sig, sizeof(sig), "%u|%s", st.locked ? LM_COL_GREEN : LM_COL_LABEL, line);
    if (!force && strcmp(sig, lmn.st_sig) == 0) return;
    snprintf(lmn.st_sig, sizeof(lmn.st_sig), "%s", sig);
    lm_pad_field(fld, sizeof(fld), line, 44);
    lm_text(6, 36, fld, st.locked ? LM_COL_GREEN : LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
}

static void lm_nav_draw_text(bool force)
{
    /* the raw/lines/shown buffers of the RTTY page are reused (only one decoder page is open) */
    lm_term_rows = 9;
    lm_term_cols = 43;
    lm_term_font = HH_F_TINY;
    lm_term_step = 14;
    lm_term_y0 = 50;
    if (force) lm_term_reset();
    char* raw = lm_rtty_raw;
    Navtex_GetText(raw, NAVTEX_TEXT_MAX + 1);
    navtex_status_t st;
    Navtex_Status(&st);
    lm_term_feed(raw, st.chars);
    lm_term_draw(force, LM_COL_TEXT, LM_COL_SPECBG);
}

static void lm_nav_draw_all(void)
{
    lmn.last_tick = ts.sysclock;
    lmn.st_sig[0] = 0;
    lmn.freq_sig[0] = 0;
    lmn.txt_valid = 0;
    memset(lm_rtty_shown, 0, sizeof(lm_rtty_shown));
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    hh_begin();
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    lm_round_rect(4, 48, 312, 140, 4, LM_COL_CARDBRD);
    lm_round_rect(5, 49, 310, 138, 3, LM_COL_SPECBG);
    hh_end();
    lm_text(6, 16, "NAVTEX", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_nav_draw_freq(true);
    lm_nav_buttons_draw();
    lm_nav_draw_status(true);
    lm_nav_draw_text(true);
}

static void lm_nav_apply(uint32_t pick)
{
    df.tune_new = pick;
    lm_ft8_force_usb_12k();
    Navtex_Clear();
    lmn.txt_valid = 0;
    lmn.last_tick = ts.sysclock - 10u;      /* redraw on the next main-loop tick */
}

/* move to the next (dir > 0) or previous (dir < 0) NAVTEX frequency (ascending list, wrap) */
static void lm_nav_step(int dir)
{
    const uint32_t cur = df.tune_new;
    int near = -1;
    for (int i = 0; i < LM_NAV_FREQ_N; i++) {
        if (cur > lm_nav_freqs[i] - 3000u && cur < lm_nav_freqs[i] + 3000u) { near = i; break; }
    }
    uint32_t pick;
    if (near >= 0) {
        pick = lm_nav_freqs[(near + ((dir >= 0) ? 1 : -1) + LM_NAV_FREQ_N) % LM_NAV_FREQ_N];
    } else if (dir >= 0) {
        pick = lm_nav_freqs[0];
        for (int i = 0; i < LM_NAV_FREQ_N; i++) {
            if (cur < lm_nav_freqs[i]) { pick = lm_nav_freqs[i]; break; }
        }
    } else {
        pick = lm_nav_freqs[LM_NAV_FREQ_N - 1];
        for (int i = LM_NAV_FREQ_N - 1; i >= 0; i--) {
            if (cur > lm_nav_freqs[i]) { pick = lm_nav_freqs[i]; break; }
        }
    }
    lm_nav_apply(pick);
}

/* frequency encoder on the NAVTEX page: steps through the NAVTEX frequencies only */
bool UiModern_NavtexEncoderStep(int8_t dir)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_NAVTEX || dir == 0) return false;
    /* audio ISR context: defer the step + redraw to lm_navtex_tick (main loop) */
    lmn.pend_steps += dir;
    lmn.pend = 1;
    return true;
}

static void lm_nav_fs_apply(uint8_t arg, uint8_t arg2)
{
    (void)arg2;
    if (arg < LM_NAV_FREQ_N) lm_nav_apply(lm_nav_freqs[arg]);
}

static void lm_nav_redraw(void)
{
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    hh_begin();
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    lm_round_rect(4, 48, 312, 140, 4, LM_COL_CARDBRD);
    lm_round_rect(5, 49, 310, 138, 3, LM_COL_SPECBG);
    hh_end();
    lm_text(6, 16, "NAVTEX", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_nav_draw_freq(true);
    lm_nav_buttons_draw();
    lm_nav_draw_status(true);
    memset(lm_rtty_shown, 0, sizeof(lm_rtty_shown));
    lm_nav_draw_text(false);
}

static const char* const lm_nav_fs_names[LM_NAV_FREQ_N] = {
    "490 kHz  NATIONAL  dial 488.5",
    "518 kHz  INTERNATIONAL  dial 516.5",
    "4209.5 kHz  TROPICAL  dial 4208.0",
};

static void lm_nav_fs_get(int idx, char* text, size_t n, uint32_t* freq, uint8_t* arg, uint8_t* arg2)
{
    if (idx < 0 || idx >= LM_NAV_FREQ_N) return;
    snprintf(text, n, "%s", lm_nav_fs_names[idx]);
    *freq = lm_nav_freqs[idx];
    *arg = (uint8_t)idx;
    *arg2 = 0;
}

static void lm_nav_open_fsel(void)
{
    lm_fsel_open(LM_SCREEN_NAVTEX, "NAVTEX FREQUENCIES", LM_NAV_FREQ_N, lm_nav_fs_get, lm_nav_fs_apply);
    lm_fsel_draw();
}

static void lm_navtex_tick(void)
{
    if (lmn.pend) {
        lmn.pend = 0;
        int s = lmn.pend_steps;
        lmn.pend_steps = 0;
        if (s > 15) s = 15;
        if (s < -15) s = -15;
        const int dir = (s >= 0) ? 1 : -1;
        const int n = (s >= 0) ? s : -s;
        for (int k = 0; k < n; k++) lm_nav_step(dir);
        lmn.last_tick = ts.sysclock - 10u;
    }
    Navtex_Task();
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lmn.last_tick) < 10U) return;      /* 100 ms refresh */
    lmn.last_tick = now;
    lm_draw_top(false);
    if (fsel.active) return;
    lm_nav_draw_freq(false);
    lm_nav_draw_status(false);
    lm_nav_draw_text(false);
}

static void lm_navtex_open(void)
{
    if (lm.screen != LM_SCREEN_MENU) return;
    lm_dec_save_ham();
    if (ts.txrx_mode != TRX_MODE_TX) lm_ft8_force_usb_12k();
    lm.screen = LM_SCREEN_NAVTEX;
    Navtex_Start();
    lm_nav_draw_all();
}

static void lm_navtex_close(void)
{
    Navtex_Stop();
    lm_ft8_close();
}

static void lm_navtex_touch(int px, int py, bool long_press)
{
    if (fsel.active) {
        if (lm_fsel_touch(px, py)) lm_nav_redraw();
        return;
    }
    if (long_press) return;
    /* tap the frequency in the header: list of NAVTEX frequencies */
    if (py >= 13 && py < 31 && px >= 180) {
        lm_nav_open_fsel();
        return;
    }
    if (py < LM_NAV_BTN_Y || py >= LM_NAV_BTN_Y + LM_NAV_BTN_H) return;
    for (int i = 0; i < LM_NAV_BTN_NUM; i++) {
        const int x = (int)lm_nav_btn_x(i);
        if (px >= x && px < x + (int)lm_nav_btn_w[i]) {
            switch (i) {
            case 0: lm_navtex_close(); return;
            case 1:
                lm_nav_step(+1);
                lm_nav_draw_freq(true);
                lm_tap_flash((uint16_t)x, LM_NAV_BTN_Y, lm_nav_btn_w[i], LM_NAV_BTN_H, "TUNE", HH_F_SMALL);
                break;
            default:
                Navtex_Clear();
                lmn.txt_valid = 0;
                lm_nav_draw_text(true);
                lm_tap_flash((uint16_t)x, LM_NAV_BTN_Y, lm_nav_btn_w[i], LM_NAV_BTN_H, "CLEAR", HH_F_SMALL);
                break;
            }
            return;
        }
    }
}

bool UiModern_NavtexActive(void)
{
    return lm.active && lm.screen == LM_SCREEN_NAVTEX;
}

/* =====================================================================================
 **   CW BEACON page (LM_SCREEN_CWBEACON): automatic CW beacon ("VVV DE <call> <grid>").
 **   Transmits one of the six CW MESSAGES slots (edited on the CW MESSAGES page) at a
 **   fixed interval (1 / 3 / 5 / 10 / 15 minutes) aligned to the UTC clock: the first
 **   transmission starts at the next UTC minute boundary that is a multiple of the
 **   interval (e.g. :00, :03, :06 for 3 minutes), then one every interval while armed.
 **   The keyer path is the same as for the CW messages (digi TX buffer + CW keyer + PTT;
 **   radio PWR and CW WPM settings apply). The beacon keeps running when the page is
 **   left - the status bar shows "BCN" (amber = armed, red = on air) on every screen and
 **   tapping it on the main screen reopens this page. STOP disarms, leaving the modern
 **   screen / entering the classic menu aborts it, power off clears it (armed is not
 **   saved). Persisted settings: ts.cw_beacon_slot (EEPROM 911), ts.cw_beacon_int_idx
 **   (EEPROM 912). Opened from the "CW BEACON" tile in the tile menu (page 2).
 ** ===================================================================================== */
#define LM_CWB_MSG_Y       34
#define LM_CWB_MSG_H       40
#define LM_CWB_INT_Y       77
#define LM_CWB_INT_H       36
#define LM_CWB_ST_Y        116
#define LM_CWB_ST_H        82
#define LM_CWB_BTN_Y       204
#define LM_CWB_BTN_H       32
#define LM_CWB_BTN_W       98
#define LM_CWB_BTN_X0      9
#define LM_CWB_BTN_GAP     4
#define LM_CWB_BTN_NUM     3

static const uint8_t lm_cwb_intervals[5] = { 1, 3, 5, 10, 15 };
#define LM_CWB_INT_N ((uint8_t)(sizeof(lm_cwb_intervals) / sizeof(lm_cwb_intervals[0])))

/* UTC time of day in milliseconds (10 ms resolution) */
static uint32_t lm_utc_day_ms(void)
{
    uint8_t h = 0, m = 0, s = 0;
    UiSwClock_GetUtc(NULL, NULL, NULL, &h, &m, &s);
    const uint32_t msf = (uint32_t)UiSwClock_GetMsFrac();
    return (((uint32_t)h * 60u + (uint32_t)m) * 60u + (uint32_t)s) * 1000u + msf;
}

static uint8_t lm_cwb_int_idx(void)
{
    return (ts.cw_beacon_int_idx < LM_CWB_INT_N) ? ts.cw_beacon_int_idx : (uint8_t)1;
}

static uint32_t lm_cwb_period_ms(void)
{
    return (uint32_t)lm_cwb_intervals[lm_cwb_int_idx()] * 60000u;
}

static void lm_cwb_msg_text(char* out, size_t n)
{
    if (n == 0) return;
    out[0] = 0;
    if (ts.cw_beacon_slot >= CW_MSG_COUNT) return;
    lm_cwmsg_read_slot(ts.cw_beacon_slot, out, n);
}

/* why the beacon cannot transmit right now ("" = ready): shown in the status card and
   checked before arming / TX NOW, so an empty slot or the straight keyer never arms a
   silent beacon */
static void lm_cwb_check(char* why, size_t n)
{
    char txt[CW_MSG_LEN + 2];
    if (n == 0) return;
    why[0] = 0;
    lm_cwb_msg_text(txt, sizeof(txt));
    if (txt[0] == 0) snprintf(why, n, "%s", "EMPTY - edit message in CW MESSAGES");
    else if (ts.cw_keyer_mode == CW_KEYER_MODE_STRAIGHT) snprintf(why, n, "%s", "KEYER STRAIGHT - set iambic keyer");
    else if (RadioManagement_IsTxDisabled()) snprintf(why, n, "%s", "TX DISABLED (practice mode)");
}

/* write a setting immediately (like the CW message editor) so a sudden power loss does not
   lose it; the normal save at power off writes it anyway */
static void lm_cwb_save_cfg(uint16_t id, uint16_t v)
{
    if (ts.configstore_in_use == CONFIGSTORE_IN_USE_FLASH || ts.configstore_in_use == CONFIGSTORE_IN_USE_I2C) {
        ConfigStorage_WriteVariable(id, v);
    }
}

static void lm_cwb_draw_static(void)
{
    hh_begin();
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    hh_end();
    lm_text(6, 16, "CW BEACON", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
}

static void lm_cwb_draw_header(bool force)
{
    char right[12], sig[32], fld[16];
    uint16_t col = LM_COL_LABEL;
    if (cwb.tx_active) { snprintf(right, sizeof(right), "%s", "ON AIR"); col = LM_COL_RED; }
    else if (cwb.armed) { snprintf(right, sizeof(right), "%s", "ARMED"); col = LM_COL_VALUE; }
    else snprintf(right, sizeof(right), "%s", "IDLE");
    snprintf(sig, sizeof(sig), "%s|%u", right, (unsigned)col);
    if (!force && strcmp(sig, cwb.hdr_sig) == 0) return;
    snprintf(cwb.hdr_sig, sizeof(cwb.hdr_sig), "%s", sig);
    lm_pad_field(fld, sizeof(fld), right, 9);
    lm_text((uint16_t)(314 - 9 * 8), 16, fld, col, LM_COL_TITLE, HH_F_SMALL);
}

/* message slot card (tap = next slot): slot number, CW speed and the message text */
static void lm_cwb_draw_msg(bool force)
{
    char txt[CW_MSG_LEN + 2], sig[CW_MSG_LEN + 32], fld[20], tmp[24];
    lm_cwb_msg_text(txt, sizeof(txt));
    snprintf(sig, sizeof(sig), "%u|%s|%u", (unsigned)ts.cw_beacon_slot, txt, (unsigned)(ts.cw_keyer_speed & 0xFF));
    if (!force && strcmp(sig, cwb.msg_sig) == 0) return;
    snprintf(cwb.msg_sig, sizeof(cwb.msg_sig), "%s", sig);
    lm_round_panel(6, LM_CWB_MSG_Y, 308, LM_CWB_MSG_H, 4, LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    snprintf(tmp, sizeof(tmp), "MESSAGE %u/%u", (unsigned)(ts.cw_beacon_slot + 1u), (unsigned)CW_MSG_COUNT);
    lm_pad_field(fld, sizeof(fld), tmp, 18);
    lm_text(14, (uint16_t)(LM_CWB_MSG_Y + 4), fld, LM_COL_VALUE, LM_COL_CARD, HH_F_TINY);
    snprintf(tmp, sizeof(tmp), "CW %u WPM", (unsigned)(ts.cw_keyer_speed & 0xFF));
    lm_pad_field(fld, sizeof(fld), tmp, 9);
    lm_text((uint16_t)(314 - 6 - 9 * 7), (uint16_t)(LM_CWB_MSG_Y + 4), fld, LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    if (txt[0]) {
        lm_text(14, (uint16_t)(LM_CWB_MSG_Y + 18), txt, LM_COL_TEXT, LM_COL_CARD, HH_F_TINY);
    } else {
        lm_text(14, (uint16_t)(LM_CWB_MSG_Y + 18), "(empty - edit in CW MESSAGES)", LM_COL_ORANGE, LM_COL_CARD, HH_F_TINY);
    }
}

/* interval card (tap = next interval: 1 / 3 / 5 / 10 / 15 minutes) */
static void lm_cwb_draw_int(bool force)
{
    char val[16], fld[20], sig[16];
    const uint16_t iv = (uint16_t)lm_cwb_intervals[lm_cwb_int_idx()];
    snprintf(val, sizeof(val), "%u MIN", (unsigned)iv);
    snprintf(sig, sizeof(sig), "%u", (unsigned)iv);
    if (!force && strcmp(sig, cwb.int_sig) == 0) return;
    snprintf(cwb.int_sig, sizeof(cwb.int_sig), "%s", sig);
    lm_round_panel(6, LM_CWB_INT_Y, 308, LM_CWB_INT_H, 4, LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    lm_text(14, (uint16_t)(LM_CWB_INT_Y + 4), "INTERVAL", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
    lm_pad_field(fld, sizeof(fld), "TAP TO CHANGE", 13);
    lm_text((uint16_t)(314 - 6 - 13 * 7), (uint16_t)(LM_CWB_INT_Y + 4), fld, LM_COL_DIMTXT, LM_COL_CARD, HH_F_TINY);
    lm_pad_field(fld, sizeof(fld), val, 8);
    lm_text(14, (uint16_t)(LM_CWB_INT_Y + 17), fld, LM_COL_TEXT, LM_COL_CARD, HH_F_SMALL);
    lm_pad_field(fld, sizeof(fld), "UTC ALIGNED", 11);
    lm_text((uint16_t)(314 - 6 - 11 * 7), (uint16_t)(LM_CWB_INT_Y + 19), fld, LM_COL_CYAN, LM_COL_CARD, HH_F_TINY);
}

/* one opaque fixed-width line of the status card: redrawn only when its text/colour changes */
static void lm_cwb_line(uint16_t x, uint16_t y, const char* txt, uint16_t fg, uint8_t font, int width,
                        char* sig, size_t sn)
{
    char cs[96], fld[64];
    snprintf(cs, sizeof(cs), "%u|%s", (unsigned)fg, txt);
    if (strcmp(cs, sig) == 0) return;
    snprintf(sig, sn, "%s", cs);
    lm_pad_field(fld, sizeof(fld), txt, width);
    lm_text(x, y, fld, fg, LM_COL_CARD, font);
}

static void lm_cwb_draw_status(bool force)
{
    if (force) {
        cwb.st1_sig[0] = 0; cwb.st2_sig[0] = 0; cwb.st3_sig[0] = 0; cwb.st4_sig[0] = 0;
    }
    const uint32_t period = lm_cwb_period_ms();
    const uint32_t now = lm_utc_day_ms();
    const uint32_t pidx = now / period;
    const uint32_t next_ms = (pidx + 1u) * period;
    const uint32_t rem_ms = next_ms - now;
    const uint32_t rem_s = (rem_ms + 999u) / 1000u;

    char s1[16], s1r[16], s2[24], why[56], s3[56], s4[56];
    uint16_t c1 = LM_COL_LABEL, c1r = LM_COL_LABEL, c2 = LM_COL_DIMTXT, c4 = LM_COL_DIMTXT;
    if (cwb.tx_active) {
        uint32_t el = (now >= cwb.tx_start_ms) ? (now - cwb.tx_start_ms) : (now + 86400000u - cwb.tx_start_ms);
        const uint32_t es = el / 1000u;
        snprintf(s1, sizeof(s1), "TRANSMITTING");
        snprintf(s1r, sizeof(s1r), "TX %02u:%02u", (unsigned)(es / 60u), (unsigned)(es % 60u));
        c1 = LM_COL_RED;
        c1r = LM_COL_RED;
        snprintf(s2, sizeof(s2), "TX  %02u:%02u", (unsigned)(es / 60u), (unsigned)(es % 60u));
        c2 = LM_COL_RED;
    } else if (cwb.armed) {
        const uint32_t nm = next_ms % 86400000u;
        snprintf(s1, sizeof(s1), "ARMED");
        snprintf(s1r, sizeof(s1r), "NEXT %02u:%02u:%02u", (unsigned)(nm / 3600000u),
                 (unsigned)((nm / 60000u) % 60u), (unsigned)((nm / 1000u) % 60u));
        c1 = LM_COL_GREEN;
        c1r = LM_COL_VALUE;
        snprintf(s2, sizeof(s2), "IN  %02u:%02u", (unsigned)(rem_s / 60u), (unsigned)(rem_s % 60u));
        c2 = LM_COL_VALUE;
    } else {
        snprintf(s1, sizeof(s1), "IDLE");
        s1r[0] = 0;
        c1 = LM_COL_LABEL;
        c1r = LM_COL_LABEL;
        snprintf(s2, sizeof(s2), "--:--");
        c2 = LM_COL_DIMTXT;
    }

    /* line 1: state (left) + next slot time / TX elapsed (right), 8x12 bold, 13-char fields */
    {
        char cs[96], f1[20], f2[20];
        snprintf(cs, sizeof(cs), "%u|%s|%u|%s", (unsigned)c1, s1, (unsigned)c1r, s1r);
        if (force || strcmp(cs, cwb.st1_sig) != 0) {
            snprintf(cwb.st1_sig, sizeof(cwb.st1_sig), "%s", cs);
            lm_pad_field(f1, sizeof(f1), s1, 13);
            lm_text(14, (uint16_t)(LM_CWB_ST_Y + 6), f1, c1, LM_COL_CARD, HH_F_SMALL);
            lm_pad_field(f2, sizeof(f2), s1r, 13);
            lm_text(210, (uint16_t)(LM_CWB_ST_Y + 6), f2, c1r, LM_COL_CARD, HH_F_SMALL);
        }
    }
    /* line 2: big countdown (12x12) */
    lm_cwb_line(14, (uint16_t)(LM_CWB_ST_Y + 26), s2, c2, HH_F_MID, 12, cwb.st2_sig, sizeof(cwb.st2_sig));
    /* line 3: static hint, line 4: warning or state hint */
    snprintf(s3, sizeof(s3), "%s", "TX USES RADIO PWR AND CW WPM SETTINGS");
    lm_cwb_check(why, sizeof(why));
    if (why[0]) {
        snprintf(s4, sizeof(s4), "%s", why);
        c4 = LM_COL_ORANGE;
    } else if (cwb.armed) {
        snprintf(s4, sizeof(s4), "%s", "ARMED: KEEPS RUNNING WHEN PAGE IS CLOSED");
        c4 = LM_COL_CYAN;
    } else {
        snprintf(s4, sizeof(s4), "%s", "START: FIRST TX AT NEXT UTC MINUTE");
        c4 = LM_COL_DIMTXT;
    }
    lm_cwb_line(14, (uint16_t)(LM_CWB_ST_Y + 46), s3, LM_COL_DIMTXT, HH_F_TINY, 42, cwb.st3_sig, sizeof(cwb.st3_sig));
    lm_cwb_line(14, (uint16_t)(LM_CWB_ST_Y + 60), s4, c4, HH_F_TINY, 42, cwb.st4_sig, sizeof(cwb.st4_sig));
}

static void lm_cwb_btn_label(int i, char* out, size_t n)
{
    switch (i) {
    case 0: snprintf(out, n, "%s", cwb.armed ? "STOP" : "START"); break;
    case 1: snprintf(out, n, "%s", (cwb.tx_active && !cwb.armed) ? "STOP TX" : "TX NOW"); break;
    default: snprintf(out, n, "%s", "BACK"); break;
    }
}

static void lm_cwb_draw_button(int i, bool force)
{
    char lab[12], sig[24];
    lm_cwb_btn_label(i, lab, sizeof(lab));
    const uint8_t lit = (uint8_t)((i == 0 && cwb.armed) || (i == 1 && cwb.tx_active && !cwb.armed));
    snprintf(sig, sizeof(sig), "%s|%u", lab, (unsigned)lit);
    if (!force && strcmp(sig, cwb.btn_sig[i]) == 0) return;
    snprintf(cwb.btn_sig[i], sizeof(cwb.btn_sig[i]), "%s", sig);
    uint16_t x = LM_CWB_BTN_X0;
    for (int k = 0; k < i; k++) x = (uint16_t)(x + LM_CWB_BTN_W + LM_CWB_BTN_GAP);
    const uint16_t ty = (uint16_t)(LM_CWB_BTN_Y + (LM_CWB_BTN_H - 12) / 2);
    if (lit) {
        lm_round_panel(x, LM_CWB_BTN_Y, LM_CWB_BTN_W, LM_CWB_BTN_H, 5, LM_COL_VALUE, LM_COL_VALUE, LM_COL_BG);
        lm_text_c(x, ty, LM_CWB_BTN_W, lab, LM_COL_BG, LM_COL_VALUE, HH_F_SMALL);
    } else {
        lm_round_panel(x, LM_CWB_BTN_Y, LM_CWB_BTN_W, LM_CWB_BTN_H, 5, LM_COL_BTNBRD, LM_COL_BTN, LM_COL_BG);
        lm_text_c(x, ty, LM_CWB_BTN_W, lab, LM_COL_BTNTXT, LM_COL_BTN, HH_F_SMALL);
    }
}

static void lm_cwb_draw_buttons(bool force)
{
    for (int i = 0; i < LM_CWB_BTN_NUM; i++) lm_cwb_draw_button(i, force);
}

/* stop the transmission (if ours) and disarm */
static void lm_cwb_stop(void)
{
    cwb.armed = 0;
    if (cwb.tx_active) {
        DigiModes_TxBufferReset();
        if (ts.txrx_mode == TRX_MODE_TX) RadioManagement_Request_TxOff();
        cwb.tx_active = 0;
    }
}

/* full abort: leaving the modern screen / entering the classic menu */
static void lm_cwb_abort(void)
{
    lm_cwb_stop();
}

static void lm_cwb_arm(void)
{
    char why[56];
    if (cwb.armed) return;
    lm_cwb_check(why, sizeof(why));
    if (why[0]) return;                     /* cannot transmit: the status card shows the reason */
    cwb.last_fire_period = lm_utc_day_ms() / lm_cwb_period_ms();
    cwb.armed = 1;
    if (ts.txrx_mode != TRX_MODE_TX && ts.dmod_mode != DEMOD_CW) UiDriver_SetDemodMode(DEMOD_CW);
}

static void lm_cwb_tx_now(void)
{
    char why[56], txt[CW_MSG_LEN + 2];
    if (cwb.tx_active || ts.txrx_mode == TRX_MODE_TX) return;
    lm_cwb_check(why, sizeof(why));
    if (why[0]) return;
    lm_cwb_msg_text(txt, sizeof(txt));
    if (lm_cw_send_text(txt) == 0) {
        cwb.tx_active = 1;
        cwb.rx_since = 0;
        cwb.tx_start_ms = lm_utc_day_ms();
    }
}

/* beacon scheduler: runs on every pass of UiModern_Tick while the modern screen is active
   (any page - the beacon keeps running in the background). On each UTC slot boundary
   (minute multiple of the interval) the selected message is sent once. The boundary index
   (UTC day ms / period) makes it fire exactly once per slot even if a pass is late; if the
   radio is busy transmitting (manual TX, another message) the slot is skipped. */
static void lm_cwb_service(void)
{
    const uint32_t now_sys = ts.sysclock;
    if (now_sys == cwb.svc_tick) return;            /* 10 ms resolution is plenty */
    cwb.svc_tick = now_sys;
    if (cwb.tx_active) {
        if (ts.txrx_mode == TRX_MODE_TX) {
            cwb.rx_since = 0;
        } else if (!DigiModes_TxBufferHasData()) {
            cwb.tx_active = 0;                      /* message sent completely, radio is back in RX */
        } else if (cwb.rx_since == 0) {
            cwb.rx_since = now_sys;
        } else if ((uint32_t)(now_sys - cwb.rx_since) > 300u) {
            /* TX did not engage for 3 s (PTT refused?): never stay stuck with a busy buffer */
            DigiModes_TxBufferReset();
            cwb.tx_active = 0;
        }
    }
    if (!cwb.armed) return;
    const uint32_t period = lm_cwb_period_ms();
    const uint32_t now = lm_utc_day_ms();
    const uint32_t pidx = now / period;
    if (pidx == cwb.last_fire_period) return;
    cwb.last_fire_period = pidx;                    /* one shot per UTC slot boundary */
    if (cwb.tx_active || ts.txrx_mode != TRX_MODE_RX) return;
    char why[56], txt[CW_MSG_LEN + 2];
    lm_cwb_check(why, sizeof(why));
    if (why[0]) return;
    lm_cwb_msg_text(txt, sizeof(txt));
    if (lm_cw_send_text(txt) == 0) {
        cwb.tx_active = 1;
        cwb.rx_since = 0;
        cwb.tx_start_ms = now;
    }
}

static void lm_cwb_tick(void)
{
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - cwb.last_tick) < 10u) return;     /* 100 ms page refresh */
    cwb.last_tick = now;
    lm_draw_top(false);
    lm_cwb_draw_header(false);
    lm_cwb_draw_msg(false);
    lm_cwb_draw_int(false);
    lm_cwb_draw_status(false);
    lm_cwb_draw_buttons(false);
}

static void lm_cwb_open(void)
{
    lm.screen = LM_SCREEN_CWBEACON;
    lmm.page = 1;                                   /* BACK returns to the tile menu page with our tile */
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    cwb.last_tick = 0;
    cwb.hdr_sig[0] = 0; cwb.msg_sig[0] = 0; cwb.int_sig[0] = 0;
    cwb.st1_sig[0] = 0; cwb.st2_sig[0] = 0; cwb.st3_sig[0] = 0; cwb.st4_sig[0] = 0;
    for (int i = 0; i < LM_CWB_BTN_NUM; i++) cwb.btn_sig[i][0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_cwb_draw_static();
    lm_round_panel(6, LM_CWB_ST_Y, 308, LM_CWB_ST_H, 4, LM_COL_CARDBRD, LM_COL_CARD, LM_COL_BG);
    lm_cwb_draw_header(true);
    lm_cwb_draw_msg(true);
    lm_cwb_draw_int(true);
    lm_cwb_draw_status(true);
    lm_cwb_draw_buttons(true);
}

static void lm_cwb_close(void)
{
    lm_return_to_menu();            /* the beacon keeps running if it is armed (BCN in the status bar) */
}

static void lm_cwb_touch(int px, int py, bool long_press)
{
    if (long_press) return;
    if (py >= LM_CWB_MSG_Y && py < LM_CWB_MSG_Y + LM_CWB_MSG_H) {
        ts.cw_beacon_slot = (uint8_t)((ts.cw_beacon_slot + 1u) % CW_MSG_COUNT);
        lm_cwb_save_cfg(EEPROM_CW_BEACON_SLOT, ts.cw_beacon_slot);
        lm_cwb_draw_msg(true);
        lm_cwb_draw_status(true);
        return;
    }
    if (py >= LM_CWB_INT_Y && py < LM_CWB_INT_Y + LM_CWB_INT_H) {
        ts.cw_beacon_int_idx = (uint8_t)((lm_cwb_int_idx() + 1u) % LM_CWB_INT_N);
        lm_cwb_save_cfg(EEPROM_CW_BEACON_INT, ts.cw_beacon_int_idx);
        if (cwb.armed) cwb.last_fire_period = lm_utc_day_ms() / lm_cwb_period_ms();
        lm_cwb_draw_int(true);
        lm_cwb_draw_status(true);
        return;
    }
    if (py >= LM_CWB_BTN_Y && py < LM_CWB_BTN_Y + LM_CWB_BTN_H) {
        for (int i = 0; i < LM_CWB_BTN_NUM; i++) {
            const int x = LM_CWB_BTN_X0 + i * (LM_CWB_BTN_W + LM_CWB_BTN_GAP);
            if (px >= x && px < x + LM_CWB_BTN_W) {
                char lab_old[12];
                lm_cwb_btn_label(i, lab_old, sizeof(lab_old));
                switch (i) {
                case 0:
                    if (cwb.armed) lm_cwb_stop(); else lm_cwb_arm();
                    break;
                case 1:
                    if (cwb.tx_active) {
                        if (!cwb.armed) lm_cwb_stop();     /* "STOP TX": abort the manual TX NOW */
                    } else {
                        lm_cwb_tx_now();
                    }
                    break;
                default:
                    lm_cwb_close();
                    return;
                }
                lm_cwb_draw_header(true);
                lm_cwb_draw_status(true);
                lm_cwb_draw_buttons(true);
                lm_tap_flash((uint16_t)x, LM_CWB_BTN_Y, LM_CWB_BTN_W, LM_CWB_BTN_H, lab_old, HH_F_SMALL);
                return;
            }
        }
    }
}

/* =====================================================================================
 **   IBP BEACONS page (LM_SCREEN_IBP): International Beacon Project (NCDXF/IARU).
 **   18 beacons transmit in turn, 10 s each on 14.100 MHz in the order listed below
 **   (4U1UN at UTC minute :00, VE8AT at :00:10 ... YV5B at 02:50), then each beacon moves
 **   to the next band (18.110, 21.150, 24.930, 28.200 MHz) for the following 10 s slot -
 **   so at any moment there is one different beacon on the air on each of the 5 bands.
 **   The 3-minute cycle is locked to the UTC clock:
 **     slot = (UTC seconds of day mod 180) / 10                  (0..17)
 **     beacon on band b (0 = 14.100 ... 4 = 28.200) = (slot - b) mod 18
 **   The page shows the beacon on the air right now on every band (callsign + location +
 **   sequence number) with the slot number and the seconds left in the slot; the row of
 **   the band the radio is tuned to is highlighted amber. Tapping a row tunes the radio
 **   to that IBP frequency in CW (switching to the band when needed). Opened from the
 **   "IBP" tile in the tile menu (page 2); BACK returns to the tile menu.
 ** ===================================================================================== */
#define LM_IBP_HDR_Y      13
#define LM_IBP_ROW_Y0     52
#define LM_IBP_ROW_H      32
#define LM_IBP_ROW_GAP    2
#define LM_IBP_ROW_X      6
#define LM_IBP_ROW_W      308
#define LM_IBP_N          5
#define LM_IBP_NBEACONS   18
#define LM_IBP_BACK_X     268
#define LM_IBP_BACK_Y     15
#define LM_IBP_BACK_W     46
#define LM_IBP_BACK_H     15

static const struct {
    const char* band;
    const char* freq;       /* MHz with 3 decimals, as shown on the page */
    uint32_t    freq_hz;
    uint8_t     band_mode;
} lm_ibp_bands[LM_IBP_N] = {
    { "20m", "14.100", 14100000u, BAND_MODE_20 },
    { "17m", "18.110", 18110000u, BAND_MODE_17 },
    { "15m", "21.150", 21150000u, BAND_MODE_15 },
    { "12m", "24.930", 24930000u, BAND_MODE_12 },
    { "10m", "28.200", 28200000u, BAND_MODE_10 },
};

/* NCDXF/IARU beacon sequence: index = 10 s slot on 14.100 MHz at UTC minute :00 + 10 s * index */
static const struct { const char* call; const char* loc; } lm_ibp_list[LM_IBP_NBEACONS] = {
    { "4U1UN",  "United Nations, New York" },
    { "VE8AT",  "Eureka, Nunavut, Canada" },
    { "W6WX",   "Mt. Umunhum, California" },
    { "KH6RS",  "Maui, Hawaii" },
    { "ZL6B",   "Masterton, New Zealand" },
    { "VK6RBP", "Western Australia" },
    { "JA2IGY", "Japan" },
    { "RR9O",   "Novosibirsk, Russia" },
    { "VR2B",   "Hong Kong" },
    { "4S7B",   "Sri Lanka" },
    { "ZS6DN",  "South Africa" },
    { "5Z4B",   "Kenya" },
    { "4X6TU",  "Israel" },
    { "OH2B",   "Finland" },
    { "CS3B",   "Madeira, Portugal" },
    { "LU4AA",  "Argentina" },
    { "OA4B",   "Peru" },
    { "YV5B",   "Venezuela" },
};

static struct {
    uint32_t last_tick;
    char     st_sig[48];
    uint8_t  slot_seen;
    int8_t   cur_seen;
} ibp;

/* current IBP slot (0..17) and seconds left in it (1..10), from the UTC clock */
static void lm_ibp_calc(uint8_t* slot, uint8_t* rem_s)
{
    uint8_t h = 0, m = 0, s = 0;
    UiSwClock_GetUtc(NULL, NULL, NULL, &h, &m, &s);
    const uint32_t sod = ((uint32_t)h * 60u + (uint32_t)m) * 60u + (uint32_t)s;
    const uint32_t cyc = sod % 180u;
    if (slot != NULL) *slot = (uint8_t)(cyc / 10u);
    if (rem_s != NULL) *rem_s = (uint8_t)(10u - (cyc % 10u));
}

/* row of the IBP band the radio is currently tuned to (-1 = not an IBP band) */
static int lm_ibp_cur_row(void)
{
    const BandInfo* b = (ts.band != NULL) ? ts.band : ts.band_effective;
    if (b == NULL) return -1;
    for (int i = 0; i < LM_IBP_N; i++) {
        if (b->band_mode == (uint32_t)lm_ibp_bands[i].band_mode) return i;
    }
    return -1;
}

static uint8_t lm_ibp_beacon_on_band(uint8_t slot, int band_idx)
{
    return (uint8_t)(((unsigned)slot + (unsigned)LM_IBP_NBEACONS - (unsigned)band_idx) % (unsigned)LM_IBP_NBEACONS);
}

static void lm_ibp_draw_row(int i, uint8_t slot, int cur_row)
{
    const uint16_t y = (uint16_t)(LM_IBP_ROW_Y0 + i * (LM_IBP_ROW_H + LM_IBP_ROW_GAP));
    const bool cur = (i == cur_row);
    const uint8_t bidx = lm_ibp_beacon_on_band(slot, i);
    const uint16_t fill = cur ? LM_COL_VALUE : LM_COL_CARD;
    const uint16_t brd = cur ? LM_COL_TEXT : LM_COL_CARDBRD;
    const uint16_t fg = cur ? LM_COL_BG : LM_COL_TEXT;
    const uint16_t lab = cur ? LM_COL_BG : LM_COL_LABEL;
    const uint16_t callc = cur ? LM_COL_BG : LM_COL_VALUE;
    char seq[10];
    lm_round_panel(LM_IBP_ROW_X, y, LM_IBP_ROW_W, LM_IBP_ROW_H, 4, brd, fill, LM_COL_BG);
    lm_text((uint16_t)(LM_IBP_ROW_X + 8), (uint16_t)(y + 4), lm_ibp_bands[i].band, fg, fill, HH_F_SMALL);
    lm_text((uint16_t)(LM_IBP_ROW_X + 8), (uint16_t)(y + 19), lm_ibp_bands[i].freq, lab, fill, HH_F_TINY);
    lm_text((uint16_t)(LM_IBP_ROW_X + 62), (uint16_t)(y + 4), lm_ibp_list[bidx].call, callc, fill, HH_F_SMALL);
    lm_text((uint16_t)(LM_IBP_ROW_X + 62), (uint16_t)(y + 19), lm_ibp_list[bidx].loc, lab, fill, HH_F_TINY);
    snprintf(seq, sizeof(seq), "%u/18", (unsigned)(bidx + 1u));
    lm_text_r((uint16_t)(LM_IBP_ROW_X + LM_IBP_ROW_W - 8), (uint16_t)(y + 12), seq, lab, fill, HH_F_TINY);
}

static void lm_ibp_draw_rows(uint8_t slot)
{
    const int cur = lm_ibp_cur_row();
    ibp.cur_seen = (int8_t)cur;
    for (int i = 0; i < LM_IBP_N; i++) lm_ibp_draw_row(i, slot, cur);
}

static void lm_ibp_static(void)
{
    hh_begin();
    lm_fill(0, LM_IBP_HDR_Y, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, LM_IBP_HDR_Y, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    hh_end();
    lm_text(6, 16, "IBP BEACONS", LM_COL_TEXT, LM_COL_TITLE, HH_F_SMALL);
    lm_round_panel(LM_IBP_BACK_X, LM_IBP_BACK_Y, LM_IBP_BACK_W, LM_IBP_BACK_H, 4,
                   LM_COL_BTNBRD, LM_COL_BTN, LM_COL_TITLE);
    lm_text_c(LM_IBP_BACK_X, (uint16_t)(LM_IBP_BACK_Y + (LM_IBP_BACK_H - 8) / 2), LM_IBP_BACK_W,
              "BACK", LM_COL_BTNTXT, LM_COL_BTN, HH_F_TINY);
    lm_text_c(0, 226, LM_W, "TAP BAND = TUNE IBP FREQ IN CW", LM_COL_DIMTXT, LM_COL_BG, HH_F_TINY);
}

/* tune the radio to the IBP frequency of row i (CW); switches band when needed */
static bool lm_ibp_tune(int i)
{
    if (i < 0 || i >= LM_IBP_N) return false;
    if (ts.txrx_mode == TRX_MODE_TX) return false;
    const BandInfo* b = (ts.band != NULL) ? ts.band : ts.band_effective;
    const bool same = (b != NULL && b->band_mode == (uint32_t)lm_ibp_bands[i].band_mode);
    if (!same) {
        UiDriver_SelectBand(lm_ibp_bands[i].band_mode);
        b = (ts.band != NULL) ? ts.band : ts.band_effective;
        if (b == NULL || b->band_mode != (uint32_t)lm_ibp_bands[i].band_mode) return false;
    }
    df.tune_new = lm_ibp_bands[i].freq_hz;
    if (ts.dmod_mode != DEMOD_CW) UiDriver_SetDemodMode(DEMOD_CW);
    return true;
}

static void lm_ibp_tick(void)
{
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - ibp.last_tick) < 10u) return;     /* 100 ms refresh */
    ibp.last_tick = now;
    lm_draw_top(false);
    uint8_t slot = 0, rem = 0;
    lm_ibp_calc(&slot, &rem);
    const int cur = lm_ibp_cur_row();
    if (slot != ibp.slot_seen || cur != (int)ibp.cur_seen) {
        ibp.slot_seen = slot;
        lm_ibp_draw_rows(slot);
    }
    char f1[16], f2[16], tmp[16], st[48];
    snprintf(tmp, sizeof(tmp), "SLOT %02u/18", (unsigned)(slot + 1u));
    lm_pad_field(f1, sizeof(f1), tmp, 11);
    snprintf(tmp, sizeof(tmp), "NEXT %02us", (unsigned)rem);
    lm_pad_field(f2, sizeof(f2), tmp, 9);
    snprintf(st, sizeof(st), "%s|%s", f1, f2);
    if (strcmp(st, ibp.st_sig) != 0) {
        snprintf(ibp.st_sig, sizeof(ibp.st_sig), "%s", st);
        lm_text(8, 36, f1, LM_COL_VALUE, LM_COL_BG, HH_F_SMALL);
        lm_text((uint16_t)(314 - 9 * 8), 36, f2, LM_COL_LABEL, LM_COL_BG, HH_F_SMALL);
    }
}

static void lm_ibp_open(void)
{
    lm.screen = LM_SCREEN_IBP;
    lmm.page = 1;
    ibp.last_tick = 0;
    ibp.st_sig[0] = 0;
    ibp.slot_seen = 0xFF;
    ibp.cur_seen = -2;
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    lm_ibp_static();
    lm_ibp_tick();
}

static void lm_ibp_close(void)
{
    lm_return_to_menu();
}

static void lm_ibp_touch(int px, int py, bool long_press)
{
    if (long_press) return;
    if (py >= LM_IBP_HDR_Y && py < 31) {
        if (px >= LM_IBP_BACK_X - 2) lm_ibp_close();
        return;
    }
    for (int i = 0; i < LM_IBP_N; i++) {
        const int y = LM_IBP_ROW_Y0 + i * (LM_IBP_ROW_H + LM_IBP_ROW_GAP);
        if (px >= LM_IBP_ROW_X && px < LM_IBP_ROW_X + LM_IBP_ROW_W && py >= y && py < y + LM_IBP_ROW_H) {
            if (lm_ibp_tune(i)) {
                uint8_t slot = 0;
                lm_ibp_calc(&slot, NULL);
                ibp.slot_seen = slot;
                lm_ibp_draw_rows(slot);
            }
            return;
        }
    }
}

/* =====================================================================================
 **   HFDL page (LM_SCREEN_HFDL): receives aviation HFDL (ARINC 753) bursts in USB on
 **   the current frequency (signal centre at ~1440 Hz audio). The decoder (hfdl_rx.c)
 **   demodulates 300..1800 bps DPSK frames, decodes ground station squitters (station,
 **   UTC sync flag, TDMA frame index, system table version) and aircraft performance
 **   reports (flight id, lat/lon, UTC time, ICAO when a logon confirm was seen).
 **   The frequency in the header opens the list of all HFDL channels with their ground
 **   station names; TUNE / frequency encoder step through the same channel list.
 **   The aircraft table is drawn as a real table (grid lines delimit FLIGHT | LAT | LON |
 **   UTC | ID), holds 6 visible rows of the decoded list with the small encoders moving the
 **   amber cursor and scrolling through it; tapping a row (or pressing the encoder on the
 **   cursor row) opens an aircraft info card: flight, ICAO / AC ID, position + Maidenhead
 **   grid, distance/bearing from MY INFO, report UTC + age, ground station.
 **   Opened from the "HFDL" tile in the tile menu (page 2); BACK restores the HAM VFO.
 ** ===================================================================================== */
#define LM_HFDL_BTN_Y       199
#define LM_HFDL_BTN_H       35
#define LM_HFDL_BTN_NUM     4
#define LM_HFDL_BTN_X0      5
#define LM_HFDL_BTN_GAP     4
#define LM_HFDL_ROWS        6
/* aircraft table geometry: outer frame 8..312, header band 105..117, 6 row cells of 11 px
   (lines at 117, 128, 139, 150, 161, 172, 183); column separators at 56 / 108 / 166 / 236 */
#define LM_HFDL_TBL_X0      8
#define LM_HFDL_TBL_X1      312
#define LM_HFDL_TBL_Y0      105
#define LM_HFDL_HDR_H       12
#define LM_HFDL_CELL_H      11
#define LM_HFDL_ROW_Y0      (LM_HFDL_TBL_Y0 + LM_HFDL_HDR_H)
#define LM_HFDL_ROW_Y(i)    (LM_HFDL_ROW_Y0 + (i) * LM_HFDL_CELL_H)
#define LM_HFDL_TBL_Y1      LM_HFDL_ROW_Y(LM_HFDL_ROWS)
/* map view inside the lower card (aircraft positions on the world map) */
#define LM_HFDL_MAP_X       6
#define LM_HFDL_MAP_Y       94
#define LM_HFDL_MAP_W       308
#define LM_HFDL_MAP_H       93
static const uint8_t lm_hfdl_btn_w[LM_HFDL_BTN_NUM] = { 68, 84, 76, 68 };
static const uint16_t lm_hfdl_colx[5] = { LM_HFDL_TBL_X0, 56, 108, 166, 236 };
static const uint16_t lm_hfdl_colw[5] = { 48, 52, 58, 70, LM_HFDL_TBL_X1 - 236 };
static void lm_hfdl_draw_map(bool force);
static void lm_hfdl_draw_info(void);
static void lm_hfdl_info_open(int rank);
static void lm_hfdl_redraw(void);

static struct {
    uint32_t last_tick;
    char     st_sig[64];
    char     freq_sig[32];
    char     sq_sig[200];
    char     ac_sig[320];
    char     bar_sig[24];
    char     cyc_sig[24];
    char     map_sig[24];
    uint8_t  map_view;
    uint8_t  pend;
    int16_t  pend_steps;
    uint8_t  top;               /* first visible aircraft rank (scroll window) */
    uint8_t  sel;               /* cursor rank in the decoded list */
    uint8_t  sel_on;            /* encoder cursor shown */
    uint8_t  info_view;         /* aircraft info card open */
    char     sel_flight[8];     /* flight id under the cursor (kept across list updates) */
    hfdl_ac_t info_ac;          /* copy of the aircraft shown in the info card */
} lmh;

static uint16_t lm_hfdl_btn_x(int i)
{
    uint16_t x = LM_HFDL_BTN_X0;
    for (int k = 0; k < i; k++) x = (uint16_t)(x + lm_hfdl_btn_w[k] + LM_HFDL_BTN_GAP);
    return x;
}

static void lm_hfdl_buttons_draw(void)
{
    for (int i = 0; i < LM_HFDL_BTN_NUM; i++) {
        const uint16_t x = lm_hfdl_btn_x(i), w = lm_hfdl_btn_w[i];
        const char* lab = (i == 0) ? "BACK" : (i == 1) ? "TUNE" : (i == 2) ? "CLEAR" : (lmh.map_view ? "LIST" : "MAP");
        uint16_t brd = LM_COL_BTNBRD, fg = LM_COL_BTNTXT;
        if (i == 1 || i == 3) { brd = LM_COL_CYAN; fg = LM_COL_CYAN; }
        lm_round_panel(x, LM_HFDL_BTN_Y, w, LM_HFDL_BTN_H, 5, brd, LM_COL_BTN, LM_COL_BG);
        lm_text_c(x, (uint16_t)(LM_HFDL_BTN_Y + (LM_HFDL_BTN_H - 12) / 2), w, lab, fg, LM_COL_BTN, HH_F_SMALL);
    }
}

static void lm_hfdl_draw_freq(bool force)
{
    char fs[16], bname[10], txt[32], fld[32];
    hh_fmt_freq_dots(hh_display_freq(), fs, sizeof(fs));
    const BandInfo* b = (ts.band_effective != NULL) ? ts.band_effective : ts.band;
    snprintf(bname, sizeof(bname), "%s", (b != NULL && b->name != NULL) ? b->name : "");
    snprintf(txt, sizeof(txt), "%s %s", fs, bname);
    if (!force && strcmp(txt, lmh.freq_sig) == 0) return;
    snprintf(lmh.freq_sig, sizeof(lmh.freq_sig), "%s", txt);
    lm_pad_field(fld, sizeof(fld), txt, 14);
    lm_text((uint16_t)(314 - 14 * 8), 16, fld, LM_COL_VALUE, LM_COL_TITLE, HH_F_SMALL);
}

static void lm_hfdl_draw_status(bool force)
{
    hfdl_status_t st;
    Hfdl_Status(&st);
    const bool searching = (!st.active || st.state <= 1);
    const int lvl = (st.level < 0) ? 0 : (st.level > 100 ? 100 : (int)st.level);
    const int fill = (lvl * 10) / 100;
    char sig[96];
    snprintf(sig, sizeof(sig), "%u|%u|%u|%d|%d", st.active ? 1u : 0u, searching ? 1u : 0u,
             (unsigned)st.frames_ok, (unsigned)st.frames_bad, lvl);
    if (!force && strcmp(sig, lmh.st_sig) == 0) return;
    snprintf(lmh.st_sig, sizeof(lmh.st_sig), "%s", sig);
    /* state pill: SEARCHING / FRAME */
    lm_round_panel(6, 33, 80, 13, 6, searching ? LM_COL_VALUE : LM_COL_GREEN,
                   searching ? LM_COL_CARD : LM_COL_OK, LM_COL_BG);
    lm_text_c(6, 36, 80, searching ? "SEARCHING" : "FRAME", searching ? LM_COL_VALUE : LM_COL_TEXT,
              searching ? LM_COL_CARD : LM_COL_OK, HH_F_TINY);
    /* counters */
    char t[24], f[24];
    snprintf(t, sizeof(t), "OK:%u", (unsigned)st.frames_ok);
    lm_pad_field(f, sizeof(f), t, 7);
    lm_text(88, 36, f, LM_COL_GREEN, LM_COL_BG, HH_F_TINY);
    snprintf(t, sizeof(t), "BAD:%u", (unsigned)st.frames_bad);
    lm_pad_field(f, sizeof(f), t, 7);
    lm_text(138, 36, f, LM_COL_RED, LM_COL_BG, HH_F_TINY);
    snprintf(t, sizeof(t), "SIG:%d%%", lvl);
    lm_pad_field(f, sizeof(f), t, 8);
    lm_text(188, 36, f, LM_COL_LABEL, LM_COL_BG, HH_F_TINY);
    /* signal bar: 10 segments */
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(252, 60, 35, 9);
    for (int j = 0; j < 9; j++) {
        for (int k = 0; k < 60; k++) {
            const int seg = k / 6;
            const int within = k % 6;
            lm_rowbuf[k] = (within >= 5) ? LM_COL_BG : ((seg < fill) ? LM_COL_CYAN : LM_COL_TRACK);
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 60);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

static void lm_hfdl_draw_cycle_bar(uint16_t y)
{
    const uint32_t ph = (uint32_t)(ts.sysclock % 3200u);
    const int fill = (int)((ph * 29u) / 3200u);
    char sig[24];
    snprintf(sig, sizeof(sig), "%d|%u", fill, (unsigned)y);
    if (strcmp(sig, lmh.cyc_sig) == 0) return;
    snprintf(lmh.cyc_sig, sizeof(lmh.cyc_sig), "%s", sig);
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite(10, 290, y, 8);
    for (int j = 0; j < 8; j++) {
        for (int k = 0; k < 290; k++) {
            const int seg = k / 10;
            const int within = k % 10;
            lm_rowbuf[k] = (within >= 9) ? LM_COL_SPECBG : ((seg < fill) ? LM_COL_VALUE : LM_COL_TRACK);
        }
        UiLcdHy28_BulkPixel_PutBuffer(lm_rowbuf, 290);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();
}

static void lm_hfdl_draw_sq(bool force)
{
    hfdl_squitter_t sq;
    Hfdl_Squitter(&sq);
    char l1[72], l2[64], sig[160], fld[56];
    uint16_t c1 = LM_COL_LABEL;
    if (sq.valid) {
        const char* nm = Hfdl_StationName(sq.gs_id);
        if (nm != NULL) snprintf(l1, sizeof(l1), "STN %u %s", (unsigned)sq.gs_id, nm);
        else snprintf(l1, sizeof(l1), "STN %u", (unsigned)sq.gs_id);
        c1 = LM_COL_VALUE;
        static const char* const chg[4] = { "NONE", "CH DOWN", "FREQ CHG", "GS DOWN" };
        snprintf(l2, sizeof(l2), "UTC%s FRAME %u.%u SYS %u CHG %s  GS %u/%u",
                 sq.utc_sync ? "+" : "-", (unsigned)sq.frame_index, (unsigned)sq.frame_offset,
                 (unsigned)sq.systable_version, chg[sq.change_note & 3u],
                 (unsigned)sq.gs2_id, (unsigned)sq.gs3_id);
    } else {
        /* no "No squitter heard" sentence: only the squitter cycle indicator */
        snprintf(l1, sizeof(l1), "%s", "32s SQUITTER CYCLE   [WAITING...]");
        c1 = LM_COL_LABEL;
        l2[0] = 0;
    }
    snprintf(sig, sizeof(sig), "%u|%s|%s", (unsigned)c1, l1, l2);
    if (!force && strcmp(sig, lmh.sq_sig) == 0) {
        lm_hfdl_draw_cycle_bar(sq.valid ? 76 : 69);
        return;
    }
    snprintf(lmh.sq_sig, sizeof(lmh.sq_sig), "%s", sig);
    hh_begin();
    lm_fill(6, 52, 308, 34, LM_COL_SPECBG);
    hh_end();
    if (sq.valid) {
        lm_pad_field(fld, sizeof(fld), l1, 43);
        lm_text(10, 55, fld, c1, LM_COL_SPECBG, HH_F_TINY);
        lm_pad_field(fld, sizeof(fld), l2, 43);
        lm_text(10, 66, fld, LM_COL_LABEL, LM_COL_SPECBG, HH_F_TINY);
    } else {
        lm_pad_field(fld, sizeof(fld), l1, 43);
        lm_text(10, 57, fld, c1, LM_COL_SPECBG, HH_F_TINY);
    }
    lmh.cyc_sig[0] = 0;
    lm_hfdl_draw_cycle_bar(sq.valid ? 76 : 69);
}

/* ---------------------------------------- HFDL aircraft table (grid) + info card */

/* Maidenhead locator (6 characters) for a latitude/longitude in degrees */
static void lm_hfdl_latlon_grid(float lat, float lon, char* out, size_t n)
{
    if (lon < -180.0f) lon = -180.0f;
    if (lon > 179.9999f) lon = 179.9999f;
    if (lat < -90.0f) lat = -90.0f;
    if (lat > 89.9999f) lat = 89.9999f;
    const float x = lon + 180.0f, y = lat + 90.0f;
    int A = (int)(x / 20.0f); if (A > 17) A = 17;
    int B = (int)(y / 10.0f); if (B > 17) B = 17;
    float xr = x - (float)A * 20.0f, yr = y - (float)B * 10.0f;
    int C = (int)(xr / 2.0f); if (C > 9) C = 9;
    int D = (int)yr; if (D > 9) D = 9;
    xr -= (float)C * 2.0f;
    yr -= (float)D;
    int E = (int)(xr * 12.0f); if (E > 23) E = 23;      /* 2 deg / 24 fields = 5' */
    int F = (int)(yr * 24.0f); if (F > 23) F = 23;      /* 1 deg / 24 = 2.5' */
    snprintf(out, n, "%c%c%c%c%c%c", 'A' + A, 'A' + B, '0' + C, '0' + D, 'a' + E, 'a' + F);
}

/* great-circle distance (km) and initial bearing (deg) between two lat/lon points */
static void lm_hfdl_dist_bearing(float lat1, float lon1, float lat2, float lon2,
                                 uint16_t* km, uint16_t* az)
{
    const float d2r = 3.14159265f / 180.0f;
    const float p1 = lat1 * d2r, p2 = lat2 * d2r;
    const float dp = (lat2 - lat1) * d2r, dl = (lon2 - lon1) * d2r;
    const float sd = sinf(dp / 2.0f), sl = sinf(dl / 2.0f);
    float a = sd * sd + cosf(p1) * cosf(p2) * sl * sl;
    if (a < 0.0f) a = 0.0f;
    if (a > 1.0f) a = 1.0f;
    const float c = 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
    const float y = sinf(dl) * cosf(p2);
    const float x = cosf(p1) * sinf(p2) - sinf(p1) * cosf(p2) * cosf(dl);
    float b = atan2f(y, x) / d2r;
    if (b < 0.0f) b += 360.0f;
    *km = (uint16_t)(6371.0088f * c + 0.5f);
    *az = (uint16_t)((int)(b + 0.5f) % 360);
}

/* clear the list cursor / scroll window (new frequency, CLEAR, page open) */
static void lm_hfdl_list_reset(void)
{
    lmh.top = 0;
    lmh.sel = 0;
    lmh.sel_on = 0;
    lmh.info_view = 0;
    lmh.sel_flight[0] = 0;
}

/* encoder step on the aircraft table: the first turn puts the amber cursor on the first
   visible row, the next ones walk through the list (wrap) and scroll the 6-row window when
   the selection leaves it. The cursor keeps its aircraft by flight id across list updates. */
static void lm_hfdl_list_move(int dir)
{
    const int total = Hfdl_AircraftCount();
    if (total <= 0) return;
    int sel = (int)lmh.sel;
    if (!lmh.sel_on) {
        lmh.sel_on = 1;
        sel = (int)lmh.top;
    } else {
        sel += ((dir > 0) ? 1 : -1);
        if (sel < 0) sel = total - 1;
        if (sel >= total) sel = 0;
    }
    if (sel < 0) sel = 0;
    if (sel >= total) sel = total - 1;
    lmh.sel = (uint8_t)sel;
    lmh.sel_flight[0] = 0;
    hfdl_ac_t t;
    if (Hfdl_AircraftPage(&t, 1, sel) == 1) snprintf(lmh.sel_flight, sizeof(lmh.sel_flight), "%s", t.flight);
    int top = (int)lmh.top;
    if (sel < top) top = sel;
    if (sel >= top + LM_HFDL_ROWS) top = sel - LM_HFDL_ROWS + 1;
    const int max_top = (total > LM_HFDL_ROWS) ? total - LM_HFDL_ROWS : 0;
    if (top > max_top) top = max_top;
    if (top < 0) top = 0;
    lmh.top = (uint8_t)top;
    lmh.last_tick = ts.sysclock - 10u;      /* lm_hfdl_tick redraws at once */
}

/* tap a row / press the encoder on the cursor row: show the aircraft info card */
static void lm_hfdl_info_open(int rank)
{
    if (Hfdl_AircraftPage(&lmh.info_ac, 1, rank) != 1) return;
    lmh.sel = (uint8_t)rank;
    lmh.sel_on = 1;
    snprintf(lmh.sel_flight, sizeof(lmh.sel_flight), "%s", lmh.info_ac.flight);
    lmh.info_view = 1;
    lm_hfdl_draw_info();
}

static void lm_hfdl_draw_info(void)
{
    const hfdl_ac_t* a = &lmh.info_ac;
    char ln[48];
    lm_round_panel(4, 32, 312, 160, 6, LM_COL_VALUE, LM_COL_CARD, LM_COL_BG);
    snprintf(ln, sizeof(ln), "%.6s", a->flight);
    lm_text(14, 38, ln, LM_COL_TEXT, LM_COL_CARD, HH_F_BIG);
    /* right column: ICAO hex (from a logon frame) and the HFDL aircraft id */
    if (a->icao_valid) {
        snprintf(ln, sizeof(ln), "ICAO %06lX", (unsigned long)a->icao);
        lm_text_r(308, 40, ln, LM_COL_CYAN, LM_COL_CARD, HH_F_SMALL);
    } else {
        lm_text_r(308, 40, "ICAO unknown", LM_COL_DIMTXT, LM_COL_CARD, HH_F_SMALL);
    }
    snprintf(ln, sizeof(ln), "AC ID %u", (unsigned)a->ac_id);
    lm_text_r(308, 56, ln, LM_COL_LABEL, LM_COL_CARD, HH_F_SMALL);
    /* position + Maidenhead locator */
    const int32_t la = (a->lat_mdeg < 0) ? -a->lat_mdeg : a->lat_mdeg;
    const int32_t lo = (a->lon_mdeg < 0) ? -a->lon_mdeg : a->lon_mdeg;
    const float flat = (float)a->lat_mdeg / 1000.0f;
    const float flon = (float)a->lon_mdeg / 1000.0f;
    char grid[8];
    lm_hfdl_latlon_grid(flat, flon, grid, sizeof(grid));
    snprintf(ln, sizeof(ln), "Pos %2ld.%02ld%c %3ld.%02ld%c  %s",
             (long)(la / 1000), (long)((la % 1000) / 10), (a->lat_mdeg < 0) ? 'S' : 'N',
             (long)(lo / 1000), (long)((lo % 1000) / 10), (a->lon_mdeg < 0) ? 'W' : 'E', grid);
    lm_text(14, 70, ln, LM_COL_TEXT, LM_COL_CARD, HH_F_SMALL);
    /* distance / bearing from MY INFO (the same grid the HFDL map uses) */
    lm_myinfo_load();
    float mylat = 0.0f, mylon = 0.0f;
    if (Ft8_LocValid(lm_my.grid) && Ft8_LocLatLon(lm_my.grid, &mylat, &mylon)) {
        uint16_t km = 0, az = 0;
        lm_hfdl_dist_bearing(mylat, mylon, flat, flon, &km, &az);
        snprintf(ln, sizeof(ln), "From %s: %u km  az %u", lm_my.grid, (unsigned)km, (unsigned)az);
        lm_text(14, 86, ln, LM_COL_LABEL, LM_COL_CARD, HH_F_SMALL);
    } else {
        lm_text(14, 86, "MY INFO grid not set", LM_COL_DIMTXT, LM_COL_CARD, HH_F_SMALL);
    }
    /* report time and its age against the radio clock */
    {
        uint8_t h = 0, mi = 0, s = 0;
        UiSwClock_GetUtc(0, 0, 0, &h, &mi, &s);
        const int now_s = (int)h * 3600 + (int)mi * 60 + (int)s;
        const int rep_s = (int)a->hour * 3600 + (int)a->min * 60 + (int)a->sec;
        int age = (now_s - rep_s) % 86400;
        if (age < 0) age += 86400;
        if (age <= 43200) {
            snprintf(ln, sizeof(ln), "Report %02u:%02u:%02uZ  (%d s ago)",
                     (unsigned)a->hour, (unsigned)a->min, (unsigned)a->sec, age);
        } else {
            snprintf(ln, sizeof(ln), "Report %02u:%02u:%02uZ",
                     (unsigned)a->hour, (unsigned)a->min, (unsigned)a->sec);
        }
        lm_text(14, 102, ln, LM_COL_LABEL, LM_COL_CARD, HH_F_SMALL);
    }
    /* ground station the report came through */
    {
        const char* nm = Hfdl_StationName(a->gs_id);
        if (nm != NULL) snprintf(ln, sizeof(ln), "GS %u %.24s", (unsigned)a->gs_id, nm);
        else snprintf(ln, sizeof(ln), "GS %u", (unsigned)a->gs_id);
        lm_text(14, 118, ln, LM_COL_LABEL, LM_COL_CARD, HH_F_SMALL);
    }
    hh_begin();
    lm_fill(14, 146, 292, 1, LM_COL_SEP);
    hh_end();
    lm_text_c(14, 160, 292, "Tap anywhere to close", LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
}

static void lm_hfdl_draw_ac(bool force)
{
    if (lmh.map_view) { lm_hfdl_draw_map(force); return; }
    const int total = Hfdl_AircraftCount();
    const int max_top = (total > LM_HFDL_ROWS) ? total - LM_HFDL_ROWS : 0;
    int top = (int)lmh.top;
    if (top > max_top) top = max_top;
    if (top < 0) top = 0;
    int sel = (int)lmh.sel;
    const int sel_show = (lmh.sel_on && total > 0) ? 1 : 0;
    if (sel_show) {
        /* keep the cursor on its aircraft when new decodes push the rows down */
        if (lmh.sel_flight[0]) {
            int found = -1;
            for (int k = 0; k < total; k++) {
                hfdl_ac_t t;
                if (Hfdl_AircraftPage(&t, 1, k) == 1 && strcmp(t.flight, lmh.sel_flight) == 0) { found = k; break; }
            }
            if (found >= 0) sel = found;
        }
        if (sel < 0) sel = 0;
        if (sel >= total) sel = total - 1;
        if (sel < top) top = sel;
        if (sel >= top + LM_HFDL_ROWS) top = sel - LM_HFDL_ROWS + 1;
        if (top > max_top) top = max_top;
        if (top < 0) top = 0;
    }
    lmh.top = (uint8_t)top;
    lmh.sel = (uint8_t)sel;
    hfdl_ac_t ac[LM_HFDL_ROWS];
    const int n = Hfdl_AircraftPage(ac, LM_HFDL_ROWS, top);
    static char lines[LM_HFDL_ROWS][48];
    for (int i = 0; i < LM_HFDL_ROWS; i++) {
        lines[i][0] = 0;
        if (i >= n) continue;
        const hfdl_ac_t* a = &ac[i];
        const int32_t la = (a->lat_mdeg < 0) ? -a->lat_mdeg : a->lat_mdeg;
        const int32_t lo = (a->lon_mdeg < 0) ? -a->lon_mdeg : a->lon_mdeg;
        char lat[10], lon[10], idbuf[10];
        snprintf(lat, sizeof(lat), "%2ld.%02ld%c", (long)(la / 1000), (long)((la % 1000) / 10), (a->lat_mdeg < 0) ? 'S' : 'N');
        snprintf(lon, sizeof(lon), "%3ld.%02ld%c", (long)(lo / 1000), (long)((lo % 1000) / 10), (a->lon_mdeg < 0) ? 'W' : 'E');
        if (a->icao_valid) snprintf(idbuf, sizeof(idbuf), "%06lX", (unsigned long)a->icao);
        else snprintf(idbuf, sizeof(idbuf), "A%03u", (unsigned)a->ac_id);
        snprintf(lines[i], sizeof(lines[i]), "%-6s %s %s %02u:%02u:%02uZ %s",
                 a->flight, lat, lon, (unsigned)a->hour, (unsigned)a->min, (unsigned)a->sec, idbuf);
    }
    uint32_t hs = 2166136261u ^ (uint32_t)n;
    for (int i = 0; i < n; i++) {
        for (const char* p = lines[i]; *p; p++) hs = (hs ^ (uint8_t)*p) * 16777619u;
    }
    /* the signature covers the rows, the scroll window and the cursor: any of them changing
       redraws the table */
    char rowsig[40];
    snprintf(rowsig, sizeof(rowsig), "%d|%d|%d|%d|%08lx", total, top, sel_show ? sel : -1, n, (unsigned long)hs);
    if (!force && strcmp(rowsig, lmh.ac_sig) == 0) return;
    snprintf(lmh.ac_sig, sizeof(lmh.ac_sig), "%s", rowsig);

    const uint16_t tx0 = LM_HFDL_TBL_X0, tx1 = LM_HFDL_TBL_X1;
    const uint16_t tw = (uint16_t)(tx1 - tx0 + 1);
    hh_begin();
    /* table background (clears the old rows) */
    lm_fill(tx0, LM_HFDL_TBL_Y0, tw, (uint16_t)(LM_HFDL_TBL_Y1 - LM_HFDL_TBL_Y0 + 1), LM_COL_SPECBG);
    /* header band and the row bands: the cursor row in TRACK, the newest row in PASSBG */
    lm_fill((uint16_t)(tx0 + 1), (uint16_t)(LM_HFDL_TBL_Y0 + 1), (uint16_t)(tw - 2),
            (uint16_t)(LM_HFDL_HDR_H - 1), LM_COL_CARD);
    for (int i = 0; i < LM_HFDL_ROWS; i++) {
        const int rank = top + i;
        uint16_t bg = LM_COL_SPECBG;
        if (rank < total) {
            if (sel_show && rank == sel) bg = LM_COL_TRACK;
            else if (rank == 0) bg = LM_COL_PASSBG;
        }
        if (bg != LM_COL_SPECBG) {
            lm_fill((uint16_t)(tx0 + 1), (uint16_t)(LM_HFDL_ROW_Y(i) + 1), (uint16_t)(tw - 2),
                    (uint16_t)(LM_HFDL_CELL_H - 1), bg);
        }
    }
    /* grid: outer frame + header underline in the card border colour, cell lines dimmer */
    lm_fill(tx0, LM_HFDL_TBL_Y0, tw, 1, LM_COL_CARDBRD);
    lm_fill(tx0, LM_HFDL_TBL_Y1, tw, 1, LM_COL_CARDBRD);
    lm_fill(tx0, LM_HFDL_TBL_Y0, 1, (uint16_t)(LM_HFDL_TBL_Y1 - LM_HFDL_TBL_Y0 + 1), LM_COL_CARDBRD);
    lm_fill(tx1, LM_HFDL_TBL_Y0, 1, (uint16_t)(LM_HFDL_TBL_Y1 - LM_HFDL_TBL_Y0 + 1), LM_COL_CARDBRD);
    lm_fill((uint16_t)(tx0 + 1), LM_HFDL_ROW_Y0, (uint16_t)(tw - 2), 1, LM_COL_CARDBRD);
    for (int k = 1; k < LM_HFDL_ROWS; k++) {
        lm_fill((uint16_t)(tx0 + 1), (uint16_t)LM_HFDL_ROW_Y(k), (uint16_t)(tw - 2), 1, LM_COL_GRID);
    }
    for (int c = 1; c < 5; c++) {
        lm_fill(lm_hfdl_colx[c], LM_HFDL_TBL_Y0, 1, (uint16_t)(LM_HFDL_HDR_H + 1), LM_COL_CARDBRD);
        lm_fill(lm_hfdl_colx[c], (uint16_t)(LM_HFDL_ROW_Y0 + 1), 1,
                (uint16_t)(LM_HFDL_TBL_Y1 - LM_HFDL_ROW_Y0 - 1), LM_COL_GRID);
    }
    hh_end();
    /* header cells */
    {
        static const char* const hdr[5] = { "FLIGHT", "LAT", "LON", "UTC", "ID" };
        for (int c = 0; c < 5; c++) {
            lm_text_c(lm_hfdl_colx[c], (uint16_t)(LM_HFDL_TBL_Y0 + 2), lm_hfdl_colw[c], hdr[c],
                      LM_COL_LABEL, LM_COL_CARD, HH_F_TINY);
        }
    }
    if (n == 0) {
        lm_text_c((uint16_t)(tx0 + 1), 146, (uint16_t)(tw - 2), "Waiting for aircraft reports...",
                  LM_COL_DIMTXT, LM_COL_SPECBG, HH_F_TINY);
    }
    /* row cells: every field in its own column, centred */
    for (int i = 0; i < n; i++) {
        const hfdl_ac_t* a = &ac[i];
        const int rank = top + i;
        const int is_cur = (sel_show && rank == sel);
        const uint16_t bg = is_cur ? LM_COL_TRACK : ((rank == 0) ? LM_COL_PASSBG : LM_COL_SPECBG);
        /* the newest decode (rank 0) stands out in yellow; the cursor row in amber on TRACK */
        const uint16_t fg = is_cur ? LM_COL_VALUE : ((rank == 0) ? LM_COL_YELLOW : LM_COL_LABEL);
        const uint16_t y = (uint16_t)(LM_HFDL_ROW_Y(i) + 1);
        const int32_t la = (a->lat_mdeg < 0) ? -a->lat_mdeg : a->lat_mdeg;
        const int32_t lo = (a->lon_mdeg < 0) ? -a->lon_mdeg : a->lon_mdeg;
        char lat[10], lon[10], utc[12], idbuf[10];
        snprintf(lat, sizeof(lat), "%2ld.%02ld%c", (long)(la / 1000), (long)((la % 1000) / 10), (a->lat_mdeg < 0) ? 'S' : 'N');
        snprintf(lon, sizeof(lon), "%3ld.%02ld%c", (long)(lo / 1000), (long)((lo % 1000) / 10), (a->lon_mdeg < 0) ? 'W' : 'E');
        snprintf(utc, sizeof(utc), "%02u:%02u:%02uZ", (unsigned)a->hour, (unsigned)a->min, (unsigned)a->sec);
        if (a->icao_valid) snprintf(idbuf, sizeof(idbuf), "%06lX", (unsigned long)a->icao);
        else snprintf(idbuf, sizeof(idbuf), "A%03u", (unsigned)a->ac_id);
        lm_text_c(lm_hfdl_colx[0], y, lm_hfdl_colw[0], a->flight, fg, bg, HH_F_TINY);
        lm_text_c(lm_hfdl_colx[1], y, lm_hfdl_colw[1], lat, fg, bg, HH_F_TINY);
        lm_text_c(lm_hfdl_colx[2], y, lm_hfdl_colw[2], lon, fg, bg, HH_F_TINY);
        lm_text_c(lm_hfdl_colx[3], y, lm_hfdl_colw[3], utc, fg, bg, HH_F_TINY);
        lm_text_c(lm_hfdl_colx[4], y, lm_hfdl_colw[4], idbuf,
                  is_cur ? LM_COL_VALUE : ((rank == 0) ? LM_COL_YELLOW
                                           : (a->icao_valid ? LM_COL_CYAN : LM_COL_LABEL)), bg, HH_F_TINY);
    }
    /* total count, right side of the title line ("N AC", fixed 6-character field) */
    {
        char cnt[12], cntf[12];
        snprintf(cnt, sizeof(cnt), "%d AC", total);
        memset(cntf, ' ', 6);
        int cl = (int)strlen(cnt);
        if (cl > 6) cl = 6;
        memcpy(cntf + (6 - cl), cnt, (size_t)cl);
        cntf[6] = 0;
        lm_text((uint16_t)(314 - 6 * 7), 95, cntf, LM_COL_CYAN, LM_COL_SPECBG, HH_F_TINY);
    }
}

/* world map (same bitmap and projection as the FT8 map view) with the HFDL ground
   station of the last squitter, the decoded aircraft positions and my own grid */
static void lm_hfdl_map_xy(float lat, float lon, int* px, int* py)
{
    float mx = (lon + 180.0f) * 320.0f / 360.0f;
    float my = (90.0f - lat) * 128.0f / 150.0f;
    if (mx < 0.0f) mx = 0.0f; else if (mx > 319.9f) mx = 319.9f;
    if (my < 0.0f) my = 0.0f; else if (my > 127.9f) my = 127.9f;
    *px = LM_HFDL_MAP_X + (int)(mx * (float)LM_HFDL_MAP_W / 320.0f + 0.5f);
    *py = LM_HFDL_MAP_Y + (int)(my * (float)LM_HFDL_MAP_H / 128.0f + 0.5f);
}

static void lm_hfdl_draw_map(bool force)
{
    hfdl_squitter_t sq;
    Hfdl_Squitter(&sq);
    /* every decoded aircraft (up to HFDL_AC_MAX) is drawn and named: the records are read
       one at a time (Hfdl_AircraftPage) so no 32-entry copy sits on the stack */
    const int na = Hfdl_AircraftCount();
    lm_myinfo_load();
    char mygrid[8];
    snprintf(mygrid, sizeof(mygrid), "%s", lm_my.grid);
    float mylat = 0.0f, mylon = 0.0f;
    const bool have_my = Ft8_LocValid(lm_my.grid) && Ft8_LocLatLon(lm_my.grid, &mylat, &mylon);
    float slat = 0.0f, slon = 0.0f;
    const bool have_st = sq.valid && Hfdl_StationLatLon(sq.gs_id, &slat, &slon);
    /* hash: stations + aircraft + my grid */
    uint32_t hs = 0x4846444Cu ^ (uint32_t)(have_st ? (sq.gs_id + 1) : 0);
    for (const char* p = mygrid; *p; p++) hs = hs * 31u + (uint8_t)*p;
    for (int i = 0; i < na; i++) {
        hfdl_ac_t a;
        if (Hfdl_AircraftPage(&a, 1, i) != 1) break;
        hs = hs * 33u + (uint32_t)a.lat_mdeg;
        hs = hs * 33u + (uint32_t)a.lon_mdeg;
        for (const char* p = a.flight; *p; p++) hs = hs * 29u + (uint8_t)*p;
    }
    char msig[24];
    snprintf(msig, sizeof(msig), "%d|%08lx", na, (unsigned long)hs);
    if (!force && strcmp(msig, lmh.map_sig) == 0) return;
    snprintf(lmh.map_sig, sizeof(lmh.map_sig), "%s", msig);

    int16_t sx[HFDL_AC_MAX], sy[HFDL_AC_MAX];
    for (int i = 0; i < na; i++) {
        hfdl_ac_t a;
        if (Hfdl_AircraftPage(&a, 1, i) != 1) break;
        int px = 0, py = 0;
        lm_hfdl_map_xy((float)a.lat_mdeg / 1000.0f, (float)a.lon_mdeg / 1000.0f, &px, &py);
        sx[i] = (int16_t)px;
        sy[i] = (int16_t)py;
    }
    int stx = 0, sty = 0, hx = 0, hy = 0;
    if (have_st) lm_hfdl_map_xy(slat, slon, &stx, &sty);
    if (have_my) lm_hfdl_map_xy(mylat, mylon, &hx, &hy);

    const int w = LM_HFDL_MAP_W, h = LM_HFDL_MAP_H, x0 = LM_HFDL_MAP_X, y0 = LM_HFDL_MAP_Y;
    const int32_t step_x = (int32_t)((320 << 16) / w);
    const int32_t step_y = (int32_t)((128 << 16) / h);
    hh_begin();
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)x0, (uint16_t)w, (uint16_t)y0, (uint16_t)h);
    for (int j = 0; j < h; j++) {
        uint16_t* row = lm_rowbuf;
        const int ysrc = (int)(((int32_t)j * step_y) >> 16);
        const uint8_t* mrow = (ysrc >= 0 && ysrc < 128) ? ft8_mapLand[ysrc] : 0;
        const uint8_t* mup = (ysrc > 0 && ysrc <= 128) ? ft8_mapLand[ysrc - 1] : 0;
        const uint8_t* mdn = (ysrc >= 0 && ysrc < 127) ? ft8_mapLand[ysrc + 1] : 0;
        int32_t xq = 0;
        for (int x = 0; x < w; x++, xq += step_x) {
            const int bx = (int)(xq >> 16);
            uint16_t c = LM_MAP_SEA;
            if (mrow != 0 && bx >= 0 && bx < 320) {
                const uint8_t mask = (uint8_t)(0x80u >> (bx & 7));
                if (mrow[bx >> 3] & mask) {
                    const bool land_l = (bx > 0) && ((mrow[(bx - 1) >> 3] & (uint8_t)(0x80u >> ((bx - 1) & 7))) != 0);
                    const bool land_r = (bx < 319) && ((mrow[(bx + 1) >> 3] & (uint8_t)(0x80u >> ((bx + 1) & 7))) != 0);
                    const bool land_u = (mup != 0) && ((mup[bx >> 3] & mask) != 0);
                    const bool land_d = (mdn != 0) && ((mdn[bx >> 3] & mask) != 0);
                    c = (land_l && land_r && land_u && land_d) ? LM_MAP_LAND : LM_MAP_COAST;
                }
            }
            row[x] = c;
        }
        const int sy_disp = y0 + j;
        /* link lines: ground station -> aircraft */
        if (have_st) {
            for (int k = 0; k < na; k++) {
                const int y1 = sty, y2 = sy[k], x1 = stx, x2 = sx[k];
                if ((y1 < y2 && sy_disp >= y1 && sy_disp <= y2) || (y1 > y2 && sy_disp <= y1 && sy_disp >= y2)) {
                    if (y1 != y2) {
                        const int xl = x1 + (int)(((int32_t)(x2 - x1) * (sy_disp - y1)) / (y2 - y1));
                        const int xi = xl - x0;
                        if (xi >= 0 && xi < w) row[xi] = lm_fade565(LM_COL_CYAN, LM_MAP_SEA, 130);
                    }
                }
            }
        }
        /* aircraft dots: newest one in amber, the others cyan */
        for (int k = 0; k < na; k++) {
            if (sy_disp >= sy[k] - 1 && sy_disp <= sy[k] + 1) {
                const int half = (sy_disp == sy[k]) ? 2 : 1;
                for (int dx = -half; dx <= half; dx++) {
                    const int xi = sx[k] - x0 + dx;
                    if (xi >= 0 && xi < w) row[xi] = (k == 0) ? LM_COL_VALUE : LM_COL_CYAN;
                }
            }
        }
        /* ground station marker */
        if (have_st && sy_disp >= sty - 2 && sy_disp <= sty + 2) {
            const int half = (sy_disp >= sty - 1 && sy_disp <= sty + 1) ? 2 : 1;
            for (int dx = -half; dx <= half; dx++) {
                const int xi = stx - x0 + dx;
                if (xi >= 0 && xi < w) row[xi] = LM_COL_GREEN;
            }
        }
        /* my position */
        if (have_my && sy_disp >= hy - 1 && sy_disp <= hy + 1) {
            const int half = (sy_disp == hy) ? 2 : 1;
            for (int dx = -half; dx <= half; dx++) {
                const int xi = hx - x0 + dx;
                if (xi >= 0 && xi < w) row[xi] = LM_COL_TEXT;
            }
        }
        UiLcdHy28_BulkPixel_PutBuffer(row, (uint32_t)w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    hh_end();

    /* flight labels: ALL decoded aircraft are named. Around its dot each label tries the
       nearest free spot (right, left, below, above, further out) so neighbours are pushed
       aside instead of dropped; the newest aircraft reserve their spot first and if no
       spot is free the default position is used anyway (no aircraft goes unnamed). The
       labels are painted oldest first, so the newest stays on top. */
    {
        /* used[k] doubles as the placed label of aircraft rank k: x < 0 = none placed */
        static struct { int16_t x, y, w; } used[HFDL_AC_MAX];
        static const int8_t cdx[12] = { 4, -4, 4, -4, 0, 0, 10, -10, 10, -10, 0, 0 };
        static const int8_t cdy[12] = { -4, -4, 3, 3, -11, 5, -10, -10, 8, 8, -19, 13 };
        for (int k = 0; k < HFDL_AC_MAX; k++) { used[k].x = -1; used[k].y = -1; used[k].w = 0; }
        for (int k = 0; k < na && k < HFDL_AC_MAX; k++) {
            hfdl_ac_t a;
            if (Hfdl_AircraftPage(&a, 1, k) != 1 || !a.flight[0]) continue;
            const int tw = (int)lm_text_w(a.flight, HH_F_TINY);
            const int maxlx = x0 + w - 2 - tw;
            const int maxly = y0 + h - 10;
            int lx = 0, ly = 0;
            for (int c = 0; c < 12; c++) {
                int cx;
                if (cdx[c] > 0) cx = (int)sx[k] + cdx[c];
                else if (cdx[c] < 0) cx = (int)sx[k] + cdx[c] - tw;
                else cx = (int)sx[k] - tw / 2;
                int cy = (int)sy[k] + cdy[c];
                if (cx > maxlx) cx = maxlx;
                if (cx < x0 + 1) cx = x0 + 1;
                if (cy > maxly) cy = maxly;
                if (cy < y0 + 1) cy = y0 + 1;
                bool clash = false;
                for (int u = 0; u < k && !clash; u++) {
                    if (used[u].x < 0) continue;
                    if (cx < used[u].x + used[u].w + 1 && cx + tw + 1 > used[u].x &&
                        cy < used[u].y + 9 && cy + 9 > used[u].y) clash = true;
                }
                if (c == 0) { lx = cx; ly = cy; }            /* fallback = the default spot */
                if (!clash) { lx = cx; ly = cy; break; }
            }
            used[k].x = (int16_t)lx;
            used[k].y = (int16_t)ly;
            used[k].w = (int16_t)tw;
        }
        for (int k = na - 1; k >= 0; k--) {
            if (k >= HFDL_AC_MAX || used[k].x < 0) continue;
            hfdl_ac_t a;
            if (Hfdl_AircraftPage(&a, 1, k) != 1) continue;
            lm_text((uint16_t)used[k].x, (uint16_t)used[k].y, a.flight, (k == 0) ? LM_COL_VALUE : LM_COL_TEXT, LM_MAP_SEA, HH_F_TINY);
        }
        if (na == 0) {
            lm_text_c(x0, (uint16_t)(y0 + h / 2 - 6), w, "Waiting for aircraft positions...", LM_COL_DIMTXT, LM_MAP_SEA, HH_F_TINY);
        }
    }
}

static void lm_hfdl_static(void)
{
    lm.top_sig[0] = 0; lm.dbm_sig[0] = 0; lm.clock_sig[0] = 0;
    hh_begin();
    lm_fill(0, 0, LM_W, LM_H, LM_COL_BG);
    hh_end();
    lm_draw_top(true);
    hh_begin();
    lm_fill(0, 13, LM_W, 18, LM_COL_TITLE);
    lm_fill(0, 13, LM_W, 1, LM_COL_CARDBRD);
    lm_fill(0, 30, LM_W, 1, LM_COL_RULBRD);
    lm_round_rect(4, 50, 312, 38, 4, LM_COL_CARDBRD);
    lm_round_rect(5, 51, 310, 36, 3, LM_COL_SPECBG);
    lm_round_rect(4, 91, 312, 98, 4, LM_COL_CARDBRD);
    lm_round_rect(5, 92, 310, 96, 3, LM_COL_SPECBG);
    hh_end();
    lm_text(6, 16, "HFDL DECODER", LM_COL_CYAN, LM_COL_TITLE, HH_F_SMALL);
    lm_text(10, 95, "AIRCRAFT TRAFFIC REPORTS", LM_COL_VALUE, LM_COL_SPECBG, HH_F_TINY);
    /* the table itself (grid + header cells + rows) is drawn by lm_hfdl_draw_ac() */
    lm_hfdl_draw_freq(true);
    lm_hfdl_buttons_draw();
    lm_hfdl_draw_status(true);
    lm_hfdl_draw_sq(true);
    lm_hfdl_draw_ac(true);
}

static void lm_hfdl_reset_sigs(void)
{
    lmh.st_sig[0] = 0; lmh.freq_sig[0] = 0; lmh.sq_sig[0] = 0; lmh.ac_sig[0] = 0;
    lmh.bar_sig[0] = 0; lmh.cyc_sig[0] = 0; lmh.map_sig[0] = 0;
}

static void lm_hfdl_redraw(void)
{
    lm_hfdl_static();
}

/* move to the next (dir > 0) or previous HFDL channel frequency (ascending list, wrap) */
static void lm_hfdl_tune_step(int dir)
{
    const int n = Hfdl_ChannelCount();
    if (n <= 0) return;
    const uint32_t cur = df.tune_new;
    uint32_t pick = Hfdl_ChannelFreq(0);
    if (dir >= 0) {
        pick = Hfdl_ChannelFreq(0);
        for (int i = 0; i < n; i++) {
            const uint32_t f = Hfdl_ChannelFreq(i);
            if (f > cur + 100u) { pick = f; break; }
        }
    } else {
        pick = Hfdl_ChannelFreq(n - 1);
        for (int i = n - 1; i >= 0; i--) {
            const uint32_t f = Hfdl_ChannelFreq(i);
            if (f + 100u < cur) { pick = f; break; }
        }
    }
    if (!Hfdl_Active() || ts.txrx_mode == TRX_MODE_TX) return;
    df.tune_new = pick;
    lm_ft8_force_usb_12k();
    Hfdl_Clear();
    lm_hfdl_reset_sigs();
    lm_hfdl_list_reset();
    lmh.last_tick = ts.sysclock - 10u;      /* UI redraw happens in lm_hfdl_tick (main loop) */
}

bool UiModern_HfdlEncoderStep(int8_t dir)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_HFDL || dir == 0) return false;
    if (fsel.active) return false;
    /* audio ISR context: defer the channel step + redraw to lm_hfdl_tick */
    lmh.pend_steps += dir;
    lmh.pend = 1;
    return true;
}

/* frequency chooser: every HFDL channel with its ground station name */
static void lm_hfdl_fs_apply(uint8_t arg, uint8_t arg2)
{
    (void)arg2;
    const uint32_t f = Hfdl_ChannelFreq((int)arg);
    if (f == 0) return;
    if (!Hfdl_Active() || ts.txrx_mode == TRX_MODE_TX) return;
    df.tune_new = f;
    lm_ft8_force_usb_12k();
    Hfdl_Clear();
    lm_hfdl_reset_sigs();
    lm_hfdl_list_reset();
}

static void lm_hfdl_fs_get(int idx, char* text, size_t n, uint32_t* freq, uint8_t* arg, uint8_t* arg2)
{
    const uint32_t f = Hfdl_ChannelFreq(idx);
    if (f == 0) return;
    const char* nm = Hfdl_ChannelStationName(idx);
    const int cnt = Hfdl_ChannelStationCount(idx);
    /* list shows the city only ("Molokai +6"): the full "City, Country" line is too long for
       the 8x12 list card and the country is visible on the HFDL page itself */
    char city[24];
    city[0] = 0;
    if (nm != NULL) {
        snprintf(city, sizeof(city), "%s", nm);
        char* comma = strchr(city, ',');
        if (comma != NULL) *comma = 0;
        for (int l = (int)strlen(city); l > 0 && city[l - 1] == ' '; l--) city[l - 1] = 0;
    }
    const unsigned long khz = (unsigned long)(f / 1000u);
    if (city[0] && cnt > 1) {
        snprintf(text, n, "%lu kHz  %s +%d", khz, city, cnt - 1);
    } else if (city[0]) {
        snprintf(text, n, "%lu kHz  %s", khz, city);
    } else {
        snprintf(text, n, "%lu kHz", khz);
    }
    *freq = f;
    *arg = (uint8_t)idx;
    *arg2 = 0;
}

static void lm_hfdl_open_fsel(void)
{
    lm_fsel_open(LM_SCREEN_HFDL, "HFDL CHANNELS", Hfdl_ChannelCount(), lm_hfdl_fs_get, lm_hfdl_fs_apply);
    lm_fsel_draw();
}

static void lm_hfdl_tick(void)
{
    if (lmh.pend) {
        lmh.pend = 0;
        int s = lmh.pend_steps;
        lmh.pend_steps = 0;
        if (s > 15) s = 15;
        if (s < -15) s = -15;
        const int dir = (s >= 0) ? 1 : -1;
        const int n = (s >= 0) ? s : -s;
        for (int k = 0; k < n; k++) lm_hfdl_tune_step(dir);
        lmh.last_tick = ts.sysclock - 10u;
    }
    Hfdl_Task();
    const uint32_t now = ts.sysclock;
    if ((uint32_t)(now - lmh.last_tick) < 10u) return;      /* 100 ms UI refresh */
    lmh.last_tick = now;
    lm_draw_top(false);
    if (fsel.active) return;
    if (lmh.info_view) return;                              /* aircraft info card is up: keep it */
    lm_hfdl_draw_freq(false);
    lm_hfdl_draw_status(false);
    lm_hfdl_draw_sq(false);
    lm_hfdl_draw_ac(false);
}

static void lm_hfdl_open(void)
{
    if (lm.screen != LM_SCREEN_MENU) return;
    lm_dec_save_ham();
    Ft8_RxStop();
    WsprRxStop();
    Hfdl_Stop();
    if (ts.txrx_mode != TRX_MODE_TX) lm_ft8_force_usb_12k();
    Hfdl_Start();
    lm.screen = LM_SCREEN_HFDL;
    lmh.last_tick = 0;
    lmh.map_view = 0;
    lm_hfdl_reset_sigs();
    lm_hfdl_list_reset();
    lm_hfdl_static();
    lm_hfdl_tick();
}

static void lm_hfdl_close(void)
{
    Hfdl_Stop();
    lm_ft8_close();
}

static void lm_hfdl_touch(int px, int py, bool long_press)
{
    if (fsel.active) {
        if (lm_fsel_touch(px, py)) lm_hfdl_redraw();
        return;
    }
    if (lmh.info_view) {
        /* any tap closes the aircraft info card and returns to the table */
        lmh.info_view = 0;
        lm_hfdl_redraw();
        return;
    }
    if (long_press) return;
    if (py >= 13 && py < 31 && px >= 170) {
        lm_hfdl_open_fsel();
        return;
    }
    /* tap an aircraft row: its info card (the table rows are the grid cells) */
    if (!lmh.map_view && px >= LM_HFDL_TBL_X0 && px <= LM_HFDL_TBL_X1 &&
        py >= LM_HFDL_ROW_Y0 && py < LM_HFDL_TBL_Y1) {
        const int i = (py - LM_HFDL_ROW_Y0) / LM_HFDL_CELL_H;
        const int rank = (int)lmh.top + i;
        if (rank >= 0 && rank < Hfdl_AircraftCount()) {
            lm_hfdl_info_open(rank);
            return;
        }
    }
    if (py < LM_HFDL_BTN_Y || py >= LM_HFDL_BTN_Y + LM_HFDL_BTN_H) return;
    for (int i = 0; i < LM_HFDL_BTN_NUM; i++) {
        const int x = (int)lm_hfdl_btn_x(i);
        if (px >= x && px < x + (int)lm_hfdl_btn_w[i]) {
            switch (i) {
            case 0: lm_hfdl_close(); return;
            case 1:
                lm_hfdl_tune_step(+1);
                lm_tap_flash((uint16_t)x, LM_HFDL_BTN_Y, lm_hfdl_btn_w[i], LM_HFDL_BTN_H, "TUNE", HH_F_SMALL);
                break;
            case 2:
                Hfdl_Clear();
                lm_hfdl_reset_sigs();
                lm_hfdl_list_reset();
                lm_hfdl_draw_status(true);
                lm_hfdl_draw_sq(true);
                lm_hfdl_draw_ac(true);
                lm_tap_flash((uint16_t)x, LM_HFDL_BTN_Y, lm_hfdl_btn_w[i], LM_HFDL_BTN_H, "CLEAR", HH_F_SMALL);
                break;
            default:
                lmh.map_view = (uint8_t)(lmh.map_view ? 0 : 1);
                lmh.info_view = 0;
                lm_hfdl_reset_sigs();
                lm_hfdl_static();
                lm_tap_flash((uint16_t)x, LM_HFDL_BTN_Y, lm_hfdl_btn_w[i], LM_HFDL_BTN_H, lmh.map_view ? "MAP" : "LIST", HH_F_SMALL);
                break;
            }
            return;
        }
    }
}

bool UiModern_HfdlActive(void)
{
    return lm.active && lm.screen == LM_SCREEN_HFDL;
}

/* repaint the button that carried the tap highlight in its real (current) state */
static void lm_tap_restore(void)
{
    if (fsel.active) { lm_fsel_draw_buttons(); return; }
    switch (lm_tap.screen) {
    case LM_SCREEN_FT8: lm_ft8_buttons_draw(); break;
    case LM_SCREEN_WSPR: for (int i = 0; i < LM_WSPR_BTN_NUM; i++) lm_wspr_draw_button(i, true); break;
    case LM_SCREEN_WSPRRX: lm_wrx_buttons_draw(); break;
    case LM_SCREEN_MENU: if (lmm.detail) lm_menu_detail_draw(); else lm_menu_buttons_draw(); break;
    case LM_SCREEN_FREQ: {
        const int c = ((int)lm_tap.x - LMFQ_X0) / LMFQ_XS;
        const int r = ((int)lm_tap.y - LMFQ_Y0) / LMFQ_YS;
        if (r >= 0 && r < 4 && c >= 0 && c < 3) lm_freq_key_draw(r, c);
        break;
    }
    case LM_SCREEN_MYINFO: {
        const int c = ((int)lm_tap.x - LM_KB_X0) / LM_KB_XS;
        const int r = ((int)lm_tap.y - LM_KB_Y0) / LM_KB_YW;
        if (r >= 0 && r < 4 && c >= 0 && c < 10) lm_myinfo_key_draw((uint8_t)c, (uint8_t)r);
        break;
    }
    case LM_SCREEN_BCAST: lm_bc_draw_controls(); lm_bc_draw_bottom(); break;
    case LM_SCREEN_RTTY: lm_rtty_buttons_draw(); break;
    case LM_SCREEN_NAVTEX: lm_nav_buttons_draw(); break;
    case LM_SCREEN_CWBEACON: lm_cwb_draw_buttons(true); break;
    case LM_SCREEN_HFDL: lm_hfdl_buttons_draw(); break;
    case LM_SCREEN_CWMSG:
        if (lmcw.editing) {
            /* repaint just the key / button that was highlighted - a full editor redraw here
               cleared the screen 30 ms after every tap (visible flicker on every character) */
            if (lm_tap.y >= LM_CWMS_BOT_Y && lm_tap.y < LM_CWMS_BOT_Y + LM_CWMS_BOT_H) lm_cwmsg_edit_bot_restore();
            else lm_cwmsg_edit_key_restore();
        } else {
            const int idx = ((int)lm_tap.x - LM_CWMS_BTN_X0) / (LM_CWMS_BTN_W + 4);
            if (lm_tap.y >= LM_CWMS_BTN_Y && lm_tap.y < LM_CWMS_BTN_Y + LM_CWMS_BTN_H && idx >= 0 && idx < 3) {
                lm_cwmsg_draw_button(idx);
            } else {
                lm_cwmsg_draw_list();
            }
        }
        break;
    case LM_SCREEN_MAIN: lm_draw_buttons(true); break;
    default: break;
    }
}

/* -------------------------------------------------------------- lifecycle */

/* classic F1 key / external callers: toggle the tile menu while the modern UI is on */
bool UiModern_TileMenuActive(void)
{
    return lm.active && lm.screen == LM_SCREEN_MENU;
}

void UiModern_ToggleTileMenu(void)
{
    if (!lm.active) return;
    if (lm.screen == LM_SCREEN_MAIN) {
        /* v131: with a popup on the main screen the MENU key closes the popup (or stops the SWR
           sweep) instead of opening the tile menu underneath it */
        if (lovl.kind == LM_OVL_SWR) { lm_swr_abort(); return; }
        if (lovl.kind == LM_OVL_WIN) { lm_win_close(); return; }
        lm_menu_open();
    }
    else if (lm.screen == LM_SCREEN_MENU) lm_menu_close();
}

/* redraw the page that owns the frequency chooser overlay (after the overlay was closed
   or a frequency was applied with the encoder click) */
static void lm_fsel_redraw_owner(void)
{
    switch (fsel.screen) {
    case LM_SCREEN_FT8:
        lm_ft8_draw_all();
        break;
    case LM_SCREEN_MAIN:                    /* v139: FT8/FT4 frequency list opened from the FT8 main view */
        if (lmfm.on) {
            lmfm.wf_sig = 0xFFFFFFFFu;
            lmfm.tab_sig[0] = 0;
            lm_draw_all();
        }
        break;
    case LM_SCREEN_SSTV:
        lm_sstv_static();
        lms.freq_sig[0] = 0;
        lms.st_sig[0] = 0;
        lms.last_tick = 0;
        lm_sstv_tick();
        break;
    case LM_SCREEN_RTTY:
        lm_rtty_redraw();
        break;
    case LM_SCREEN_NAVTEX:
        lm_nav_redraw();
        break;
    case LM_SCREEN_HFDL:
        lm_hfdl_redraw();
        break;
    case LM_SCREEN_WSPR:
        lm_wspr_draw_all();
        break;
    case LM_SCREEN_WSPRRX:
        wrxu.last_tick = ts.sysclock - 10u;
        lm_wrx_redraw_all();
        break;
    default:
        break;
    }
}

/* encoder button while the frequency chooser is open: short = place cursor (first press) /
   apply the row under the cursor; long = close the list without changing anything */
static bool lm_fsel_encoder_press(bool long_press)
{
    if (long_press) {
        fsel.active = 0;
        lm_fsel_redraw_owner();
        return true;
    }
    if (!fsel.cursor_on) {
        lm_fsel_cursor_init();
        lm_fsel_draw();
        return true;
    }
    if (fsel.count > 0 && fsel.cursor < fsel.count && fsel.get != NULL) {
        char text[48] = "";
        uint32_t freq = 0;
        uint8_t arg = 0, arg2 = 0;
        void (*ap)(uint8_t, uint8_t) = fsel.apply;
        fsel.get((int)fsel.cursor, text, sizeof(text), &freq, &arg, &arg2);
        fsel.active = 0;
        if (ap != NULL) ap(arg, arg2);
    } else {
        fsel.active = 0;
    }
    lm_fsel_redraw_owner();
    return true;
}

/* frequency (VFO) encoder rotation while a frequency chooser list is open: move the cursor
   instead of tuning the radio underneath the overlay */
bool UiModern_FselEncoderStep(int8_t dir)
{
    if (!lm.active || !fsel.active) return false;
    /* called from the audio ISR context (UiDriver_CheckFrequencyEncoder): only collect the
       detents, the main loop service (UiModern_Tick) moves the cursor and redraws the list */
    if (dir != 0) {
        fsel.pend_steps += dir;
        fsel.dirty = 1;
    }
    return true;
}

/* frequency (VFO) encoder rotation while the manual entry keypad is open: move the amber
   cursor across the digit keys instead of tuning the radio underneath (same deferred pattern
   as the chooser list: collected in the audio ISR, applied by lm_freq_tick) */
bool UiModern_FreqEncoderStep(int8_t dir)
{
    if (!UiModern_IsActive() || lm.screen != LM_SCREEN_FREQ) return false;
    if (dir != 0) {
        lmfq.pend_steps += dir;
        lmfq.dirty = 1;
    }
    return true;
}

/* encoder rotation while a tile menu detail card is open adjusts the value (like the classic
   menu: UI encoders change the selected item); in the bare tile grid the encoder moves the
   amber cursor across the tiles (FT-710 style), and the tile selected for value editing
   (lit amber) is changed directly. Also moves the cursor in an open frequency chooser list.
   Returns true when the turn was consumed. */
bool UiModern_EncoderStep(int8_t pot_diff)
{
    if (!lm.active) return false;
    /* v131: a BW / DSP window is open on the main screen: the encoders adjust the selected row
       (BW: filter, SIDETONE: 10 Hz, NR: strength, NOTCH/PEAK: 5 Hz); the SWR sweep swallows them */
    if (lovl.kind == LM_OVL_WIN) {
        if (pot_diff != 0) {
            if (lm_win_adjust(lovl.win_sel, (pot_diff > 0) ? 1 : -1)) lm_win_redraw_value();   /* value box only: no flicker */
        }
        return true;
    }
    if (lovl.kind == LM_OVL_MENU2) {
        /* v181: MENU 2 open: the small encoders move the amber selection across the cells
           (encoder click activates the selected cell, see UiModern_EncoderPress) */
        if (pot_diff != 0) lm_m2_cursor_move((pot_diff > 0) ? 1 : -1);
        return true;
    }
    if (lovl.kind == LM_OVL_SWR) return true;
    if (fsel.active) {
        if (pot_diff != 0) lm_fsel_cursor_move(pot_diff > 0 ? 1 : -1);
        return true;
    }
    if (lm.screen == LM_SCREEN_CWMSG) {
        /* CW MESSAGES list: the small encoders move the amber selection across the six
           messages; pressing one sends the selected message (UiModern_EncoderPress).
           The VFO encoder is not touched here - it keeps tuning the frequency shown in
           the page header (the operator: "de vfo as vrea sa schimb frecventa").
           v184: while the CQ REPEAT popup is open the encoders are swallowed (no row cursor
           movement under the popup card; the encoder button cancels the popup) */
        if (lmcw.editing) return false;
        if (lmcw.rep_popup) return true;
        if (pot_diff != 0) lm_cwmsg_cursor_move((pot_diff > 0) ? 1 : -1);
        return true;
    }
    if (lm.screen == LM_SCREEN_FREQ) {
        if (pot_diff != 0) {
            lmfq.pend_steps += (int16_t)((pot_diff > 0) ? 1 : -1);
            lmfq.dirty = 1;
        }
        return true;
    }
    if (lm.screen == LM_SCREEN_BCAST) {
        /* BROADCAST page: the encoder moves an amber cursor across the band tiles like the
           tile menu cursor; pressing the encoder tunes the band under the cursor */
        if (pot_diff != 0) {
            if (!lbc.cursor_on) {
                lbc.cursor_idx = (lbc.sel < LM_BC_N) ? lbc.sel : lbc.cursor_idx;
                lbc.cursor_on = 1;
            } else {
                int ni = (int)lbc.cursor_idx + ((pot_diff > 0) ? 1 : -1);
                if (ni < 0) ni = LM_BC_N - 1;
                if (ni >= LM_BC_N) ni = 0;
                lbc.cursor_idx = (uint8_t)ni;
            }
            lm_bc_refresh(false);
        }
        return true;
    }
    if (lm.screen == LM_SCREEN_COLORS) {
        /* COLOURS page: the encoder moves the cursor over presets / element tabs / colour
           swatches / buttons (click activates, long click = back) */
        if (pot_diff != 0) lm_colors_cursor_step((pot_diff > 0) ? 1 : -1);
        return true;
    }
    if (lm.screen == LM_SCREEN_HFDL) {
        /* HFDL page: the small encoders move the amber cursor through the decoded aircraft
           list and scroll the table past its 6 visible rows; pressing opens the aircraft
           info card (UiModern_EncoderPress). The VFO encoder is not touched here - it keeps
           stepping the HFDL channels (UiModern_HfdlEncoderStep). While the info card is up
           the turn is swallowed so the encoders do not change AFG/RFG/WPM behind it. */
        if (lmh.info_view) return true;
        if (lmh.map_view) return false;
        if (pot_diff != 0) lm_hfdl_list_move((pot_diff > 0) ? 1 : -1);
        return true;
    }
    if (lm.screen != LM_SCREEN_MENU) return false;
    if (lmm.detail) {
        if (lmm.sel_kind != (uint8_t)MENU_ITEM) return true;
        if (pot_diff != 0) {
            lm_menu_detail_change((pot_diff < 0) ? -1 : 1);
        }
        return true;
    }
    if (lmm.sel_active && lmm.sel_kind == (uint8_t)MENU_ITEM) {
        /* selected item tile: the encoder changes its value directly on the tile */
        if (pot_diff != 0) {
            UiMenu_TileChildChange(lm_menu_gid(), lmm.sel, (pot_diff < 0) ? -1 : 1);
            lm_menu_item_redraw(lmm.sel);
        }
        return true;
    }
    {
        const uint16_t count = lm_menu_count();
        if (count == 0) return true;
        if (!lmm.cursor) {
            lm_menu_cursor_set((lmm.sel < count) ? lmm.sel : 0);
            return true;
        }
        if (pot_diff != 0) {
            int ni = (int)lmm.sel + ((pot_diff > 0) ? 1 : -1);
            if (ni < 0) ni = (int)count - 1;
            if (ni >= (int)count) ni = 0;
            lm_menu_cursor_set((uint16_t)ni);
        }
        return true;
    }
}

/* hardware encoder button press (short = confirm/activate the cursor tile or toggle the value
   edit state, long = back/exit) while the tile menu is open; returns true when consumed */
bool UiModern_EncoderPress(bool long_press)
{
    if (!lm.active) return false;
    if (lovl.kind == LM_OVL_MENU2) {
        /* v181: encoder button while MENU 2 is open: short press activates the selected cell
           (the amber frame moved by the encoder turns), long press closes MENU 2 (BACK) */
        if (long_press) lm_m2_close();
        else lm_m2_act(lovl.win_sel, false);
        return true;
    }
    if (fsel.active) return lm_fsel_encoder_press(long_press);
    if (lm.screen == LM_SCREEN_CWMSG) {
        /* short press = send the selected message, long press = BACK */
        if (lmcw.editing) return false;
        lm_cwmsg_encoder_press(long_press);
        return true;
    }
    if (lm.screen == LM_SCREEN_HFDL) {
        /* info card up: any press closes it; otherwise short press puts the cursor on the
           first visible row (when hidden) or opens the info card of the cursor row */
        if (lmh.info_view) {
            lmh.info_view = 0;
            lm_hfdl_redraw();
            return true;
        }
        if (long_press || lmh.map_view) return false;
        if (!lmh.sel_on) {
            lmh.sel_on = 1;
            lmh.sel = lmh.top;
            lmh.sel_flight[0] = 0;
            hfdl_ac_t t;
            if (Hfdl_AircraftPage(&t, 1, (int)lmh.sel) == 1) snprintf(lmh.sel_flight, sizeof(lmh.sel_flight), "%s", t.flight);
            lmh.last_tick = ts.sysclock - 10u;
        } else {
            lm_hfdl_info_open((int)lmh.sel);
        }
        return true;
    }
    if (lm.screen == LM_SCREEN_FREQ) return lm_freq_encoder_press(long_press);
    if (lm.screen == LM_SCREEN_BCAST) {
        if (long_press) {                       /* long press = BACK to the main screen */
            lm_bc_close();
            return true;
        }
        if (ts.txrx_mode != TRX_MODE_TX) {
            if (!lbc.cursor_on) {               /* first press shows the cursor on the current band */
                lbc.cursor_idx = (lbc.sel < LM_BC_N) ? lbc.sel : lbc.cursor_idx;
                lbc.cursor_on = 1;
                lm_bc_refresh(false);
            } else {                            /* press = tune the band under the cursor */
                lm_bc_apply_band(lbc.cursor_idx);
                lm_bc_refresh(false);
            }
        }
        return true;
    }
    if (lm.screen == LM_SCREEN_COLORS) return lm_colors_encoder_press(long_press);
    if (lm.screen != LM_SCREEN_MENU) return false;
    if (lmm.detail) {
        lmm.detail = 0;
        lm_menu_draw_page();                /* v181: card + tiles + buttons */
        return true;
    }
    if (long_press) {
        if (lmm.depth > 0) {
            lmm.depth--;
            lmm.page = 0;
            lmm.sel_active = 0;
            lmm.cursor = 0;
            lmm.detail = 0;
            if (lmm.depth > 0) {
                uint16_t gi;
                snprintf(lmm.title, sizeof(lmm.title), "%s", "MENU");
                for (gi = 0; gi < UiMenu_TileGroupCount(); gi++) {
                    if (UiMenu_TileGroupId(gi) == lmm.stack[lmm.depth - 1]) {
                        snprintf(lmm.title, sizeof(lmm.title), "%s", UiMenu_TileGroupLabel(gi));
                        break;
                    }
                }
            }
            lm_menu_draw_page();
        } else {
            lm_menu_close();
        }
        return true;
    }
    const uint16_t count = lm_menu_count();
    if (count == 0) return true;
    if (lmm.sel_active) {
        lmm.sel_active = 0;             /* confirm: leave value edit, cursor remains on the tile */
        lm_menu_item_redraw(lmm.sel);
        return true;
    }
    if (!lmm.cursor) {
        lm_menu_cursor_set((lmm.sel < count) ? lmm.sel : 0);
        return true;
    }
    lm_menu_tile_activate(lmm.sel);
    return true;
}

/* v171: the v165-v166 edge-slide tuning strips (left edge 1 kHz / right edge fine zones) were
   removed at the operator's request ("scoate te rog ajustarea frecventei de pe marginea
   ecranului"). The edges of the main screen are ordinary touch area again. */

void UiModern_Tick(void)
{
    /* WSPR transmitter slot scheduler / PTT release must keep running even after the WSPR
       page has been closed, otherwise the radio could stay in TX or the audio path in WSPR mode */
    WsprTx_Tick();
    if (lm_tap.active && (uint32_t)(ts.sysclock - lm_tap.tick) >= 30u) {
        lm_tap.active = 0;
        if (lm.active && lm_tap.screen == lm.screen) lm_tap_restore();
    }
    /* the auxiliary (broadcast) tuning flag was cleared elsewhere (band change, VFO toggle,
       power-off ...): drop the saved HAM station and the STOP LISTEN state */
    if (lbc.listen_active && !UiDriver_IsAuxTuning()) {
        lbc.listen_active = 0;
        lbc.saved_valid = 0;
        lbc.sel = 0xFF;
        lm_bc_sigs_reset();
    }
    if (!UiModern_ConfigEnabled() || !UiHandheld_DisplaySupported() || UiHandheld_ConfigEnabled() || hh_special_mode()) {
        if (lm.active) {
            if (lm.screen == LM_SCREEN_FT8 || lm.screen == LM_SCREEN_MYINFO) Ft8_RxStop();
            if (lm.screen == LM_SCREEN_SSTV) Sstv_RxStop();
            if (lm.screen == LM_SCREEN_WSPRRX) WsprRxStop();
            if (lm.screen == LM_SCREEN_WSPR) WsprTx_Abort();
            if (lm.screen == LM_SCREEN_CWMSG) { if (lmcw.tx_active) lm_cwmsg_stop(); lmcw.editing = 0; lmcw.playing = 0xFF; }
            if (lm.screen == LM_SCREEN_BCAST) { if (lbc.txdis_owned) { ts.tx_disable &= (uint8_t)(~TX_DISABLE_USER); lbc.txdis_owned = 0; } lm_bc_sigs_reset(); }
            if (lm.screen == LM_SCREEN_RTTY) RttyDwd_Stop();
            if (lm.screen == LM_SCREEN_NAVTEX) Navtex_Stop();
            if (lm.screen == LM_SCREEN_HFDL) Hfdl_Stop();
            if (cwb.armed || cwb.tx_active) lm_cwb_abort();
            lm_dec_restore_ham();
            lm_overlay_reset();
            lm.active = false;
            lm.screen = LM_SCREEN_MAIN;
            /* the modern screen was switched off in the tile menu (or the handheld screen took
               over): if no other renderer owns the display, repaint the whole classic desktop -
               otherwise only partial classic updates are drawn over the old modern pixels */
            if (!UiModern_ConfigEnabled() && !UiHandheld_ConfigEnabled() && !hh_special_mode() && UiHandheld_DisplaySupported()) {
                UiDriver_RebuildClassicDesktop();
            }
        }
        return;
    }
    if (!lm.active) {
        lm.active = true;
        lm.screen = LM_SCREEN_MAIN;
        UiDriver_ModernEncoderDefaults();
        hh.cflt = filter_path_change;
        lm.last_tick = ts.sysclock;
        lm.last_spec_tick = ts.sysclock;
        lm.view_seen = hh_view_code();
        lm.scope_sig = lm_scope_sig();
        lm.wf_line_seen = sd.wfall_line;
        lm_draw_all();
        return;
    }
    /* CW beacon scheduler: runs on every active pass, whatever page is shown (the beacon keeps
       running in the background after its page is closed; BCN indicator in the status bar) */
    lm_cwb_service();
    if (fsel.active && fsel.dirty) {
        fsel.dirty = 0;
        const int steps = fsel.pend_steps;
        fsel.pend_steps = 0;
        if (steps != 0) lm_fsel_cursor_advance(steps);
    }
    if (lm.screen == LM_SCREEN_COLORS && lmc_pend_steps != 0) {
        /* COLOURS page: apply the VFO encoder detents collected in the audio ISR */
        const int16_t st = lmc_pend_steps;
        lmc_pend_steps = 0;
        const int dir = (st < 0) ? -1 : 1;
        int n = (st < 0) ? -(int)st : (int)st;
        if (n > 8) n = 8;
        while (n-- > 0) lm_colors_cursor_step(dir);
    }
    if (lm.screen == LM_SCREEN_FT8) {
        lm_ft8_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_MYINFO) {
        /* keep the FT8 receiver running (audio ring drained, slots decoded) while editing */
        lm_ftx_rx_service();
        return;
    }
    if (lm.screen == LM_SCREEN_SSTV) {
        lm_sstv_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_WSPR) {
        lm_wspr_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_WSPRRX) {
        lm_wrx_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_CWMSG) {
        lm_cwmsg_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_BCAST) {
        lm_bc_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_RTTY) {
        lm_rtty_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_NAVTEX) {
        lm_navtex_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_CWBEACON) {
        lm_cwb_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_IBP) {
        lm_ibp_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_HFDL) {
        lm_hfdl_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_FREQ) {
        lm_freq_tick();
        return;
    }
    if (lm.screen == LM_SCREEN_MENU) {
        lm_menu_tick();
        return;
    }
    if (lm.screen != LM_SCREEN_MAIN) {
        return;
    }
    lm_overlay_tick();                 /* v131 overlays: popup expiry, pending VFO steps, SWR sweep */
    lm_plan_vfo_tick();                /* v145: VFO crossing a band-plan segment boundary switches CW <-> SSB */
    if (fsel.active) {
        /* v139: FT8/FT4 frequency list overlay on top of the FT8 main view: keep the decoder
           running (audio drained, slots decoded) but do not paint the main screen under it */
        if (lmfm.on) lm_ftx_rx_service();
        return;
    }
    uint32_t now = ts.sysclock;
    /* poll on every pass: lm_refresh_spectrum() only compares cheap signatures and draws when the
       engine produced a new scope frame / waterfall line. The old 40 ms gate (>= 4 sysclock ticks)
       capped the modern waterfall at ~25 lines/s and made it visibly slower than the classic screen
       (which draws every line as soon as the engine has it). */
    lm.last_spec_tick = now;
    if (lmfm.on) {
        /* v137: FT8/FT4 decoder on the main screen: run the decoder task and redraw the FT8
           view (audio spectrum + waterfall + decode table) when its content changed */
        lm_ftx_rx_service();
        lm_ft8main_draw();
    } else {
        lm_refresh_spectrum();
    }
    if ((uint32_t)(now - lm.last_tick) < 8U) {
        return;
    }
    lm.last_tick = now;
    lm_refresh_periodic();
}

void UiModern_OnSpecModeChanged(void)
{
    if (!lm.active || lm.screen != LM_SCREEN_MAIN) return;
    lm.view_seen = hh_view_code();
    lm.scope_sig = 0;
    lm.wf_line_seen = 0xFFFFFFFFu;
    lm.ruler_sig[0] = 0;
    lm_draw_middle_force();
}

void UiModern_OnMenuExit(void)
{
    lm.active = false;
    if (UiModern_ConfigEnabled() && UiHandheld_DisplaySupported() && !UiHandheld_ConfigEnabled() && !hh_special_mode()) {
        lm.active = true;
        lm.screen = LM_SCREEN_MAIN;
        UiDriver_ModernEncoderDefaults();
        hh.cflt = filter_path_change;
        lm.last_tick = ts.sysclock;
        lm.last_spec_tick = ts.sysclock;
        lm.view_seen = hh_view_code();
        lm.scope_sig = lm_scope_sig();
        lm_draw_all();
        lm.wf_line_seen = 0xFFFFFFFFu;
    }
}

