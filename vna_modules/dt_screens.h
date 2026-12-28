/*
 * Dude Tested UI screens. Builds each screen's display list from a plain data
 * model (dt_model_t), so the same code draws on the NanoVNA-H4 and on a PC.
 * GPL v3 or later, same as NanoVNA-D.
 */
#pragma once
#include "dt_gfx.h"

// DipStick 2.0 features that are on the H4 only so far. The ports (DT_V2: the NanoVNA-F V2, V3,
// NanoVNA-F and V2_2 builds) are built without them, so their files stay as they are until each
// has been tried on its own hardware.
#if defined(DT_LITEVNA) && defined(DT_FREQ64)
#define DT_CAL_EVERYTHING     // the LiteVNA 64: Everything is slot 5, This band only moves to slot 6
#endif
#ifndef DT_V2
#define DT_CAL_EVERYTHING     // a fourth range in Calibrate: one rough calibration over 1.5 to 1000 MHz
#define DT_ADVICE_GATE        // Antenna Check: no trim advice while the best SWR is still HI (10 or more): the
                              // lowest noisy point of an antenna that matches nowhere is not a dip (#324, found
                              // and fixed on Lite by Slushy90)
#ifndef DT_S21
#define DT_S21                // the PORT 2 screens (Loss / Gain, Filter Check, Choke Check) and the THRU step
#endif
#ifndef DT_RES_MARK
#define DT_RES_MARK           // the Smith and R + jX charts mark where X crosses zero (#76)
#endif
#define DT_CHOKE_JIG          // Choke Check takes the jig out (JIG: the leads joined, then apart)
#endif

// Frequencies in Hz. 32 bits reach 4.29 GHz; a build that goes higher (the LiteVNA 64, to 6.3 GHz)
// defines DT_FREQ64. Every other build is unchanged.
#ifdef DT_FREQ64
typedef uint64_t dt_hz_t;
#else
typedef uint32_t dt_hz_t;
#endif

typedef struct {
  const char *name;
  dt_color_t bg, panel, text, strong, muted, para, border, rule, accent, accent_text,
             on_accent, good, warn, trace_color, band_fill, two_line, bad, done;   // bad: errors (card missing, calibration wrong, nothing read)
} dt_theme_t;

#ifdef DT_LITEVNA
#define DT_THEME_COUNT 3                    // LiteVNA 64: PURPLE, NIGHT, PHOSPHOR (the other models keep their five)
#else
#define DT_THEME_COUNT 5
#endif
extern const dt_theme_t dt_themes[DT_THEME_COUNT];

enum {
  DT_SCR_MENU = 0,     // main menu
  DT_SCR_CHECK,        // antenna check
  DT_SCR_LIST,         // generic list (band groups, bands, calibration setup, settings)
  DT_SCR_CAL_STEP,     // calibration: attach OPEN / SHORT / LOAD
  DT_SCR_CAL_DONE,     // calibration saved
  DT_SCR_ABOUT,        // version and credits
  DT_SCR_TUNE,         // one frequency, live
  DT_SCR_KEYPAD,       // type a frequency
  DT_SCR_CHART,        // SWR, Smith or R / X chart with a marker
  DT_SCR_CABLE,        // cable length, loss and far end
  DT_SCR_HELP,         // help text for a screen (note), paragraphs split by '\n'
  DT_SCR_COAXT,        // Coax Test: length, open, short, Z0 and VF
  DT_SCR_FILTER,       // Filter Check: what the filter between the ports passes and blocks (DT_S21)
#ifdef DT_LITEVNA
  DT_SCR_CONNECT,      // connect the part before Loss / Gain or Choke Check measures (LiteVNA 64)
  DT_SCR_CHANNELS,     // FPV 5.8 GHz channel table (LiteVNA 64)
  DT_SCR_PART,         // Coil / Capacitor meter: what a part on PORT 1 is worth (LiteVNA 64)
  DT_SCR_NAMEKB,       // a keyboard to type a name for a saved result (LiteVNA 64)
  DT_SCR_ANT,          // Antenna Calculator: wire lengths for a frequency (LiteVNA 64)
#endif
};

enum { DT_CHART_SWR = 0, DT_CHART_SMITH, DT_CHART_RX, DT_CHART_COUNT,
       DT_CHART_LOSS = DT_CHART_COUNT,
       DT_CHART_FAULT };                   // LiteVNA 64: Cable Fault, a chart of echo against distance   // Loss / Gain through PORT 2: not one of the charts the CHART key steps through

// Analyzer result flags (same meaning as in dt_analyzer.c)
#define DTM_DIP_BELOW  0x01
#define DTM_DIP_ABOVE  0x02
#define DTM_BW_VALID   0x04
#define DTM_BW_EDGE_LO 0x08
#define DTM_BW_EDGE_HI 0x10
#define DTM_FLAT       0x20
#define DTM_OPEN       0x40
#define DTM_VALID      0x80

#ifdef DT_PORT_EXT
#define DT_LIST_MAX   14     // LiteVNA 64: Settings has the port extension, Export and Averaging rows too
#elif defined(DT_LITEVNA)
#define DT_LIST_MAX   13     // Settings, without the port extension
#else
#define DT_LIST_MAX   12
#endif
extern uint8_t dt_help_clipped;      // set by the last help page drawn if any of its text did not make it
#define DT_COAX_LIST_MAX 12          // Cable Check selector: one row per coax type
// Glyphs outside ASCII in the DipStick fonts
#define OHM    "\x7f"
#define MDOT   "\x80"
#define MINUS  "\x81"
#define NDASH  "\x83"

// What Filter Check found (the numbers of DT_FILT_* in nanovna.h, which this file does not see)
#define DTM_FILT_NOSIG 1
#define DTM_FILT_FLAT  2
#define DTM_FILT_BAND  3
#define DTM_FILT_LOW   4
#define DTM_FILT_HIGH  5
#define DTM_FILT_NOTCH 6

#define DT_CURVE_MAX  64
#define DT_CHART_MAX  101
#define DT_RES_MAX    4             // resonances marked on a chart (DT_RES_MARK)
#define DT_RES_DEAD   0.02f         // |gamma imag| that counts as neither sign: about 2 ohm of X at 50 ohm

typedef struct {
  const char *label;
  const char *value;     // right-hand text, may be NULL
  uint8_t value_good;    // draw value in the "good" color
  uint8_t value_warn;    // draw value in the "warn" color
  uint8_t stars;         // 1-5: star rating drawn left of the value, 0 none
} dt_item_t;

typedef struct {
  uint8_t screen, theme;
  // status bar
  const char *title;           // e.g. "ANTENNA CHECK"
  const char *band;            // e.g. "20m" or NULL
  int8_t cal;                  // 1 ok, 2 starter (approximate), 0 none, -1 not shown
  uint8_t help;                // a help page exists: tap the title for it
  uint8_t z75;                 // 75 ohm reference in use
#ifdef DT_LITEVNA
  uint8_t hold;                // the sweep is held: the screen shows the last one
#endif
  int8_t battery;              // percent, -1 unknown
  // keys along the bottom (up to 5, last one is the main action); NULL = unused.
  // DT_KEY_DOWN / DT_KEY_UP draw as a triangle instead of text.
  const char *keys[5];
#ifdef DT_LITEVNA
  uint8_t key_main;            // index in keys[] of the highlighted key; 0: the last one (as every screen has it)
#endif
  uint8_t key_wide_last;       // 1: the main action (last in keys[]) takes double width
  // antenna check
  uint8_t flags;
  float swr, r, x, swr_edge_lo, swr_edge_hi;   // swr: best (at the dip); r, x: at the dip
  float t_swr, t_r, t_x;       // at the target frequency (the big number and the impedance row)
  dt_hz_t f_dip, bw, target, f0, f1, band_lo, band_hi;
  const char *mode;            // operating mode under TARGET (CW / SSB / ...), or NULL
#ifdef DT_LITEVNA
  const char *mode_label;      // the row's own label (LiteVNA: CHANNEL on the FPV 5.8 GHz bands), or NULL
#endif
#ifdef DT_LITEVNA
  // FPV 5.8 GHz channel table: bands A, B, E, F, R (columns) of eight channels (rows)
  const uint16_t (*ch_mhz)[8]; // the frequencies, MHz
  float ch_swr[5][8];          // SWR at each, 0 = no reading
  uint8_t ch_sel, ch_target;   // the cursor (band * 8 + channel); the channel the target is on, 255 none
#endif
  float curve[DT_CURVE_MAX];   // SWR across the sweep
  uint8_t curve_n;
  uint8_t stamp;               // DUDE APPROVED easter egg visible
  uint8_t uncal;               // no calibration loaded: show a warning instead of the trim hint
  uint8_t stars;               // star rating of the dip, 0 none
  // saved result drawn under the live curve (compare)
  const uint16_t *ref_curve;   // SWR x100 per point, NULL = none
  uint8_t ref_n;
  dt_hz_t ref_f0, ref_f1;
  const char *ref_label;       // e.g. "#3  1.20 @ 14.050"
#ifdef DT_LITEVNA
  float ref_t_swr;             // the saved curve's SWR at the target, 0 = the target is outside what it swept
  float ref_best;              // the saved result's best SWR ...
  dt_hz_t ref_f_dip;           // ... and where it was
  int8_t ref_cmp;              // live against saved at the target: 1 better, 0 about the same, -1 worse
#endif
  // tune mode (uses swr, r, x, uncal; flags DTM_VALID / DTM_OPEN)
  dt_hz_t tune_f, tune_step;
  float tune_best;             // lowest SWR seen at this frequency, 0 = none
  // charts (also use f0, f1, band_lo, band_hi; marker values in swr, r, x)
  uint8_t chart, chart_n, mk;  // chart type, samples, marker sample
#ifdef DT_LITEVNA
  // Cable Fault (a chart of echo level against distance, ca[] in dB)
  dt_hz_t ant_f; float ant_len[5]; uint8_t ant_vf, ant_feet; const char *ant_band;   // Antenna Calculator: frequency, lengths in m, wire factor %, feet, band name
  uint8_t note_kind;           // note: 0 plain, 1 done (yellow), 2 error (red)
  uint8_t note_tight;          // a list may draw its rows tighter so that its note shows (Settings, on the country)
  uint8_t note_rows;           // with note_tight: room for this many note lines whatever the note is, so the rows stay where they are when the note changes (0: the note's own)
  uint8_t avg_n;               // Antenna Check: sweeps averaged (0: off)
  uint8_t cal_over;            // Antenna Check: the readings after calibration are impossible (|S11| above 1): red warning
  const char *exp_msg;         // Antenna Check, held: the hint or what TO SD did
  float flt_dmax, flt_res, flt_d1, flt_db1, flt_d2, flt_db2;   // metres: the far end of the chart, what it can tell apart, the two strongest echoes
  uint8_t flt_feet, flt_zoom, flt_peaks, flt_nocal;
  uint8_t mkb_on, mkb;         // the second marker B: set, and its sample
  dt_hz_t mkb_f; float mkb_swr;
#endif
  dt_hz_t mk_f;                // marker frequency
  float ca[DT_CHART_MAX];      // SWR / gamma real / R
  float cb[DT_CHART_MAX];      // -    / gamma imag / X
#ifdef DT_RES_MARK
  // Smith and R + jX: where X crosses zero (#76). The line under the chart describes res_sel,
  // the one nearest the marker.
  uint8_t res_n, res_sel;
  float res_x[DT_RES_MAX];     // where: Smith, gamma (on the real axis); R + jX, 0 to 1 along the sweep
  dt_hz_t res_f;
  float res_r, res_swr;
#endif
  // cable check
  uint8_t cab_flags;           // DT_CABLE_* (0 = not measured yet), plus busy below
  uint8_t cab_busy, cab_feet, cab_nocal;
  float cab_len;               // metres
  float cab_vf;
  const char *cab_coax;
  float cab_loss_hf, cab_loss_vhf;   // dB one way at 28 and 146 MHz, < 0 = not measured
  const char *cab_band;        // band in use, for the "LOSS ON" row (NULL: none or not measured)
  float cab_loss_band;
  uint8_t cab_band_hf;         // the band in use is below 45 MHz
  // coax selector pushed up over the rows (coax_open)
  uint8_t coax_open, coax_n, coax_sel;
  const char *coax_name[DT_COAX_LIST_MAX];
  float coax_vf[DT_COAX_LIST_MAX];
  // custom velocity factor keypad (0.XX, the leading 0. is fixed)
  uint8_t vf_edit, vf_n, vf_d0, vf_d1, vf_key, vf_err;
  // coax test
  uint8_t cx_step, cx_busy;    // 0 length, 1 open, 2 short, 3 results
  const char *cx_len;          // real length typed so far, e.g. "50.0", or NULL = not given
  const char *cx_unit, *cx_stepv;   // "ft" / "m", the jog step e.g. "1 ft"
  const char *cx_msg;          // a warning for this step, or NULL
#ifdef DT_LITEVNA
  uint8_t conn;                // DT_SCR_CONNECT: 1 Loss / Gain, 2 Choke Check, 3 Coil / Capacitor, 4 Cable Fault
  const char *kb_text;         // DT_SCR_NAMEKB: what is typed so far
  uint8_t kb_sel, kb_max;      // the key the jog is on (0-39 letters, 40 SPACE, 41 DEL, 42 OK), and the most characters
  // DT_SCR_PART (state and flags as dt_part.h: DT_PART_*, DT_PARTF_*)
  uint8_t part_state, part_cap, part_flags, part_busy, part_more;   // part_more: a VHF/UHF calibration would read smaller parts
  float part_val, part_r, part_x, part_q, part_lim;   // henry or farad (ohm for a resistor), the series resistance, the reactance there and Q, the limit that was crossed (H or F)
  dt_hz_t part_f, part_srf, part_flo, part_fhi;   // read at; the part's self-resonance (0: not in the sweeps); the range swept
#endif
  float cx_z0, cx_vf, cx_delay; // results: Z0 (0 = couldn't tell), VF (0 = no length), one-way delay s
  // keypad
  const char *kp_text;         // digits typed so far
  const char *kp_err;          // why the last entry was refused, or NULL
  // list screens (menu, bands, setup, settings)
  dt_item_t items[DT_LIST_MAX];
  uint8_t n_items, sel, numbered;
  const char *note;            // description under the list
#ifdef DT_LITEVNA
  uint8_t sect_n, sect_at[4], guide;           // main menu: captions that start before these rows; the first-time steps (1: no calibration, 2: starter calibrations only)
  const char *sect_name[4];
#endif
#ifdef DT_FV2
  const char *owner;           // main menu: call sign line above the keys, or NULL (not on the H4: its RAM is nearly full)
#endif
  // calibration
  uint8_t cal_step;            // 0 open, 1 short, 2 load
  uint8_t cal_done_mask;       // bit per finished step
  uint8_t cal_save_bad;        // the calibration did not read back from flash
  uint8_t cal_warn;            // 0 none, else what the part reads like: 1 open, 2 short, 3 load; 4 the OPEN step was a load
  uint8_t cal_busy;            // measuring now
#ifdef DT_LITEVNA
  uint8_t cal_bad;             // with cal_warn 4, 5 or 8: the parts to measure again (bit 0 OPEN, 1 SHORT, 2 LOAD)
#endif
  const char *cal_name;        // e.g. "HF ALL"
  dt_hz_t cal_lo, cal_hi;
  uint16_t cal_points;
  const char *cal_bands;       // e.g. "160m - 10m"
  const char *cal_band_list[12];
  uint8_t cal_band_n;
#ifdef DT_CAL_EVERYTHING
  uint8_t cal_rough;           // the calibration just saved is Everything: used only where no other reaches
#endif
#ifdef DT_S21
  uint8_t cal_thru;            // the calibration has the THRU step (cal done), or is at it (cal step 3)
  // PORT 2 screens. need: 0 ready, 1 the band's calibration has no THRU step, 2 no calibration at all
  uint8_t s21_need;
  const char *s21_cal;         // need 1: the calibration the THRU step would be added to
  // Loss / Gain (a chart: also f0, f1, band_lo, band_hi, chart_n, ca[], mk, mk_f)
  float loss_mk, loss_pk;      // dB at the marker; the least loss in the sweep
  dt_hz_t loss_pk_f;
#ifdef DT_LITEVNA
  const int16_t *ref_db;       // Loss / Gain: a saved curve to draw behind the live one (hundredths of a dB, chart_n values), or NULL
#endif
  // Filter Check
  uint8_t fl_state, fl_busy;   // 0 not measured yet, 1 measured
  uint8_t fl_type;             // DT_FILT_* (dt_analyzer.c)
  uint8_t fl_inside;           // the band in use is inside the passband
  float fl_loss;               // dB through it in the band in use (negative: a loss)
  float fl_peak;               // the least loss anywhere, or a notch's depth
  dt_hz_t fl_lo, fl_hi, fl_f;  // the 3 dB edges; a notch's deepest point
  float fl_blk[3];             // dB at half, twice and three times the band's center; above 0: not in the sweep
  const char *fl_blk_name[3];  // "80m  3.575 MHz"
#endif
#ifdef DT_PORT_EXT
  const char *kp_hint;         // the number pad: what to type, in place of the frequency hint
  uint8_t cab_ext;             // Cable Check opened from the port extension keypad: 1 no reading to use yet, 2 USE takes this one
  const char *ext_txt;         // "EXT 5.0 ns" in the status bar while a port extension is on, else NULL
#endif
  // about
  const char *version;
#if !defined(DT_V2) || defined(DT_LITEVNA)
  const char *build;           // "2026-12-15 20:07" (UTC), or NULL: what tells one build from another
#endif
} dt_model_t;
#ifdef DT_LITEVNA
int dt_list_rows_h(const dt_model_t *m, int row_h);   // the height of a list row as it is drawn (the touch code divides by it)
#endif

// Build the display list for the model's screen (call dt_gfx_render after)
void dt_screen_build(const dt_model_t *m);

// Layout constants shared with touch handling
// DT_SMALL: the 2.8" V2_2 panel (240 x 320 portrait). Same pixel pitch as the
// 4" panels (~143 PPI), so type keeps its size and the layout loses rows instead.
#define DT_SMALL      (DT_H < 400)
#if DT_SMALL
int dt_help_pages(const char *note);   // pages the help text takes (the help screen draws page m->sel)
#endif
#define DT_STATUS_H   22
#ifdef DT_FV2
#define DT_KEYS_Y     468                            // taller keys (64 against 36) and 24 more lines for lists, notes and help
#elif DT_SMALL
#define DT_KEYS_Y     (DT_H - 36)                    // 2.8" V2_2: the same 36-line keys, at the bottom
#else
#define DT_KEYS_Y     444
#endif
#define DT_KEYS_H     (DT_H - DT_KEYS_Y)
#define DT_MENU_ROW_H 36
#ifdef DT_LITEVNA
#define DT_SECT_H     15                            // a caption between groups of rows on the main menu
#define DT_SETTINGS_NOTE_ROWS 4                     // Settings reserves this many note lines (the longest note is 4)
#define DT_SECT_ROW_H 31                            // and the rows then, to leave room for the first-time steps
#endif
#define DT_HERO_H     (DT_SMALL ? 92 : 100)               // big-number card
#define DT_CHOKE_ROW_H 30   // Choke Check's twelve rows, with room for its note under them
#define DT_CAL_ROWS_Y 224                             // calibration steps: the rows OPEN, SHORT, LOAD
#define DT_CAL_ROW_H  38
#define DT_CHECK_ROW_H    29                              // Antenna Check detail rows
#if DT_SMALL                                              // BAND EDGES is dropped: TARGET is row 4
#define DT_CHECK_TARGET_Y (DT_STATUS_H + DT_HERO_H + 3 * DT_CHECK_ROW_H)
#else
#define DT_CHECK_TARGET_Y (DT_STATUS_H + 100 + 4 * DT_CHECK_ROW_H)   // the TARGET row
#endif
#define DT_CHECK_MODE_H   24                              // indented MODE sub-row under TARGET
#define DT_CHECK_MODE_Y   (DT_CHECK_TARGET_Y + DT_CHECK_ROW_H)
#define DT_CABLE_LEN_H    (DT_SMALL ? 92 : 100)           // Cable Check length card
#define DT_CABLE_COAX_Y   (DT_STATUS_H + DT_CABLE_LEN_H)  // the COAX row under it
// Coax row under a touch while the selector is open: 0..n-1,
// -1 on the box but not a row (the heading), -2 outside the box
int dt_coax_hit(const dt_model_t *m, int x, int y);
// Charts: plot area (SWR and R/X use a frame inside it, Smith the whole height)
#if DT_SMALL
#define DT_CHART_Y    96
#define DT_CHART_H    188
#define DT_CHART_PX   10
#define DT_CHART_PY   (DT_CHART_Y + 4)
#define DT_CHART_PW   220
#define DT_CHART_PH   162
#else
#define DT_CHART_Y    116
#define DT_CHART_H    296
#define DT_CHART_PX   12                                // SWR, R/X frame
#define DT_CHART_PY   (DT_CHART_Y + 4)
#define DT_CHART_PW   296
#define DT_CHART_PH   270
#endif
// Sample nearest a touch on the chart, or -1
int dt_chart_hit(const dt_model_t *m, int x, int y);

// Frequency keypad: 3 x 4 grid of 1-9, ".", 0, backspace
#define DT_KP_LEN     10
#ifdef DT_LITEVNA
// The name keyboard (DT_SCR_NAMEKB): four rows of ten keys, then SPACE, DEL and OK; the layout is shared with dt_ui.c's hit test
#define DT_KB_COLS    10
#define DT_KB_Y       116
#define DT_KB_ROW_H   54
#define DT_KB_KEYS    40
#define DT_KB_SPACE   40
#define DT_KB_DEL     41
#define DT_KB_OK      42
#define DT_KB_COUNT   43
static const char dt_kb_chars[DT_KB_KEYS + 1] = "1234567890QWERTYUIOPASDFGHJKL-ZXCVBNM.:%";
#endif
#define DT_KP_MIN     10000                             // 10 kHz
#define DT_KP_Y       (DT_SMALL ? 100 : 128)
#define DT_KP_ROW_H   (DT_SMALL ? 46 : 76)
// Key under a touch: '0'-'9', '.', '<' (backspace) or 0 for none
char dt_kp_key_at(int x, int y);
// Custom velocity-factor keypad (same grid): 0..11, or -1
int dt_vf_key_at(int x, int y);
#define DT_KEY_DOWN   "\x01"
#define DT_KEY_UP     "\x02"
#define DT_LIST_ROW_H (DT_SMALL ? 30 : 38)
#ifdef DT_LITEVNA
// FPV channel table geometry: best channels, band letters, 5 x 8 cells, one line of key
#define DT_CH_HEAD_H  52
#define DT_CH_COLS_Y  (DT_STATUS_H + DT_CH_HEAD_H)
#define DT_CH_GRID_Y  (DT_CH_COLS_Y + 20)
#define DT_CH_PITCH   ((DT_KEYS_Y - 22 - DT_CH_GRID_Y) / 8)
#define DT_CH_X0      19                  // a narrow column with the channel numbers sits to the left
#define DT_CH_COLW    60
// Cell under a touch: band * 8 + channel, or -1
int dt_chan_at(int x, int y);
#endif
// Which soft key a touch at x falls on (0..3), given the model's key layout
// Star rating for a band's best SWR: 5 at 1.2 or lower, 4 to 1.5, 3 to 2.0,
// 2 to 2.5, 1 to 3.0, 0 above 3
int dt_stars(float swr);
#ifdef DT_LITEVNA
// The SWR scale of every screen (compared with the value as shown, to 2 decimals): GREAT up to 1.50, GOOD up to 2.00, FAIR up to 3.00
#define DT_SWR_GREAT 1.505f
#define DT_SWR_GOOD  2.005f
#define DT_SWR_FAIR  3.005f
// 0 good (GREAT, GOOD), 1 fair, 2 poor
#define DT_SWR_CLASS(s) ((s) <= DT_SWR_GOOD ? 0 : (s) <= DT_SWR_FAIR ? 1 : 2)
const char *dt_swr_word(float swr);   // GREAT / GOOD / FAIR / POOR
#endif
int dt_key_at(const dt_model_t *m, int x);

// Number formatting without printf (keeps float printf code out of flash)
char *dt_fmt_uint(char *p, uint32_t v);
char *dt_fmt_fixed(char *p, float v, int decimals);
char *dt_fmt_freq(char *p, dt_hz_t hz);     // "14.050 MHz", "595 kHz"

// Names of the cable tools: LiteVNA 64 says what each one does, the other models keep the old names
#ifdef DT_LITEVNA
#define DT_NM_CABLE    "Cable Length and Loss"
#define DT_NM_CABLE_UP "CABLE LENGTH AND LOSS"
#define DT_NM_CABLE_POSS "the Cable Length and Loss"
#define DT_NM_COAX     "Coax Impedance"
#define DT_NM_COAX_UP  "COAX IMPEDANCE"
#define DT_NM_FAULT_UP "FIND CABLE FAULT"
#else
#define DT_NM_CABLE    "Cable Check"
#define DT_NM_CABLE_UP "CABLE CHECK"
#define DT_NM_CABLE_POSS "Cable Check's"
#define DT_NM_COAX     "Coax Test"
#define DT_NM_COAX_UP  "COAX TEST"
#define DT_NM_FAULT_UP "CABLE FAULT"
#endif
