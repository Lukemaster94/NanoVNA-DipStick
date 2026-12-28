/*
 * Dude Tested full-screen interface (portrait, ports on top).
 *
 * Included at the end of ui.c so it can use the button and touch helpers.
 * Screens are drawn by dt_screens.c from a dt_model_t that this file fills
 * from the live firmware state. On the H4 this is the whole interface: the
 * NanoVNA-D Classic screens are not built (see dt_plot.c).
 *
 * GPL v3 or later, same as NanoVNA-D.
 */
#ifdef __DT_UI__
#include "dt_screens.h"
#ifndef DT_LITEVNA
#define DT_LITEVNA_POOR "HIGH"
#define DT_BAND_HIDDEN(b) 0     // only the LiteVNA 64 hides bands that its country does not have
#else
#define DT_LITEVNA_POOR "POOR"
#endif
#ifndef DT_BANDS_ALL
#define DT_BANDS_ALL DT_BAND_COUNT   // a build without the custom range (the ports define only DT_BAND_COUNT)
#endif

void lcd_set_rotation(uint8_t r);
void lcd_set_flip(bool flip);
#define DT_ROT_PORTRAIT      3     // MADCTL MX: ports on top (H4 turned a quarter turn clockwise)
#define DT_ROT_PORTRAIT_ALT  1     // the other portrait orientation, selectable in Settings

// Settings kept in the config's spare bytes, so the config layout does not change
#define DT_CFG_THEME     config._reserved[0]
#define DT_CFG_FLAGS     config._reserved[1]
#define DT_CFG_BAND      config._reserved[2]   // bits 0-4: last band used + 1 (0 = none). Bits 5-6: custom VF. Bit 7: ITU
#define DT_FLAG_ROT_ALT  0x01
#define DT_FLAG_JOG_REV  0x02
#define DT_FLAG_ITU0     0x04      // ITU region bit 0 (was Classic Mode; ignored legacy bit reused)
#define DT_FLAG_IMPORTED 0x08      // stock-layout calibrations already looked for
#define DT_FLAG_METRES   0x20      // Cable Check in metres (default feet)
#define DT_FLAG_VF_CUSTOM 0x40     // Cable Check uses a typed velocity factor, not a coax in the list
#define DT_FLAG_VF_B4    0x80      // custom VF hundredths, bit 4
#ifdef DT_LITEVNA
// German texts (LiteVNA only): bit 2 of _reserved[3], the byte the Averaging setting keeps (0xA0 | code; code uses bits 0-1).
// NOT a bit of DT_CFG_FLAGS: all eight of those are taken (0x10 is the 75 ohm reference). Only valid while the high nibble is 0xA.
#define DT_LANG_ON       ((config._reserved[3] & 0xF4) == 0xA4)
#define DT_LANG_TOGGLE() (config._reserved[3] = (uint8_t)(((config._reserved[3] & 0xF0) == 0xA0 ? config._reserved[3] ^ 4 : 0xA4)))
#define DT_AVG_KEEP()    ((config._reserved[3] & 0xF0) == 0xA0 ? config._reserved[3] & 4 : 0)
#endif
#ifdef DT_FLAG_Z75       // every settings bit must have one meaning only (the language once sat on 0x10 = the 75 ohm reference)
_Static_assert((DT_FLAG_ROT_ALT | DT_FLAG_JOG_REV | DT_FLAG_ITU0 | DT_FLAG_IMPORTED | DT_FLAG_METRES | DT_FLAG_VF_CUSTOM | DT_FLAG_VF_B4 | DT_FLAG_Z75)
               == DT_FLAG_ROT_ALT + DT_FLAG_JOG_REV + DT_FLAG_ITU0 + DT_FLAG_IMPORTED + DT_FLAG_METRES + DT_FLAG_VF_CUSTOM + DT_FLAG_VF_B4 + DT_FLAG_Z75,
               "two settings share a flag bit");
#endif
// Custom velocity factor is 0.00-0.99 (two digits). The config has no spare byte, so the
// hundredths are split across bits that the other settings do not use:
//   bits 0-3  theme high nibble (that nibble is the coax index when custom is off)
//   bit 4     DT_FLAG_VF_B4
//   bit 5     DT_CFG_BAND bit 0x20
//   bit 6     DT_CFG_BAND bit 0x40
// ITU region: FLAGS bit 0x04 + BAND bit 0x80, see dt_itu_load()
#define DT_BAND_MASK     0x1F
#define DT_BAND_VF_MASK  0x60
#define DT_BAND_ITU1     0x80
#define DT_BAND_NUM      (DT_CFG_BAND & DT_BAND_MASK)
#define DT_SET_BAND(n)   (DT_CFG_BAND = (uint8_t)((DT_CFG_BAND & ~DT_BAND_MASK) | ((n) & DT_BAND_MASK)))
#define DT_FLAG_CLASSIC  DT_FLAG_ITU0   // old name kept for the sim's legacy-flag test
// Theme byte: low nibble theme, high nibble Cable Check coax type
#ifdef DT_LITEVNA
// LiteVNA 64 has three themes: 0 PURPLE, 1 NIGHT, 2 PHOSPHOR. The stored number stays what older builds wrote (PURPLE 5, NIGHT 1,
// PHOSPHOR 3), so a setting, an old backup and a way back to an older build all agree. Anything else (a theme that is gone, an
// empty or new config, a number from a later build) is PURPLE.
static const uint8_t dt_theme_code[3] = { 5, 1, 3 };
static int dt_theme_of(unsigned s) { s &= 0x0F; return s == 1 ? 1 : s == 3 ? 2 : 0; }
#define DT_THEME_IDX     dt_theme_of(DT_CFG_THEME)
#else
#define DT_THEME_IDX     ((DT_CFG_THEME & 0x0F) % DT_THEME_COUNT)
#endif
#define DT_COAX_IDX      ((DT_CFG_THEME >> 4) % DT_COAX_COUNT)

#if defined(DT_LITEVNA) && defined(__USE_SD_CARD__)
#define DT_CAL_SETS            // LiteVNA 64: Settings > Cal sets (several calibration sets on the SD card)
#endif
#if defined(DT_LITEVNA) && defined(DT_S21)
#define DT_BAND_PICK                                // BAND on Loss / Gain, Filter Check and the charts: the band list from there
#endif
#ifdef DT_LITEVNA
#define DT_NAME_LEN    14                // the longest name for a saved result
#endif
#ifdef DT_LITEVNA
#define DT_TOO_HIGH "Too high for this unit"
#else
#define DT_TOO_HIGH "Too high for the H4"
#endif
enum { V_MENU, V_CHECK, V_MULTI, V_GROUPS, V_BANDS, V_CAL_SETUP, V_CAL_STEP, V_CAL_DONE, V_SETTINGS, V_ABOUT, V_SAVED, V_TUNE, V_KEYPAD, V_CHART, V_CABLE, V_HELP, V_CABLE_TBL, V_COAXT, V_ADV,
       V_CUSTOM,     // V_CUSTOM: BANDS > Custom range (only with DT_CUSTOM_RANGE)
       V_FILTER, V_CHOKE      // Filter Check and Choke Check on PORT 2 (only with DT_S21)
#ifdef DT_BAND_RC_FIRST
       , V_CHAN               // FPV 5.8 GHz channels (LiteVNA 64: FPV 5.8G bands)
#endif
#ifdef DT_CAL_SETS
       , V_SETS               // Settings > Cal sets: calibration sets on the SD card (LiteVNA 64)
#endif
#ifdef DT_LITEVNA
       , V_PART               // Advanced > Coil / Capacitor: what a part on PORT 1 is worth (LiteVNA 64)
       , V_NAME               // Saved results > NAME: a name for the result, picked from a list (LiteVNA 64)
       , V_NAMEKB             // ... or typed on a keyboard (LiteVNA 64)
       , V_ANT                // Advanced > Antenna Calculator: wire lengths for a frequency (LiteVNA 64)
       , V_RES                // Advanced > Resonance List: where the antenna is resonant, with R and SWR (LiteVNA 64)
       , V_FIT                // Advanced > Which Bands Fit?: every calibrated band rated, best first (LiteVNA 64)
       , V_SVC                // Advanced > Radio Services: the radio services of the chosen country, one tap to their frequency (LiteVNA 64)
#endif
};

// Main menu entries
// Cable Check coax types: velocity factor (typical; foam and solid versions differ)
static const struct { const char *name; float vf; } dt_coax[] = {
  {"RG-58", 0.66f}, {"RG-8X", 0.78f}, {"RG-213", 0.66f}, {"LMR-240", 0.84f},
  {"LMR-400", 0.85f}, {"RG-174", 0.66f}, {"RG-316", 0.69f}, {"RG-6", 0.85f}, {"RG-59", 0.66f},
};
#define DT_COAX_COUNT ((int)(sizeof dt_coax / sizeof dt_coax[0]))
#define DT_VF_MIN 30                 // custom velocity factor: 0.30 or more (real coax is about 0.60-0.95)
static int dt_vf_on(void) { return (DT_CFG_FLAGS & DT_FLAG_VF_CUSTOM) != 0; }
static int dt_vf_hh(void) {          // 0-99, only meaningful while dt_vf_on()
  int v = (DT_CFG_THEME >> 4) & 0x0F;
  if (DT_CFG_FLAGS & DT_FLAG_VF_B4) v |= 0x10;
  if (DT_CFG_BAND & 0x20) v |= 0x20;
  if (DT_CFG_BAND & 0x40) v |= 0x40;
  return v > 99 ? 99 : v;
}
static char *dt_cat(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }

// Cable Check loss table: one frequency per band
static const struct { const char *name; freq_t f; } dt_loss_tbl[] = {
  {"160m", 1850000}, {"80m", 3650000}, {"40m", 7150000}, {"20m", 14175000}, {"15m", 21225000},
  {"10m", 28500000}, {"6m", 50300000}, {"2m", 146000000}, {"1.25m", 223500000}, {"70cm", 440000000},
  {"LoRa 868", 868000000}, {"LoRa 915", 915000000},
};
#define DT_LOSS_TBL ((int)(sizeof dt_loss_tbl / sizeof dt_loss_tbl[0]))
#define DT_C_MPS      299792458.0f

// The main menu holds what a first-time user needs. Charts and tests that go deeper sit one
// level down, under Advanced, so new ones never crowd the first screen.
#ifdef DT_LITEVNA
enum { M_CHECK, M_MULTI, M_TUNE, M_SWR, M_CABLE, M_CAL, M_ADV, M_SETTINGS, M_COUNT };   // Saved Results lives in Settings
#else
enum { M_CHECK, M_MULTI, M_TUNE, M_SWR, M_CABLE, M_SAVED, M_CAL, M_ADV, M_SETTINGS, M_COUNT };
#endif
#ifdef DT_S21
#ifdef DT_LITEVNA
enum { A_SMITH, A_RX, A_SVC, A_RES, A_ANT, A_COAXT, A_FAULT, A_PART, A_LOSS, A_FILTER, A_CHOKE, A_COUNT };   // charts, antenna questions, cables and parts; the last three measure through PORT 2
#else
enum { A_SMITH, A_RX, A_COAXT, A_LOSS, A_FILTER, A_CHOKE, A_COUNT };   // the last three measure through PORT 2
#endif
_Static_assert(DTM_FILT_NOSIG == DT_FILT_NOSIG && DTM_FILT_NOTCH == DT_FILT_NOTCH, "dt_screens.h has the filter types of nanovna.h");
#else
enum { A_SMITH, A_RX, A_COAXT, A_COUNT };   // the SWR Chart is on the main menu: an SWR curve is a beginner's view too
#endif
#if defined(DT_V2) && !defined(DT_S21)
#define DT_VERSION "DT-1.17"      // the DipStick these ports were last brought up to; they show their own version
#else
#define DT_VERSION "DT-2.01"      // shown on the H4's About screen (keep main.c's "info" text in step), and on the
                                  // 4" V2_2, which builds the 2.0 features (NANOVNA_V2/Makefile DT_FEATURES)
#endif
#define DT_FV2_VERSION "V0.17"    // the NanoVNA-F V2 port's own version (the same number is in NANOVNA_F_V2/Makefile)
#define DT_LITEVNA_VERSION "V2.1-test2"  // the LiteVNA 64 port's own version (the same number is in LITEVNA64/compile.sh)
#if defined(DT_FV2)
#if defined(DT_DEEPVNA)           // DeepVNA 101: its own version number (the same number is in NANOVNA_F_V2/Makefile)
#undef DT_FV2_VERSION
#define DT_FV2_VERSION "V0.2.3"
#define DT_FV2_NAME "DeepVNA 101 port "
#elif defined(DT_FV3)             // NanoVNA-F V3: its own version number (the same number is in NANOVNA_F_V2/Makefile)
#undef DT_FV2_VERSION
#define DT_FV2_VERSION "V0.2"
#define DT_FV2_NAME "NanoVNA-F V3 port "
#elif defined(DT_F1)              // original NanoVNA-F: its own version number (the same number is in NANOVNA_F/Makefile)
#undef DT_FV2_VERSION
#define DT_FV2_VERSION "V0.2"
#define DT_FV2_NAME "NanoVNA-F port "
#elif defined(DT_FV2_REVC)
#define DT_FV2_NAME "NanoVNA-F V2 Rev.C "
#else
#define DT_FV2_NAME "NanoVNA-F V2 port "
#endif
// About line with the screen ID added, filled in by the port at start-up (dt_fv2_set_lcd). The ID
// is what tells the F V2's different LCD panels apart, so it is the first thing to ask for in a report.
static char dt_fv2_about[56];
// callsign.txt from the update drive, for the main menu: read once at start-up (NANOVNA_F_V2/callsign.c).
// Longer files are ignored, as the stock firmware does.
#define DT_OWNER_MAX 50
static char dt_owner[DT_OWNER_MAX + 1];   // "" = none
static void dt_fv2_set_lcd(const uint8_t id[3]) {
  static const char base[] = DT_FV2_VERSION " \x80 LCD ", hex[] = "0123456789ABCDEF";
  char *q = dt_fv2_about;
  for (const char *b = DT_FV2_NAME; *b;) *q++ = *b++;
  for (const char *b = base; *b;) *q++ = *b++;
  for (int k = 0; k < 3; k++) { *q++ = hex[id[k] >> 4]; *q++ = hex[id[k] & 15]; }
  *q = 0;
}
#endif
// Settings entries
#if defined(DT_DEEPVNA)
// DeepVNA 101: like the F V2 (no SD card, no H4 generator chip, its own U-disk bootloader), but
// with a dimmable backlight and a screen that can be turned over. Entries past S_COUNT are never listed.
enum { S_THEME, S_BRIGHT, S_SCREEN, S_JOG, S_TOUCH, S_REF, S_ITU, S_ABOUT, S_COUNT, S_GEN = S_COUNT, S_BACKUP, S_RESTORE, S_DFU };
#elif defined(DT_FV2)
// NanoVNA-F V2: no SD card, no H4 generator chip, firmware goes in through its own
// U-disk bootloader, and the screen has one way up. Entries past S_COUNT are never
// listed (their code stays as is); they reuse S_COUNT's number on, so every index
// stays inside M.items[].
enum { S_THEME, S_JOG, S_TOUCH, S_REF, S_ITU, S_ABOUT, S_COUNT, S_BRIGHT = S_COUNT, S_SCREEN, S_GEN, S_BACKUP, S_RESTORE, S_DFU };
#elif defined(DT_LITEVNA)
// LiteVNA 64: V2_2's entries, plus a dimmable backlight (lv_backlight in LITEVNA64/board.c),
// the microSD slot (LITEVNA64/sd.c) and the port extension (DT_PORT_EXT).
// Cal sets (DT_CAL_SETS, defined at the top): one row for the SD card's calibration sets and the
// old backup in place of the two rows Back up to SD / Restore from SD.
#ifdef DT_PORT_EXT
enum { S_THEME, S_BRIGHT, S_SCREEN, S_JOG, S_LANG, S_TOUCH, S_REF, S_ITU, S_AVG, S_EXT, S_SETS, S_DFU, S_ABOUT, S_COUNT, S_GEN = S_COUNT };
#else
enum { S_THEME, S_BRIGHT, S_SCREEN, S_JOG, S_LANG, S_TOUCH, S_REF, S_ITU, S_AVG, S_SETS, S_DFU, S_ABOUT, S_COUNT, S_GEN = S_COUNT };
#endif
#elif defined(DT_V2)
// V2_2: no dimmable backlight, no SD card, no H4 generator chip: those entries
// sit past S_COUNT, so they are never listed (their code stays as is). They
// start at S_COUNT's own number so the last one stays inside M.items[].
enum { S_THEME, S_SCREEN, S_JOG, S_TOUCH, S_REF, S_ITU, S_DFU, S_ABOUT, S_COUNT, S_BRIGHT = S_COUNT, S_GEN, S_BACKUP, S_RESTORE };
#else
enum { S_THEME, S_BRIGHT, S_SCREEN, S_JOG, S_TOUCH, S_REF, S_ITU, S_GEN, S_BACKUP, S_RESTORE, S_DFU, S_ABOUT, S_COUNT };
#endif

// ITU region code: FLAGS 0x04 = bit 0, BAND 0x80 = bit 1.
//   0 = Region 2 (virgin), 1 = Region 2 (0x04 alone is the old Classic Mode flag,
//   so units upgraded from DT-0.4/0.5 stay on Region 2), 2 = Region 1, 3 = Region 3
static int dt_itu_load(void) {
  int c = ((DT_CFG_FLAGS & DT_FLAG_ITU0) ? 1 : 0) | ((DT_CFG_BAND & DT_BAND_ITU1) ? 2 : 0);
  return c == 2 ? DT_ITU_R1 : c == 3 ? DT_ITU_R3 : DT_ITU_R2;
}
static void dt_itu_store(int r) {
  DT_CFG_FLAGS &= (uint8_t)~DT_FLAG_ITU0;
  DT_CFG_BAND &= (uint8_t)~DT_BAND_ITU1;
  if (r == DT_ITU_R1) DT_CFG_BAND |= DT_BAND_ITU1;
  else if (r == DT_ITU_R3) { DT_CFG_BAND |= DT_BAND_ITU1; DT_CFG_FLAGS |= DT_FLAG_ITU0; }
}

typedef struct { const char *name, *span; freq_t lo, hi; uint8_t slot; } dt_calrange_t;
static const dt_calrange_t dt_cal_ranges[] = {
  {"HF ALL",    "1.5\x83" "31 MHz",    1500000,   31000000, 0},
  {"VHF/UHF",   "45\x83" "475 MHz",   45000000,  475000000, 1},
  {"LoRa/33cm", "800\x83" "1000 MHz", 800000000, 1000000000, 2},
#ifdef DT_V2
#ifdef DT_F1
  {"1-1.3 GHz", "1\x83" "1.3 GHz",     1000000000U, 1300000000U, 3},   // original NanoVNA-F: 23cm and ADS-B 1090
#else
#ifdef DT_DEEPVNA
  {"1-1.5 GHz", "1\x83" "1.5 GHz",     1000000000U, 1500000000U, 3},   // 23cm, ADS-B (the DeepVNA stops at 1.5 GHz)
#else
  {"1-3 GHz",   "1\x83" "3 GHz",       1000000000U, 3000000000U, 3},   // 23cm, ADS-B, 2.4 GHz
#ifdef DT_FREQ64
  {"3-6.3 GHz", "3\x83" "6.3 GHz",     3000000000ULL, 6300000000ULL, 4},   // 5 GHz Wi-Fi and the top of the LiteVNA 64
#ifdef DT_CAL_EVERYTHING
  {"EVERYTHING", "1.5\x83" "1000 MHz", 1500000, 1000000000, 5},    // the rough one (slot 5: a band's until it is calibrated)
#endif
#endif
#endif
#endif
};
#ifdef DT_FREQ64
#ifdef DT_CAL_EVERYTHING
#define DT_CAL_PRESETS 6
#define DT_CAL_WIDE    5                       // the accurate ranges: HF ALL to 3-6.3 GHz
#define DT_CAL_SEL_BAND DT_CAL_PRESETS
#define DT_CAL_EXACT(range) ((range) >= DT_CAL_WIDE)
#else
#define DT_CAL_PRESETS 5
#endif
#else
#define DT_CAL_PRESETS 4
#endif
#define DT_CAL_BAND_SLOT (SAVEAREA_MAX - 1)   // "This band only" (5 slots on the SAA-2N)
#elif defined(DT_CAL_EVERYTHING)
  // DT-2.0: one rough calibration for the whole of 1.5 to 1000 MHz. dt_find_cal_slot() takes the narrowest
  // calibration that covers a range, so this one is used only where none of the others reaches:
  // between HF and VHF/UHF, between VHF/UHF and LoRa, and for any custom range. 201 points over
  // 1 GHz are 5 MHz apart (HF ALL: 0.15 MHz), which is why the accurate ranges are not stretched
  // to meet instead. It has slot 3, which is a band's slot until this is calibrated.
  {"EVERYTHING", "1.5\x83" "1000 MHz", 1500000, 1000000000, 3},
};
#define DT_CAL_PRESETS 4
#define DT_CAL_WIDE    3                       // the accurate ranges, HF ALL to LoRa/33cm
#define DT_CAL_SEL_BAND DT_CAL_PRESETS         // the This band only row in Calibrate
#define DT_CAL_EXACT(range) ((range) >= DT_CAL_WIDE)   // Everything, like This band only, replaces whatever its slot holds
#else
};
#define DT_CAL_PRESETS 3
#endif
#ifndef DT_CAL_WIDE
#define DT_CAL_WIDE    DT_CAL_PRESETS          // every preset is an accurate range
#define DT_CAL_SEL_BAND 3
#define DT_CAL_EXACT(range) ((range) == DT_CAL_PRESETS)
#endif

#ifdef DT_LITEVNA
#define DT_SCAN_GROUPS   // SCAN opens a list of the groups first (the LiteVNA 64 build only)
#endif
static const struct { const char *name, *span; uint8_t first, count; } dt_groups[] = {
  {"HF",             "160m\x83" "10m",   DT_BAND_HF_FIRST,   DT_BAND_VU_FIRST - DT_BAND_HF_FIRST},
  {"VHF / UHF",      "6m\x83" "23cm",    DT_BAND_VU_FIRST,   DT_BAND_LORA_FIRST - DT_BAND_VU_FIRST},
  {"LoRa / ISM",     "433 \x80 868 \x80 915", DT_BAND_LORA_FIRST, DT_BAND_SVC_FIRST - DT_BAND_LORA_FIRST},
#ifdef DT_BAND_MW_FIRST
  {"Other services", "Air \x80 Marine \x80 GMRS \x80 CB", DT_BAND_SVC_FIRST, DT_BAND_MW_FIRST - DT_BAND_SVC_FIRST},
#ifdef DT_BAND_RC_FIRST
  {"Microwave",      "13cm \x83 5.8 GHz", DT_BAND_MW_FIRST, DT_BAND_RC_FIRST - DT_BAND_MW_FIRST},
  {"RC / FPV",       "433 \x83 5.8 GHz",  DT_BAND_RC_FIRST, DT_BAND_COUNT - DT_BAND_RC_FIRST},
};
#define DT_GROUPS 6
#else
  {"Microwave",      "13cm \x83 5.8 GHz", DT_BAND_MW_FIRST, DT_BAND_COUNT - DT_BAND_MW_FIRST},
};
#define DT_GROUPS 5
#endif
#else
  {"Other services", "Air \x80 Marine \x80 GMRS \x80 CB", DT_BAND_SVC_FIRST, DT_BAND_COUNT - DT_BAND_SVC_FIRST},
};
#define DT_GROUPS 4
#endif

#define DT_FIT_MAX 40                           // Scan Bands (LiteVNA 64): up to eight services and every band, compact
#define DT_FIT_WIN 9                            // rows on the screen at once; PAGE and the jog scroll
#if defined(DT_S21)
#define DT_MULTI_MAX 12                         // and Choke Check's twelve rows, 160m to 2m
#else
#define DT_MULTI_MAX 10
#endif
static struct {
  bool active, dirty, have;
  uint8_t view, sel, group;
  uint8_t cal_range;               // 0..2 presets, 3 = this band only
  uint8_t cal_step, cal_done, cal_warn, cal_busy, cal_save_bad;
#ifdef DT_LITEVNA
  uint8_t cal_bad;                                 // see dt_model_t
#endif
  dt_result_t res;
  // multi-band scan
  uint8_t multi_group, multi_busy, multi_n;
#ifdef DT_BAND_PICK
  uint8_t band_pick;                   // V_GROUPS / V_BANDS were opened from another screen: its view + 1, and it gets the band picked
#endif
#ifdef DT_SCAN_GROUPS
  uint8_t scan_pick;                   // V_GROUPS lists the groups for the multi-band scan: 1 from the menu, 2 from the scan
#endif
  uint8_t set_g;                       // Settings: 0 the four groups, else the settings of group set_g - 1
  uint8_t svc_g;                       // Radio Services: 0 the groups, else the services of group svc_g - 1
  freq_t  res_f[DT_LIST_MAX]; uint16_t res_r[DT_LIST_MAX]; float res_swr[DT_LIST_MAX]; uint8_t res_b[DT_LIST_MAX], res_n, res_nocal, res_cur; uint16_t res_tot;   // Resonance List: frequency, resistance (ohm), SWR, rows used, 1 = no calibration
#ifdef DT_LITEVNA
  uint8_t fit_b[DT_FIT_MAX], fit_i[DT_FIT_MAX], fit_n, fit_nocal, fit_top, fit_done, fit_all;   // Scan Bands: band (0x80 + n: service n), its best point (0..50), rows used, bands left out for want of a calibration, first row on the screen
  uint16_t fit_s[DT_FIT_MAX];                      // the SWR times 100 (0xFFFF: no calibration reaches it)
#else
  uint8_t fit_b[DT_MULTI_MAX], fit_n, fit_nocal;   // Which Bands Fit?: band (0x80 + n: service n), rows used, bands left out for want of a calibration
#endif
  uint8_t multi_state[DT_MULTI_MAX];   // 0 not scanned, 1 measured, 2 no calibration, 3 scanning
  float   multi_swr[DT_MULTI_MAX];
  freq_t  multi_f[DT_MULTI_MAX];
  // saved results
  uint16_t cmp_seq;                    // saved result drawn in Antenna Check, 0 = none
  uint8_t del_armed;                   // DELETE pressed once, press again to delete
  uint8_t sd_armed;                    // Restore pressed once, press again to restore
  uint8_t cal_armed;                   // This band only would replace a calibration another band uses: START again
                                       // (2: a whole range named the older calibrations inside it, which it replaces)
#ifdef DT_CAL_EVERYTHING
  uint8_t cal_inner;                   // those calibrations' slots, one bit each: cleared when the new one is saved
#endif
  const char *exp_msg;                 // under the curve while HOLD is on: what TO SD did
  uint8_t exp_bad;                     // ... and whether it went wrong
  freq_t ant_f;                        // Antenna Calculator: the frequency (0: not chosen yet)
  uint8_t ant_vf, kp_ant;              // ... the wire factor in percent; the keypad is typing its frequency
  const char *sd_msg;                  // result of the last SD backup / restore
#ifdef DT_CAL_SETS
  uint8_t set_state[6];                // Cal sets: 0 empty, 1 saved, 2 saved and the same as the unit; [4]: files of the old backup
  uint8_t set_arm;                     // 1 SAVE pressed once, 2 LOAD pressed once: press again
  uint8_t set_card;                    // the card answered the last time
  const char *set_msg;                 // result of the last SAVE / LOAD
#endif
  uint8_t band_save;                   // band changed with the arrows, not saved yet
  uint8_t chart, mk, mk_set;           // chart type, marker sample, marker placed by the user
  uint8_t fault_zoom, fault_nocal;     // Cable Fault: the chart shows a quarter of the distance; no calibration to measure with
  uint8_t mkb, mkb_on;                 // LiteVNA 64: the second marker B (SWR, Smith, R + jX charts): its sample, and whether it is set
  uint8_t chart_adv;                   // the chart was opened from Advanced: back returns there, not to the main menu
  uint8_t help_from, help_sel;         // the screen a help page was opened from
  uint8_t dfu_armed;
  uint8_t about_taps;                  // taps on the About screen (easter egg at 5)                   // Settings > Firmware update pressed once
  // cable check
  uint8_t cab_busy, cab_nocal, cab_pick, cab_pick_sel;   // cab_pick: coax selector box is up
  // coax test: step 0 length, 1 open, 2 short, 3 results
  uint8_t cx_step, cx_lstep, cx_err, cx_busy;
  int16_t cx_len10;                    // real length in tenths of a foot or metre, 0 = not given
  float cx_z0;
  dt_cable_t cx;
  uint8_t vf_edit, vf_n, vf_d0, vf_d1, vf_key, vf_err;  // custom velocity factor: 0.XX
  dt_cable_t cab;
  float cab_loss_hf, cab_loss_vhf, cab_loss_band;
  float cab_tbl[DT_LOSS_TBL];          // loss per dt_loss_tbl entry, < 0 = not measured
  int8_t cab_band;                     // band whose loss is in cab_loss_band, -1 none
  systime_t band_time;                 // when it changed
  // tune mode
  freq_t tune_f;
  uint8_t tune_step, tune_have;
#ifdef DT_LITEVNA
  uint8_t fit_grp;                     // Scan Bands: 0 all bands and the services, else the band group (dt_groups index + 1)
  uint8_t sets_cal;                    // Saved calibrations was opened from Calibrate (1): BACK returns there, not to Settings
  uint8_t cal_ret;                     // a screen with no calibration sent us to Calibrate: this view (bit 7: Cable Check for the port extension) is where it leads back when done
#endif
  int8_t tune_cal;                     // calibration slot covering tune_f, -1 none
  float tune_swr, tune_r, tune_x, tune_best;
  // frequency keypad (Tune Mode, and Antenna Check's TARGET)
  char kp[DT_KP_LEN + 1];
#ifdef DT_PORT_EXT
  uint8_t kp_ext;                      // the keypad types the port extension (Settings), not a frequency
  uint8_t cab_ext;                     // Cable Check was opened from that keypad: USE takes the reading as the port extension, CANCEL goes back to Settings
#endif
  uint8_t kp_target;                   // the keypad was opened from Antenna Check, to type the TARGET (issue #68);
                                       // 2 and 3: from Custom range, for its start and its end
  const char *kp_err;
#ifdef DT_CUSTOM_RANGE
  // Custom range as it is being typed (BANDS > Custom range). "Use this range" checks it and
  // makes it the custom range (dt_custom_lo/hi); until then the one in use is untouched.
  freq_t cu_lo, cu_hi;                 // 0 = not typed yet
  uint8_t cu_err;                      // why "Use this range" said no (the notes in V_CUSTOM), 0 = it did not
#endif
#ifdef DT_CAL_EVERYTHING
  uint8_t clr_armed;                   // Calibrate: CLEAR pressed once on the highlighted row, press again to remove it
#endif
#ifdef DT_S21
  // PORT 2 screens. (Choke Check keeps its rows in the multi-band scan's arrays: multi_state
  // (1 measured), multi_swr for the dB and multi_f for the ohms.)
#ifdef DT_LITEVNA
  uint8_t name_rec;                    // Saved results > NAME: the record being named
  char    kb[DT_NAME_LEN + 1];         // the keyboard: what is typed
  uint8_t kb_n, kb_sel;                // ...its length, and the key the jog is on
#endif
  int8_t thru_slot;                    // the calibration the THRU step is added to
#if defined(DT_LITEVNA) && defined(DT_S21)
  uint8_t conn;                        // 1 / 2: Loss / Gain or Choke Check shows a connect page before the first measurement; 3: Coil / Capacitor
  dt_part_t part;                      // Coil / Capacitor: the last reading
  float part_flo, part_fhi;            // the lowest and the highest frequency it was swept at
  uint8_t part_busy, part_rough;
#endif
  uint8_t thru_ret;                    // the PORT 2 screen that asked for the THRU step (0: the calibration steps did)
  uint8_t s21_wide;                    // Loss / Gain shows the wide sweep
  uint8_t s21_need;                    // as M.s21_need, for the screen that is open
  uint8_t fl_state, fl_busy;           // Filter Check: 0 not measured, 1 measured
#ifdef DT_CHOKE_JIG
  uint8_t ck_step;                     // Choke Check reading its leads: 0 no, 1 join the leads, 2 part them
  uint8_t ck_jig;                      // bit g: group g's leads measured joined
  uint8_t ck_done;                     // both lead readings taken since Choke Check was opened
  uint8_t ck_err;                      // the step just tried: 1 the leads did not read as joined, 2 not as parted
  uint16_t ck_jbad;                    // rows where the lead readings found the leads not fit to measure with
  uint16_t ck_bad;                     // rows that warn: those, and the ones where the last MEASURE read R below zero
#endif
  uint8_t fl_inside;
  freq_t fl_bl, fl_bh;                 // the band it was measured for
  dt_filter_t fl;
  float fl_loss, fl_blk[3];
#endif
} U;
#ifdef DT_LITEVNA
static const char *dt_redo_key(void);
#endif
static char dt_cal_warn[64];                       // what dt_cal_start() found ("Replaces what " + band + " and others use. START again.")

static const freq_t dt_tune_steps[] = {100, 1000, 10000, 100000, 1000000};
#define DT_TUNE_STEPS (int)(sizeof dt_tune_steps / sizeof dt_tune_steps[0])

static dt_model_t M;
static char dt_cal_name[12];
static char dt_multi_txt[DT_MULTI_MAX][28];     // Filter Check's "ADS-B 1090  1090.00 MHz" needs 24
#ifdef DT_CAL_EVERYTHING
static int dt_cal_row_slot(int i);
#endif
#if defined(DT_LITEVNA) && defined(DT_CAL_SETS)
#define DT_CAL_SAVED_ROW (dt_band >= 0 ? DT_CAL_PRESETS + 1 : DT_CAL_PRESETS)   // the last row of Calibrate: Saved calibrations
#endif
#ifdef DT_S21
static int dt_s21_cal(int thru);
static uint8_t dt_s21_need(void);
// Choke Check lists the HF bands, 160m to 10m, then 6m and 2m, which come straight after 10m
// in dt_bands. Each group is swept on its own calibration: HF ALL, and VHF/UHF.
#define DT_CHOKE_FIRST DT_BAND_HF_FIRST
#define DT_CHOKE_HF    (DT_BAND_VU_FIRST - DT_BAND_HF_FIRST)
#define DT_CHOKE_N     (DT_CHOKE_HF + 2)
#endif

bool dt_ui_active(void) { return U.active; }

//------------------------------------------------------------------------------
// Helpers
//------------------------------------------------------------------------------
static int8_t dt_battery_pct(void) {
  int v = adc_vbat_read();
  if (v <= 0) return -1;
  int p = (v - 3200) * 100 / (4100 - 3200);
  return p < 0 ? 0 : p > 100 ? 100 : p;
}

#ifdef DT_LITEVNA
// After a calibration no reading can have |S11| above 1. A quarter of the points clearly above it (1.15) means the OPEN, SHORT or
// LOAD was wrong; noise at an open port (about 0.01 to 0.05) can not get there.
static bool dt_cal_impossible(void) {
  if (!(cal_status & CALSTAT_APPLY) || sweep_points < 8) return false;
  int bad = 0;
  for (int i = 0; i < sweep_points; i++) {
    const float *g = measured[0][i];
    if (g[0] * g[0] + g[1] * g[1] > 1.3225f) bad++;
  }
  return bad * 4 >= sweep_points;
}
#endif
static bool dt_cal_ok(void) { return (cal_status & CALSTAT_APPLY) != 0; }
// For the status bar: 1 calibrated, 2 a built-in starter (approximate), 0 none
static int dt_cal_state(void) { return !dt_cal_ok() ? 0 : current_props._reserved == DT_CAL_STARTER ? 2 : 1; }
// The same for a saved slot (-1: none)
static int dt_slot_state(int slot) {
  const properties_t *p = slot >= 0 ? get_properties(slot) : NULL;
  return !p || !(p->_cal_status & CALSTAT_APPLY) ? 0 : p->_reserved == DT_CAL_STARTER ? 2 : 1;
}
// Any calibration made on this unit (not a built-in starter)?
static bool dt_own_cal(void) {
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    const properties_t *p = get_properties(id);
    if (p && (p->_cal_status & CALSTAT_APPLY) && p->_reserved != DT_CAL_STARTER) return true;
  }
  return false;
}

// Name for a saved slot: preset name if it is one of ours, else "SLOT n". One buffer per slot:
// the band list keeps the pointer for every row, so a shared one showed every row the last slot.
static const char *dt_slot_name(int slot) {
  static char name[SAVEAREA_MAX][8];
  if (slot < 0 || slot >= SAVEAREA_MAX) return NULL;
  char *buf = name[slot];
  { const properties_t *p = get_properties(slot);
    if (p && p->_reserved == DT_CAL_STARTER) return "STARTER"; }
  for (int i = 0; i < DT_CAL_PRESETS; i++)
    if (dt_cal_ranges[i].slot == slot) {
      const properties_t *p = get_properties(slot);
      if (p && p->_cal_frequency0 == dt_cal_ranges[i].lo && p->_cal_frequency1 == dt_cal_ranges[i].hi)
        return dt_cal_ranges[i].name;
    }
  const properties_t *p = get_properties(slot);
  if (p && p->_reserved == DT_CAL_IMPORTED) return "IMPORTED";
  if (p && p->_reserved == DT_CAL_FROM_SD) return "FROM SD";
  memcpy(buf, "SLOT ", 5);
  dt_fmt_uint(buf + 5, slot);
  return buf;
}

static void dt_view_range(int b, freq_t *lo, freq_t *hi) {
  freq_t m = (dt_band_hi(b) - dt_band_lo(b)) / 2;
#ifdef DT_CUSTOM_RANGE
  if (b == DT_BAND_CUSTOM) m = 0;                  // swept, and calibrated, exactly as typed
#endif
  *lo = dt_band_lo(b) - m;
  *hi = dt_band_hi(b) + m;
}

#ifndef DT_V2
// The calibration's name beside band b (or the custom range): one made for just that band, with
// This band only, reads BAND ONLY. It used to read "SLOT 5", which told nobody what it was.
static const char *dt_cal_label(int slot, int b) {
  const char *n = dt_slot_name(slot);
  const properties_t *p = get_properties(slot);
  freq_t lo, hi;
  dt_view_range(b, &lo, &hi);
  return p && n[0] == 'S' && n[1] == 'L' && p->_cal_frequency0 == lo && p->_cal_frequency1 == hi ? "BAND ONLY" : n;
}
#else
#define dt_cal_label(slot, b) dt_slot_name(slot)
#endif

static void dt_tune_leave(void);
static int dt_sd_restore(uint8_t mark);
#ifdef DT_CAL_SETS
static void dt_sets_open(void);
#define DT_SETS_RESET U.set_arm = 0; U.set_msg = NULL;
#else
#define DT_SETS_RESET
#endif
static float dt_cx_len_m(void);
#ifdef DT_PORT_EXT
static bool dt_ext_cable_ok(void);
#endif
static bool dt_cx_vf_ok(void);
#if defined(DT_LITEVNA) && defined(DT_S21)
// The connect page comes first when nothing stands in the way of measuring (a THRU step or a calibration still needed goes first)
#define DT_CONN_SET(n) do { if (!U.s21_need) U.conn = (n); } while (0)
#define DT_CONN_ON (U.conn != 0)
#else
#define DT_CONN_SET(n) do { } while (0)
#define DT_CONN_ON 0
#endif
#ifdef DT_LITEVNA
// Settings on the LiteVNA 64: four groups, each opens with tall rows (twelve rows in one list were 22 px high). U.sel is the setting
// itself (S_...) inside a group and the group's number on the overview. The groups are runs of the S_ numbers.
static const uint8_t dt_set_lo[5] = { S_THEME, S_REF, S_SETS, S_DFU, S_COUNT };
static int dt_set_grp(int s) { int g = 0; while (g < 3 && s >= dt_set_lo[g + 1]) g++; return g; }
static int dt_set_off(void) { return U.view == V_SETTINGS && U.set_g ? dt_set_lo[U.set_g - 1] : 0; }
#define DT_SET_OFF() dt_set_off()
#define DT_FIT_OFF() (U.view == V_FIT ? U.fit_top : 0)
#define DT_FIT_ROW_OK(i) (U.view != V_FIT || (i) < M.n_items)   // Scan Bands shows a window of its rows
static int dt_set_len(void) { return U.set_g ? dt_set_lo[U.set_g] - dt_set_lo[U.set_g - 1] : 5; }
#endif
#ifndef DT_LITEVNA
#define DT_SET_OFF() 0
#define DT_FIT_OFF() 0
#define DT_FIT_ROW_OK(i) 1
#endif
static void dt_go(uint8_t view, uint8_t sel) {
#ifdef DT_LITEVNA
  if (view != V_KEYPAD && view != V_HELP) dt_avg_block = view == V_TUNE || (view == V_CHART && U.chart == DT_CHART_FAULT);   // Tune and Cable Fault want a quick reaction: no averaging there
#endif
  if (view != U.view) DT_LOG("view %d -> %d", U.view, view);
  if (U.view == V_TUNE && view != V_TUNE && view != V_KEYPAD && view != V_HELP) dt_tune_leave();   // keypad and help stay in Tune Mode
#ifdef DT_S21
  // Loss / Gain sweeps its own range with its own calibration: leaving it (not for its help page)
  // puts the band back as Antenna Check has it
  if (U.view == V_CHART && U.chart == DT_CHART_LOSS && view != V_CHART && view != V_HELP && dt_band >= 0) {
    dt_select_band(dt_band);
    U.have = false;
  }
#endif
#ifdef DT_LITEVNA
  // Cable Fault sweeps a whole range with its own calibration: leaving it puts the band back, and the port extension too
  if (U.view == V_CHART && U.chart == DT_CHART_FAULT && view != V_CHART && view != V_HELP) {
#ifdef DT_PORT_EXT
    dt_ext_hold = false;
#endif
    if (dt_band >= 0) dt_select_band(dt_band);
    U.have = false;
  }
#endif
  U.cab_pick = 0;
#ifdef DT_LITEVNA
  if (view != V_CAL_SETUP && view != V_CAL_STEP && view != V_CAL_DONE && view != V_HELP) U.cal_ret = 0;   // only the calibration steps lead back
#endif
#ifdef DT_PORT_EXT
  if (view != V_CABLE && view != V_HELP) U.cab_ext = 0;   // a normal visit to Cable Check knows nothing of this
#endif
#if defined(DT_LITEVNA) && defined(DT_S21)
  U.conn = 0;
#endif
#ifdef DT_SCAN_GROUPS
  if (view != V_GROUPS) U.scan_pick = 0;
#endif
#ifdef DT_BAND_PICK
  if (view != V_GROUPS && view != V_BANDS) U.band_pick = 0;
#endif
#ifdef DT_LITEVNA
  dt_hold = 0; U.exp_msg = NULL;                   // HOLD ends with the screen
  if (view != V_CHART) U.mkb_on = 0;               // and marker B with the chart
#endif
  U.vf_edit = 0;
  U.about_taps = 0;
  U.cal_armed = 0;
#ifdef DT_CAL_EVERYTHING
  U.clr_armed = 0;
#endif
  U.sd_armed = 0; U.dfu_armed = 0;                 // Settings: "press again" does not outlive the screen
#ifdef DT_LITEVNA
  if (view == V_SETTINGS) U.set_g = sel < S_COUNT ? (uint8_t)(dt_set_grp(sel) + 1) : 0;   // a setting: its group; the main menu then asks for the overview
#endif
  U.view = view;
  U.sel = sel;
  U.dirty = true;
}
#ifdef DT_SCAN_GROUPS
// The list of the groups of bands, before a multi-band scan (from = 1 the menu, 2 the scan screen)
static void dt_scan_groups(uint8_t from) {
  dt_go(V_GROUPS, U.multi_group < DT_GROUPS ? U.multi_group : 0);
  U.scan_pick = from;
}
#endif

#ifdef DT_BAND_RC_FIRST
// FPV 5.8 GHz video channels (MHz): bands A, B, E, F and R (Raceband). Opened from Antenna Check on
// FPV 5.8G and FPV 5.8G EU; a channel sets the TARGET. Green: 5725 to 5875 MHz, the part that is legal in the EU.
static const uint16_t dt_fpv_ch[5][8] = {
  {5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725},   // A
  {5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866},   // B
  {5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945},   // E
  {5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880},   // F
  {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917},   // R
};
static const char dt_fpv_letter[5] = {'A', 'B', 'E', 'F', 'R'};
#define DT_BAND_FPV58 (DT_BAND_RC_FIRST + 5)
#define dt_is_fpv58(b) ((b) == DT_BAND_FPV58 || (b) == DT_BAND_FPV58 + 1)
#define dt_fpv_eu(f)  ((f) >= 5725 && (f) <= 5875)
static char dt_chan_near[16];
static uint8_t dt_ch_pick = 0xFF;                        // the channel picked last (band * 8 + index) and the TARGET it set:
static freq_t dt_ch_pick_f;                              // two channels can share a frequency (F8 and R7: 5880)
// The channel the TARGET is on (band * 8 + index): the one picked, if the target is still where that put it,
// else the closest one within 3 MHz (the first of equal ones); -1 if none
static int dt_fpv_nearest_idx(freq_t f) {
  if (dt_ch_pick < 40 && f == dt_ch_pick_f) return dt_ch_pick;
  int best_i = -1;
  freq_t best = 3000001;
  for (int i = 0; i < 40; i++) {
    freq_t c = (freq_t)dt_fpv_ch[i / 8][i % 8] * 1000000, d = f > c ? f - c : c - f;
    if (d < best) { best = d; best_i = i; }
  }
  return best_i;
}
static const char *dt_fpv_nearest(freq_t f) {            // "R5" for the CHANNEL row ("near R5" if the target is off it), or NULL
  int i = dt_fpv_nearest_idx(f);
  if (i < 0) return NULL;
  freq_t c = (freq_t)dt_fpv_ch[i / 8][i % 8] * 1000000;
  char *p = dt_chan_near;
  if (f != c) { strcpy(p, "near "); p += 5; }
  *p++ = dt_fpv_letter[i / 8]; *p++ = (char)('1' + i % 8); *p = 0;
  return dt_chan_near;
}
static void dt_chan_open(void) {
  int i = dt_fpv_nearest_idx(dt_target_freq);
  dt_go(V_CHAN, i >= 0 ? (uint8_t)i : 0);
}
#else
#define dt_is_fpv58(b) 0
#endif

static void dt_save_config(void) { config_save(); }
#ifdef DT_PORT_EXT
static const char *dt_ext_text(char *b, uint32_t ps);
#endif

static void dt_set_keys(const char *a, const char *b, const char *c, const char *d) {
  M.keys[0] = a; M.keys[1] = b; M.keys[2] = c; M.keys[3] = d; M.keys[4] = NULL;
}

static void dt_apply_rotation(void) {
#ifdef DT_LITEVNA
  dt_lang = DT_LANG_ON ? 1 : 0;       // the language rides along: same places as the rotation (start, restore)
#endif
  lcd_set_rotation((DT_CFG_FLAGS & DT_FLAG_ROT_ALT) ? DT_ROT_PORTRAIT_ALT : DT_ROT_PORTRAIT);
}

static void dt_restore_landscape(void) {
#ifdef __FLIP_DISPLAY__
  lcd_set_flip(VNA_MODE(VNA_MODE_FLIP_DISPLAY));
#else
  lcd_set_rotation(0);
#endif
}

// ui.c turns the screen with these around the stock screens laid out for
// landscape (touch calibration, touch test, firmware update), so the USB
// commands get the same result as the Settings row. Not for the classic screens.
void dt_ui_landscape(bool on) {
  if (!U.active) return;
  if (on) { dt_restore_landscape(); return; }
  dt_apply_rotation();
  U.dirty = true;
}
// The message box is drawn over the portrait screen: redraw it afterwards
void dt_ui_redraw(void) { U.dirty = true; }

//------------------------------------------------------------------------------
// Saved results: up to DT_SAVED_MAX records in one flash page, oldest first.
// Read straight from flash (no RAM copy); every change rewrites the page,
// built in spi_buffer, which is free outside of drawing.
//------------------------------------------------------------------------------
#define DT_SAVED_MAX   10
#define DT_SAVED_MAGIC 0xD75Au
typedef struct {
  uint16_t magic, seq;
  uint8_t band, curve_n;
  uint16_t swr100;
  freq_t f_dip, f0, f1;
  uint16_t curve[DT_CURVE_MAX];         // SWR x100, 65535 = off scale
  uint16_t check;
  uint16_t pad;
} dt_saved_t;

#ifndef DT_SAVED_AREA                   // the PC simulator brings its own
#define DT_SAVED_AREA     ((const dt_saved_t *)DT_RESULTS_ADDR)
#define DT_SAVED_WRITE(buf) flash_program_half_word_buffer((uint16_t *)DT_RESULTS_ADDR, (uint16_t *)(buf), DT_RESULTS_SIZE)
#endif

_Static_assert(DT_SAVED_MAX * sizeof(dt_saved_t) <= DT_RESULTS_SIZE, "saved results must fit one page");
_Static_assert(DT_RESULTS_SIZE <= sizeof spi_buffer, "spi_buffer holds the page image");

#ifdef DT_LITEVNA
// Names for saved results. They sit in the free room of the same flash page, between the ten records and
// the custom range, and are tied to a record by its number (seq), so the records keep their layout: what
// was saved before reads as before, with no name. A page without this table (older firmware) has no names.
typedef struct { uint16_t seq; char s[DT_NAME_LEN + 2]; } dt_name_t;          // 18 bytes; seq 0xFFFF = free
typedef struct { uint16_t magic, check; dt_name_t e[DT_SAVED_MAX]; } dt_names_t;
#define DT_NAMES_MAGIC 0x4E4Du
#define DT_NAMES_OFS   (DT_SAVED_MAX * sizeof(dt_saved_t))
#define DT_NAME_COUNT  12
#define DT_NAME_OWN    0                 // the first row opens the keyboard
#define DT_NAME_NONE   1                 // the second takes the name off
static const char *const dt_name_list[DT_NAME_COUNT] = {
  "Type your own", "No name", "Dipole", "Vertical", "Yagi", "Loop", "Whip", "Mobile", "Portable", "Before", "After", "Indoor"
};
static uint16_t dt_names_sum(const dt_names_t *t) {
  const uint8_t *b = (const uint8_t *)t->e;
  uint16_t sum = 0x4E5D;
  for (unsigned i = 0; i < sizeof t->e; i++) sum = (uint16_t)(sum * 31 + b[i]);
  return sum;
}
static const dt_names_t *dt_names_flash(void) { return (const dt_names_t *)((const uint8_t *)DT_SAVED_AREA + DT_NAMES_OFS); }
static bool dt_names_ok(const dt_names_t *t) { return t->magic == DT_NAMES_MAGIC && t->check == dt_names_sum(t); }
// Preferences, in the free room after the names: the country, the favourite bands and a target typed for a
// band. Frequencies in kHz (a Hz value does not fit 32 bits above 4.29 GHz). A page without it reads as
// "nothing chosen", so a unit from before keeps everything it had.
#define DT_PF_FAV 8
#define DT_PF_TGT 6
typedef struct { uint16_t magic, check; uint8_t country, nfav; uint8_t fav[DT_PF_FAV]; uint8_t ntgt, tb[DT_PF_TGT]; uint32_t tkhz[DT_PF_TGT]; } dt_prefs_t;
#define DT_PF_MAGIC 0x5046u
#define DT_PREFS_OFS (DT_NAMES_OFS + sizeof(dt_names_t))
_Static_assert(DT_PREFS_OFS % _Alignof(dt_prefs_t) == 0, "the preferences sit on an aligned address in the flash page");
#define DT_FAVG DT_GROUPS                                      // the Favourites, one group past the real ones
static dt_prefs_t dt_pf;                                       // the copy in RAM (all 0xFF until something is kept)
static uint16_t dt_pf_sum(const dt_prefs_t *t) {
  const uint8_t *b = (const uint8_t *)&t->country;
  uint16_t sum = 0x5057;
  for (unsigned i = 0; i < sizeof *t - offsetof(dt_prefs_t, country); i++) sum = (uint16_t)(sum * 31 + b[i]);
  return sum;
}
// The name kept for a result, or NULL
static const char *dt_saved_name(uint16_t seq) {
  const dt_names_t *t = dt_names_flash();
  if (!dt_names_ok(t)) return NULL;
  for (int i = 0; i < DT_SAVED_MAX; i++)
    if (t->e[i].seq == seq && t->e[i].s[0] && (uint8_t)t->e[i].s[0] != 0xFF) return t->e[i].s;
  return NULL;
}
#endif

#ifdef DT_CUSTOM_RANGE
// Custom range (DT-2.0). What is stored never holds its dt_bands[] index, which moves when a
// preset is added: the power-on band is DT_BAND_CFG_CUSTOM and a saved result's band byte is
// DT_SAVED_BAND_CUSTOM. A DipStick from before the custom range reads the first as "no band".
// It takes the second for the end of the saved list, so it shows the results before that one.
#define DT_BAND_CFG_CUSTOM   31
#define DT_SAVED_BAND_CUSTOM 0xFE
#ifdef DT_BAND_RC_FIRST
// The power-on band has five bits: bands from index 30 up (the RC / FPV group) are not remembered
#define dt_band_cfg(b)       ((b) == DT_BAND_CUSTOM ? DT_BAND_CFG_CUSTOM : (b) + 1 < DT_BAND_CFG_CUSTOM ? (b) + 1 : 0)
#else
#define dt_band_cfg(b)       ((b) == DT_BAND_CUSTOM ? DT_BAND_CFG_CUSTOM : (b) + 1)
#endif
#define dt_saved_band(b)     ((b) == DT_BAND_CUSTOM ? DT_SAVED_BAND_CUSTOM : (b))
#define dt_saved_index(r)    ((r)->band == DT_SAVED_BAND_CUSTOM ? DT_BAND_CUSTOM : (r)->band)
#define dt_saved_band_ok(r)  ((r)->band < DT_BAND_COUNT || (r)->band == DT_SAVED_BAND_CUSTOM)
// The range itself is kept at the end of the saved-results page, past the ten records: the
// config has no spare byte left. dt_saved_image() writes it from dt_custom_lo/hi, so every
// change to the page carries it along, and dt_custom_load() reads it back at start-up.
typedef struct { uint16_t magic, check; freq_t lo, hi; } dt_custom_rec_t;
#define DT_CUSTOM_MAGIC      0xC57Au
#define DT_CUSTOM_MIN_SPAN   10000                   // 10 kHz
#define DT_CUSTOM_REC_OFS    (DT_RESULTS_SIZE - sizeof(dt_custom_rec_t))
_Static_assert(DT_SAVED_MAX * sizeof(dt_saved_t) + sizeof(dt_custom_rec_t) <= DT_RESULTS_SIZE, "the custom range fits after the saved results");
#ifdef DT_LITEVNA
_Static_assert(DT_NAMES_OFS + sizeof(dt_names_t) <= DT_CUSTOM_REC_OFS, "the names fit between the saved results and the custom range");
_Static_assert(DT_PREFS_OFS + sizeof(dt_prefs_t) <= DT_CUSTOM_REC_OFS, "the preferences fit between the names and the custom range");
#endif
static uint16_t dt_custom_sum(freq_t lo, freq_t hi) { uint32_t x = lo * 31u + hi; return (uint16_t)(x ^ (x >> 16) ^ 0x5AD7u); }
// A range DipStick can sweep: inside what the unit reaches, the end above the start, 10 kHz or more
static bool dt_custom_ok(freq_t lo, freq_t hi) {
  return lo >= DT_KP_MIN && hi <= FREQUENCY_MAX && hi > lo && hi - lo >= DT_CUSTOM_MIN_SPAN;
}
#else
#define dt_band_cfg(b)       ((b) + 1)
#define dt_saved_band(b)     (b)
#define dt_saved_index(r)    ((r)->band)
#define dt_saved_band_ok(r)  ((r)->band < DT_BAND_COUNT)
#endif

static uint16_t dt_saved_sum(const dt_saved_t *r) {
  const uint16_t *w = (const uint16_t *)r;
  uint16_t sum = 0x5AD7;
  for (unsigned i = 0; i < offsetof(dt_saved_t, check) / 2; i++) sum = (uint16_t)(sum * 31 + w[i]);
  return sum;
}

static bool dt_saved_ok(const dt_saved_t *r) {
  return r->magic == DT_SAVED_MAGIC && r->check == dt_saved_sum(r) && dt_saved_band_ok(r) &&
         r->curve_n <= DT_CURVE_MAX;
}

// Records are kept packed from the start of the page
static int dt_saved_count(void) {
  int n = 0;
  while (n < DT_SAVED_MAX && dt_saved_ok(&DT_SAVED_AREA[n])) n++;
  return n;
}

static const dt_saved_t *dt_saved_find(uint16_t seq) {
  int n = dt_saved_count();
  for (int i = 0; i < n; i++) if (DT_SAVED_AREA[i].seq == seq) return &DT_SAVED_AREA[i];
  return NULL;
}

// Build the page image in spi_buffer from the old records except `skip`
// (-1 none). Returns the number copied; the next record slot is free.
static int dt_saved_image(int skip) {
  dt_saved_t *img = (dt_saved_t *)spi_buffer;
  memset(img, 0xFF, DT_RESULTS_SIZE);
  int n = dt_saved_count(), k = 0;
  for (int i = 0; i < n; i++) if (i != skip) img[k++] = DT_SAVED_AREA[i];
#ifdef DT_LITEVNA
  {                                                // the names of the records that stay go with them
    dt_names_t *nt = (dt_names_t *)((uint8_t *)spi_buffer + DT_NAMES_OFS);
    int m = 0;
    for (int i = 0; i < k; i++) {
      const char *nm = dt_saved_name(img[i].seq);
      if (!nm) continue;
      nt->e[m].seq = img[i].seq;
      memset(nt->e[m].s, 0, sizeof nt->e[m].s);
      strncpy(nt->e[m].s, nm, DT_NAME_LEN);
      m++;
    }
    if (m) { nt->magic = DT_NAMES_MAGIC; nt->check = dt_names_sum(nt); }
    if (dt_pf.magic == DT_PF_MAGIC) { dt_prefs_t *pf = (dt_prefs_t *)((uint8_t *)spi_buffer + DT_PREFS_OFS); *pf = dt_pf; pf->check = dt_pf_sum(pf); }
  }
#endif
#ifdef DT_CUSTOM_RANGE
  if (dt_custom_hi > dt_custom_lo) {               // the custom range rides at the end of the page
    dt_custom_rec_t *c = (dt_custom_rec_t *)((uint8_t *)spi_buffer + DT_CUSTOM_REC_OFS);
    c->magic = DT_CUSTOM_MAGIC; c->lo = dt_custom_lo; c->hi = dt_custom_hi;
    c->check = dt_custom_sum(c->lo, c->hi);
  }
#endif
  return k;
}

#ifdef DT_CUSTOM_RANGE
// The custom range as it was last kept, or none. Run once at start-up, before anything writes the page.
static void dt_custom_load(void) {
  const dt_custom_rec_t *c = (const dt_custom_rec_t *)((const uint8_t *)DT_SAVED_AREA + DT_CUSTOM_REC_OFS);
  dt_custom_lo = dt_custom_hi = 0;
  if (c->magic == DT_CUSTOM_MAGIC && c->check == dt_custom_sum(c->lo, c->hi) && dt_custom_ok(c->lo, c->hi)) {
    dt_custom_lo = c->lo; dt_custom_hi = c->hi;
  }
}
// Make lo..hi the custom range and keep it (one flash write, none if it is the same range)
static void dt_custom_set(freq_t lo, freq_t hi) {
  if (lo == dt_custom_lo && hi == dt_custom_hi) return;
  dt_custom_lo = lo; dt_custom_hi = hi;
  dt_saved_image(-1);
  DT_SAVED_WRITE(spi_buffer);
}
// "40.000" for 40 MHz: MHz to the nearest kHz, in whole numbers (a float loses the kHz above 100 MHz)
static char *dt_fmt_mhz3(char *p, freq_t hz) {
  uint32_t khz = (hz + 500) / 1000;
  p = dt_fmt_uint(p, khz / 1000);
  *p++ = '.';
  *p++ = (char)('0' + khz / 100 % 10); *p++ = (char)('0' + khz / 10 % 10); *p++ = (char)('0' + khz % 10);
  *p = 0;
  return p;
}
#ifdef DT_LITEVNA
// One notation for every list: MHz below 2 GHz, GHz from 2 GHz (as dt_fmt_freq and the marker lines do).
// "433.920" / "5.800 GHz"; unit 1 adds " MHz" to the MHz form too, unit 0 leaves the MHz bare (the GHz form then still says GHz), unit 2 no unit at all. gd = 3 or 4 GHz decimals.
static char *dt_fmt_fx(char *p, freq_t hz, int unit, int gd) {
  if (hz >= 2000000000UL) {
    uint32_t u = (uint32_t)((hz + (gd == 4 ? 50000UL : 500000UL)) / (gd == 4 ? 100000UL : 1000000UL)), d = gd == 4 ? 10000 : 1000;
    p = dt_fmt_uint(p, u / d); *p++ = '.';
    for (uint32_t k = d / 10; k; k /= 10) *p++ = (char)('0' + u / k % 10);
    *p = 0;
    return unit == 2 ? p : dt_cat(p, " GHz");
  }
  if (unit) { p = dt_fmt_mhz3(p, hz); return unit == 1 ? dt_cat(p, " MHz") : p; }
  return dt_fmt_fixed(p, hz / 1e6f, hz >= 100000000 ? 2 : 3);                 // the lists without a unit keep their MHz as they were
}
#endif
#endif

#ifdef DT_LITEVNA
// ---- Preferences kept in the saved-results page: load, keep, the country, the favourites, a typed target ----
static void dt_pf_load(void) {
  const dt_prefs_t *f = (const dt_prefs_t *)((const uint8_t *)DT_SAVED_AREA + DT_PREFS_OFS);
  memset(&dt_pf, 0xFF, sizeof dt_pf);
  if (f->magic == DT_PF_MAGIC && f->check == dt_pf_sum(f) && f->nfav <= DT_PF_FAV && f->ntgt <= DT_PF_TGT) dt_pf = *f;
  else dt_pf.magic = 0xFFFF;
}
static void dt_pf_keep(void) {                      // one flash write of the page, with everything else carried along
  dt_pf.magic = DT_PF_MAGIC;
  if (dt_pf.nfav > DT_PF_FAV) dt_pf.nfav = 0;
  if (dt_pf.ntgt > DT_PF_TGT) dt_pf.ntgt = 0;
  dt_saved_image(-1);
  DT_SAVED_WRITE(spi_buffer);
}
static int dt_pf_nfav(void) { return dt_pf.magic == DT_PF_MAGIC && dt_pf.nfav <= DT_PF_FAV ? dt_pf.nfav : 0; }
// The target typed for this band (0 = none; LoRa 868's own default is not one)
static freq_t dt_tgt_typed(int b) {
  if (dt_pf.magic == DT_PF_MAGIC && dt_pf.ntgt <= DT_PF_TGT)
    for (int i = 0; i < dt_pf.ntgt; i++) if (dt_pf.tb[i] == b) return (freq_t)dt_pf.tkhz[i] * 1000;
  return 0;
}
static bool dt_fav_has(int b) { for (int i = 0; i < dt_pf_nfav(); i++) if (dt_pf.fav[i] == b) return true; return false; }
// Make a band a favourite, or take it off again. Returns false when there is no room (8).
static bool dt_fav_toggle(int b) {
  if (b < 0 || b >= DT_BAND_COUNT) return false;
  int n = dt_pf_nfav();
  if (dt_pf.magic != DT_PF_MAGIC) { memset(&dt_pf, 0xFF, sizeof dt_pf); n = 0; }
  for (int i = 0; i < n; i++) if (dt_pf.fav[i] == b) {
    for (int j = i; j + 1 < n; j++) dt_pf.fav[j] = dt_pf.fav[j + 1];
    dt_pf.fav[n - 1] = 0xFF; dt_pf.nfav = (uint8_t)(n - 1); dt_pf_keep(); return true;
  }
  if (n >= DT_PF_FAV) return false;
  dt_pf.fav[n] = (uint8_t)b; dt_pf.nfav = (uint8_t)(n + 1); dt_pf_keep();
  return true;
}
// A target typed for a band (kept), else the one the band should start on: LoRa 868 on the middle LoRaWAN channel, not the band's middle
freq_t dt_band_target_pref(int b) {
  if (dt_pf.magic == DT_PF_MAGIC && dt_pf.ntgt <= DT_PF_TGT)
    for (int i = 0; i < dt_pf.ntgt; i++) if (dt_pf.tb[i] == b) return (freq_t)dt_pf.tkhz[i] * 1000;
  return b == DT_BAND_LORA_FIRST + 1 ? (freq_t)868300000 : 0;
}
// Keep a typed target for a band, or (f 0) take it back to the default
static void dt_tgt_keep(int b, freq_t f) {
  if (b < 0 || b >= DT_BAND_COUNT) return;
  if (dt_pf.magic != DT_PF_MAGIC) { memset(&dt_pf, 0xFF, sizeof dt_pf); dt_pf.nfav = 0; dt_pf.ntgt = 0; }
  int n = dt_pf.ntgt, at = -1;
  for (int i = 0; i < n; i++) if (dt_pf.tb[i] == b) at = i;
  if (!f) {
    if (at < 0) return;
    for (int j = at; j + 1 < n; j++) { dt_pf.tb[j] = dt_pf.tb[j + 1]; dt_pf.tkhz[j] = dt_pf.tkhz[j + 1]; }
    dt_pf.ntgt = (uint8_t)(n - 1);
  } else {
    if (at < 0) {
      if (n >= DT_PF_TGT) { for (int j = 0; j + 1 < n; j++) { dt_pf.tb[j] = dt_pf.tb[j + 1]; dt_pf.tkhz[j] = dt_pf.tkhz[j + 1]; } n--; }   // the oldest makes room
      at = n; dt_pf.ntgt = (uint8_t)(n + 1);
    }
    dt_pf.tb[at] = (uint8_t)b; dt_pf.tkhz[at] = (uint32_t)((f + 500) / 1000);
  }
  dt_pf_keep();
}

// Country / region: where this unit is used. It gives the ITU region (band edges, MODE targets) and the radio services.
typedef struct { const char *name, *info; uint8_t itu; } dt_ctry_t;
#define DT_CTRY_N 9
static const dt_ctry_t dt_ctry[DT_CTRY_N] = {
  {"Europe, R1",        "Europe and the UK. ITU Region 1 = Europe, Africa, Middle East, northern Asia.", 1},
  {"USA / Canada, R2",  "USA and Canada. ITU Region 2 = North and South America.", 2},
  {"Australia / NZ, R3","Australia and New Zealand. ITU Region 3 = the rest of Asia, Australia, Oceania.", 3},
  {"Japan / SE Asia, R3","Japan, Singapore, Malaysia, Taiwan, Thailand. ITU Region 3 = rest of Asia, Oceania.", 3},
  {"India, R3",         "India. ITU Region 3 = the rest of Asia, Australia, Oceania.", 3},
  {"South Korea, R3",   "South Korea. ITU Region 3 = the rest of Asia, Australia, Oceania.", 3},
  {"Other, Region 1",   "Any other country in Region 1: Europe, Africa, Middle East, northern Asia. No services listed.", 1},
  {"Other, Region 2",   "Any other country in Region 2: North and South America. No services listed.", 2},
  {"Other, Region 3",   "Any other country in Region 3: rest of Asia, Australia, Oceania. No services listed.", 3},
};
// The country in use: the one kept if it still fits the ITU region, else what the region alone says
static int dt_country(void) {
  if (dt_pf.magic == DT_PF_MAGIC && dt_pf.country < DT_CTRY_N && dt_ctry[dt_pf.country].itu == dt_itu) return dt_pf.country;
  return dt_itu == DT_ITU_R1 ? 6 : dt_itu == DT_ITU_R3 ? 8 : 7;
}
static bool dt_band_hidden(int b);
static void dt_country_set(int c) {
  if (dt_pf.magic != DT_PF_MAGIC) { memset(&dt_pf, 0xFF, sizeof dt_pf); dt_pf.nfav = 0; dt_pf.ntgt = 0; }
  dt_pf.country = (uint8_t)c;
  dt_itu_store(dt_ctry[c].itu);
  dt_itu_apply(dt_ctry[c].itu);
  {                                                // a favourite this country does not have (33cm in Europe) goes off the list
    int n = dt_pf_nfav(), m = 0;
    for (int i = 0; i < n; i++) if (!dt_band_hidden(dt_pf.fav[i])) dt_pf.fav[m++] = dt_pf.fav[i];
    for (int i = m; i < n; i++) dt_pf.fav[i] = 0xFF;
    dt_pf.nfav = (uint8_t)m;
  }
  dt_pf_keep();
}

// Radio services per country. The frequency is the one to tune an antenna for: a default channel, or the middle of
// a sub-band or range. Sources: LoRaWAN Regional Parameters / The Things Network frequency plans (EU868 default
// channels 868.1 / .3 / .5, US915 and AU915 sub-band 2, AS923 join channels, IN865, KR920 uplinks), the Meshtastic
// documentation (EU_868 869.525, EU_433 433.875, US slot 20 906.875), the MeshCore EU/UK (Narrow) preset 869.618,
// Wi-Fi HaLow 863-868 MHz in Europe and 902-928 MHz in the USA.
typedef struct { uint16_t mask; uint8_t grp; const char *name; uint32_t khz, lo, hi; } dt_svc_t;   // lo, hi: a range is judged by its worst SWR; 0 = one frequency
// More sources: Z-Wave frequencies per region (Wikipedia, Z-Wave: EU 868.4, US 908.4, AU/NZ 919.8, India 865.2); the European
// SRD bands (433.05-434.79, 2400-2483.5, 5725-5875 and the 863-870 sub-bands, Wikipedia, Short-range device); CB: Germany
// 80 channels 26.565-27.405, the US 40 channels 26.965-27.405 (Wikipedia, Citizens band radio); PMR446 446.0-446.2; AIS
// 161.975 and 162.025 (SIGID wiki); DAB band III 5A 174.928 to 13F 239.200 (electronics-notes); LTE bands 8, 3, 1, 7 and n78
// as used in Germany (mobiflip.de, 3GPP band definitions).
#define DT_SVC_ALL 0x1FFu
#define DT_SVC_GROUPS 5
static const char *const dt_svc_grp[DT_SVC_GROUPS] = {"LoRa and mesh", "Smart home", "Voice radio", "Broadcast, sea, sky", "Mobile and WLAN"};
static const dt_svc_t dt_svc[] = {
  {1 << 0, 0, "LoRaWAN EU868",     868300, 0, 0}, {1 << 0, 0, "Meshtastic EU 868", 869525, 0, 0}, {1 << 0, 0, "Meshtastic EU 433", 433875, 0, 0},
  {1 << 0, 0, "MeshCore EU/UK",    869618, 0, 0}, {1 << 0, 0, "Wi-Fi HaLow EU",    865500, 863000, 868000},
  {1 << 1, 0, "LoRaWAN US915",     904600, 0, 0}, {1 << 1, 0, "Meshtastic US",     906875, 0, 0}, {1 << 1, 0, "Wi-Fi HaLow US",    915000, 902000, 928000},
  {1 << 2, 0, "LoRaWAN AU915",     917500, 0, 0},
  {1 << 3, 0, "LoRaWAN AS923",     923200, 0, 0},
  {1 << 4, 0, "LoRaWAN IN865",     865500, 0, 0},
  {1 << 5, 0, "LoRaWAN KR920",     922700, 0, 0},
  {1 << 0, 1, "Z-Wave EU",         868400, 0, 0}, {1 << 1, 1, "Z-Wave US",         908400, 0, 0}, {1 << 2, 1, "Z-Wave AU / NZ",    919800, 0, 0},
  {1 << 4, 1, "Z-Wave India",      865200, 0, 0}, {1 << 0, 1, "433 MHz ISM",       433920, 433050, 434790},
  {DT_SVC_ALL, 1, "WLAN 2.4 GHz", 2441750, 2400000, 2483500},
  {1 << 0, 2, "CB radio EU",        26985, 26565, 27405}, {1 << 1, 2, "CB radio US",        27185, 26965, 27405}, {1 << 0, 2, "PMR446",           446100, 446000, 446200},
  {DT_SVC_ALL, 3, "AIS ships",     162000, 161975, 162025}, {1 << 0, 3, "DAB+ radio",      207064, 174928, 239200},
  {1 << 0, 4, "LTE 900",           920000, 880000, 960000}, {1 << 0, 4, "LTE 1800",       1795000, 1710000, 1880000},
  {1 << 0, 4, "LTE 2100",         2045000, 1920000, 2170000}, {1 << 0, 4, "LTE 2600",     2595000, 2500000, 2690000},
  {1 << 0, 4, "5G n78",           3550000, 3300000, 3800000},
  {DT_SVC_ALL, 4, "WLAN 5.8 GHz", 5800000, 5725000, 5875000},
  // max20: Freenet 149.01875-149.11875 (Bundesnetzagentur Vfg 60/2019); GPS L1 1575.42 and L2 1227.60, bands 20.46 MHz wide
  // (IS-GPS-200); radiosonde bands 400.15-406 and 1668.4-1700 (ITU-R RS.1263); ADS-B 1090 and 978 UAT (US); FM broadcast 87.5-108
  // in Region 1 and 76-95 in Japan; DECT 1880-1900 (ETSI); LTE 800 = band 20, 791-862. Homematic and ExpressLRS name only the
  // 868 MHz band (863-870) and ExpressLRS FCC the 902-928 band; no centre frequency is given at the source.
  {1 << 0, 0, "ELRS EU 868",       866500, 863000, 870000}, {1 << 1, 0, "ELRS FCC 915",     915000, 902000, 928000},
  {1 << 0, 1, "Homematic 868",     866500, 863000, 870000},
  // max32, read at the sources: wM-Bus S mode 868.3 (G1, 868.0-868.6) and T mode 868.95 (G2, 868.7-869.2), Analog Devices AN-0987;
  // LoRa APRS 433.775, DARC EDQH "LoRa APRS" (the UK uses 439.9125 and is not listed). 6 GHz WLAN (5945-6425, EU 2021/1067) is left out:
  // the LiteVNA's calibration ends at 6.3 GHz, so it could not be rated.
  {1 << 0, 1, "wM-Bus S mode",     868300, 868000, 868600}, {1 << 0, 1, "wM-Bus T mode",     868950, 868700, 869200},
  {1 << 0, 0, "LoRa APRS EU",      433775, 0, 0},
  {1 << 0, 2, "Freenet (DE)",      149068, 149019, 149119},
  {1 << 0, 3, "FM radio",           97750, 87500, 108000}, {1 << 3, 3, "FM radio Japan",    85500, 76000, 95000},
  {DT_SVC_ALL, 3, "GPS L1",       1575420, 1565190, 1585650}, {DT_SVC_ALL, 3, "GPS L2",   1227600, 1217370, 1237830},
  {DT_SVC_ALL, 3, "ADS-B 1090",   1090000, 0, 0}, {1 << 1, 3, "ADS-B UAT 978",   978000, 0, 0},
  {DT_SVC_ALL, 3, "Sonde 400 MHz", 403075, 400150, 406000}, {DT_SVC_ALL, 3, "Sonde 1680 MHz", 1684200, 1668400, 1700000},
  {1 << 0, 4, "LTE 800",           826500, 791000, 862000}, {1 << 0, 4, "DECT",            1890000, 1880000, 1900000},
};
#define DT_SVC_N (sizeof dt_svc / sizeof dt_svc[0])
// The services of this country in group g (g < 0: every group), and the k-th of them
static int dt_svcg_n(int g) {
  int n = 0, c = dt_country();
  for (unsigned i = 0; i < DT_SVC_N; i++) if ((dt_svc[i].mask & (1u << c)) && (g < 0 || dt_svc[i].grp == g)) n++;
  return n;
}
static const dt_svc_t *dt_svcg_at(int g, int k) {
  int c = dt_country();
  for (unsigned i = 0; i < DT_SVC_N; i++) if ((dt_svc[i].mask & (1u << c)) && (g < 0 || dt_svc[i].grp == g)) { if (!k--) return &dt_svc[i]; }
  return NULL;
}
// The groups that have something for this country: the i-th of them, and how many
static int dt_svcgrp_n(void) { int n = 0; for (int g = 0; g < DT_SVC_GROUPS; g++) if (dt_svcg_n(g)) n++; return n; }
static int dt_svcgrp_at(int i) { for (int g = 0; g < DT_SVC_GROUPS; g++) if (dt_svcg_n(g) && !i--) return g; return 0; }
static int dt_svcgrp_row(int grp) { int r = 0; for (int g = 0; g < grp; g++) if (dt_svcg_n(g)) r++; return r; }
// What the Radio Services list is showing: the groups (U.svc_g 0), or the services of group U.svc_g - 1
static int dt_svc_n(void) { return U.svc_g ? dt_svcg_n(U.svc_g - 1) : dt_svcgrp_n(); }
static const dt_svc_t *dt_svc_at(int k) { return U.svc_g ? dt_svcg_at(U.svc_g - 1, k) : NULL; }
static void dt_goto_freq(freq_t f);
static void dt_svc_go(int k) {
  if (!U.svc_g) { if (k < dt_svcgrp_n()) { U.svc_g = (uint8_t)(dt_svcgrp_at(k) + 1); dt_go(V_SVC, 0); } return; }   // a group: its services
  const dt_svc_t *v = dt_svc_at(k);
  if (v) dt_goto_freq((freq_t)v->khz * 1000);
}
#endif

#ifdef DT_LITEVNA
// The bands of group g that this region has (see dt_band_hidden): how many, the i-th, and where band b is among them
static bool dt_band_hidden(int b);
#define DT_BAND_HIDDEN(b) dt_band_hidden(b)
// A band this country does not have, and the band to go to instead: 1.25m -> 2m, 33cm -> LoRa 868 (the licence-free band of that
// range here; typing 915 MHz still opens LoRa 915), MURS -> 2m, GMRS / FRS -> 70cm
static int dt_band_shown(int b) { return b == 12 ? 11 : b == 14 ? DT_BAND_LORA_FIRST + 1 : b == 20 ? 11 : b == 22 ? 13 : b; }
static int dt_gcount(int g) { int n = 0; for (int i = 0; i < dt_groups[g].count; i++) if (!dt_band_hidden(dt_groups[g].first + i)) n++; return n; }
static int dt_gband(int g, int i) { for (int j = 0; j < dt_groups[g].count; j++) if (!dt_band_hidden(dt_groups[g].first + j) && !i--) return dt_groups[g].first + j; return dt_groups[g].first; }
static int dt_gindex(int g, int b) { int n = 0; for (int j = 0; j < dt_groups[g].count; j++) { int x = dt_groups[g].first + j; if (dt_band_hidden(x)) continue; if (x == b) return n; n++; } return -1; }
#endif

static void dt_saved_delete(int i) {
  dt_saved_image(i);
  DT_SAVED_WRITE(spi_buffer);
}
#ifdef DT_LITEVNA
// Give record i a name (NULL or empty: none): one write of the page
static void dt_name_set(int i, const char *name) {
  if (i >= dt_saved_count()) return;
  uint16_t seq = DT_SAVED_AREA[i].seq;
  bool has = name && *name;
  dt_saved_image(-1);
  dt_names_t *nt = (dt_names_t *)((uint8_t *)spi_buffer + DT_NAMES_OFS);
  dt_name_t *e = NULL;
  for (int j = 0; j < DT_SAVED_MAX; j++) if (nt->e[j].seq == seq && nt->magic == DT_NAMES_MAGIC) e = &nt->e[j];
  if (!e && has) for (int j = 0; j < DT_SAVED_MAX; j++) if (nt->e[j].seq == 0xFFFF) { e = &nt->e[j]; break; }
  if (!e) { if (has) return; }                     // (no free entry cannot happen: one per record)
  else if (!has) memset(e, 0xFF, sizeof *e);
  else { e->seq = seq; memset(e->s, 0, sizeof e->s); strncpy(e->s, name, DT_NAME_LEN); }
  nt->magic = DT_NAMES_MAGIC; nt->check = dt_names_sum(nt);
  DT_SAVED_WRITE(spi_buffer);
}
#endif

// Save the current Antenna Check result; returns its list position or -1
static int dt_saved_add(void) {
  if (!U.have || !(U.res.flags & DTM_VALID) || (U.res.flags & DTM_OPEN) || dt_band < 0) return -1;
  int n = dt_saved_count();
  uint16_t seq = 0;
  for (int i = 0; i < n; i++) if (DT_SAVED_AREA[i].seq > seq) seq = DT_SAVED_AREA[i].seq;
  int k = dt_saved_image(n >= DT_SAVED_MAX ? 0 : -1);   // full: the oldest goes
  dt_saved_t *r = (dt_saved_t *)spi_buffer + k;          // built in place, no RAM copy
  memset(r, 0, sizeof *r);
  r->magic = DT_SAVED_MAGIC; r->seq = (uint16_t)(seq + 1) ? (uint16_t)(seq + 1) : 1;   // 0 means none
  r->band = dt_saved_band(dt_band); r->f_dip = U.res.f_dip; r->f0 = frequency0; r->f1 = frequency1;
  r->swr100 = U.res.swr < 600.0f ? (uint16_t)(U.res.swr * 100.0f + 0.5f) : 65535;
  int pts = sweep_points < DT_CURVE_MAX ? sweep_points : DT_CURVE_MAX;
  for (int i = 0; i < pts; i++) {
    float v = dt_swr_point(i * (sweep_points - 1) / (pts - 1));
    r->curve[i] = v < 600.0f ? (uint16_t)(v * 100.0f + 0.5f) : 65535;
  }
  r->curve_n = pts;
  r->check = dt_saved_sum(r);
  DT_SAVED_WRITE(spi_buffer);
  return k;
}

#ifdef DT_LITEVNA
// The saved curve's SWR at f, read off its points; 0 when f is outside what it swept or the point is off scale
static float dt_saved_swr_at(const dt_saved_t *r, dt_hz_t f) {
  if (r->curve_n < 2 || r->f1 <= r->f0 || f < r->f0 || f > r->f1) return 0;
  float pos = (float)(f - r->f0) / (float)(r->f1 - r->f0) * (r->curve_n - 1);
  int i = (int)pos;
  if (i >= r->curve_n - 1) i = r->curve_n - 2;
  float fr = pos - i;
  if (r->curve[i] == 65535 || r->curve[i + 1] == 65535) return 0;
  return (r->curve[i] * (1.0f - fr) + r->curve[i + 1] * fr) / 100.0f;
}
#endif

// "1.20 · 14.050" for a record (MHz, like the multi-band scan)
static void dt_saved_text(char *t, const dt_saved_t *r) {
  if (r->swr100 >= 999) { strcpy(t, DT_LITEVNA_POOR); return; }
  char *p = dt_fmt_fixed(t, r->swr100 / 100.0f, 2);
  *p++ = ' '; *p++ = '\x80'; *p++ = ' ';
#ifdef DT_LITEVNA
  dt_fmt_fx(p, r->f_dip, 0, 4);
#else
  dt_fmt_fixed(p, r->f_dip / 1e6f, r->f_dip >= 100000000 ? 2 : 3);
#endif
}

//------------------------------------------------------------------------------
// Model building
//------------------------------------------------------------------------------
static const char *const dt_menu_notes[] = {
  "Big SWR at your target, best SWR, 2:1 width and a trim hint for the chosen band.",
#ifdef DT_LITEVNA
  "Rates every calibrated band and radio service for your antenna, best first. GROUP limits it to HF, VHF/UHF or LoRa.",
#else
  "Best SWR in every band of a group, one sweep each. Good for multiband antennas.",
#endif
  "One frequency, live: SWR, impedance and L or C. For adjusting a tuner, a whip or a match.",
  "SWR across the band with a marker. Jog moves it, tap the chart to jump.",
  "Length, loss and open or shorted far end of a coax run. Leave the far end open.",
#ifndef DT_LITEVNA
  "Results you saved in Antenna Check. Lay one over a live sweep to see what changed.",
#endif
#if defined(DT_LITEVNA) && defined(DT_S21)
  "Open, short and load calibration on PORT 1, in any order, plus an optional THRU step for the PORT 2 tests.",
#ifdef DT_LITEVNA
  "The Smith and R + jX charts, Coax Test, Coil / Capacitor, and Loss / Gain, Filter Check and Choke Check between PORT 1 and PORT 2.",
#else
  "The Smith and R + jX charts, Coax Test, and Loss / Gain, Filter Check and Choke Check between PORT 1 and PORT 2.",
#endif
#else
  "Step-by-step open, short and load calibration on PORT 1.",
  "The Smith and R + jX charts and Coax Test, for when you want more than SWR.",
#endif
#ifdef DT_LITEVNA
  "Theme, brightness, touch calibration, reference, country, Saved calibrations and your Saved Results.",
#else
  "Theme, brightness, screen orientation, jog direction, touch calibration and SD backup.",
#endif
};
_Static_assert(sizeof dt_menu_notes / sizeof dt_menu_notes[0] == M_COUNT, "one note per main menu entry");
static const char *const dt_adv_notes[] = {
  "Impedance on the Smith chart, with the 2:1 circle and a marker.",
  "Resistance and reactance across the band, with a marker.",
#ifndef DT_LITEVNA
  "A cable's impedance (Z0) from open and shorted readings, and its VF if you know the length.",
#endif
#ifdef DT_LITEVNA
  "LoRaWAN, Meshtastic, MeshCore and Wi-Fi HaLow for your country: one tap opens Antenna Check on their frequency.",
  "Every frequency where the antenna is resonant, with its resistance and SWR. One tap opens Antenna Check there.",
  "How long to cut the wire for a frequency: a dipole, a quarter-wave vertical with radials, or a full-wave loop. Then straight to Antenna Check.",
  "A cable's impedance (Z0) from open and shorted readings, and its VF if you know the length.",
  "Where a cable is open, shorted, kinked or badly joined: echoes against distance, from the length of a few metres up to a hundred. The cable's far end shows too.",
  "What a coil or a capacitor on PORT 1 is worth, in nH to mH or pF to uF, with its Q and self-resonance.",
#endif
#ifdef DT_S21
  "Loss or gain through whatever joins PORT 1 to PORT 2, across the band or wide. Needs the THRU step.",
  "Connect a filter between PORT 1 and PORT 2: what it passes, how much it loses and what it blocks.",
  "A common-mode choke between the two ports: how much it blocks on every band, 160m to 2m.",
#endif
};
_Static_assert(sizeof dt_adv_notes / sizeof dt_adv_notes[0] == A_COUNT, "one note per Advanced entry");

// Help pages: '#' starts a heading line, '\n' a new paragraph
static const char *dt_help_text(uint8_t view) {
  switch (view) {
  case V_ADV:      return "#ADVANCED\nThe screens here go further than SWR: the Smith chart and R + jX across the band, each with a marker, and "
#ifdef DT_LITEVNA
                          "Coax Impedance"
#else
                          "Coax Test"
#endif
                          " for a cable's impedance.\n"
#ifdef DT_S21
                          "#PORT 2\nLoss / Gain, Filter Check and Choke Check measure what gets from PORT 1 to PORT 2. They need the THRU step of the calibration, and ask for it.\n"
#endif
                          "Nothing here is needed to check an antenna. Antenna Check does that. Hold the push, or press MENU, to return to the main menu."
#ifdef DT_LITEVNA
                          "\n#MORE TOOLS\nFind Cable Fault finds a break in a cable by its distance. Antenna Calculator gives the wire lengths.\n"
                          "Radio Services lists LoRa, mesh, Wi-Fi HaLow and more for your country, and tunes to them."
#endif
                          ;
  case V_MENU:     return
#if defined(DT_FV2) && !defined(DT_DEEPVNA)
                          "#GETTING AROUND\nThe left and right keys move (hold one to keep going), the middle key opens. Hold the middle key to go back. Where a screen says jog, it means those keys.\n"
                          "You can also tap rows and the keys along the bottom. Tap a title with a ? for its help page.\n"
#else
                          "#GETTING AROUND\nRoll the jog to move (hold it to keep going), push it to open. Hold the push to go back. You can also tap rows and the keys along the bottom. Tap a title with a ? for its help page.\n"
#endif
#if defined(DT_V2) && !defined(DT_LITEVNA)
                          "#FIRST TIME\nCalibrate once per range with the OPEN, SHORT and LOAD from the box. Until then no reading can be trusted.";
#elif defined(DT_LITEVNA)
                          "#FIRST TIME\nCalibrate once per range with the OPEN, SHORT and LOAD from the box. Until then the numbers are rough, and the screens say NO CAL.";
#else
                          "#FIRST TIME\nCalibrate once per range with the OPEN, SHORT and LOAD from the box. Until then the built-in STARTER calibrations give rough readings.";
#endif
  // (a paragraph must stay under 200 characters, and a page must fit above the keys: the simulator checks both)
  case V_CHECK:    return "#ANTENNA CHECK\nThe big number is the SWR at your TARGET, rated "
#ifdef DT_LITEVNA
                          "GREAT / GOOD / FAIR / POOR, with up to five squares."
#else
                          "GOOD / OK / HIGH and with up to five squares."
#endif
                          " BEST SWR is the lowest point of the sweep and where it is.\n"
                          "#TARGET AND MODE\nMODE is what you'll use the band for (CW, DIGITAL, SSB, AM, FM). TARGET moves to the middle of that part of the band plan for your "
#ifdef DT_LITEVNA
                          "country (Settings).\n"
#else
                          "ITU region (Settings).\n"
#endif
#ifdef DT_CUSTOM_RANGE
                          "Push the jog or tap MODE for the next mode. Roll the jog to nudge the TARGET, or tap it to type any frequency, in this band or not. RESET puts it back.\n"
#else
                          "Push the jog or tap MODE for the next mode. Roll the jog to nudge the TARGET, or tap it to type an exact frequency; RESET there puts it back.\n"
#endif
                          "#TRIMMING\nSHORTEN: the dip is below your target, so the antenna is too long. LENGTHEN: it is too short.\n"
                          #ifdef DT_LITEVNA
                          "#KEYS\nBAND picks another band. SAVE keeps it to compare. HOLD freezes it; TO SD saves it.";
#else
                          "#KEYS\nThe arrows step bands, BAND opens the list, SAVE keeps the result to compare later.";
#endif
#ifndef DT_LITEVNA                                  // the Scan Bands list (V_FIT) has taken over: no Multi-band Scan screen any more
  case V_MULTI:    return "#MULTI-BAND SCAN\nSweeps every band of a group, one at a time, and shows the best SWR and its frequency in each. Good for fan dipoles, EFHWs and verticals.\n"
#ifdef DT_SCAN_GROUPS
                          "GROUP lists the groups of bands to scan. Select a band to open it in Antenna Check.";
#else
                          "GROUP picks HF, VHF/UHF, LoRa or other services. Select a band to open it in Antenna Check.";
#endif

#endif
  case V_COAXT:    return "#" DT_NM_COAX_UP "\nMeasures a cable's impedance (Z0) and, if you know its real length, its velocity factor (VF). Handy for unmarked coax and home-made lines.\n"
                          "Measure with the far end open, then shorted: Z0 = square root of (Z open x Z short), so it needs no length or VF. Needs the HF calibration (and VHF/UHF for short cables).\n"
                          "USE VF saves the measured VF as " DT_NM_CABLE_POSS " custom VF.";
#ifdef DT_LITEVNA
  case V_ANT:      return "#ANTENNA CALCULATOR\nType the frequency you want to use. It shows how long to cut a dipole (both legs and each leg), a quarter-wave vertical with its radials, and a full-wave loop.\n"
                          "#WIRE FACTOR\nBare wire in free air needs about 95 percent of the wavelength. Insulated wire, thick tubing or a nearby roof or tree need 2 to 5 percent shorter: change the factor with the jog or FACTOR.\n"
                          "#THEN TRIM\nCut a little long. CHECK opens Antenna Check on this frequency: SHORTEN or LENGTHEN tells which way to trim. The lengths are for the wire only, not the feed line.";
  case V_RES:      return "#RESONANCE LIST\nSweeps the whole calibrated range of the band you are on and lists every frequency where the antenna is resonant, with its resistance and SWR. Tap a row to open Antenna Check there.\n"
                          "#READ IT RIGHT\nResonant means the reactance is zero. A low resistance near 50 ohm is a good match; a high one is a harmonic or a trap.";
  case V_FIT:      return "#SCAN BANDS\nSweeps every calibrated band once and rates it, best first: GREAT up to SWR 1.5, GOOD up to 2, FAIR up to 3, POOR above. Tap a row to open Antenna Check there. GROUP scans one group only.\n"
                          "#SERVICES\nThe services of your country come first. A wide one such as HaLow is rated by its worst SWR over the whole range.\n"
                          "#READ IT RIGHT\nA good SWR only means the antenna matches the radio, not that it radiates well. Bands without a calibration are not rated.";
  case V_SVC:      return "#RADIO SERVICES\nLoRaWAN, Meshtastic, MeshCore and Wi-Fi HaLow for the country chosen in Settings. Tap one: Antenna Check opens on its frequency. Wide services show their middle.\n"
                          "#WHAT IS LISTED\nOnly what was checked against the LoRaWAN Regional Parameters, the Meshtastic documentation, the MeshCore community page or Wi-Fi HaLow documents. Nothing else is guessed.";
  case V_PART:     return "#COIL / CAPACITOR\nPut a coil or capacitor on PORT 1 and press START. Every calibrated range is swept, and it shows what the part is worth, its Q and its own self-resonance.\n"
                          "Above that resonance a coil acts as a capacitor and a capacitor as a coil, so only the part below half of it is used, and corrected.\n"
                          "#WHAT IT CAN READ\n5 to 800 " OHM " of reactance at some calibrated frequency: with HF ALL about 0.1 to 85 uH and 6 pF to 20 nF, VHF/UHF adds smaller parts. Else: too large or too small.\n"
                          "Good to about 10 percent. Calibrate where the part sits.";
#endif
  case V_TUNE:     return "#TUNE MODE\nOne frequency, measured live: for adjusting a tuner, a matching network or a whip while you watch.\n"
                          "FREQ (or tap the frequency) to type one in. The jog and " MINUS " / + move it by the STEP. The white line on the meter is the best SWR seen since you arrived.";
  case V_CABLE:    return "#" DT_NM_CABLE_UP "\nConnect the coax to PORT 1 with the far end open (nothing on it). Press COAX, tap a cable or press CUSTOM, then press MEASURE.\n"
                          "Length comes from the coax's velocity factor, so the right type matters.\n"
                          "Loss is one way through the whole run: on the band you last used, and for every band under TABLE. The LoRa rows need a LoRa / 33cm calibration.\n"
                          "If the far end reads as a SHORT, the length shown is the distance to it: look for a short or a crushed spot there.";
#ifdef DT_S21
  case V_FILTER:   return "#FILTER CHECK\nConnect the filter between PORT 1 and PORT 2 with two cables and press MEASURE. Pick the band the filter is for first ("
#ifdef DT_LITEVNA
                          "BAND"
#else
                          "Antenna Check, BAND"
#endif
                          ").\n"
                          "It says what kind of filter it is, how much it loses on your band, where it passes (down 3 dB at the edges) and what it does at half, twice and three times your frequency.\n"
                          "CHART shows the whole curve.\n"
                          "#THRU\nThe ports must be calibrated together once: join PORT 1 to PORT 2 with the cables you will use, without the filter. THRU asks for it.";
  case V_CHOKE:    return "#CHOKE CHECK\nHow much a common-mode choke blocks on each band, 160m to 10m on HF ALL and 6m and 2m on VHF/UHF. More dB down is better: 30 dB is about 3 k" OHM ", a good choke.\n"
                          "#CONNECTING IT\nThe signal must go through the SHIELD, not the inside of the coax. Join the shield at one end of the choke to the center pin of PORT 1, and the shield at the other end to the center pin of PORT 2.\n"
                          "Two short clip leads will do. For a choke wound with two wires, join both wires together at each end.\n"
#ifdef DT_CHOKE_JIG
                          "#6M AND 2M\nOn 6m and 2m the leads are part of what is measured. MEASURE there reads them first: joined, then parted.\n"
#endif
                          "Select a band to see its curve in Loss / Gain.";
#endif
  case V_CHART:
#ifdef DT_LITEVNA
    if (U.chart == DT_CHART_FAULT)
      return "#" DT_NM_FAULT_UP "\nEchoes of a cable against distance. Calibrate on PORT 1 without the cable, connect it and leave its far end open: that end is the strongest echo, near 0 dB. Anything before it is a fault or a join.\n"
             "The distance uses the velocity factor set in " DT_NM_CABLE ".\n"
             "Roll the jog to move the marker. ZOOM shows a quarter of the distance, finer. HOLD freezes the sweep. Short cables of a few metres blur: the chart can tell apart only what its width says.";
#endif
#ifdef DT_S21
    if (U.chart == DT_CHART_LOSS)
                   return "#LOSS / GAIN\nWhat gets from PORT 1 to PORT 2, in dB: 0 is everything, " MINUS "20 is a hundredth of the power. Above 0 is gain. For filters, attenuators, cable loss and chokes.\n"
#ifdef DT_LITEVNA
                          "Roll the jog to move the marker or tap the chart. WIDE shows a third to three times the band's frequency, NARROW goes back to the band itself. BAND opens the list of bands. HOLD freezes the sweep, then TO SD saves the curve, SET REF keeps it as a dim line. FILTER reads the curve for you.\n"
#else
                          "Roll the jog to move the marker or tap the chart. WIDE shows from a third of the band's frequency to three times it, BAND the band itself. FILTER reads the curve for you.\n"
#endif
                          "#THRU\nThe ports must be calibrated together once: join PORT 1 to PORT 2 with the cables you will use, and nothing between. THRU asks for it.\n"
#ifdef DT_LITEVNA
                          "Below about " MINUS "60 dB the screen says 'over 60 dB': that is too weak to tell from nothing.";
#else
                          "The H4 cannot tell less than about " MINUS "60 dB from nothing (less above 300 MHz).";
#endif
#endif
                   return "#CHARTS\nSWR, Smith and R + jX across the band. Roll the jog to move the marker or tap the chart; its readings are at the top.\nPush the jog or press CHART for the next chart. "
#if defined(DT_LITEVNA) && defined(DT_BAND_PICK)
                          "BAND: bands. HOLD freezes; TO SD saves it.\nMARK B sets a second marker and shows the difference to the first.\n"
#else
                          "The arrows step bands.\n"
#endif
                          "On the Smith chart the green circle is SWR 2:1: inside it is under 2.";
#ifdef DT_LITEVNA
  case V_SAVED:    return "#SAVED RESULTS\nResults you saved in Antenna Check. Tap one, or press COMPARE, to lay its curve under a live sweep and see what your last change did. NAME gives it a name, DELETE removes it.";
#else
  case V_SAVED:    return "#SAVED RESULTS\nResults you saved in Antenna Check. Select one to lay its curve under a live sweep and see what your last change did.";
#endif
#ifdef DT_CUSTOM_RANGE
  case V_CUSTOM:   return "#CUSTOM RANGE\nA band of your own, for a frequency that is not in the lists. Tap Start and End to type them, then Use this range.\n"
                          "Antenna Check, the charts and Tune Mode then work on it, and the sweep shows exactly what you typed.\n"
                          "#CALIBRATION\nIt uses a calibration that covers the whole range. If none does, Calibrate opens, with This band only for just this range.\n"
                          "Or calibrate Everything once: any range from 1.5 to 1000 MHz then opens without that, with rough readings.\n"
                          "One range is kept, also when the unit is off. "
#ifdef DT_LITEVNA
                          "In Antenna Check, BAND opens the lists, and Custom range is in them.";
#else
                          "In Antenna Check the arrows step to the amateur band above or below it.";
#endif
#endif
  case V_SETTINGS: return
#ifdef DT_LITEVNA
                          "#SETTINGS\nPick a group, then tap a row or press CHANGE to step a setting. The text under the list explains the marked one.\n"
                          "#REFERENCE\n75 " OHM " for TV coax. Calibrate with your usual 50 " OHM " LOAD.\n"
                          "#COUNTRY / REGION\nSets band edges, MODE targets and the Radio Services list.\n"
                          "#AVERAGING\nOff, 2, 4 or 8 sweeps: steadier, slower.\n"
#ifdef DT_PORT_EXT
                          "#PORT EXTENSION\nA cable between the calibration and the antenna.\n"
#endif
                          "#CAL SETS\nSets of calibrations on the SD card, for example the unit alone and with cables. EVERYTHING: the whole unit in one file."
#else
                          "#SETTINGS\nReference 75 " OHM " is for TV coax and 75 " OHM " antennas: SWR and the Smith chart are worked out against 75 " OHM ". Calibrate with your normal 50 " OHM " LOAD as usual.\n"
                          "#ITU REGION\nPicks the IARU band plan for Antenna Check MODE targets and for band edges that differ by region (40m, 80m, 160m, 2m, 70cm). Region 2 is the Americas default.\n"
                          "#TOUCH CALIBRATION\nUse the stylus or a fingernail, not a fingertip, or taps land a little off.\n"
#if !defined(DT_V2)
                          "#SD CARD\nBack up to SD copies every calibration to the card's DIPSTICK folder."
#else
                          ""
#endif
#endif
                          ;
  }
  return NULL;
}

#ifdef DT_RES_MARK
// Where X crosses zero (#76). The reflection's imaginary part is zero there too, series or
// parallel, and is a smooth line through both, which X is not at a parallel resonance. Only a
// change of sign clear of a small dead band counts, so noise around zero is not a string of
// resonances; the crossing itself is the last one in the raw values before it, so a flat X
// that hovers near zero (a 40m vertical, say) is not read as a straight line across the gap.
// k: the marker's sweep point. The line under the chart describes the crossing nearest it.
static void __attribute__((noinline)) dt_res_find(int k) {
  float bd = 1e9f, bp = 0, gl = 0, pg = 0, pr = 0, ga = 0, gb = 0, ra = 0, rb = 0, gr, gi, r, x;
  int n = 0, c = 0;
  for (int i = 0; i < sweep_points; i++) {
    dt_point(i, &gr, &gi, &r, &x);                            // gamma against the charts' 50 or 75 ohm
    if (i && pg * gi <= 0) { c = i - 1; ga = pg; gb = gi; ra = pr; rb = gr; }   // raw crossing
    pg = gi; pr = gr;
    if (!(fabsf(gi) > DT_RES_DEAD)) continue;                 // NaN is skipped too
    if (gl * gi < 0 && n < DT_RES_MAX) {                      // a crossing since the last clear point
      float t = ga != gb ? ga / (ga - gb) : 0.5f, p = (float)c + t;
      float d = fabsf(p - (float)k);
      if (d < bd) { bd = d; bp = p; M.res_sel = n; }
      M.res_x[n++] = U.chart == DT_CHART_SMITH ? ra + t * (rb - ra) : p / (float)(sweep_points - 1);
    }
    gl = gi;
  }
  M.res_n = n;
  M.res_f = frequency0 + (freq_t)(bp * (float)getFrequencyStep() + 0.5f);
  dt_at_freq(M.res_f, &M.res_swr, &M.res_r, &x);              // the nearest point's
}
#endif
#ifdef DT_SCAN_BEGIN        // the port lets a touch or press stop the scan, and says so
#define DT_SCANNING_NOTE "Scanning, one band at a time. Touch or press to stop."
#else
#define DT_SCANNING_NOTE "Scanning, one band at a time..."
#endif
#ifdef DT_LITEVNA
// The UP and DOWN soft keys are not drawn where the jog and a tap already do all they did: on the lists
// (a tap on a row picks it and goes on, as SELECT does) and on Antenna Check and the charts (BAND picks
// another band). The handlers in dt_key() keep their old key numbers: dt_kmap[] turns the number of a key
// that is drawn into the one it had before. Choke Check keeps the arrows:
// and a tap on a Choke row opens Loss / Gain instead of picking it for MEASURE.
static uint8_t dt_kmap[5], dt_kmap_on;
static void dt_hold_toggle(void);
static bool dt_nav_key(const char *s) {
  return s && (s[0] == DT_KEY_UP[0] || s[0] == DT_KEY_DOWN[0] || !strcmp(s, "UP") || !strcmp(s, "DOWN"));
}
static void dt_drop_nav(void) {
  bool drop = false;
  if (U.conn) return;
  switch (U.view) {
  case V_MENU: case V_ADV: case V_GROUPS: case V_BANDS: case V_CAL_SETUP: case V_SETTINGS: case V_CUSTOM: case V_NAME: case V_SVC: case V_FIT: case V_RES:
#ifdef DT_BAND_RC_FIRST
  case V_CHAN:
#endif
    drop = true; break;
  case V_CHECK:
    drop = true; break;
  case V_CHART:
#ifdef DT_S21
#ifdef DT_BAND_PICK
    drop = U.chart == DT_CHART_LOSS || (M.keys[4] && !strcmp(M.keys[4], "BAND"));
#else
    drop = U.chart != DT_CHART_LOSS && M.keys[4] && !strcmp(M.keys[4], "BAND");
#endif
#else
    drop = false;
#endif
    break;
  default: break;
  }
  if (!drop) return;
  int n = 0;
  const char *k[5] = {0};
  for (int i = 0; i < 5; i++) {
    if (!M.keys[i] || dt_nav_key(M.keys[i])) continue;
    k[n] = M.keys[i]; dt_kmap[n] = (uint8_t)i; n++;
  }
  for (int i = 0; i < 5; i++) M.keys[i] = k[i];
  dt_kmap_on = 1;
}
#endif


#ifdef DT_LITEVNA
// An L network that matches the antenna's R + jX at one frequency to the system impedance: one part in series,
// one across. Ideal parts, at this frequency only. Returns false if there is nothing to suggest.
static char *dt_match_part(char *p, float h_or_f, bool coil) {      // "82 nH", "1.2 uH", "56 pF", "1.5 nF"
  float v = h_or_f < 0 ? -h_or_f : h_or_f;
  const char *u;
  if (coil) { if (v < 1e-6f) { v *= 1e9f; u = " nH"; } else if (v < 1e-3f) { v *= 1e6f; u = " uH"; } else { v *= 1e3f; u = " mH"; } }
  else      { if (v < 1e-9f) { v *= 1e12f; u = " pF"; } else if (v < 1e-6f) { v *= 1e9f; u = " nF"; } else { v *= 1e6f; u = " uF"; } }
  p = dt_fmt_fixed(p, v, v < 10.0f ? 1 : 0);
  while (*u) *p++ = *u++;
  return p;
}
static bool dt_match_text(char *out, float f, float r, float x, float z0) {
  if (!(r > 0.5f) || !(f > 0) || r != r || x != x) return false;
  float w = 6.2831853f * f;
  float xs[2], bp[2];                                // the two answers: series reactance, shunt susceptance
  bool shunt_first;                                  // true: the shunt part sits across the antenna, the series part toward the radio
  float g = r / (r * r + x * x), b = -x / (r * r + x * x);
  {                                                  // already on the R = z0 circle (one series part cancels X) or on the G = 1/z0 circle (one part across cancels B): one part is enough
    char *q = out; const char *a = dt_tr("At the antenna: ");
    if (fabsf(r - z0) <= 0.02f * z0 && fabsf(x) > 0.02f * z0) {
      while (*a) *q++ = *a++;
      q = (x < 0) ? dt_match_part(q, -x / w, true) : dt_match_part(q, 1.0f / (w * x), false);
      a = dt_tr(" in series."); while (*a) *q++ = *a++;
      *q = 0; return true;
    }
    if (fabsf(g - 1.0f / z0) <= 0.02f / z0 && fabsf(b) > 0.02f / z0) {
      while (*a) *q++ = *a++;
      q = (b < 0) ? dt_match_part(q, -b / w, false) : dt_match_part(q, 1.0f / (w * b), true);
      a = dt_tr(" across it."); while (*a) *q++ = *a++;
      *q = 0; return true;
    }
  }
  if (g <= 1.0f / z0) {                              // the antenna looks like 50 ohm or more in parallel: shunt part first
    shunt_first = true;
    float bt = g / z0 - g * g; bt = bt > 0 ? sqrtf(bt) : 0;
    for (int k = 0; k < 2; k++) { float t = k ? -bt : bt; bp[k] = t - b; xs[k] = t / (g * g + t * t); }
  } else {                                           // series part first, then the shunt part across the radio side
    shunt_first = false;
    float xt = r * (z0 - r); xt = xt > 0 ? sqrtf(xt) : 0;
    for (int k = 0; k < 2; k++) { float t = k ? -xt : xt; xs[k] = t - x; bp[k] = t / (r * r + t * t); }
  }
  int pick = (xs[0] >= 0 && bp[0] >= 0) ? 0 : (xs[1] >= 0 && bp[1] >= 0) ? 1 : 0;   // coil in series and capacitor across if there is such an answer
  float s = xs[pick], b2 = bp[pick];
  char *p = out;
  const char *a = dt_tr("At the antenna: ");
  if (shunt_first) {
    while (*a) *p++ = *a++;
    if (b2 >= 0) p = dt_match_part(p, b2 / w, false); else p = dt_match_part(p, 1.0f / (w * -b2), true);
    a = dt_tr(" across it, then "); while (*a) *p++ = *a++;
    if (s >= 0) p = dt_match_part(p, s / w, true); else p = dt_match_part(p, 1.0f / (w * -s), false);
    a = dt_tr(" in series."); while (*a) *p++ = *a++;
  } else {
    while (*a) *p++ = *a++;
    if (s >= 0) p = dt_match_part(p, s / w, true); else p = dt_match_part(p, 1.0f / (w * -s), false);
    a = dt_tr(" in series, then "); while (*a) *p++ = *a++;
    if (b2 >= 0) p = dt_match_part(p, b2 / w, false); else p = dt_match_part(p, 1.0f / (w * -b2), true);
    a = dt_tr(" across the radio side."); while (*a) *p++ = *a++;
  }
  *p = 0;
  return true;
}
#endif

#ifdef DT_LITEVNA
// Cable Fault: S11 of a whole calibrated range, turned into echoes against distance. For each distance a reflection
// there would turn the reading by e^(-j 2 pi f 2 d / v), so the readings are turned back by that, windowed (Hann) and
// added: an echo at that distance adds up, the others do not. The phase is kept in whole turns of 2^32 and the turn
// per step is worked out in integers, as the port extension does: at 400 MHz and 50 m a float phase has no digits left.
static void dt_sincos32(uint32_t ph, float *s, float *c) {             // ph: turns x 2^32; a short series on the nearest quarter turn, as dt_ext_rotate
  float u = (float)ph * (4.0f / 4294967296.0f);                          // quarter turns, 0 up to 4
  int q = (int)(u + 0.5f);
  float r = (u - (float)q) * 1.57079633f, r2 = r * r;
  float sn = r * (1.0f + r2 * (-1.0f / 6 + r2 * (1.0f / 120 + r2 * (-1.0f / 5040))));
  float cs = 1.0f + r2 * (-0.5f + r2 * (1.0f / 24 + r2 * (-1.0f / 720)));
  switch (q & 3) { case 0: *s = sn; *c = cs; break; case 1: *s = cs; *c = -sn; break; case 2: *s = -sn; *c = -cs; break; default: *s = -cs; *c = sn; break; }
}
static float dt_fault_vf(void) {
  int ci = DT_COAX_IDX;
  if (ci < 0 || ci >= DT_COAX_COUNT) ci = 0;
  return dt_vf_on() ? dt_vf_hh() / 100.0f : dt_coax[ci].vf;
}
// db[0..n-1]: echo level in dB (0 = everything comes back) at n distances from 0 to dmax metres. False if the sweep is no use.
static bool dt_fault_calc(float *db, int n, float dmin, float dmax, float vf) {
  int N = sweep_points;
  if (N < 8 || frequency1 <= frequency0) return false;
  uint64_t span = frequency1 - frequency0;
  float W = 0;
  uint32_t th = (uint32_t)(4294967296.0 / (double)(N - 1) + 0.5);       // the window's own phase step
  static float win[SWEEP_POINTS_MAX];                                   // the Hann window, computed once per call, not once per distance
  if (N > SWEEP_POINTS_MAX) return false;
  { uint32_t ph = 0; for (int k = 0; k < N; k++, ph += th) { float s, c; dt_sincos32(ph, &s, &c); win[k] = 0.5f - 0.5f * c; W += win[k]; } }
  for (int j = 0; j < n; j++) {
    float d = dmin + (dmax - dmin) * (float)j / (float)(n - 1);
    bool neg = d < 0;                                                   // a little before the port: the plane of the calibration is a bit behind the open
    if (neg) d = -d;
    uint64_t ps = (uint64_t)(d / (vf * DT_C_MPS) * 1e12f + 0.5f);       // one way, in ps
    uint64_t t0 = ((uint64_t)frequency0 * 2u * ps) % 1000000000000ULL;   // turns x 1e12 at the first point, and per step
    uint64_t ts = (span * 2u * ps / (uint64_t)(N - 1)) % 1000000000000ULL;
    uint32_t ph = (uint32_t)((double)t0 * (4294967296.0 / 1e12) + 0.5), st = (uint32_t)((double)ts * (4294967296.0 / 1e12) + 0.5);
    if (neg) { ph = 0u - ph; st = 0u - st; }
    float re = 0, im = 0;
    for (int k = 0; k < N; k++, ph += st) {
      float s, c;
      dt_sincos32(ph, &s, &c);
      float w = win[k];
      const float *v = measured[0][k];
      re += w * (v[0] * c - v[1] * s); im += w * (v[1] * c + v[0] * s);
    }
    float m2 = (re * re + im * im) / (W * W);
    db[j] = m2 > 1e-6f ? vna_log10f_x_10(m2) : -60.0f;
  }
  return true;
}
// The last result of the echo analysis: dt_build_model() runs for every jog step and twice for a tap, the sweep only every few seconds.
// The key covers everything the analysis reads (the readings, the range, the point count, the velocity factor, ZOOM).
static struct { uint32_t key; bool have; float ca[DT_CHART_MAX]; float d1, db1, d2, db2; uint8_t peaks; uint8_t nc; float cd0; } dt_fc;
static uint32_t dt_fault_key(float vf, int zoom) {
  uint32_t h = 2166136261u;
  const uint32_t *w = (const uint32_t *)measured[0];
  for (int i = 0; i < 2 * sweep_points; i++) h = (h ^ w[i]) * 16777619u;
  h = (h ^ (uint32_t)frequency0) * 16777619u; h = (h ^ (uint32_t)(frequency0 >> 32)) * 16777619u;
  h = (h ^ (uint32_t)frequency1) * 16777619u; h = (h ^ (uint32_t)(frequency1 >> 32)) * 16777619u;
  h = (h ^ (uint32_t)sweep_points) * 16777619u; h = (h ^ (uint32_t)zoom) * 16777619u;
  { union { float f; uint32_t u; } x; x.f = vf; h = (h ^ x.u) * 16777619u; }
  return h;
}
// The calibration this measures with: VHF / UHF (the finest), else HF. -1 if there is none
static int dt_fault_slot(void) {
  int s = dt_cal_slot_for(50000000, 200000000);
  return s >= 0 ? s : dt_cal_slot_for(3000000, 28000000);
}
static void dt_fault_open(void) {
  int s = dt_fault_slot();
  U.chart = DT_CHART_FAULT; U.chart_adv = 1; U.mk_set = 0; U.mkb_on = 0; U.fault_zoom = 0; U.fault_nocal = s < 0;
  dt_go(V_CHART, 0);
  U.have = false;
  if (s < 0) return;
#ifdef DT_PORT_EXT
  dt_ext_hold = true;                              // the cable itself, as Cable Check sees it, not minus a port extension
#endif
  load_properties(s);
  set_sweep_points(SWEEP_POINTS_MAX);
  set_sweep_frequency(ST_START, cal_frequency0);
  set_sweep_frequency(ST_STOP, cal_frequency1);
#ifdef DT_S21
  DT_CONN_SET(4);                                  // what to connect first, with the picture of PORT 1
#endif
}
#endif
#ifdef DT_LITEVNA
// Antenna Calculator: the lengths for a frequency, in metres. vf is the wire factor in percent (95: bare wire in air).
// [0] dipole, whole  [1] each leg  [2] quarter-wave radiator  [3] a radial (5 percent longer than the radiator)  [4] full-wave loop
static void dt_ant_calc(float *out, freq_t f, unsigned vf) {
  float lam = 299792458.0f / (float)f, k = (float)vf / 100.0f;
  out[0] = lam * 0.5f * k; out[1] = out[0] * 0.5f; out[2] = lam * 0.25f * k; out[3] = out[2] * 1.05f; out[4] = out[0] * 2.147f;
}
static void dt_ant_open(void) {
  if (!U.ant_vf) U.ant_vf = 95;
  if (!U.ant_f) U.ant_f = dt_target_freq ? dt_target_freq : frequency1 > frequency0 ? (frequency0 + frequency1) / 2 : 14200000;
  if (U.ant_f < 100000) U.ant_f = 100000;
  dt_go(V_ANT, 0);
}
#endif
#ifdef DT_LITEVNA
static bool dt_avg_on(void) { return DT_AVG_N > 1 && !dt_avg_block && (cal_status & CALSTAT_APPLY); }   // the sweeps on this screen are averaged
// Loss / Gain: a curve kept as the reference, drawn dim behind the live one, with the difference at the
// marker in words. It belongs to the sweep it was taken on (band, width, points): another sweep does not show it.
static int16_t dt_ref21[DT_CHART_MAX];
static freq_t dt_ref21_f0, dt_ref21_f1; static uint16_t dt_ref21_n;
static bool dt_ref21_have(void) {
  return dt_ref21_n && dt_ref21_n == sweep_points && dt_ref21_f0 == frequency0 && dt_ref21_f1 == frequency1;
}
static void dt_ref21_toggle(void) {
  if (dt_ref21_have()) { dt_ref21_n = 0; return; }                  // REF OFF
  if (!U.have || sweep_points < 2 || !dt_sweep_whole()) return;   // never a half-updated sweep (HOLD pressed in mid-sweep: "Holding...")
  for (int i = 0; i < DT_CHART_MAX; i++) {
    float v = dt_s21_db(i * (sweep_points - 1) / (DT_CHART_MAX - 1));
    dt_ref21[i] = (int16_t)(v > 200.0f ? 20000 : v < -200.0f ? -20000 : (v == v ? v : -200.0f) * 100.0f);
  }
  dt_ref21_f0 = frequency0; dt_ref21_f1 = frequency1; dt_ref21_n = (uint16_t)sweep_points;
}
static const char *dt_ref21_note(float live, float ref) {          // what the marker says against the reference
  static char t[48];
  float d = live - ref;
  if (!(d == d)) return NULL;
  char *p = t;
  if (d > -0.05f && d < 0.05f) return dt_tr("Marker: the same as the reference");
  p = dt_fmt_fixed(p, d < 0 ? -d : d, 1);
  p = dt_cat(p, d > 0 ? dt_tr(" dB less loss than the reference") : dt_tr(" dB more loss than the reference"));
  *p = 0;
  return t;
}
static const char *dt_avg_note(const char *note) {                  // "Jog moves the marker.  AVERAGING 4"
  static char t[80];
  if (!dt_avg_on() || !note) return note;
  char *p = t; while (*note && p < t + 56) *p++ = *note++;
  p = dt_cat(p, "   AVG "); p = dt_fmt_uint(p, DT_AVG_N); *p = 0;
  return t;
}
#endif
static void dt_build_model(void) {
  memset(&M, 0, sizeof M);
#ifdef DT_LITEVNA
  dt_kmap_on = 0;
#endif
  M.theme = DT_THEME_IDX;
  M.battery = dt_battery_pct();
  M.cal = -1;
  M.sel = U.sel;
  M.z75 = (DT_CFG_FLAGS & DT_FLAG_Z75) != 0;
#ifdef DT_LITEVNA
  M.hold = dt_hold;
#endif
  M.help = dt_help_text(U.view) != NULL;
#ifdef DT_PORT_EXT
  { static char et[16];                            // on every screen that shows S11, so no one reads shifted values unawares
    uint32_t ps = dt_ext_get();
    bool s11 = U.view != V_CAL_SETUP && U.view != V_CAL_STEP && U.view != V_CAL_DONE && U.view != V_CABLE && U.view != V_CABLE_TBL &&
               U.view != V_COAXT && U.view != V_FILTER && U.view != V_CHOKE && !(U.view == V_CHART && (U.chart == DT_CHART_LOSS
#ifdef DT_LITEVNA
                                                                                                  || U.chart == DT_CHART_FAULT
#endif
                                                                                                  ));
    if (ps && s11) { char *p = dt_cat(et, "EXT "); p = dt_fmt_fixed(p, ps / 1000.0f, 1); dt_cat(p, " ns"); M.ext_txt = et; } }
#endif
#if defined(DT_LITEVNA) && defined(DT_S21)
  if (U.conn) {                                    // the connect page: nothing else of the screen behind it is built
    M.screen = DT_SCR_CONNECT; M.conn = U.conn; M.help = 0;
    M.title = U.conn == 4 ? "FIND CABLE FAULT" : U.conn == 3 ? "COIL / CAPACITOR" : U.conn == 2 ? "CHOKE CHECK" : "LOSS / GAIN";
    M.cal = dt_cal_state();
    dt_set_keys("BACK", "START", NULL, NULL); M.key_wide_last = 1;
    return;
  }
#endif
  switch (U.view) {
  case V_HELP:
    M.screen = DT_SCR_HELP; M.title = "HELP";
    M.note = dt_help_text(U.help_from);
    M.help = 0;
#if DT_SMALL
    {                                              // 2.8": the text comes in pages, MORE turns them
      static char t[] = "HELP 1/1";
      int n = dt_help_pages(M.note);
      if (n > 1) { t[5] = (char)('1' + U.sel); t[7] = (char)('0' + n); M.title = t; }
      dt_set_keys("BACK", n > 1 ? "MORE" : NULL, NULL, NULL);
    }
#else
    dt_set_keys("BACK", NULL, NULL, NULL);
#endif
    break;
  case V_MENU: {
    static const char *const labels[M_COUNT] = {"Antenna Check",
#ifdef DT_LITEVNA
                                                "Scan Bands",
#else
                                                "Multi-band Scan",
#endif
                                                "Tune Mode", "SWR Chart",
#ifdef DT_LITEVNA
                                                "Cable Length and Loss",
#else
                                                "Cable Check",
#endif
#ifndef DT_LITEVNA
                                                "Saved Results",
#endif
                                                "Calibrate", "Advanced", "Settings"};
    bool any_cal = dt_own_cal();                   // starters alone still say START HERE
    M.screen = DT_SCR_MENU; M.title = "MAIN MENU"; M.numbered = 1;
    M.cal = dt_cal_state();
    for (int i = 0; i < M_COUNT; i++) M.items[i].label = labels[i];
    M.items[M_CHECK].value = dt_band >= 0 ? dt_bands[dt_band].name : NULL;
#ifdef DT_LITEVNA
    M.items[M_MULTI].value = U.fit_grp ? dt_groups[U.fit_grp - 1].name : "all";
#else
    M.items[M_MULTI].value = dt_groups[U.multi_group].name;
#endif
    M.items[M_TUNE].value = "one freq";
    M.items[M_CABLE].value = dt_vf_on() ? "Custom" : dt_coax[DT_COAX_IDX].name;
#ifndef DT_LITEVNA
    { static char cnt[10]; int n = dt_saved_count();
      if (n) { char *p = dt_fmt_uint(cnt, n); strcpy(p, dt_tr(" saved")); M.items[M_SAVED].value = cnt; }
      else M.items[M_SAVED].value = "none"; }
#endif
    M.items[M_SWR].value = dt_band >= 0 ? dt_bands[dt_band].name : NULL;
#if defined(DT_LITEVNA) && defined(DT_S21)
    M.items[M_ADV].value = "charts, tests";
#else
    M.items[M_ADV].value = "charts, coax";
#endif
    M.items[M_CAL].value = !any_cal ? "START HERE" : dt_cal_state() == 1 ? "OK" : "NEEDED";
    M.items[M_CAL].value_good = any_cal && dt_cal_state() == 1;
    M.items[M_CAL].value_warn = !M.items[M_CAL].value_good;
    M.n_items = M_COUNT;
#ifdef DT_LITEVNA
    // Four groups, so the first thing to do is not lost among the pro tools
    M.sect_n = 3;
    M.sect_at[0] = M_CHECK; M.sect_name[0] = "MEASURE";
    M.sect_at[1] = M_TUNE;  M.sect_name[1] = "TUNE AND LOOK";
    M.sect_at[2] = M_CAL;   M.sect_name[2] = "CALIBRATE, TOOLS, SETUP";
    M.guide = !any_cal ? (dt_any_cal_slot() >= 0 ? 2 : 1) : 0;
#endif
#ifdef DT_FV2
    if (dt_owner[0]) M.owner = dt_owner;
#endif
    M.note = !any_cal ? (dt_any_cal_slot() >= 0
                          ? "Starter calibrations let you measure now, roughly. Calibrate with your kit for real accuracy: about a minute per range."
                          : "No calibration saved yet. Start with Calibrate: it takes about a minute and you only do it once.")
                      : dt_menu_notes[U.sel < M_COUNT ? U.sel : 0];
    dt_set_keys("BACK", "UP", "DOWN", "OPEN");
    break;
  }
  case V_ADV: {
#ifdef DT_S21
#ifdef DT_LITEVNA
    static const char *const labels[A_COUNT] = {"Smith Chart", "R + jX Chart", "Radio Services", "Resonance List", "Antenna Calculator", "Coax Impedance", "Find Cable Fault", "Coil / Capacitor", "Loss / Gain", "Filter Check", "Choke Check"};
    M.items[A_PART].value = "PORT 1";
    M.items[A_FAULT].value = "PORT 1";
    M.items[A_ANT].value = "no cable";
    M.items[A_SVC].value = dt_ctry[dt_country()].name;
    M.items[A_RES].value = "PORT 1";
#else
    static const char *const labels[A_COUNT] = {"Smith Chart", "R + jX Chart", "Coax Test", "Loss / Gain", "Filter Check", "Choke Check"};
#endif
#ifdef DT_LITEVNA
    M.items[A_LOSS].value = M.items[A_FILTER].value = M.items[A_CHOKE].value = "PORT 1 + 2";   // they use both ports
#else
    M.items[A_LOSS].value = M.items[A_FILTER].value = M.items[A_CHOKE].value = "PORT 2";
#endif
#else
    static const char *const labels[A_COUNT] = {"Smith Chart", "R + jX Chart", "Coax Test"};
#endif
    M.screen = DT_SCR_MENU; M.title = "ADVANCED"; M.numbered = 1;
    M.cal = dt_cal_state();
    for (int i = 0; i < A_COUNT; i++) M.items[i].label = labels[i];
    M.items[A_SMITH].value = M.items[A_RX].value = dt_band >= 0 ? dt_bands[dt_band].name : NULL;
    M.items[A_COAXT].value = "Z0, VF";
    M.n_items = A_COUNT;
#if defined(DT_LITEVNA) && defined(DT_S21)
#ifdef DT_LITEVNA
    M.sect_n = 4;
    M.sect_at[0] = A_SMITH; M.sect_name[0] = "CHARTS";
    M.sect_at[1] = A_SVC;   M.sect_name[1] = "ANTENNA QUESTIONS";
    M.sect_at[2] = A_COAXT; M.sect_name[2] = "CABLES AND PARTS";
    M.sect_at[3] = A_LOSS;  M.sect_name[3] = "THROUGH PORT 2";
#else
    M.sect_n = 3;
    M.sect_at[0] = A_SMITH; M.sect_name[0] = "CHARTS";
    M.sect_at[1] = A_COAXT; M.sect_name[1] = "CABLES, PARTS, ANTENNAS";
    M.sect_at[2] = A_LOSS;  M.sect_name[2] = "THROUGH PORT 2";
#endif
#endif
    M.note = dt_adv_notes[U.sel < A_COUNT ? U.sel : 0];
    dt_set_keys("MENU", "UP", "DOWN", "OPEN");
    break;
  }
  case V_CHECK: {
    M.screen = DT_SCR_CHECK; M.title = "ANTENNA CHECK";
    M.band = dt_band >= 0 ? dt_bands[dt_band].name : NULL;
    M.cal = dt_cal_state();
    M.uncal = !dt_cal_ok();
    const dt_saved_t *ref = U.cmp_seq ? dt_saved_find(U.cmp_seq) : NULL;
    if (!ref || dt_saved_index(ref) != dt_band) { ref = NULL; U.cmp_seq = 0; }
#ifdef DT_CUSTOM_RANGE
    // A result saved on the custom range belongs to the range it was swept on, not to whatever is typed now
    if (ref && dt_band == DT_BAND_CUSTOM && (ref->f0 != frequency0 || ref->f1 != frequency1)) { ref = NULL; U.cmp_seq = 0; }
#endif
#ifdef DT_LITEVNA
    dt_set_keys("MENU", dt_hold ? "RESUME" : "HOLD", ref ? "CLEAR" : "BAND", DT_KEY_UP);   // HOLD sits second on every screen that sweeps
#else
    dt_set_keys("MENU", DT_KEY_DOWN, ref ? "CLEAR" : "BAND", DT_KEY_UP);
#endif
    M.keys[4] = M.uncal ? "CAL" : "SAVE";
#ifdef DT_LITEVNA
    if (dt_avg_on()) M.avg_n = (uint8_t)DT_AVG_N;
    if (dt_hold) { M.keys[2] = "TO SD"; M.exp_msg = U.exp_msg ? U.exp_msg : dt_sweep_partial ? "Holding..." : "Held. TO SD saves this sweep."; M.note_kind = U.exp_msg ? 1 + U.exp_bad : 0; }   // while it is frozen, the BAND / CLEAR key writes it out (a band change would end the hold anyway)
#endif
    if (ref) {
      static char title[18], lbl[24];          // "COMPARE #65535"
      strcpy(title, dt_tr("COMPARE #")); dt_fmt_uint(title + strlen(title), ref->seq);
      M.title = title;
      strcpy(lbl, "was "); dt_saved_text(lbl + 4, ref);
      M.ref_curve = ref->curve; M.ref_n = ref->curve_n; M.ref_f0 = ref->f0; M.ref_f1 = ref->f1; M.ref_label = lbl;
#ifdef DT_LITEVNA
      M.ref_best = ref->swr100 / 100.0f; M.ref_f_dip = ref->f_dip;
#endif
    }
    M.f0 = frequency0; M.f1 = frequency1;
    M.target = dt_target_freq ? dt_target_freq : get_sweep_frequency(ST_CENTER);
    M.mode = dt_band >= 0 ? dt_mode_name(dt_mode) : NULL;
#ifdef DT_LITEVNA
    if (dt_band >= 0 && dt_band < DT_BAND_COUNT && dt_mode == DT_MODE_BAND && dt_tgt_typed(dt_band)) M.mode = "YOUR TARGET";   // not the band's middle: RESET on the TARGET keypad goes back
#endif
#ifdef DT_BAND_RC_FIRST
    if (dt_is_fpv58(dt_band)) {                     // the mode snaps to nothing here: the row picks a video channel
      const char *ch = dt_fpv_nearest(dt_target_freq);
      M.mode_label = DT_SMALL ? "CHANNEL" : "CHANNEL (TAP OR PUSH)"; M.mode = ch ? ch : "pick one";
    }
#endif
    if (dt_band >= 0) { M.band_lo = dt_band_lo(dt_band); M.band_hi = dt_band_hi(dt_band); }
    if (U.have) {
#ifdef DT_LITEVNA
      M.cal_over = dt_cal_impossible() && M.cal != 2;
#endif
      M.flags = U.res.flags; M.swr = U.res.swr; M.r = U.res.r; M.x = U.res.x;
      M.f_dip = U.res.f_dip; M.bw = U.res.bw_hi - U.res.bw_lo;
      dt_at_freq(M.target, &M.t_swr, &M.t_r, &M.t_x);
#ifdef DT_LITEVNA
      if (ref) {                                   // which of the two is better where you will operate
        M.ref_t_swr = dt_saved_swr_at(ref, M.target);
        if (M.ref_t_swr > 0 && (U.res.flags & DTM_VALID) && !(U.res.flags & DTM_OPEN))
          M.ref_cmp = M.t_swr < M.ref_t_swr - 0.05f ? 1 : M.t_swr > M.ref_t_swr + 0.05f ? -1 : 0;
        else M.ref_t_swr = 0;
      }
#endif
      // Stars rate the SWR at the target: that's where you'll operate
      if ((U.res.flags & DTM_VALID) && !(U.res.flags & DTM_OPEN) && !M.uncal && M.cal != 2) M.stars = dt_stars(M.t_swr);   // no stars for rough readings (none or a starter)
      if (M.band_hi > M.band_lo) { M.swr_edge_lo = dt_swr_at_freq(M.band_lo); M.swr_edge_hi = dt_swr_at_freq(M.band_hi); }
      int n = sweep_points < DT_CURVE_MAX ? sweep_points : DT_CURVE_MAX;
      for (int i = 0; i < n; i++) M.curve[i] = dt_swr_point(i * (sweep_points - 1) / (n - 1));
      M.curve_n = n;
    }
    break;
  }
#ifndef DT_LITEVNA
  case V_MULTI: {
    int first = dt_groups[U.multi_group].first;
    M.screen = DT_SCR_LIST; M.title = "MULTI-BAND SCAN";
    for (int i = 0; i < U.multi_n; i++) {
      M.items[i].label = dt_bands[first + i].name;
      char *t = dt_multi_txt[i];
      switch (U.multi_state[i]) {
        case 1: {
          if (!(U.multi_swr[i] < 5.0f)) {                  // no usable dip in this band
            M.items[i].value = DT_LITEVNA_POOR; M.items[i].value_warn = 1;
            break;
          }
          char *p = dt_fmt_fixed(t, U.multi_swr[i], 2);
          *p++ = ' '; *p++ = '\x80'; *p++ = ' ';
#ifdef DT_LITEVNA
          dt_fmt_fx(p, U.multi_f[i], 0, 4);
#else
          dt_fmt_fixed(p, U.multi_f[i] / 1e6f, U.multi_f[i] >= 100000000 ? 2 : 3);
#endif
          M.items[i].value = t;
#ifdef DT_LITEVNA
          M.items[i].value_good = U.multi_swr[i] <= DT_SWR_GOOD;
          M.items[i].value_warn = U.multi_swr[i] > DT_SWR_FAIR ? 9 : U.multi_swr[i] > DT_SWR_GOOD ? 1 : 0;
#else
          M.items[i].value_good = U.multi_swr[i] <= 1.5f;
          M.items[i].value_warn = U.multi_swr[i] > 2.0f;
#endif
          M.items[i].stars = dt_stars(U.multi_swr[i]);
          break;
        }
        case 2: M.items[i].value = "NO CAL"; M.items[i].value_warn = 1; break;
        case 3: M.items[i].value = "scanning..."; break;
#ifdef DT_DEEPVNA
        case 4: M.items[i].value = "RF ERROR"; M.items[i].value_warn = 1; break;
#endif
        default: M.items[i].value = "-"; break;
      }
    }
    M.n_items = U.multi_n;
    M.note = U.multi_busy ? DT_SCANNING_NOTE :
#ifdef DT_SCAN_GROUPS
             "Best SWR and its frequency in MHz. Select a band to tune it. GROUP lists the groups of bands.";
#else
             "Best SWR and its frequency in MHz. Select a band to tune it. GROUP picks HF, VHF/UHF, LoRa or other.";
#endif
    dt_set_keys("MENU", "GROUP", "SCAN", "OPEN");
    break;
  }
#endif
#ifdef DT_BAND_RC_FIRST
  case V_CHAN:
    M.screen = DT_SCR_CHANNELS; M.title = "FPV CHANNELS";
    M.ch_mhz = dt_fpv_ch;
    M.ch_sel = U.sel;
    { int t = dt_fpv_nearest_idx(dt_target_freq);
      M.ch_target = t >= 0 ? (uint8_t)t : 255; }
    for (int i = 0; i < 40; i++) {                   // the SWR the last sweep shows at each channel
      freq_t f = (freq_t)dt_fpv_ch[i / 8][i % 8] * 1000000;
      M.ch_swr[i / 8][i % 8] = 0;
      if (dt_cal_ok() && f >= frequency0 && f <= frequency1) {
        float s, r, x;
        dt_at_freq(f, &s, &r, &x);
        M.ch_swr[i / 8][i % 8] = s > 0 ? s : 0;
      }
    }
    M.cal = dt_cal_state();
    M.band = dt_band >= 0 ? dt_bands[dt_band].name : NULL;
    dt_set_keys("BACK", "UP", "DOWN", "SELECT");
    break;
#endif
  case V_GROUPS:
#ifdef DT_SCAN_GROUPS
    M.screen = DT_SCR_LIST; M.title = U.scan_pick ? "SCAN WHICH GROUP" : "BANDS";
#else
    M.screen = DT_SCR_LIST; M.title = "BANDS";
#endif
    for (int i = 0; i < DT_GROUPS; i++) { M.items[i].label = dt_groups[i].name; M.items[i].value = dt_groups[i].span; }
    M.n_items = DT_GROUPS;
    M.note = "Pick a group, then a band. Bands without a calibration go straight to the calibration steps.";
#ifdef DT_SCAN_GROUPS
    if (U.scan_pick) {
      M.note = "Pick a group: every band in it is swept, one at a time, and the best SWR of each is listed.";
      dt_set_keys("BACK", "UP", "DOWN", "SCAN");
      break;
    }
#endif
#ifdef DT_CUSTOM_RANGE
    { static char span[28];                        // "1234.567-1234.567 MHz"
      M.items[DT_GROUPS].label = "Custom range";
      if (dt_custom_hi) {
#ifdef DT_LITEVNA
        bool g1 = dt_custom_lo >= 2000000000UL, g2 = dt_custom_hi >= 2000000000UL;
        char *t = dt_fmt_fx(span, dt_custom_lo, g1 != g2 ? 1 : 2, 3); *t++ = '\x83'; dt_fmt_fx(t, dt_custom_hi, 1, 3);
#else
        char *t = dt_fmt_mhz3(span, dt_custom_lo); *t++ = '\x83'; strcpy(dt_fmt_mhz3(t, dt_custom_hi), " MHz");
#endif
        M.items[DT_GROUPS].value = span;
      } else M.items[DT_GROUPS].value = "type your own";
      M.n_items = DT_GROUPS + 1;
      M.note = "Pick a group, then a band, or type a range of your own. Bands without a calibration go straight to the calibration steps."; }
#endif
#ifdef DT_BAND_PICK
    if (U.band_pick) { M.n_items = DT_GROUPS; M.note = "Pick a group, then the band for this screen."; }
#endif
#ifdef DT_LITEVNA
    if (dt_pf_nfav()) {                            // the Favourites first: nothing changes for anyone who has none
      static char fav[14];
      char *t = dt_fmt_uint(fav, (uint32_t)dt_pf_nfav()); strcpy(t, dt_pf_nfav() == 1 ? dt_tr(" band") : dt_tr(" bands"));
      for (int i = M.n_items; i > 0; i--) M.items[i] = M.items[i - 1];       // the Favourites first: the quickest way to your own bands
      M.items[0].label = "Favourites"; M.items[0].value = fav; M.items[0].value_good = M.items[0].value_warn = 0; M.items[0].stars = 0; M.n_items++;
    }
#endif
    dt_set_keys(dt_band >= 0 ? "BACK" : "MENU", "UP", "DOWN", "SELECT");
    break;
  case V_BANDS: {
#ifdef DT_LITEVNA
    bool fg = U.group == DT_FAVG;
    M.screen = DT_SCR_LIST; M.title = fg ? "FAVOURITES" : dt_groups[U.group].name;
    int n = fg ? dt_pf_nfav() : dt_gcount(U.group);
    for (int i = 0; i < n && i < DT_LIST_MAX; i++) {
      int b = fg ? dt_pf.fav[i] : dt_gband(U.group, i);
      int slot = dt_band_cal_slot(b);
      M.items[i].label = dt_bands[b].name;
      M.items[i].value = slot >= 0 ? dt_cal_label(slot, b) : "NO CAL";
      M.items[i].value_warn = slot < 0;
      if (dt_fav_has(b)) {                           // a favourite says so, in the good colour
        static char fv[DT_LIST_MAX][28];
        char *t = fv[i]; strcpy(t, "FAV \x80 "); strcat(t, M.items[i].value); M.items[i].value = t; M.items[i].value_good = 1;
      }
    }
    M.n_items = n;
    { int cur = fg ? dt_pf.fav[U.sel < n ? U.sel : 0] : dt_gband(U.group, U.sel);
      if (U.exp_msg) { M.note_kind = 1 + U.exp_bad; }
      M.note = U.exp_msg ? U.exp_msg : fg ? "The bands you keep close. UNFAV takes off the one marked." : "FAV keeps a band in your Favourites: its own group, last in the BANDS list.";
      if (!fg && !n) cur = -1;
      dt_set_keys("BACK", n && dt_fav_has(cur) ? "UNFAV" : "FAV", "DOWN", "SELECT"); }
    break;
#else
    M.screen = DT_SCR_LIST; M.title = dt_groups[U.group].name;
    int first = dt_groups[U.group].first, n = dt_groups[U.group].count;
    for (int i = 0; i < n && i < DT_LIST_MAX; i++) {
      int slot = dt_band_cal_slot(first + i);
      M.items[i].label = dt_bands[first + i].name;
      M.items[i].value = slot >= 0 ? dt_cal_label(slot, first + i) : "NO CAL";
      M.items[i].value_warn = slot < 0;
    }
    M.n_items = n;
    dt_set_keys("BACK", "UP", "DOWN", "SELECT");
    break;
#endif
  }
  case V_CAL_SETUP:
    M.screen = DT_SCR_LIST; M.title = "CALIBRATE"; M.cal = dt_cal_state();
    for (int i = 0; i < DT_CAL_PRESETS; i++) M.items[i].value = dt_cal_ranges[i].span;
    M.items[0].label = "HF all bands"; M.items[1].label = "VHF / UHF"; M.items[2].label = "LoRa / 33cm";
#ifdef DT_V2
#ifdef DT_F1
    M.items[3].label = "1 to 1.3 GHz";
#else
#ifdef DT_DEEPVNA
    M.items[3].label = "1 to 1.5 GHz";
#else
    M.items[3].label = "1 to 3 GHz";
#ifdef DT_FREQ64
    M.items[4].label = "3 to 6.3 GHz";
#endif
#endif
#endif
#endif
    M.n_items = DT_CAL_PRESETS;
    if (dt_band >= 0) { M.items[DT_CAL_PRESETS].label = "This band only"; M.items[DT_CAL_PRESETS].value = dt_bands[dt_band].name; M.n_items = DT_CAL_PRESETS + 1; }
#ifdef DT_LITEVNA
    M.note = "Tap a range, or roll the jog to it and press START. You need the OPEN, SHORT and LOAD from the kit. About a minute.";
#else
    M.note = "You need the OPEN, SHORT and LOAD from the kit. Takes about a minute, and every band in the range is then ready to measure.";
#endif
#ifdef DT_CAL_EVERYTHING
    M.items[DT_CAL_WIDE].label = "Everything";
    if (U.sel == DT_CAL_WIDE)
      M.note = "One rough calibration from 1.5 to 1000 MHz. DipStick uses it only where none of the others reaches, so custom ranges open without calibrating.";
    // What is already done: a range calibrated on this unit shows in green, and the note says so
    // for the highlighted one. This band only: when the band has a calibration of its own.
    for (int i = 0; i < M.n_items; i++) {
      if (U.cal_armed && i == U.sel) continue;       // this row is asking to replace something: "press again"
      if (dt_cal_row_slot(i) < 0) continue;
      M.items[i].value_good = 1;
      if (U.sel == i)
        M.note = i == DT_CAL_WIDE ? "Calibrated on this unit. DipStick uses it only where none of the others reaches."
                                  : "Calibrated on this unit. Do it again after you change cables or adapters.";
    }
#endif
#ifdef DT_LITEVNA
    if (U.sel < DT_CAL_WIDE) {                     // the way to pick, and which bands the marked range holds (from the band table)
      static char cn[200];
      char *p = dt_cat(cn, "Tap a range, or roll the jog to it and press START. It covers: ");
      int first = 1, more = 0;
      for (int b = 0; b < DT_BAND_COUNT; b++) {
        if (DT_BAND_HIDDEN(b) || dt_band_lo(b) < dt_cal_ranges[U.sel].lo || dt_band_hi(b) > dt_cal_ranges[U.sel].hi) continue;
        if ((size_t)(p - cn) + strlen(dt_bands[b].name) + 34 > sizeof cn) { more = 1; break; }
        if (!first) p = dt_cat(p, ", ");
        p = dt_cat(p, dt_bands[b].name); first = 0;
      }
      if (more) p = dt_cat(p, ", ...");
      p = dt_cat(p, ".");
#ifdef DT_CAL_EVERYTHING
      if (dt_cal_row_slot(U.sel) >= 0) dt_cat(p, " Calibrated on this unit.");
#endif
      M.note = cn;
    }
#endif
    if (U.cal_armed) {                             // dt_cal_start(): another band uses the calibration it would replace
      M.items[U.sel].value = "press again"; M.items[U.sel].value_warn = 1;
      M.note = dt_cal_warn;
    }
    dt_set_keys("MENU", "UP", "DOWN", "START");
#if defined(DT_LITEVNA) && defined(DT_CAL_SETS)
    { int sr = DT_CAL_SAVED_ROW;
      M.items[sr].label = "Saved calibrations"; M.items[sr].value = "SD card"; M.n_items = (uint8_t)(sr + 1);
      if (U.sel == sr) { M.note = "Calibrations you saved on the SD card: load one, or save the ones in the unit. BACK returns here."; dt_set_keys("MENU", "UP", "DOWN", "OPEN"); }
    }
#endif
#ifdef DT_CAL_EVERYTHING
    if (!U.cal_armed && U.sel < DT_CAL_PRESETS + (dt_band >= 0) && dt_cal_row_slot(U.sel) >= 0) {   // a calibration to remove: CLEAR, twice
      M.keys[3] = "CLEAR"; M.keys[4] = "START";
      if (U.clr_armed) {
        M.items[U.sel].value = "press again"; M.items[U.sel].value_warn = 1; M.items[U.sel].value_good = 0;
        M.note = "CLEAR again removes this calibration. What used it then uses the next one that covers it.";
      }
    }
#endif
    break;
  case V_CAL_STEP:
    M.screen = DT_SCR_CAL_STEP; M.cal_name = dt_cal_name;
    M.cal_step = U.cal_step; M.cal_done_mask = U.cal_done; M.cal_warn = U.cal_warn; M.cal_busy = U.cal_busy;
#ifdef DT_LITEVNA
    M.cal_bad = U.cal_bad;
#endif
    M.key_wide_last = 1;
#ifdef DT_S21
    if (U.cal_step == 3) {                         // the THRU step: PORT 1 joined to PORT 2
      M.cal_thru = 1;
      // After the three steps it can be skipped. Opened from a PORT 2 screen there is nothing to
      // skip: the way out is one step back, and says so
      dt_set_keys(U.thru_ret ? "BACK" : "SKIP", U.cal_busy ? "MEASURING" : U.cal_warn ? "MEASURE AGAIN" : "MEASURE", NULL, NULL);
      break;
    }
#endif
    if (U.cal_busy)      dt_set_keys("BACK", "MEASURING", NULL, NULL);
#ifdef DT_DEEPVNA
    else if (U.cal_warn == 6) dt_set_keys("BACK", "MEASURE AGAIN", NULL, NULL);
    else if (U.cal_warn == 7) dt_set_keys("BACK", "REDO OPEN", NULL, NULL);
#endif
#ifdef DT_LITEVNA
    else if (U.cal_warn == 5 || U.cal_warn == 8) dt_set_keys("BACK", dt_redo_key(), NULL, NULL);
    else if (U.cal_warn == 4) dt_set_keys("BACK", "IGNORE", dt_redo_key(), NULL);
#else
    else if (U.cal_warn == 5) dt_set_keys("BACK", "REDO OPEN", NULL, NULL);
    else if (U.cal_warn == 4) dt_set_keys("BACK", "IGNORE", "REDO OPEN", NULL);
#endif
    else if (U.cal_warn) dt_set_keys("BACK", "IGNORE", "MEASURE AGAIN", NULL);
    else                 dt_set_keys("BACK", "MEASURE", NULL, NULL);
    break;
  case V_CAL_DONE: {
    M.screen = DT_SCR_CAL_DONE; M.title = "CALIBRATE"; M.cal = 1; M.cal_save_bad = U.cal_save_bad;
#ifdef DT_S21
    M.cal_thru = (cal_status & CALSTAT_ET) != 0;
#endif
#ifdef DT_DEEPVNA
    if (U.cal_save_bad) M.cal = dt_cal_state();
    else if (journal_pending >= 0) M.cal_save_bad = 2; // durable journal, primary not restored
#endif
    M.cal_name = dt_cal_name; M.cal_lo = cal_frequency0; M.cal_hi = cal_frequency1; M.cal_points = cal_sweep_points;
    int first = -1, last = -1;
    for (int b = 0; b < DT_BAND_COUNT && M.cal_band_n < 12; b++)
      if (!DT_BAND_HIDDEN(b) && dt_band_lo(b) >= cal_frequency0 && dt_band_hi(b) <= cal_frequency1) {
        M.cal_band_list[M.cal_band_n++] = dt_bands[b].name;
        if (first < 0) first = b;
        last = b;
      }
#ifdef DT_CUSTOM_RANGE
    if (dt_custom_hi && dt_custom_lo >= cal_frequency0 && dt_custom_hi <= cal_frequency1) {   // the typed range is ready too
      if (M.cal_band_n < 12) M.cal_band_list[M.cal_band_n++] = dt_bands[DT_BAND_CUSTOM].name;
      if (first < 0) first = last = DT_BAND_CUSTOM;
    }
#endif
    static char span[24];
    if (first >= 0) {
      char *p = span;
      for (const char *s = dt_bands[first].name; *s; ) *p++ = *s++;
      if (last != first) { *p++ = ' '; *p++ = '\x83'; *p++ = ' '; for (const char *s = dt_bands[last].name; *s; ) *p++ = *s++; }
      *p = 0;
      M.cal_bands = span;
    } else M.cal_bands = "-";
#ifdef DT_CAL_EVERYTHING
    if (U.cal_range == DT_CAL_WIDE) { M.cal_rough = 1; M.cal_band_n = 0; M.cal_bands = "any, roughly"; }
#endif
    M.key_wide_last = 1;
#ifdef DT_LITEVNA
    dt_set_keys(U.cal_ret ? "BACK" : "MENU", "REDO", "ANTENNA CHECK", NULL);
#else
    dt_set_keys("MENU", "REDO", "ANTENNA CHECK", NULL);
#endif
    break;
  }
  case V_SETTINGS: {
#ifdef DT_LITEVNA
    if (!U.set_g) {
      static const char *const gn[4] = {"Display and controls", "Measuring", "SD card", "Device"};
      static const char *const gi[4] = {"Theme, brightness, screen, jog direction, touch calibration.", "Reference impedance, country, averaging, port extension.", "Calibration sets and a backup of the whole unit on the SD card.", "Firmware update and About."};
      static char cnt[5][12];
      M.screen = DT_SCR_LIST; M.title = "SETTINGS";
      for (int g = 0; g < 4; g++) {
        M.items[g].label = gn[g];
        char *t = dt_fmt_uint(cnt[g], (uint32_t)(dt_set_lo[g + 1] - dt_set_lo[g])); strcpy(t, dt_set_lo[g + 1] - dt_set_lo[g] == 1 ? dt_tr(" setting") : dt_tr(" settings"));
        M.items[g].value = cnt[g];
      }
      M.items[4].label = "Saved Results";
      { int n = dt_saved_count(); if (n) { char *t = dt_fmt_uint(cnt[4], (uint32_t)n); strcpy(t, dt_tr(" saved")); M.items[4].value = cnt[4]; } else M.items[4].value = "none"; }
      M.n_items = 5;
      M.note = U.sel < 4 ? gi[U.sel] : U.sel == 4 ? "Results you saved in Antenna Check, with a name if you like. Lay one over a live sweep to see what changed." : gi[0]; M.note_tight = 1;
      dt_set_keys("MENU", "UP", "DOWN", "OPEN");
      break;
    }
#endif
    static char bright[8];
    char *p = dt_fmt_uint(bright, config._brightness); p[0] = '%'; p[1] = 0;
    M.screen = DT_SCR_LIST; M.title = "SETTINGS";
    M.items[S_THEME].label = "Theme";               M.items[S_THEME].value = dt_themes[M.theme].name;
    M.items[S_BRIGHT].label = "Brightness";         M.items[S_BRIGHT].value = bright;
#if defined(DT_V2) && !defined(DT_DEEPVNA) && DT_SMALL
    // The 2.8" V2_2's panel is not turned: the default rotation is upright
    M.items[S_SCREEN].label = "Screen";             M.items[S_SCREEN].value = (DT_CFG_FLAGS & DT_FLAG_ROT_ALT) ? "Flipped" : "Normal";
#elif defined(DT_V2) && !defined(DT_DEEPVNA)
    // The SAA-2N's panel sits the other way round from the H4's: its upright
    // view is the alternative rotation, which the V2 host sets as its default
    M.items[S_SCREEN].label = "Screen";             M.items[S_SCREEN].value = (DT_CFG_FLAGS & DT_FLAG_ROT_ALT) ? "Normal" : "Flipped";
#else
    M.items[S_SCREEN].label = "Screen";             M.items[S_SCREEN].value = (DT_CFG_FLAGS & DT_FLAG_ROT_ALT) ? "Flipped" : "Ports on top";
#endif
    M.items[S_JOG].label = "Jog direction";         M.items[S_JOG].value = (DT_CFG_FLAGS & DT_FLAG_JOG_REV) ? "Reversed" : "Normal";
#ifdef DT_LITEVNA
    M.items[S_LANG].label = "Language";             M.items[S_LANG].value = DT_LANG_ON ? "Deutsch" : "English";
#endif
#if defined(DT_FV2) || defined(DT_LITEVNA)      // three crosses, the screen stays upright (the H4 turns to landscape for it)
    M.items[S_TOUCH].label = "Touch calibration";   M.items[S_TOUCH].value = "3 crosses";
#else
    M.items[S_TOUCH].label = "Touch calibration";   M.items[S_TOUCH].value = "landscape";
#endif
#ifdef DT_CAL_SETS
    M.items[S_SETS].label = "Saved calibrations";       M.items[S_SETS].value = "save, load";
    { static const char *const avn[4] = {"off", "2 sweeps", "4 sweeps", "8 sweeps"};
      M.items[S_AVG].label = "Averaging";             M.items[S_AVG].value = avn[DT_AVG_N == 8 ? 3 : DT_AVG_N == 4 ? 2 : DT_AVG_N == 2 ? 1 : 0]; }
#else
    M.items[S_BACKUP].label = "Back up to SD";       M.items[S_BACKUP].value = U.sel == S_BACKUP && U.sd_msg ? U.sd_msg : "calibrations";
    M.items[S_RESTORE].label = "Restore from SD";    M.items[S_RESTORE].value = U.sd_armed ? "press again" :
                                                     U.sel == S_RESTORE && U.sd_msg ? U.sd_msg : "replaces slots";
    M.items[S_RESTORE].value_warn = U.sd_armed;
#endif
    M.items[S_REF].label = "Reference";             M.items[S_REF].value = (DT_CFG_FLAGS & DT_FLAG_Z75) ? "75 " OHM : "50 " OHM;
#ifdef DT_LITEVNA
    M.items[S_ITU].label = "Country / region";      M.items[S_ITU].value = dt_ctry[dt_country()].name;
#else
    M.items[S_ITU].label = "ITU region";            M.items[S_ITU].value = dt_itu_name(dt_itu);
#endif
    { static const char *const gen[3] = {"Si5351", "MS5351", "SWC5351"};
      M.items[S_GEN].label = "Generator chip";      M.items[S_GEN].value = gen[config._band_mode < 3 ? config._band_mode : 0]; }
#ifdef DT_PORT_EXT
    { static char ext[28];
      M.items[S_EXT].label = "Port extension";      M.items[S_EXT].value = dt_ext_text(ext, dt_ext_get());
      M.items[S_EXT].value_warn = dt_ext_get() != 0; }
#endif
    M.items[S_DFU].label = "Firmware update";       M.items[S_DFU].value = U.dfu_armed ? "press again" : "DFU mode";
    M.items[S_DFU].value_warn = U.dfu_armed;
    M.items[S_ABOUT].label = "About";
#ifdef DT_LITEVNA
    { int lo = dt_set_lo[U.set_g - 1], n = dt_set_len();           // only this group's rows, from the top, and tall
      memmove(&M.items[0], &M.items[lo], (size_t)n * sizeof M.items[0]);
      M.n_items = n; M.sel = (uint8_t)(U.sel - lo); }
    M.note_tight = 1; M.note_rows = DT_SETTINGS_NOTE_ROWS;   // the same rows whatever is marked: they do not jump under the finger when the note appears
#else
    M.n_items = S_COUNT;
#endif
    M.note =
#ifdef DT_CAL_SETS
             U.sel == S_AVG
           ? "Smooths the live reading by averaging the last sweeps. Steadier, but slower to follow when you move the antenna. Not used while calibrating."
           : U.sel == S_SETS
           ? "Calibration sets on the SD card, and EVERYTHING: a backup of the whole unit. Loading replaces what is in the unit."
#else
             U.sel == S_BACKUP || U.sel == S_RESTORE
           ? "Calibrations go to the card's DIPSTICK folder, one file per slot. Restore puts them back."
#endif
#ifdef DT_PORT_EXT
           : U.sel == S_EXT ? "For a cable between the calibration plane and the antenna: SWR, Smith chart and R + jX are then shown at the cable's far end. Takes out its delay, not its loss."
#endif
           : U.sel == S_GEN ? "Must match the H4's oscillator chip (most new ones are MS5351). Wrong = bad readings above 300 MHz."
           : U.sel == S_DFU ? "Press twice: the screen goes dark, ready for a new firmware over USB. Switch off and on to cancel."
           : U.sel == S_REF ? "75 " OHM " for TV coax and 75 " OHM " antennas. Calibrate with the usual 50 " OHM " LOAD."
#ifdef DT_LITEVNA
           : U.sel == S_ITU ? dt_ctry[dt_country()].info
#else
           : U.sel == S_ITU ? "IARU Region 1 Europe/Africa, 2 Americas, 3 Asia-Pacific. Sets Antenna Check MODE targets and band edges."
#endif
           : U.sel == S_TOUCH ? "Use the stylus or a fingernail, not a fingertip. A fingertip gives a rough calibration, and taps then land a little off."
#if defined(DT_DEEPVNA)
           : U.sel == S_SCREEN ? "Pick Flipped if the picture is upside down with the ports on top. Touch and the knob follow."
           : "CHANGE steps through each setting. Jog direction: if turning the knob moves the wrong way.";
#elif defined(DT_FV2)
           : "CHANGE steps through each setting. Jog direction swaps what the left and right keys do.";
#elif defined(DT_V2)
           : "CHANGE steps through each setting. Screen: change it if the picture is upside down.";
#else
           : "CHANGE steps through each setting. Screen: pick Flipped if the picture is upside down with the ports on top.";
#endif
    dt_set_keys("MENU", "UP", "DOWN", "CHANGE");
    break;
  }
#ifdef DT_CAL_SETS
  case V_SETS: {
    static const char *const names[6] = {"DIRECT", "KIT CABLES", "CABLE A", "CABLE B", "Old backup", "EVERYTHING"};
    static char old[16];
    M.screen = DT_SCR_LIST; M.title = "SAVED CALIBRATIONS";
    for (int i = 0; i < 6; i++) {
      uint8_t st = U.set_state[i];
      M.items[i].label = names[i];
      M.items[i].value_good = 0; M.items[i].value_warn = 0;
      if (!U.set_card)  { M.items[i].value = "no card"; M.items[i].value_warn = 9; }
      else if (i < 4)   { M.items[i].value = st == 2 ? "in the unit" : st ? "saved" : "empty"; M.items[i].value_good = st == 2; }
      else if (i == 5)  M.items[i].value = st ? "backup file" : "none";
      else              { if (st) { char *p = dt_fmt_uint(old, st); strcpy(p, dt_tr(" slots")); M.items[i].value = old; }
                          else M.items[i].value = "none"; }
    }
    if (U.set_msg && U.sel < 6) { M.items[U.sel].value = U.set_msg; M.items[U.sel].value_warn = (!strcmp(U.set_msg, "no card") || !strcmp(U.set_msg, "no cal in unit") || !strcmp(U.set_msg, "no good cal") || !strcmp(U.set_msg, "write failed") || !strcmp(U.set_msg, "file not good")) ? 9 : 0; }
    if (U.set_arm && U.sel < 6) { M.items[U.sel].value = "press again"; M.items[U.sel].value_warn = 1; }
    M.n_items = 6;
    M.note = U.sel == 5 ? (U.set_arm == 1 ? "SAVE again replaces the backup file."
           : U.set_arm == 2 ? "The file is good. LOAD again puts everything in it back: settings, results, favourites and calibrations. A slot that is empty in the file is emptied here."
           : "Settings, saved results, favourites, targets, country and every calibration in one file on the card.")
           : U.set_arm == 1 ? "SAVE again replaces this set with the calibrations in the unit."
           : U.set_arm == 2 ? "LOAD again replaces the calibrations in the unit with this set. Save them first if you still need them."
           : U.sel == 4 ? "Your earlier backup (DIPSTICK folder). LOAD puts it back. SAVE never touches it."
           : "SAVE puts the unit's calibrations in the picked set. LOAD brings a set back. \"in the unit\" marks the set the unit has now.";
    dt_set_keys("BACK", "SAVE", U.set_arm == 2 ? "CONFIRM" : "LOAD", NULL);
    if (U.set_arm == 1) M.keys[1] = "CONFIRM";
    break;
  }
#endif
  case V_ABOUT:
    M.screen = DT_SCR_ABOUT; M.title = "ABOUT";
    M.stamp = U.about_taps >= 5;                     // easter egg: tap the About screen 5 times
#if defined(DT_FV2)
    M.version = dt_fv2_about[0] ? dt_fv2_about : DT_VERSION " \x80 " DT_FV2_NAME DT_FV2_VERSION;
#elif defined(DT_LITEVNA)
    M.version = DT_VERSION " \x80 LiteVNA 64 port " DT_LITEVNA_VERSION;
#ifdef DT_BUILD_DAY
    M.build = DT_BUILD_DAY " " DT_BUILD_HM;            // the time compile.sh ran, in UTC
#endif
#elif defined(DT_V2)
#if DT_SMALL
    M.version = DT_VERSION " \x80 V2_2 2.8\" port";
#else
    M.version = DT_VERSION " \x80 V2_2 / SAA-2N port";
#endif
#else
    M.version = DT_VERSION " \x80 NanoVNA-D 1.2.52";
#ifdef DT_BUILD_DAY
    M.build = DT_BUILD_DAY " " DT_BUILD_HM;            // the Makefile's build number as a time, in UTC
#endif
#endif
    dt_set_keys("BACK", NULL, NULL, NULL);
    break;
  case V_TUNE:
    M.screen = DT_SCR_TUNE; M.title = "TUNE";
    M.cal = dt_slot_state(U.tune_cal);             // STARTER when the slot in use is one
    M.uncal = U.tune_cal < 0;
    // The band that was chosen, while the frequency is still in it; else the first band that holds it.
    // (Bands overlap: 5.8G WLAN sits in 6cm, 868 and 915 in the LoRa and RC bands.) The LiteVNA 64 for
    // now (#381); the other models take it with their next versions.
#ifdef DT_LITEVNA
    if (dt_band >= 0 && U.tune_f >= dt_band_lo(dt_band) && U.tune_f <= dt_band_hi(dt_band)) M.band = dt_bands[dt_band].name;
    else
#endif
      for (int b = 0; b < DT_BAND_COUNT; b++)
        if (!DT_BAND_HIDDEN(b) && U.tune_f >= dt_band_lo(b) && U.tune_f <= dt_band_hi(b)) { M.band = dt_bands[b].name; break; }
    M.tune_f = U.tune_f; M.tune_step = dt_tune_steps[U.tune_step];
    if (U.tune_have) {
      M.flags = DTM_VALID | (U.tune_swr > 50.0f || U.tune_swr != U.tune_swr ? DTM_OPEN : 0);
      M.swr = U.tune_swr; M.r = U.tune_r; M.x = U.tune_x;
      M.tune_best = U.tune_best;
      if (!(M.flags & DTM_OPEN) && !M.uncal && M.cal != 2) M.stars = dt_stars(U.tune_swr);
#ifdef DT_LITEVNA
      { static char mt[96];                        // from 1.3 up, and only for a reading that can be trusted
        if (!M.uncal && M.cal != 2 && !(M.flags & DTM_OPEN) && U.tune_swr >= 1.3f &&
            dt_match_text(mt, (float)U.tune_f, U.tune_r, U.tune_x, (DT_CFG_FLAGS & DT_FLAG_Z75) ? 75.0f : 50.0f)) M.note = mt; }
#endif
    }
    dt_set_keys("MENU", "STEP", "\x81", "+");
    M.keys[4] = "FREQ";
    break;
  case V_CHART: {
    static const char *const titles[DT_CHART_COUNT] = {"SWR CHART", "SMITH CHART", "R + jX CHART"};
#ifdef DT_S21
    M.screen = DT_SCR_CHART; M.title = U.chart < DT_CHART_COUNT ? titles[U.chart] : U.chart == DT_CHART_FAULT ? "FIND CABLE FAULT" : "LOSS / GAIN";
#else
    M.screen = DT_SCR_CHART; M.title = titles[U.chart];
#endif
    M.chart = U.chart;
    M.band = dt_band >= 0 ? dt_bands[dt_band].name : NULL;
    M.cal = dt_cal_state();
    M.f0 = frequency0; M.f1 = frequency1;
    if (dt_band >= 0) { M.band_lo = dt_band_lo(dt_band); M.band_hi = dt_band_hi(dt_band); }
#ifdef DT_LITEVNA
    if (U.chart == DT_CHART_FAULT) {               // echoes against distance
      M.title = "FIND CABLE FAULT"; M.band = NULL; M.band_lo = M.band_hi = 0;
      M.flt_nocal = U.fault_nocal; M.flt_feet = !(DT_CFG_FLAGS & DT_FLAG_METRES); M.flt_zoom = U.fault_zoom;
      dt_set_keys("BACK", dt_hold ? "RESUME" : "HOLD", U.fault_zoom ? "FULL" : "ZOOM", U.fault_nocal ? "CAL" : NULL);
      if (U.fault_nocal) { M.cal = -1; break; }
      if (U.have && sweep_points >= 8) {
        float vf = dt_fault_vf(), step = (float)(frequency1 - frequency0) / (float)(sweep_points - 1);
        float unamb = vf * DT_C_MPS / (2.0f * step);       // beyond this the readings repeat
        float full = unamb < 150.0f ? unamb : 150.0f;
        M.flt_dmax = U.fault_zoom ? full / 4 : full;
        M.flt_res = vf * DT_C_MPS / (2.0f * (float)(frequency1 - frequency0)) * 2.0f;   // x2: the window widens each echo
        int n = DT_CHART_MAX;
        uint32_t fkey = dt_fault_key(vf, U.fault_zoom);
        bool fhit = dt_fc.have && dt_fc.key == fkey;
        if (fhit || dt_fault_calc(M.ca, n, 0.0f, M.flt_dmax, vf)) {
          M.chart_n = n;
          if (U.mk >= n) U.mk = n - 1;
          M.mk = U.mk;
          float cd[3], cl[3]; int nc = 0, near = 0;
          if (fhit) {                                    // the same readings as last time: the same answer
            memcpy(M.ca, dt_fc.ca, sizeof M.ca[0] * (size_t)n);
            M.flt_d1 = dt_fc.d1; M.flt_db1 = dt_fc.db1; M.flt_d2 = dt_fc.d2; M.flt_db2 = dt_fc.db2; M.flt_peaks = dt_fc.peaks;
            nc = dt_fc.nc; cd[0] = dt_fc.cd0;
          } else {
          // The echoes: local peaks beyond the first 2 x resolution (what is nearer is one blob with the connector).
          // A strong response in that blob is looked at again on a fine scale: right at the port (open or short there,
          // or a cable shorter than the resolution) or a short cable at a distance the coarse bins would skip
          int k = (int)(M.flt_res / (M.flt_dmax / (float)(n - 1))) + 2, top = 0;
          for (int i = 1; i < n; i++) if (M.ca[i] > M.ca[top]) top = i;
          // (the scale repeats only where the range reaches the unambiguous distance: a hair before the port then shows at its far end;
          // in ZOOM or on HF, where the range ends sooner, the right edge is just another distance)
          bool wraps = M.flt_dmax >= 0.99f * unamb, claimed = false;
          if (top <= 2 * k || (wraps && top >= n - 1 - 2 * k)) {
            float fb[DT_CHART_MAX];
            if (dt_fault_calc(fb, n, -2.0f * M.flt_res, 2.0f * M.flt_res, vf)) {
              int ft = 0;
              for (int i = 1; i < n; i++) if (fb[i] > fb[ft]) ft = i;
              float fd = -2.0f * M.flt_res + 4.0f * M.flt_res * (float)ft / (float)(n - 1);
              if (fd < 0.0f) fd = 0.0f;                  // a hair before the calibration plane is the port: there is no negative length
              // an open or short at the port (or a cable shorter than the resolution) comes back with nearly all of it: a weaker
              // response near 0 m is an echo from far away that the repeating scale folded onto the port (a 45 m cable on a 46 m scale)
              if (fb[ft] > -6.0f) {
                if (fabsf(fd) < M.flt_res) near = 1;
                cd[nc] = fd; cl[nc] = fb[ft]; nc++; claimed = 1;
              }
            }
          }
          for (int i = 2 * k; i < (wraps && !claimed ? n - 1 : n - 1 - 2 * k) && nc < 3; i++) {   // the far end counts when nothing at the port explains it
            if (M.ca[i] < -40.0f || M.ca[i] < M.ca[i - 1] || M.ca[i] < M.ca[i + 1]) continue;
            float d = M.flt_dmax * (float)i / (float)(n - 1);
            if (nc && fabsf(d - cd[nc - 1]) < 2.0f * M.flt_res) { if (M.ca[i] > cl[nc - 1]) { cd[nc - 1] = d; cl[nc - 1] = M.ca[i]; } continue; }
            cd[nc] = d; cl[nc] = M.ca[i]; nc++;
          }
          for (int a = 0; a < nc; a++) for (int c = a + 1; c < nc; c++) if (cl[c] > cl[a]) { float t = cl[a]; cl[a] = cl[c]; cl[c] = t; t = cd[a]; cd[a] = cd[c]; cd[c] = t; }
          if (nc > 0) { M.flt_d1 = cd[0]; M.flt_db1 = cl[0]; M.flt_peaks = 1; }
          if (nc > 1) { M.flt_d2 = cd[1]; M.flt_db2 = cl[1]; M.flt_peaks = 2; }
          if (nc > 0 && near && fabsf(cd[0]) < M.flt_res) M.flt_peaks = 3;   // the strongest echo is closer than this range can tell from the port
          if (!nc) {                                     // no echo: only a small reflection overall is "a clean line"
            float pw = 0; for (int i = 0; i < sweep_points; i++) pw += measured[0][i][0] * measured[0][i][0] + measured[0][i][1] * measured[0][i][1];
            if (pw > 0.1f * (float)sweep_points) M.flt_peaks = 4;
          }
          memcpy(dt_fc.ca, M.ca, sizeof M.ca[0] * (size_t)n);
          dt_fc.d1 = M.flt_d1; dt_fc.db1 = M.flt_db1; dt_fc.d2 = M.flt_d2; dt_fc.db2 = M.flt_db2; dt_fc.peaks = M.flt_peaks;
          dt_fc.nc = (uint8_t)nc; dt_fc.cd0 = nc ? cd[0] : 0.0f; dt_fc.key = fkey; dt_fc.have = true;
          }
          if (!U.mk_set) {                               // until moved, the marker sits on the strongest echo (none: at the start)
            int mb = nc && cd[0] > 0 ? (int)(cd[0] / M.flt_dmax * (float)(n - 1) + 0.5f) : 0;
            U.mk = (uint8_t)(mb < n ? mb : n - 1); M.mk = U.mk;
          }
        }
      }
      M.note = "Jog moves the marker. An open or shorted end reads near 0 dB.";
      break;
    }
#endif
#ifdef DT_S21
    if (U.chart == DT_CHART_LOSS) {                // what gets from PORT 1 to PORT 2, in dB
      M.s21_need = U.s21_need;
      if (U.s21_need) {
        M.cal = -1;
        if (U.s21_need == 1) M.s21_cal = dt_slot_name(dt_s21_cal(0));
        dt_set_keys("BACK", U.s21_need == 1 ? "THRU" : "CAL", NULL, NULL);
        break;
      }
      if (U.have && sweep_points >= 2) {
        int n = DT_CHART_MAX, best = 0;
        for (int i = 0; i < n; i++) {
          M.ca[i] = dt_s21_db(i * (sweep_points - 1) / (n - 1));
          if (M.ca[i] > M.ca[best]) best = i;
        }
        M.chart_n = n;
        if (!U.mk_set) {                           // until moved, the marker sits on the middle of the band
          freq_t c = M.band_lo / 2 + M.band_hi / 2;
          freq_t span = frequency1 - frequency0;   // (the nearest sample: a wide sweep's are far apart)
          U.mk = c <= frequency0 ? 0 : c >= frequency1 ? n - 1 : (uint8_t)(((uint64_t)(c - frequency0) * (unsigned)(n - 1) + span / 2) / span);
        }
        if (U.mk >= n) U.mk = n - 1;
        M.mk = U.mk;
        M.loss_mk = M.ca[U.mk]; M.mk_f = getFrequency(U.mk * (sweep_points - 1) / (n - 1));
        M.loss_pk = M.ca[best]; M.loss_pk_f = getFrequency(best * (sweep_points - 1) / (n - 1));
      }
#ifdef DT_BAND_PICK
      M.note = "Jog moves the marker. Push: pick a band";
#else
      M.note = "Jog moves the marker. Push: the band, or wide";
#endif
#ifdef DT_LITEVNA
      M.note = dt_avg_note(M.note);
#endif
#if defined(DT_LITEVNA) && defined(DT_BAND_PICK)
      dt_set_keys("BACK", dt_hold ? "RESUME" : "HOLD", dt_hold ? "TO SD" : "BAND", dt_hold ? (dt_ref21_have() ? "REF OFF" : "SET REF") : "FILTER");   // BAND = the list of bands, as everywhere; no arrows; frozen: TO SD and the reference
      if (dt_ref21_have() && U.have) { M.ref_db = dt_ref21; if (!dt_hold) { const char *rn = dt_ref21_note(M.loss_mk, dt_ref21[U.mk] / 100.0f); if (rn) M.note = rn; } }
      if (dt_hold) { M.note = U.exp_msg ? U.exp_msg : dt_sweep_partial ? "Holding..." : dt_ref21_have() ? "Held. REF OFF drops the reference. TO SD saves the curve." : "Held. SET REF keeps this curve. TO SD saves it."; M.note_kind = U.exp_msg ? 1 + U.exp_bad : 0; }
#else
      dt_set_keys("BACK", DT_KEY_DOWN, DT_KEY_UP, "FILTER");
#endif
#ifdef DT_CUSTOM_RANGE
      if (dt_band == DT_BAND_CUSTOM) { M.note = "Jog moves the marker"; break; }   // swept as typed: no wide view
#endif
#if defined(DT_LITEVNA) && defined(DT_BAND_PICK)
      M.keys[4] = U.s21_wide ? "NARROW" : "WIDE";
#else
      M.keys[4] = U.s21_wide ? "BAND" : "WIDE";
#endif
      break;
    }
#endif
    if (U.have && sweep_points >= 2) {
      int n = DT_CHART_MAX, best = 0;
      float bs = INFINITY;
      for (int i = 0; i < n; i++) {
        int k = i * (sweep_points - 1) / (n - 1);
        float gr, gi, r, x;
        dt_point(k, &gr, &gi, &r, &x);
        float s = dt_swr_point(k);
        if (s < bs) { bs = s; best = i; }
        if (U.chart == DT_CHART_SWR)        { M.ca[i] = s; M.cb[i] = 0; }
        else if (U.chart == DT_CHART_SMITH) { M.ca[i] = gr; M.cb[i] = gi; }
        else                                { M.ca[i] = r; M.cb[i] = x; }
      }
      M.chart_n = n;
      if (!U.mk_set) U.mk = best;                  // until moved, the marker follows the dip
      if (U.mk >= n) U.mk = n - 1;
      M.mk = U.mk;
      int k = U.mk * (sweep_points - 1) / (n - 1);
      float gr, gi;
      dt_point(k, &gr, &gi, &M.r, &M.x);
      M.swr = dt_swr_point(k);
      M.mk_f = getFrequency(k);
#ifdef DT_LITEVNA
      if (U.mkb_on) {
        if (U.mkb >= n) U.mkb = n - 1;
        int kb = U.mkb * (sweep_points - 1) / (n - 1);
        M.mkb_on = 1; M.mkb = U.mkb; M.mkb_f = getFrequency(kb); M.mkb_swr = dt_swr_point(kb);
      }
#endif
#ifdef DT_RES_MARK
      if (U.chart != DT_CHART_SWR) dt_res_find(k);
#endif
    }
    M.note = !M.cal ? "NO CAL: readings are rough" : "Jog moves the marker. Push: next chart";
#ifdef DT_LITEVNA
    M.note = dt_avg_note(M.note);
#endif
    dt_set_keys(U.chart_adv ? "BACK" : "MENU", DT_KEY_DOWN, DT_KEY_UP, "CHART");
#ifdef DT_BAND_PICK
    M.keys[4] = "BAND";
#ifdef DT_LITEVNA
    M.keys[1] = dt_hold ? "RESUME" : "HOLD";       // HOLD is the first key on the left on every screen that sweeps (the arrows are not drawn)
    if (dt_hold) { M.keys[4] = "TO SD"; M.note = U.exp_msg ? U.exp_msg : dt_sweep_partial ? "Holding..." : "Held. TO SD writes this sweep to the card."; M.note_kind = U.exp_msg ? 1 + U.exp_bad : 0; }
    M.keys[2] = U.mkb_on ? "CLEAR B" : "MARK B";   // a second marker: B stays where it is, the jog moves A, the difference is written under the chart
#endif
#endif
    break;
  }
#ifdef DT_S21
  case V_FILTER: {
    M.screen = DT_SCR_FILTER; M.title = "FILTER CHECK";
    M.band = dt_bands[dt_band].name;
    M.s21_need = U.s21_need;
    if (U.s21_need) {
      if (U.s21_need == 1) M.s21_cal = dt_slot_name(dt_s21_cal(0));
      dt_set_keys("BACK", U.s21_need == 1 ? "THRU" : "CAL", NULL, NULL);
      break;
    }
    M.fl_busy = U.fl_busy; M.fl_state = U.fl_state;
    M.fl_type = U.fl.type; M.fl_inside = U.fl_inside;
    M.fl_loss = U.fl_loss; M.fl_lo = U.fl.f_lo; M.fl_hi = U.fl.f_hi;
    M.fl_peak = U.fl.type == DT_FILT_NOTCH ? U.fl.notch_db : U.fl.peak_db;
    M.fl_f = U.fl.type == DT_FILT_NOTCH ? U.fl.f_notch : U.fl.f_peak;
    M.band_lo = dt_band_lo(dt_band); M.band_hi = dt_band_hi(dt_band);
    freq_t c = M.band_lo / 2 + M.band_hi / 2;
    for (int k = 0; k < 3; k++) {                  // "80m  3.575 MHz": the band that frequency is in, if any
      freq_t f = k ? c * (freq_t)(k + 1) : c / 2;
      char *t = dt_multi_txt[k];
      M.fl_blk[k] = U.fl_blk[k];
      for (int b = 0; b < DT_BAND_COUNT; b++)
        if (!DT_BAND_HIDDEN(b) && f >= dt_band_lo(b) && f <= dt_band_hi(b)) { t = dt_cat(dt_cat(t, dt_bands[b].name), "  "); break; }
      dt_fmt_freq(t, f);
      M.fl_blk_name[k] = dt_multi_txt[k];
    }
    if (U.fl_busy) dt_set_keys("BACK", "MEASURING", NULL, NULL);
    else           dt_set_keys("BACK", "CHART", "MEASURE", NULL);
#ifdef DT_BAND_PICK
    if (!U.fl_busy) M.keys[3] = "BAND";
#endif
    break;
  }
  case V_CHOKE: {
    static char note[64];
    M.screen = DT_SCR_MENU; M.title = "CHOKE CHECK";
    M.s21_need = U.s21_need = dt_s21_need();      // for the highlighted row's group
    for (int i = 0; i < U.multi_n; i++) {
      M.items[i].label = dt_bands[DT_CHOKE_FIRST + i].name;
      M.items[i].value = "-";
      if (U.multi_state[i] != 1) continue;
      float db = U.multi_swr[i];
      char *t = dt_multi_txt[i];
      if (db < -60.0f) { *t++ = '<'; db = -60.0f; }             // under what the H4 can tell from nothing
      if (db < 0) { *t++ = '\x81'; db = -db; } else *t++ = '+';
      dt_cat(dt_fmt_fixed(t, db, 0), " dB");
      M.items[i].value = dt_multi_txt[i];
      db = U.multi_swr[i];
      if (db < 0) db = -(float)(int)(0.5f - db);                  // rated by the dB as shown, so "-30 dB" counts as 30
      M.items[i].stars = db <= -33 ? 5 : db <= -30 ? 4 : db <= -25 ? 3 : db <= -20 ? 2 : db <= -10 ? 1 : 0;
      M.items[i].value_good = db <= -30;                          // good: green
      M.items[i].value_warn = db > -20 ? 3 : db > -30 ? 2 : 4;    // 4 good: green, 2 okay: yellow, 3 not effective: red (build_list)
#ifdef DT_CHOKE_JIG
      // A row the leads upset is not rated, and does not show a number that could pass for a rating
      if (U.ck_bad >> i & 1) { M.items[i].value = "leads?"; M.items[i].stars = 0; M.items[i].value_good = 0; M.items[i].value_warn = 5; }
#endif
    }
    M.n_items = U.multi_n;
    M.note = "Connect the choke between PORT 1 and PORT 2, then press MEASURE. Tap the title for how.";
    if (U.multi_busy) M.note = "Measuring...";
    else if (U.s21_need == 1) {
      dt_cat(dt_cat(dt_cat(note, "Needs the THRU step in "), dt_slot_name(dt_s21_cal(0))), ". Press THRU.");
      M.note = note;
    } else if (U.s21_need) {
      dt_cat(dt_cat(dt_cat(note, "Calibrate "), dt_cal_ranges[U.sel >= DT_CHOKE_HF].name), " first. Press CAL.");
      M.note = note;
    }
#ifdef DT_CHOKE_JIG
    else if (U.ck_step) M.note = U.ck_err == 1 ? "The leads did not read as joined. Clip them together, or shorten them, then MEASURE."
                               : U.ck_err      ? "The leads still read as joined. Part them, then press MEASURE."
                               : U.ck_step == 1 ? "6m and 2m, step 1 of 2: clip the two leads together, no choke, then press MEASURE."
                                                : "Step 2 of 2: part the leads as far as the choke's ends, then press MEASURE.";
    else if (U.sel < U.multi_n && (U.ck_bad >> U.sel & 1)) {
      dt_cat(dt_cat(note, dt_bands[DT_CHOKE_FIRST + U.sel].name), ": the leads upset this. Shorten them, or BACK and redo.");
      M.note = note;
    }
    else if (U.sel >= DT_CHOKE_HF && U.sel < U.multi_n && !U.ck_done)
      M.note = U.multi_state[U.sel] == 1 ? "The leads are still in this reading. Press MEASURE on this row to take them out."
                                         : "6m and 2m: MEASURE on this row reads the leads first, in two steps.";
    else if (U.sel >= DT_CHOKE_HF && U.sel < U.multi_n && U.multi_state[U.sel] != 1)
      M.note = "Leads read. Now put the choke between them and press MEASURE.";
#endif
    else if (U.sel < U.multi_n && U.multi_state[U.sel] == 1) {   // "20m: about 6.2 k ohm. 30 dB or more is a good choke."
      char *t = dt_cat(dt_cat(note, dt_bands[DT_CHOKE_FIRST + U.sel].name), ": about ");
      freq_t z = U.multi_f[U.sel];
      if (z >= 1000) t = dt_cat(dt_fmt_fixed(t, (float)z / 1000.0f, z >= 10000 ? 0 : 1), " k" OHM);
      else t = dt_cat(dt_fmt_uint(t, z), " " OHM);
      dt_cat(t, ". 30 dB or more is good.");
      M.note = note;
    }
    dt_set_keys("BACK", "UP", "DOWN", !U.s21_need ? "MEASURE" : U.s21_need == 1 ? "THRU" : "CAL");
#ifdef DT_CHOKE_JIG
    if (U.ck_step && !U.s21_need) dt_set_keys("BACK", "MEASURE", NULL, NULL);
#endif
    break;
  }
#endif
  case V_CABLE: {
    // The list previews length from the highlighted cable. Otherwise a saved
    // custom velocity factor wins over the named coax.
    int ci = U.cab_pick ? U.cab_pick_sel : DT_COAX_IDX;
    if (ci < 0 || ci >= DT_COAX_COUNT) ci = 0;
    float vf = dt_coax[ci].vf;
    const char *cname = dt_coax[ci].name;
    if (!U.cab_pick && !U.vf_edit && dt_vf_on()) { vf = dt_vf_hh() / 100.0f; cname = "Custom"; }
    M.screen = DT_SCR_CABLE; M.title = U.vf_edit ? "CUSTOM VF" :
#ifdef DT_LITEVNA
                                           "CABLE LENGTH AND LOSS";
#else
                                           "CABLE CHECK";
#endif
    { int cs = dt_cal_slot_for(3000000, 28000000);   // the HF calibration Cable Check measures with
      M.cal = dt_slot_state(cs >= 0 ? cs : dt_any_cal_slot()); }
    M.cab_busy = U.cab_busy; M.cab_nocal = U.cab_nocal;
    M.cab_flags = U.cab.flags;
    M.cab_len = DT_C_MPS * vf * U.cab.delay / 2;
    M.cab_vf = vf; M.cab_coax = cname;
    M.cab_feet = !(DT_CFG_FLAGS & DT_FLAG_METRES);
    M.cab_loss_hf = U.cab_loss_hf; M.cab_loss_vhf = U.cab_loss_vhf;
    if (U.cab_band >= 0 && U.cab_loss_band >= 0) {
      M.cab_band = dt_bands[U.cab_band].name; M.cab_loss_band = U.cab_loss_band;
      M.cab_band_hf = dt_band_hi(U.cab_band) < 45000000;
    }
    M.coax_open = U.cab_pick && !U.vf_edit;
    M.coax_n = DT_COAX_COUNT < DT_COAX_LIST_MAX ? DT_COAX_COUNT : DT_COAX_LIST_MAX;
    M.coax_sel = ci;
    for (int i = 0; i < M.coax_n; i++) { M.coax_name[i] = dt_coax[i].name; M.coax_vf[i] = dt_coax[i].vf; }
    M.vf_edit = U.vf_edit; M.vf_n = U.vf_n; M.vf_d0 = U.vf_d0; M.vf_d1 = U.vf_d1;
    M.vf_key = U.vf_key; M.vf_err = U.vf_err;
    if (U.vf_edit)       dt_set_keys("CANCEL", "OK", NULL, NULL);
    else if (U.cab_pick) dt_set_keys("CANCEL", "CUSTOM", "SELECT", NULL);
    else                 dt_set_keys("MENU", "COAX", M.cab_feet ? "M" : "FT", "TABLE");
    if (!U.cab_pick && !U.vf_edit) M.keys[4] = "MEASURE";
#ifdef DT_PORT_EXT
    M.cab_ext = U.cab_ext ? (dt_ext_cable_ok() ? 2 : 1) : 0;
    if (U.cab_ext && !U.cab_pick && !U.vf_edit) { M.keys[0] = "BACK"; M.keys[3] = M.cab_ext == 2 ? "USE" : "MEASURE"; if (M.cab_ext != 2) M.keys[4] = NULL; }   // no TABLE here: USE takes the reading as the port extension
#endif
#ifdef DT_LITEVNA
    if (U.cab_nocal == 1 && !U.cab_pick && !U.vf_edit) { M.keys[3] = "CAL"; M.keys[4] = "MEASURE"; }   // no calibration: on to Calibrate and back
#endif
    M.key_wide_last = 1;
    break;
  }
#ifdef DT_LITEVNA
  case V_PART: {
    M.screen = DT_SCR_PART; M.title = "COIL / CAPACITOR";
    M.part_busy = U.part_busy;
    M.part_state = U.part.state; M.part_cap = U.part.cap; M.part_flags = U.part.flags;
    M.part_val = U.part.val; M.part_r = U.part.r; M.part_x = U.part.x; M.part_q = U.part.q;
    M.part_f = (dt_hz_t)U.part.f; M.part_srf = (dt_hz_t)U.part.srf;
    M.part_flo = (dt_hz_t)U.part_flo; M.part_fhi = (dt_hz_t)U.part_fhi;
    M.part_more = U.part_fhi < 400e6f || U.part_flo > 3e6f;
    M.part_lim = U.part.state == DT_PART_BIG ? (U.part.cap ? dt_part_cmax(U.part_flo) : dt_part_lmax(U.part_flo))
               : U.part.state == DT_PART_SMALL || U.part.state == DT_PART_SHORT ? (U.part.cap ? dt_part_cmin(U.part_fhi) : dt_part_lmin(U.part_fhi)) : 0;
    dt_set_keys("BACK", "AGAIN", NULL, NULL); M.key_wide_last = 1;
    if (U.part.state == DT_PART_NOCAL && !U.part_busy) { M.keys[2] = "CAL"; M.key_wide_last = 0; }   // no calibration: on to Calibrate and back
    break;
  }
  case V_RES: {
    static char rl[DT_LIST_MAX][26], rv[DT_LIST_MAX][20], rn[96];
    M.screen = DT_SCR_LIST; M.title = "RESONANCE LIST";
    for (int i = 0; i < U.res_n; i++) {
      char *t = rl[i]; strcpy(t, dt_bands[U.res_b[i]].name); t += strlen(t); *t++ = ' '; dt_fmt_fx(t, U.res_f[i], 1, 3);
      M.items[i].label = rl[i];
      t = rv[i];
      if (U.res_r[i] & 0x8000) strcpy(t, dt_tr("Dip")), t += strlen(t);                     // a good match without a resonance: marked as a dip
      else { *t++ = 'R'; *t++ = ' '; t = dt_fmt_uint(t, U.res_r[i]); }
      *t++ = ' '; *t++ = ' '; strcpy(t, "SWR "); t += 4;
      dt_fmt_fixed(t, U.res_swr[i] < 9.99f ? U.res_swr[i] : 9.99f, 1);
      M.items[i].value = rv[i];
      M.items[i].value_good = U.res_swr[i] <= DT_SWR_GOOD;
      M.items[i].value_warn = U.res_swr[i] > DT_SWR_FAIR ? 9 : U.res_swr[i] > DT_SWR_GOOD ? 1 : 0;
    }
    M.n_items = U.res_n;
    if (!U.res_n && !U.multi_busy) { M.items[0].label = U.res_nocal ? "No calibration" : "None found"; M.items[0].value = U.res_nocal ? "CALIBRATE" : NULL; M.items[0].value_warn = U.res_nocal ? 1 : 0; M.n_items = 1; }
    if (!U.res_n && U.multi_busy) { M.items[0].label = "Scanning..."; M.items[0].value = NULL; M.n_items = 1; }
    if (U.multi_busy) { strcpy(rn, dt_tr("Scanning ")); strcat(rn, dt_bands[U.res_cur].name);
#ifdef DT_SCAN_BEGIN
      strcat(rn, dt_tr(". Touch or press to stop."));
#else
      strcat(rn, "...");
#endif
      M.note = rn; }
    else if (U.res_n && U.res_tot > U.res_n) { char *t = dt_fmt_uint(rn, U.res_n); strcpy(t, dt_tr(" best of ")); t = dt_fmt_uint(t + strlen(t), U.res_tot); strcpy(t, dt_tr(" entries shown. Pick a band to see the rest.")); M.note = rn; }
    else M.note = U.res_n ? "Reactance zero, band by band. Dip: good match, no resonance. Tap one to check there." : U.res_nocal ? "Tap CALIBRATE: HF all bands, then BACK brings you here." : "No resonance in the calibrated bands.";
    M.note_tight = 1;
    dt_set_keys("BACK", "SCAN", U.res_nocal ? "CAL" : NULL, "OPEN");
    break;
  }
  case V_FIT: {
    static char gt[26], pg[60];
    M.screen = DT_SCR_LIST;
    if (U.multi_busy) {                                      // on every page: how far the scan is
      char *q = gt; strcpy(q, dt_tr("SCANNING ")); q += strlen(q); q = dt_fmt_uint(q, U.fit_done); *q++ = '/'; dt_fmt_uint(q, U.fit_all);
    } else { strcpy(gt, dt_tr("SCAN: ")); strcpy(gt + strlen(gt), U.fit_grp ? dt_tr(dt_groups[U.fit_grp - 1].name) : dt_tr("ALL")); }   // always says what is scanned
    M.title = gt;
    int total = U.fit_n + (U.fit_nocal ? 1 : 0), top = U.fit_top;
    if (U.sel < top) top = U.sel;
    if (U.sel >= top + DT_FIT_WIN) top = U.sel - DT_FIT_WIN + 1;
    if (top >= total) top = total ? total - 1 : 0;
    U.fit_top = (uint8_t)top;
    int n = 0;
    for (int r = top; r < total && n < DT_FIT_WIN; r++, n++) {
      int i = n;
      if (r >= U.fit_n) {                                    // the "not rated" row
        static char nc[20];
        char *t = dt_fmt_uint(nc, U.fit_nocal); strcpy(t, U.fit_nocal == 1 ? dt_tr(" band not rated") : dt_tr(" bands not rated"));
        M.items[i].label = nc; M.items[i].value = "CALIBRATE"; M.items[i].value_warn = 1;
        continue;
      }
      uint8_t id = U.fit_b[r];
      char *t = dt_multi_txt[i];
      M.items[i].label = id & 0x80 ? dt_svcg_at(0, id & 0x7F)->name : dt_bands[id].name;
      if (U.fit_s[r] == 0xFFFF) { M.items[i].value = "NO CAL"; M.items[i].value_warn = 1; continue; }   // no calibration reaches this service
      float sw = (float)U.fit_s[r] / 100.0f;
      strcpy(t, dt_tr(dt_swr_word(sw))); t += strlen(t); *t++ = ' ';
      t = dt_fmt_fixed(t, sw < 9.99f ? sw : 9.99f, 2);
      if (!(id & 0x80)) { freq_t lo = dt_band_lo(id); *t++ = ' '; *t++ = '\x80'; *t++ = ' '; dt_fmt_fx(t, lo + (freq_t)U.fit_i[r] * ((dt_band_hi(id) - lo) / 50), 0, 4); }
      else *t = 0;
      M.items[i].value = dt_multi_txt[i];
      M.items[i].value_good = sw <= DT_SWR_GOOD;
      M.items[i].value_warn = sw > DT_SWR_FAIR ? 9 : sw > DT_SWR_GOOD ? 1 : 0;
    }
    M.n_items = n; M.sel = (uint8_t)(U.sel - top);
    if (U.multi_busy) M.note = DT_SCANNING_NOTE;
    else if (total > DT_FIT_WIN) {                           // more rows than fit: say which, and how to reach the rest
      strcpy(pg, dt_tr("Done: ")); char *q = dt_fmt_uint(pg + strlen(pg), top + 1); *q++ = '-'; q = dt_fmt_uint(q, top + n); strcpy(q, dt_tr(" of ")); q += strlen(q); q = dt_fmt_uint(q, total);
      strcpy(q, dt_tr(". PAGE or the jog shows more.")); M.note = pg;
    }
    else M.note = U.fit_n ? "A good SWR means matched, not that it radiates well. GROUP: HF, VHF/UHF, LoRa or other." : "No calibrated band yet: calibrate first.";
    M.note_tight = 1;
    dt_set_keys("MENU", "SCAN", "GROUP", total > DT_FIT_WIN ? "PAGE" : "OPEN");
    if (total > DT_FIT_WIN) M.keys[4] = "OPEN";
    break;
  }
  case V_SVC: {
    static char fr[DT_LIST_MAX][14];
    M.screen = DT_SCR_LIST;
    int n = dt_svc_n();
    if (n > DT_LIST_MAX) n = DT_LIST_MAX;            // M.items and fr[] hold DT_LIST_MAX rows
    if (!U.svc_g) {                                // the groups
      M.title = "RADIO SERVICES";
      for (int i = 0; i < n; i++) {
        int g = dt_svcgrp_at(i);
        M.items[i].label = dt_svc_grp[g];
        char *t = dt_fmt_uint(fr[i], (uint32_t)dt_svcg_n(g)); strcpy(t, dt_tr(" listed")); M.items[i].value = fr[i];
      }
      M.note = "Pick a group. Your country: change it in Settings > Country / region. Only what was checked at a source is listed.";
    } else {
      M.title = dt_svc_grp[U.svc_g - 1];
      for (int i = 0; i < n; i++) {
        const dt_svc_t *v = dt_svc_at(i);
        M.items[i].label = v->name;
        dt_fmt_fx(fr[i], (freq_t)v->khz * 1000, 1, 3); M.items[i].value = fr[i];
      }
      M.note = "One tap opens Antenna Check on that frequency. A wider service shows its middle.";
    }
    if (!n) { M.items[0].label = "No services listed"; M.items[0].value = "Settings"; n = 1; }
    M.n_items = n;
    dt_set_keys("BACK", "UP", "DOWN", "SELECT");
    break;
  }
  case V_ANT: {
    M.screen = DT_SCR_ANT; M.title = "ANTENNA CALCULATOR";
    M.ant_f = U.ant_f; M.ant_vf = U.ant_vf ? U.ant_vf : 95; M.ant_feet = !(DT_CFG_FLAGS & DT_FLAG_METRES);
    dt_ant_calc(M.ant_len, U.ant_f, M.ant_vf);
    M.ant_band = NULL;
    for (int b = 0; b < DT_BAND_COUNT; b++) if (!DT_BAND_HIDDEN(b) && U.ant_f >= dt_band_lo(b) && U.ant_f <= dt_band_hi(b)) { M.ant_band = dt_bands[b].name; break; }
    dt_set_keys("BACK", "FREQ", "FACTOR", "CHECK");
    break;
  }
#endif
  case V_COAXT: {
    static char len[12], stepv[12];
    bool feet = !(DT_CFG_FLAGS & DT_FLAG_METRES);
    M.screen = DT_SCR_COAXT;
#ifdef DT_LITEVNA
    M.title = "COAX IMPEDANCE";
#else
    M.title = "COAX TEST";
#endif
    M.cx_step = U.cx_step; M.cx_busy = U.cx_busy;
    M.cx_unit = feet ? "ft" : "m";
    if (U.cx_len10) { dt_fmt_fixed(len, U.cx_len10 / 10.0f, 1); M.cx_len = len; }
    { static const char *const st[3] = {"0.1", "1", "10"}; char *p = dt_cat(stepv, st[U.cx_lstep % 3]); p = dt_cat(p, " "); dt_cat(p, M.cx_unit); M.cx_stepv = stepv; }
    static const char *const msgs[] = {NULL,
#ifdef DT_LITEVNA
      "No calibration yet. Press CAL: HF all bands (and VHF/UHF for short cables). BACK then returns here.",
#else
      "No reading: calibrate HF all bands first (and VHF/UHF for short cables).",
#endif
      "Most of the signal is soaked up at the far end: take the antenna or load off.",
      "Too long for this sweep to measure.",
      "The far end doesn't read as a short. Check the short and press MEASURE again.",
      "The far end reads as a short. Open it (if it is open, the cable has a fault) and press MEASURE again."};
    M.cx_msg = U.cx_err < 6 ? msgs[U.cx_err] : NULL;
    M.cx_z0 = U.cx_z0; M.cx_delay = U.cx.delay / 2;
    float lm = dt_cx_len_m();
    M.cx_vf = lm > 0 && U.cx.delay > 0 ? 2.0f * lm / (DT_C_MPS * U.cx.delay) : 0;
    if (U.cx_step == 0)      { dt_set_keys("BACK", "STEP", "\x81", "+"); M.keys[4] = "NEXT"; }
#ifdef DT_LITEVNA
    else if (U.cx_step < 3)  { dt_set_keys("BACK", "MEASURE", U.cx_err == 1 ? "CAL" : NULL, NULL); M.key_wide_last = U.cx_err != 1; }   // 1: no calibration (DT_CX_NOCAL)
#else
    else if (U.cx_step < 3)  { dt_set_keys("BACK", "MEASURE", NULL, NULL); M.key_wide_last = 1; }
#endif
    else if (dt_cx_vf_ok())  dt_set_keys("BACK", feet ? "M" : "FT", "AGAIN", "USE VF");
    else                     dt_set_keys("BACK", feet ? "M" : "FT", "AGAIN", NULL);
    break;
  }
  case V_CABLE_TBL: {
    static char txt[DT_LOSS_TBL][32];
    float vf_now = dt_vf_on() ? dt_vf_hh() / 100.0f : dt_coax[DT_COAX_IDX].vf;
    float len = DT_C_MPS * vf_now * U.cab.delay / 2;
    bool feet = !(DT_CFG_FLAGS & DT_FLAG_METRES);
    bool ok = (U.cab.flags & DT_CABLE_VALID) && !(U.cab.flags & DT_CABLE_LOADED) && !(U.cab.flags & DT_CABLE_ALIAS) && len > 0.5f;
    M.screen = DT_SCR_LIST; M.title = "CABLE LOSS";
    for (int i = 0; i < DT_LOSS_TBL; i++) {
      M.items[i].label = dt_loss_tbl[i].name;
      if (U.cab_tbl[i] < 0 || !U.cab.flags || (U.cab.flags & DT_CABLE_LOADED)) { M.items[i].value = "-"; continue; }
      char *p = dt_fmt_fixed(txt[i], U.cab_tbl[i], 2); p = dt_cat(p, " dB");
      if (ok) {                                    // per 100 ft / 100 m, from the measured length
        float per = U.cab_tbl[i] * 100.0f / (feet ? len * 3.28084f : len);
        p = dt_cat(p, "  " MDOT "  "); p = dt_fmt_fixed(p, per, per < 10 ? 2 : 1); dt_cat(p, feet ? "/100ft" : "/100m");
      }
      M.items[i].value = txt[i];
      M.items[i].value_warn = U.cab_tbl[i] > 3.0f;   // half the power gone
    }
    M.n_items = DT_LOSS_TBL;
    M.sel = 0xFF;                                  // nothing to select
    dt_set_keys("BACK", NULL, NULL, NULL);
    break;
  }
  case V_KEYPAD:
    M.screen = DT_SCR_KEYPAD; M.title = U.kp_target ? "ENTER TARGET" : "ENTER FREQUENCY";
#ifdef DT_LITEVNA
    if (U.kp_ant) M.title = "ANTENNA FREQUENCY";
#endif
    M.kp_text = U.kp;
    M.kp_err = U.kp_err;
#ifdef DT_PORT_EXT
    if (U.kp_ext) {                                // Settings > Port extension: a delay or the cable's length
      M.title = "PORT EXTENSION";
      M.kp_hint = "Type a delay (NS) or the cable's length";
      dt_set_keys("BACK", "OFF", "CABLE", "NS");
      M.keys[4] = (DT_CFG_FLAGS & DT_FLAG_METRES) ? "M" : "FT";
      break;
    }
#endif
    if (U.kp_target) dt_set_keys("BACK", "RESET", "kHz", "MHz");      // RESET: the target back to the MODE's frequency
    else             dt_set_keys("BACK", "kHz", "MHz", NULL);
#ifdef DT_FREQ64
#ifdef DT_LITEVNA
    // microwave: type 5.8, press GHz. In order kHz, MHz, GHz; MHz stays the highlighted (main) key
    if (U.kp_target) { M.keys[3] = "MHz"; M.keys[4] = "GHz"; M.key_main = 3; }
    else             { M.keys[2] = "MHz"; M.keys[3] = "GHz"; M.key_main = 2; }
#else
    if (U.kp_target) { M.keys[3] = "GHz"; M.keys[4] = "MHz"; }       // microwave: type 5.8, press GHz (MHz stays the main key)
    else             { M.keys[2] = "GHz"; M.keys[3] = "MHz"; }
#endif
#endif
#ifdef DT_CUSTOM_RANGE
    if (U.kp_target >= 2) {                        // Custom range: its start or its end
      M.title = U.kp_target == 2 ? "ENTER START" : "ENTER END";
      dt_set_keys("BACK", "kHz", "MHz", NULL);
#ifdef DT_FREQ64
#ifdef DT_LITEVNA
      M.keys[2] = "MHz"; M.keys[3] = "GHz"; M.key_main = 2;   // microwave: type 4.6, press GHz
#endif
#endif
    }
#endif
    break;
#ifdef DT_CUSTOM_RANGE
  case V_CUSTOM: {
    char *lo = dt_multi_txt[0], *hi = dt_multi_txt[1];   // "1234.567 MHz" each (the list screens' text rows, free here)
    static const char *const notes[] = {
      "Type where the sweep starts and where it ends. The range then works like a band: Antenna Check, the charts and This band only.",
      "Type a start and an end first.",
      "The end has to be above the start.",
      "Too narrow: a range has to be 10 kHz or more.",
    };
    M.screen = DT_SCR_LIST; M.title = "CUSTOM RANGE";
    M.items[0].label = "Start"; M.items[1].label = "End"; M.items[2].label = "Use this range";
#ifdef DT_LITEVNA
    if (U.cu_lo) { dt_fmt_fx(lo, U.cu_lo, 1, 3); M.items[0].value = lo; } else M.items[0].value = "not set";
    if (U.cu_hi) { dt_fmt_fx(hi, U.cu_hi, 1, 3); M.items[1].value = hi; } else M.items[1].value = "not set";
#else
    if (U.cu_lo) { strcpy(dt_fmt_mhz3(lo, U.cu_lo), " MHz"); M.items[0].value = lo; } else M.items[0].value = "not set";
    if (U.cu_hi) { strcpy(dt_fmt_mhz3(hi, U.cu_hi), " MHz"); M.items[1].value = hi; } else M.items[1].value = "not set";
#endif
    // What the range will be measured with, as the band lists say it: a calibration's name, or NO CAL
    // (Use this range then opens Calibrate). Nothing while the range is not a range yet.
    if (U.cu_err) { M.items[2].value = "check the range"; M.items[2].value_warn = 1; }
    else if (U.cu_lo && U.cu_hi > U.cu_lo) {
      int sl = dt_cal_slot_for(U.cu_lo, U.cu_hi);
      const properties_t *p = sl >= 0 ? get_properties(sl) : NULL;
      M.items[2].value = !p ? "NO CAL" : dt_slot_name(sl);
      if (p && !p->_reserved && p->_cal_frequency0 == U.cu_lo && p->_cal_frequency1 == U.cu_hi && M.items[2].value[0] == 'S' && M.items[2].value[1] == 'L')
        M.items[2].value = "BAND ONLY";            // its own calibration, made with This band only
      M.items[2].value_warn = sl < 0;
    }
    M.n_items = 3;
    M.note = notes[U.cu_err < 4 ? U.cu_err : 0];
    dt_set_keys("BACK", "UP", "DOWN", "SELECT");
    break;
  }
#endif
  case V_SAVED: {
    static char lbl[DT_SAVED_MAX][32];      // "#65535  GMRS/FRS": 16 and the end; with a name "#12  Portable  GMRS/FRS"
    int n = dt_saved_count();
    M.screen = DT_SCR_LIST; M.title = "SAVED RESULTS";
    for (int i = 0; i < n; i++) {
      const dt_saved_t *r = &DT_SAVED_AREA[i];
#ifdef DT_LITEVNA
      char *p = lbl[i];
      const char *nm = dt_saved_name(r->seq);
      if (nm) {                                    // "Dipole  30m": the name instead of the number, and the band if there is room before the stars
        const char *bn = dt_bands[dt_saved_index(r)].name;
        p = dt_cat(p, nm);
        if (strlen(nm) + 1 + strlen(bn) <= 14) { *p++ = ' '; *p++ = ' '; strcpy(p, bn); }
      } else {
        *p++ = '#'; p = dt_fmt_uint(p, r->seq); *p++ = ' '; *p++ = ' ';
        strcpy(p, dt_bands[dt_saved_index(r)].name);
      }
#else
      char *p = lbl[i]; *p++ = '#'; p = dt_fmt_uint(p, r->seq); *p++ = ' '; *p++ = ' ';
      strcpy(p, dt_bands[dt_saved_index(r)].name);
#endif
      M.items[i].label = lbl[i];
      dt_saved_text(dt_multi_txt[i], r);
      M.items[i].value = dt_multi_txt[i];
      M.items[i].stars = dt_stars(r->swr100 / 100.0f);
#ifdef DT_LITEVNA
      M.items[i].value_good = r->swr100 <= 200;
      M.items[i].value_warn = r->swr100 > 300 ? 9 : r->swr100 > 200 ? 1 : 0;
#else
      M.items[i].value_good = r->swr100 <= 150;
      M.items[i].value_warn = r->swr100 > 200;
#endif
    }
    M.n_items = n;
#ifdef DT_LITEVNA
    M.note = n ? "NAME gives a result a name. COMPARE lays the saved curve under a live sweep of the same band. The newest 10 are kept."
#else
    M.note = n ? "COMPARE lays the saved curve under a live sweep of the same band. The newest 10 are kept."
#endif
               : "Nothing saved yet. In Antenna Check, press SAVE to keep a result to compare against later.";
    M.key_wide_last = 1;
    // Armed: "CONFIRM", not "DELETE?": the key font (dt_font_bodyb) has no '?', which vanished
#ifdef DT_LITEVNA
    if (n) dt_set_keys("BACK", U.del_armed ? "CONFIRM" : "DELETE", "NAME", "COMPARE");
    else   dt_set_keys("BACK", NULL, NULL, NULL);
#else
    if (n) dt_set_keys("MENU", U.del_armed ? "CONFIRM" : "DELETE", "COMPARE", NULL);
    else   dt_set_keys("MENU", NULL, NULL, NULL);
#endif
    break;
  }
#ifdef DT_LITEVNA
  case V_NAME: {
    M.screen = DT_SCR_LIST; M.title = "NAME THIS RESULT";
    for (int i = 0; i < DT_NAME_COUNT; i++) M.items[i].label = dt_name_list[i];
    M.n_items = DT_NAME_COUNT;
    M.note = "Pick a name, or type your own. No name takes it off again.";
    dt_set_keys("BACK", "UP", "DOWN", "SELECT");
    break;
  }
  case V_NAMEKB:
    M.screen = DT_SCR_NAMEKB; M.title = "NAME THIS RESULT";
    M.kb_text = U.kb; M.kb_sel = U.kb_sel; M.kb_max = DT_NAME_LEN;
    dt_set_keys("BACK", "DEL", "CLEAR", "OK");
    M.key_wide_last = 1;
    break;
#endif
  }
#ifdef DT_LITEVNA
  dt_drop_nav();
#endif
}

//------------------------------------------------------------------------------
// Drawing
//------------------------------------------------------------------------------
#ifdef DT_DEBUG
static uint16_t dt_dbg_renders, dt_dbg_flushes, dt_dbg_sweeps, dt_dbg_trace = 3;   // step-log the first 3 renders
#define DT_STEP(...) do { if (dt_dbg_trace) DT_LOG(__VA_ARGS__); } while (0)
#else
#define DT_STEP(...) do {} while (0)
#endif

#ifndef DT_PANEL_EPOCH
#define DT_PANEL_EPOCH() 0u                        // the port says when someone else drew on the panel (dipstick.c)
#endif
#ifdef DT_PERF
// Timing for a test build: the last 8 screen draws, in CPU cycles (dipstick.c reads them for the console's `perf`)
typedef struct { uint8_t view, sent, skipped; uint32_t build, total, spi; } dt_perf_t;
static dt_perf_t dt_perf[8];
static uint8_t dt_perf_n;
static uint32_t dt_perf_spi;
static uint8_t dt_perf_sent;
#endif
static void dt_flush(int y, int h, const uint16_t *buf) {
  (void)buf;                       // buf is spi_buffer, which lcd_bulk sends
#ifdef DT_DEBUG
  if (dt_dbg_trace && y == 0) DT_LOG(" flush y0 h%d", h);
  dt_dbg_flushes++;
#endif
#ifdef DT_PERF
  uint32_t t0 = DT_CYC();
#endif
  lcd_bulk(0, y, DT_DW, h);   // real pixels (the same as DT_W on the H4)
#ifdef DT_PERF
  dt_perf_spi += DT_CYC() - t0; dt_perf_sent++;
#endif
}

// The H4's chip has 8 KB more RAM at 0x10000000 (CCM). Only the processor can reach it, not DMA:
// the display list fits, because it is drawn into spi_buffer and DMA sends that. Cleared at start-up.
// Never put a buffer there that the screen, SD card, ADC or audio codec DMA reads or writes.
#if defined(STM32F303xC) && !defined(DT_V2)
#define DT_CCM __attribute__((section(".ram4_clear")))
#else
#define DT_CCM
#endif
static void dt_render(void) {
  // DipStick's own drawing memory. (It used to borrow the classic plot's
  // trace_index, but that shrinks with the point count: about 4 KB at 201.)
  // 8020 bytes on the H4; a 64-bit host (the simulator) has bigger primitives
  // (pointers), so it gets the same room for points and text
  static uint32_t DT_CCM dt_gfx_mem[(8020 + (DT_MAX_PRIMS - 150) * 20 + (sizeof(void *) - 4) * 2 * DT_MAX_PRIMS) / 4];
  DT_STEP("render v%d", U.view);
#ifdef DT_LITEVNA
  { static uint32_t seen_epoch;                    // something else drew on the panel (info screen, saving note, screenshot):
    uint32_t e = DT_PANEL_EPOCH();                 // every band has to go out again
    if (e != seen_epoch) { seen_epoch = e; dt_gfx_invalidate(); } }
#endif
#ifdef DT_PERF
  uint32_t pt0 = DT_CYC(); dt_perf_spi = 0; dt_perf_sent = 0;
#endif
  dt_gfx_set_memory(dt_gfx_mem, sizeof dt_gfx_mem);
  dt_build_model();
  DT_STEP(" model ok scr%d stars%d", M.screen, M.stars);
  dt_screen_build(&M);
#ifdef DT_LAYOUT_HOOK
  DT_LAYOUT_HOOK();                                // the simulator checks the layout of every screen it draws
#endif
  DT_STEP(" built %d prims ovf%d", dt_gfx_prim_count(), dt_gfx_overflow());
#ifdef DT_PERF
  uint32_t pt1 = DT_CYC();
#endif
  dt_gfx_render(0, DT_H, spi_buffer, SPI_BUFFER_SIZE, dt_flush);
#ifdef DT_LAYOUT_AFTER
  DT_LAYOUT_AFTER();
#endif
#ifdef DT_PERF
  { dt_perf_t *r = &dt_perf[dt_perf_n++ & 7]; r->view = U.view; r->build = pt1 - pt0; r->total = DT_CYC() - pt0;
    r->spi = dt_perf_spi; r->sent = dt_perf_sent; r->skipped = (uint8_t)dt_gfx_skipped; }
#endif
  DT_STEP(" rendered");
#ifdef DT_DEBUG
  dt_dbg_renders++;
  if (dt_dbg_trace) dt_dbg_trace--;
#endif
  U.dirty = false;
}

bool dt_ui_draw(uint16_t redraw) {
#ifdef DT_DEBUG
  { static systime_t last; systime_t now = chVTGetSystemTimeX();
    if (redraw & REDRAW_PLOT) dt_dbg_sweeps++;
    if (now - last > MS2ST(30000)) { last = now;
      DT_LOG("alive act%d v%d sweeps%u renders%u flushes%u", U.active, U.view, dt_dbg_sweeps, dt_dbg_renders, dt_dbg_flushes); } }
#endif
  if (!U.active) return false;
  if ((redraw & REDRAW_PLOT) && !dt_sweep_fresh) {
    // What is swept changed (update_frequencies() asks for REDRAW_PLOT too) and no sweep of
    // it has completed: measured[] still holds the old one, so show nothing until it has
    U.have = false; U.tune_have = 0;
    U.dirty = true;
  } else if (redraw & REDRAW_PLOT) {     // a sweep of what is on screen finished
    dt_sweep_fresh = false;
    dt_analyze(&U.res);
    U.have = true;
#ifdef DT_BAND_RC_FIRST
    if ((U.view == V_CHECK || U.view == V_CHART || U.view == V_CHAN) && !DT_CONN_ON) U.dirty = true;
#else
    if ((U.view == V_CHECK || U.view == V_CHART) && !DT_CONN_ON) U.dirty = true;
#endif
    // Save the band picked with the arrows once it has stayed for 5 s, so
    // stepping through several bands is one flash write, not one per press
    if (U.band_save && dt_band >= 0 && chVTGetSystemTimeX() - U.band_time >= MS2ST(5000)) {
      U.band_save = 0;
      if (DT_BAND_NUM != dt_band_cfg(dt_band)) { DT_SET_BAND(dt_band_cfg(dt_band)); dt_save_config(); }
    }
    if (U.view == V_TUNE) {
      dt_tune_read(&U.tune_swr, &U.tune_r, &U.tune_x);
      if (U.tune_swr < 50.0f && (!U.tune_best || U.tune_swr < U.tune_best)) U.tune_best = U.tune_swr;
      U.tune_have = 1;
      U.dirty = true;
    }
  }
  if (U.dirty) dt_render();
  return true;
}

//------------------------------------------------------------------------------
// Enter / leave
//------------------------------------------------------------------------------
//------------------------------------------------------------------------------
// Built-in starter calibrations: a range with no calibration at all gets one in
// its preset slot, or in the first free slot when that one is taken. Calibrating
// the range replaces it.
//------------------------------------------------------------------------------
#ifndef DT_V2
#include "dt_starter.c"

static void dt_install_starters(void) {
  bool any = false;
  for (int k = 0; k < DT_STARTER_COUNT; k++) {
    const dt_starter_t *s = &dt_starters[k];
    const properties_t *p = get_properties(s->slot);
    // A starter from DT-1.02 or earlier had OPEN and SHORT swapped: replace it
    bool stale = p && p->_reserved == DT_CAL_STARTER && p->_cal_data[CAL_SHORT][0][0] != s->e[2][0][0];
    if (!stale && dt_cal_slot_for(s->f0, s->f1) >= 0) continue;
    int slot = s->slot;
    if (p && !stale) {                             // its preset slot is taken: the first free one
      slot = -1;
      for (int id = 0; id < SAVEAREA_MAX && slot < 0; id++) if (!get_properties(id)) slot = id;
      if (slot < 0) continue;
    }
    cal_frequency0 = s->f0;
    cal_frequency1 = s->f1;
    cal_sweep_points = DT_STARTER_POINTS;
    cal_status = CALSTAT_ED | CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY;
    for (int i = 0; i < DT_STARTER_POINTS; i++) {
      for (int t = 0; t < 3; t++) { cal_data[t][i][0] = s->e[t][i][0]; cal_data[t][i][1] = s->e[t][i][1]; }
      cal_data[CAL_THRU][i][0] = 1; cal_data[CAL_THRU][i][1] = 0;     // ET
      cal_data[CAL_ISOLN][i][0] = 0; cal_data[CAL_ISOLN][i][1] = 0;   // EX
    }
    current_props._reserved = DT_CAL_STARTER;
    caldata_save(slot);
    DT_LOG("starter cal -> slot %d", slot);
    any = true;
  }
  if (any) { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
}
#endif // !DT_V2

void dt_ui_enter(void) {
  U.active = true;
  dt_apply_rotation();
  dt_go(V_MENU, dt_own_cal() ? M_CHECK : M_CAL);   // first run: point at Calibrate
}

void dt_ui_start(void) {
  DT_LOG("dt start flags %x band %d", DT_CFG_FLAGS, DT_CFG_BAND);
  U.cab_loss_hf = U.cab_loss_vhf = U.cab_loss_band = -1; U.cab_band = -1;   // Cable Check: nothing measured yet (0 is 160m)
  dt_itu_apply(dt_itu_load());                     // band edges + MODE table for the saved region
#ifdef DT_CUSTOM_RANGE
  dt_custom_load();                                // the custom range, if one was kept
#ifdef DT_LITEVNA
  dt_pf_load();                                    // country, favourites and typed targets
#endif
#endif
  // Once: bring over calibrations from the stock layout (factory or DipStick 0.6)
  if (!(DT_CFG_FLAGS & DT_FLAG_IMPORTED)) {
    DT_CFG_FLAGS |= DT_FLAG_IMPORTED;              // marked first: never retried, even if it fails
    dt_save_config();
    dt_import_old_cal();
  }
  // Nothing calibrated at all: starter calibrations from the card, if there are any
  if (dt_any_cal_slot() < 0) { int n = dt_sd_restore(DT_CAL_FROM_SD); DT_LOG("sd starter %d", n); (void)n; }
#ifndef DT_V2
  // Ranges still with nothing: the built-in starter calibrations
  dt_install_starters();
#endif
  dt_ui_enter();
  // Power up on the last band used, if its calibration is still there
  int b = (int)DT_BAND_NUM - 1;
#ifdef DT_CUSTOM_RANGE
  if (b >= DT_BAND_COUNT) b = DT_BAND_NUM == DT_BAND_CFG_CUSTOM ? DT_BAND_CUSTOM : -1;
#endif
  if (b >= 0 && b < DT_BANDS_ALL && dt_band_cal_slot(b) >= 0) {
    dt_select_band(b);
    dt_go(V_CHECK, 0);
  }
#if defined(DT_V2) && DT_SMALL
  // 2.8": first start, or the touch was never calibrated: the crosses come up
  // before anything else (the default can send taps onto the title -> HELP).
  // Cancelled with the jog, they come back at the next power-on.
  if (dt_touch_needs_cal()) { ui_touch_cal_exec(); U.dirty = true; }
#endif
}

//------------------------------------------------------------------------------
// Calibration wizard
//------------------------------------------------------------------------------
static const uint8_t dt_cal_type[3] = {CAL_OPEN, CAL_SHORT, CAL_LOAD};

static void dt_cal_begin(uint8_t range) {
  freq_t lo, hi;
#ifdef DT_DEEPVNA
  dt_osl_begin();
  U.have = false; U.tune_have = 0; U.cal_save_bad = 0;
#endif
  U.cal_range = range;
  if (range < DT_CAL_PRESETS) {
    lo = dt_cal_ranges[range].lo; hi = dt_cal_ranges[range].hi;
    strcpy(dt_cal_name, dt_cal_ranges[range].name);
  } else {
    dt_view_range(dt_band, &lo, &hi);
    strcpy(dt_cal_name, dt_bands[dt_band].name);
  }
  set_sweep_points(SWEEP_POINTS_MAX);
  set_sweep_frequency(ST_START, lo);
  set_sweep_frequency(ST_STOP, hi);
  cal_status = 0;
  U.cal_step = U.cal_done = U.cal_warn = U.cal_busy = 0;
#ifdef DT_CAL_EVERYTHING
  U.cal_inner = 0;
#endif
  dt_go(V_CAL_STEP, 0);
}


// What the part just measured on PORT 1 looks like, 0 if it looks right;
// 4 = the SHORT step shows the earlier OPEN was really a LOAD.
// Open and short read 180 degrees apart at every frequency (internal wiring
// shifts both equally), and a load reads far smaller than either.
// How strong the raw signal reads differs from unit to unit and falls off above
// 300 MHz (the generator runs on harmonics), so an OPEN on one unit can read as
// small as a LOAD does on another. With nothing to compare against yet, the
// OPEN step is never judged alone: the SHORT step compares the two (issue #45).
// Did the right part go on? Judged from the raw readings, by shape and not by size, so it holds on
// every band and on units with a weak signal (issue #45 showed that size alone does not):
//  - a real OPEN and SHORT are close to equal and opposite, so |o + s| is small next to |o - s|
//    (0.05 to 0.2 measured on an H4 from 1.5 MHz to 1 GHz; 0.8 or more with a LOAD in either place);
//  - a real LOAD sits well away from both (0.4 to 0.5 of the distance between them, measured).
// The OPEN step cannot be judged alone; a wrong part there shows up at the SHORT step.
// Between a clear pair (0.4 or less) and a clear wrong part (over 0.9) the SHORT step says nothing:
// a weak 2.8" H near 1 GHz read a correct pair as high as 0.58 (issue #72, measured on Lite, same
// rule), while another unit reads a LOAD at the OPEN step as low as 0.59. The LOAD step settles it:
// a LOAD that reads the same as the OPEN step did means one of the two was the wrong part.
static uint8_t dt_cal_check(uint8_t step) {
  int n = sweep_points, votes_load = 0, votes_open = 0, votes_short = 0, votes_open_load = 0, judged = 0, es_bad = 0;
  if (step == 0) return 0;
  for (int i = 0; i < n; i++) {
    const float *o = cal_data[CAL_OPEN][i], *s = cal_data[CAL_SHORT][i], *l = cal_data[CAL_LOAD][i];
    judged++;
    if (step == 1) {
      float sum2 = (o[0] + s[0]) * (o[0] + s[0]) + (o[1] + s[1]) * (o[1] + s[1]);
      float dif2 = (o[0] - s[0]) * (o[0] - s[0]) + (o[1] - s[1]) * (o[1] - s[1]);
      if (sum2 <= 0.81f * dif2) continue;                              // |o + s| <= 0.9 |o - s|: not clearly wrong
      float mo2 = o[0] * o[0] + o[1] * o[1], ms2 = s[0] * s[0] + s[1] * s[1];
      if (s[0] * o[0] + s[1] * o[1] > 0 && mo2 < 4 * ms2 && ms2 < 4 * mo2) votes_open++;   // the same part twice
      else if (ms2 < mo2) votes_load++;                                // this step read far smaller: a load
      else votes_open_load++;                                          // the OPEN step read far smaller
    } else {
      float span2 = (o[0] - s[0]) * (o[0] - s[0]) + (o[1] - s[1]) * (o[1] - s[1]);
      float dopen = (l[0] - o[0]) * (l[0] - o[0]) + (l[1] - o[1]) * (l[1] - o[1]);
      float dshort = (l[0] - s[0]) * (l[0] - s[0]) + (l[1] - s[1]) * (l[1] - s[1]);
      if (dopen < dshort) {                                            // within a quarter of the way: that part again
        if (dopen < 0.0625f * span2) {
          float sum2 = (o[0] + s[0]) * (o[0] + s[0]) + (o[1] + s[1]) * (o[1] + s[1]);
          if (sum2 <= 0.16f * span2) votes_open++;                     // OPEN and SHORT were a clear pair: this is the OPEN again
          else votes_open_load++;                                      // not clear which of the two was wrong
        }
      }
      else if (dshort < 0.0625f * span2) votes_short++;
      // Source match ES = (o' + s') / (o' - s'), with the LOAD taken off both. Any real bridge
      // keeps |ES| well under 1 (0.14 to 0.16 on an H4, at most 0.14 on the weak H of #72); the
      // same part at the OPEN and SHORT steps makes o' - s' about zero and |ES| huge, and the
      // calibration computed from it would read every load as SWR 1.00.
      float op0 = o[0] - l[0], op1 = o[1] - l[1], sp0 = s[0] - l[0], sp1 = s[1] - l[1];
      if ((op0 + sp0) * (op0 + sp0) + (op1 + sp1) * (op1 + sp1) >
          (op0 - sp0) * (op0 - sp0) + (op1 - sp1) * (op1 - sp1)) es_bad++;
    }
  }
  int half = judged / 2;
  if (!judged) return 0;
  if (step == 2 && votes_open + votes_open_load > half) return votes_open_load > votes_open ? 4 : 1;
  if (votes_open_load > half) return 4;
  if (votes_load > half) return 3;
  if (votes_open > half) return 1;
  if (votes_short > half) return 2;
  if (step == 2 && es_bad > half) return 5;          // OPEN and SHORT read alike: no IGNORE for this one
  return 0;
}

#ifdef DT_LITEVNA
// The same judgement for parts measured in any order (the LiteVNA 64 lets you pick the next part).
// x is the part just measured (0 OPEN, 1 SHORT, 2 LOAD); U.cal_done says which others are there.
//  - OPEN and SHORT alone are compared as dt_cal_check() does at its SHORT step;
//  - all three are compared as it does at its LOAD step, whichever was measured last;
//  - one part alone, or a LOAD with only one of the two, has nothing to be compared with: no verdict yet.
// U.cal_bad gets the parts to measure again. 8 = SHORT and LOAD read alike (new, for the free order).
static uint8_t dt_cal_check_any(uint8_t x) {
  uint8_t d = U.cal_done | (1u << x);
  U.cal_bad = 1u << x;
  if (d != 3 && d != 7) return 0;
  bool all = d == 7;
  int n = sweep_points, votes_load = 0, votes_open = 0, votes_short = 0, votes_open_load = 0, es_bad = 0;
  for (int i = 0; i < n; i++) {
    const float *o = cal_data[CAL_OPEN][i], *s = cal_data[CAL_SHORT][i], *l = cal_data[CAL_LOAD][i];
    if (!all) {
      float sum2 = (o[0] + s[0]) * (o[0] + s[0]) + (o[1] + s[1]) * (o[1] + s[1]);
      float dif2 = (o[0] - s[0]) * (o[0] - s[0]) + (o[1] - s[1]) * (o[1] - s[1]);
      if (sum2 <= 0.81f * dif2) continue;
      float mo2 = o[0] * o[0] + o[1] * o[1], ms2 = s[0] * s[0] + s[1] * s[1];
      if (s[0] * o[0] + s[1] * o[1] > 0 && mo2 < 4 * ms2 && ms2 < 4 * mo2) votes_open++;   // the same part twice
      else if (ms2 < mo2) votes_load++;                                // the SHORT reads far smaller: a load
      else votes_open_load++;                                          // the OPEN reads far smaller
    } else {
      float span2 = (o[0] - s[0]) * (o[0] - s[0]) + (o[1] - s[1]) * (o[1] - s[1]);
      float dopen = (l[0] - o[0]) * (l[0] - o[0]) + (l[1] - o[1]) * (l[1] - o[1]);
      float dshort = (l[0] - s[0]) * (l[0] - s[0]) + (l[1] - s[1]) * (l[1] - s[1]);
      if (dopen < dshort) {
        if (dopen < 0.0625f * span2) {
          float sum2 = (o[0] + s[0]) * (o[0] + s[0]) + (o[1] + s[1]) * (o[1] + s[1]);
          if (sum2 <= 0.16f * span2) votes_open++; else votes_open_load++;
        }
      }
      else if (dshort < 0.0625f * span2) votes_short++;
      float op0 = o[0] - l[0], op1 = o[1] - l[1], sp0 = s[0] - l[0], sp1 = s[1] - l[1];
      if ((op0 + sp0) * (op0 + sp0) + (op1 + sp1) * (op1 + sp1) >
          (op0 - sp0) * (op0 - sp0) + (op1 - sp1) * (op1 - sp1)) es_bad++;
    }
  }
  int half = n / 2;
  if (!n) return 0;
  if (!all) {
    if (votes_open_load > half) { if (x == 0) return 3; U.cal_bad = 1; return 4; }   // the OPEN reads like a LOAD
    if (votes_load > half)      { if (x == 1) return 3; U.cal_bad = 2; return 4; }   // the SHORT does
    if (votes_open > half) return x == 1 ? 1 : 2;                      // the one just measured reads like the other
    return 0;
  }
  if (votes_open + votes_open_load > half) {                           // the LOAD reads like the OPEN
    if (x == 2 && votes_open >= votes_open_load) return 1;
    U.cal_bad = 7; return 4;                                           // which of the two was wrong is not known
  }
  if (votes_short > half) { if (x == 2) return 2; U.cal_bad = 6; return 8; }
  if (es_bad > half) { U.cal_bad = 3; return 5; }
  return 0;
}
// The soft key that measures the parts in cal_bad again
static const char *dt_redo_key(void) { return (U.cal_bad & 1) ? "REDO OPEN" : (U.cal_bad & 2) ? "REDO SHORT" : "REDO LOAD"; }
#endif

#ifndef DT_V2
// Where "This band only" saves; the preset ranges keep slots 0 to DT_CAL_PRESETS - 1. It used to
// be DT_CAL_PRESETS + (band & 3), so 40m, 2m, 23cm and Airband shared one slot, and the first
// band calibration usually replaced the stock calibration the import had just put there.
// Then one brought in was replaced only as a last resort, but a stock unit with four or more
// calibrations has every band slot imported, so each band calibration replaced the one before.
// Now: the same range calibrated again goes back into its own slot; otherwise a free slot, then
// a starter, then one brought in (imported or from the card), the narrowest first so a wide
// factory calibration goes last. When every band slot holds a band calibration made here, a
// preset's slot comes next if its brought-in calibration is used by no band: one that ranks above
// it covers its whole range (a calibration made here always does). Calibrating that preset asks
// first (dt_cal_start). Last, a band calibration made here, the old fixed slot first.
_Static_assert(SAVEAREA_MAX > DT_CAL_PRESETS, "a slot for This band only");
// (DT_CAL_WIDE below: the accurate ranges' slots. It is DT_CAL_PRESETS except with Everything.)
static bool dt_cal_brought(const properties_t *p) { return p->_reserved == DT_CAL_IMPORTED || p->_reserved == DT_CAL_FROM_SD; }
static int dt_band_only_slot(freq_t lo, freq_t hi) {
  int free_id = -1, starter = -1, brought = -1, unused = -1, own = -1;
  freq_t span = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    const properties_t *p = get_properties(id);
    bool cal = p && (p->_cal_status & CALSTAT_APPLY);
    if (cal && p->_cal_frequency0 == lo && p->_cal_frequency1 == hi) return id;
    if (id < DT_CAL_WIDE) {
      if (unused < 0 && cal && dt_cal_brought(p) && dt_cal_slot_for(p->_cal_frequency0, p->_cal_frequency1) != id) unused = id;
      continue;
    }
#ifdef DT_CAL_EVERYTHING
    // Everything's slot is a band's slot until Everything is calibrated: nobody who does not use
    // it loses a slot to it. Once it is there, no band calibration takes its place.
    if (id == dt_cal_ranges[DT_CAL_WIDE].slot && cal && p->_cal_frequency0 == dt_cal_ranges[DT_CAL_WIDE].lo &&
        p->_cal_frequency1 == dt_cal_ranges[DT_CAL_WIDE].hi) continue;
#endif
    if (!cal) { if (free_id < 0) free_id = id; continue; }
    freq_t w = p->_cal_frequency1 - p->_cal_frequency0;
    if (p->_reserved == DT_CAL_STARTER) { if (starter < 0) starter = id; }
    else if (dt_cal_brought(p)) { if (brought < 0 || w < span) { brought = id; span = w; } }
    else if (own < 0 || id == DT_CAL_WIDE + (dt_band & 3)) own = id;
  }
  return free_id >= 0 ? free_id : starter >= 0 ? starter : brought >= 0 ? brought : unused >= 0 ? unused : own;
}
#endif

static void dt_cal_advance(void) {
  U.cal_warn = 0;
  U.cal_done |= 1 << U.cal_step;
#ifdef DT_LITEVNA
  if (U.cal_done != 7) {                           // any order: on to the next part that is still missing
    do U.cal_step = (U.cal_step + 1) % 3; while ((U.cal_done >> U.cal_step) & 1);
    U.dirty = true; return;
  }
#else
  if (U.cal_step < 2) { U.cal_step++; U.dirty = true; return; }
#endif
  // All three done: compute and save
#ifdef DT_DEEPVNA
  if (U.cal_done != 7 || !cal_done()) { U.cal_done &= ~(1u << U.cal_step); U.cal_warn = 7; U.dirty = true; return; }
#else
  cal_done();
#endif
  dt_cal_repair();                           // spikes where the generator changes mode
#ifdef DT_V2
  int slot = U.cal_range < DT_CAL_PRESETS ? dt_cal_ranges[U.cal_range].slot : DT_CAL_BAND_SLOT;
#else
  int slot = U.cal_range < DT_CAL_PRESETS ? dt_cal_ranges[U.cal_range].slot : dt_band_only_slot(cal_frequency0, cal_frequency1);
#endif
  current_props._reserved = 0;               // a new calibration is never "imported"
#ifdef DT_DEEPVNA
  U.cal_save_bad = caldata_save(slot) != 0 || !dt_osl_saved_matches(slot);
  if (U.cal_save_bad) dt_osl_abort();
  else dt_osl_commit();
  U.have = false; U.tune_have = 0; dt_sweep_fresh = false;
#else
  U.cal_save_bad = caldata_save(slot) != 0 || !caldata_verify(slot);
#endif
  if (U.cal_save_bad) DT_LOG("cal save %d did not verify", slot);
#ifdef DT_CAL_EVERYTHING
  // A whole range replaces the older calibrations made here inside it (dt_cal_start() named them):
  // only now, with the new one saved and read back. (One of them in this range's own slot is
  // gone already: the save went over it.)
  for (int id = 0; id < SAVEAREA_MAX && !U.cal_save_bad; id++)
    if (id != slot && (U.cal_inner >> id & 1)) caldata_clear(id);
  U.cal_inner = 0;
#endif
#ifdef DT_S21
  // PORT 2: the THRU step comes next, and may be skipped. The calibration is complete and saved
  // already, so skipping it (or switching off here) loses nothing.
  if (!U.cal_save_bad) { U.thru_slot = (int8_t)slot; U.thru_ret = 0; U.cal_step = 3; U.dirty = true; return; }
#endif
  dt_go(V_CAL_DONE, 0);
}

// START on "This band only": if the slot it will save to holds a calibration another band is
// using, name that band and wait for START again (a tap on the row counts as START). Recalibrating
// the same band, a free slot, or a calibration no other band uses start at once. A preset asks the
// same only for a calibration made here outside its range: one This band only put in its slot.
// DT-2.0: an accurate range (HF ALL, VHF/UHF, LoRa/33cm) also names the calibrations made here
// inside it, which it replaces (dt_cal_inside), and waits for START again.
#ifdef DT_CAL_EVERYTHING
// The calibrations made on this unit for a narrower range inside lo..hi: their slots, one bit
// each. A band with its own older calibration keeps using it after its whole range is calibrated
// again (the narrowest wins), with the cable and adapters of that day, and its readings then
// differ from its neighbors' for no reason anyone can see. So HF ALL, VHF/UHF and LoRa/33cm
// replace them, and say so first. Everything does not: it is the rough one, used only where
// nothing else reaches. One brought in from the card or the stock firmware is left alone: a
// calibration made here already wins over it.
_Static_assert(SAVEAREA_MAX <= 8, "one bit per slot in a uint8_t");
static uint8_t dt_cal_inside(freq_t lo, freq_t hi) {
  uint8_t mask = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    const properties_t *p = get_properties(id);
    if (p && (p->_cal_status & CALSTAT_APPLY) && !p->_reserved && p->_cal_frequency0 >= lo && p->_cal_frequency1 <= hi &&
        (p->_cal_frequency0 != lo || p->_cal_frequency1 != hi))
      mask |= (uint8_t)(1 << id);
  }
  return mask;
}
#endif

static void dt_cal_start(uint8_t range) {
#ifdef DT_CAL_EVERYTHING
  uint8_t inside = range < DT_CAL_WIDE ? dt_cal_inside(dt_cal_ranges[range].lo, dt_cal_ranges[range].hi) : 0;
#endif
  if (!U.cal_armed) {
    freq_t lo, hi;
    int s;
    if (range < DT_CAL_PRESETS) { lo = dt_cal_ranges[range].lo; hi = dt_cal_ranges[range].hi; s = dt_cal_ranges[range].slot; }
    else {                                         // the row is there only with a band chosen
      dt_view_range(dt_band, &lo, &hi);
#ifdef DT_V2
      s = DT_CAL_BAND_SLOT;
#else
      s = dt_band_only_slot(lo, hi);
#endif
    }
    const properties_t *p = get_properties(s);   // a slot without CALSTAT_APPLY is no band's: n stays 0
#ifdef DT_CAL_EVERYTHING
    if (p && range == DT_CAL_WIDE && p->_reserved == DT_CAL_STARTER) p = NULL;   // Everything over a starter in its slot: no question
#endif
    if (p && (DT_CAL_EXACT(range) ? p->_cal_frequency0 != lo || p->_cal_frequency1 != hi
                                  : p->_reserved == 0 && (p->_cal_frequency0 < lo || p->_cal_frequency1 > hi))) {
      int n = 0, first = 0, skip = range < DT_CAL_PRESETS ? -1 : dt_band;   // a preset is no band's
      for (int b = 0; b < DT_BANDS_ALL; b++)       // (the custom range counts as a band here)
        if (b != skip && dt_band_cal_slot(b) == s && !n++) first = b;
      if (n) {
        strcpy(dt_cal_warn, "Replaces what "); strcat(dt_cal_warn, dt_bands[first].name);
        strcat(dt_cal_warn, n > 1 ? " and others use" : " uses");
        strcat(dt_cal_warn, ". START again.");
        U.cal_armed = 1; U.dirty = true; return;
      }
    }
  }
#ifdef DT_CAL_EVERYTHING
  if (inside && U.cal_armed < 2) {                 // name one, count the rest, and wait for START again
    int n = 0;
    const char *name = "older";                    // one no band has as its own: made for a custom range since changed
    for (int id = 0; id < SAVEAREA_MAX; id++) n += inside >> id & 1;
    for (int b = DT_BANDS_ALL - 1; b >= 0; b--) {
      freq_t lo, hi;
      dt_view_range(b, &lo, &hi);
      int sl = hi > lo ? dt_cal_slot_for(lo, hi) : -1;
      const properties_t *q = sl >= 0 ? get_properties(sl) : NULL;
      if (q && (inside >> sl & 1) && q->_cal_frequency0 == lo && q->_cal_frequency1 == hi) name = dt_bands[b].name;
    }
    char *w = dt_cal_warn;                         // "Replaces your 20m calibration and 2 more. START again."
    strcpy(w, "Replaces your "); strcat(w, name); strcat(w, " calibration");
    if (n > 1) { strcat(w, " and "); dt_fmt_uint(w + strlen(w), (uint32_t)(n - 1)); strcat(w, " more"); }
    else strcat(w, " too");
    strcat(w, ". START again.");
    U.cal_armed = 2; U.dirty = true; return;
  }
#endif
  U.cal_armed = 0;
  dt_cal_begin(range);
#ifdef DT_CAL_EVERYTHING
  U.cal_inner = inside;
#endif
}

#ifdef DT_CAL_EVERYTHING
// The calibration made on this unit that row i of Calibrate stands for (its slot), or -1: a range
// calibrated here, in its own slot, or for This band only the band's own calibration. It is what
// the row shows in green, and what CLEAR removes.
static int dt_cal_row_slot(int i) {
  freq_t lo, hi;
  int sl;
  if (i < DT_CAL_PRESETS) { lo = dt_cal_ranges[i].lo; hi = dt_cal_ranges[i].hi; sl = dt_cal_ranges[i].slot; }
  else {
    if (dt_band < 0) return -1;
    dt_view_range(dt_band, &lo, &hi);
    sl = dt_cal_slot_for(lo, hi);
  }
  const properties_t *p = sl >= 0 ? get_properties(sl) : NULL;
  return p && (p->_cal_status & CALSTAT_APPLY) && !p->_reserved && p->_cal_frequency0 == lo && p->_cal_frequency1 == hi ? sl : -1;
}

// CLEAR on Calibrate: remove the highlighted row's calibration, on the second press. A band that
// used it then uses the next one that covers it (20m with its own calibration cleared: HF ALL),
// and a range left with nothing gets its starter back.
static void dt_cal_clear(void) {
  int sl = dt_cal_row_slot(U.sel);
  U.cal_armed = 0;
  U.dirty = true;
  if (sl < 0) return;
  if (!U.clr_armed) { U.clr_armed = 1; return; }
  U.clr_armed = 0;
  caldata_clear(sl);
#ifndef DT_V2
  dt_install_starters();
#endif
  if (dt_band >= 0) dt_select_band(dt_band);       // what was in use may be the one just removed
  else { int any = dt_any_cal_slot(); if (any >= 0) load_properties(any); else cal_status &= ~CALSTAT_APPLY; }
  U.have = false;
}
#endif

// The SHORT step showed the OPEN was really a LOAD: back to step 1
static void dt_cal_redo_open(void) {
#ifdef DT_LITEVNA
  // Only the parts that were wrong (cal_bad), the others stay measured; the first of them is next
  uint8_t bad = U.cal_bad & 7 ? U.cal_bad & 7 : 7;
  U.cal_done &= ~bad; U.cal_warn = 0;
  U.cal_step = (bad & 1) ? 0 : (bad & 2) ? 1 : 2;
#else
  U.cal_step = 0; U.cal_done = 0; U.cal_warn = 0;
#endif
#ifdef DT_DEEPVNA
  cal_status = 0;
#endif
  U.dirty = true;
}

#ifdef DT_S21
static void dt_thru_measure(void);
#endif
static void dt_cal_measure(void) {
#ifdef DT_S21
  if (U.cal_step == 3) { dt_thru_measure(); return; }
#endif
  U.cal_busy = 1; U.cal_warn = 0;
  dt_render();                                     // show "measuring" first
  last_button = 0;
#ifdef DT_DEEPVNA
  bool ok = cal_collect(dt_cal_type[U.cal_step]);
  U.cal_busy = 0;
  if (!ok) { U.cal_warn = 6; U.dirty = true; return; }
#else
  cal_collect(dt_cal_type[U.cal_step]);
  U.cal_busy = 0;
#endif
#ifdef DT_LITEVNA
  U.cal_warn = dt_cal_check_any(U.cal_step);
#else
  U.cal_warn = dt_cal_check(U.cal_step);
#endif
  if (!U.cal_warn) dt_cal_advance();
  U.dirty = true;
}

//------------------------------------------------------------------------------
// Multi-band scan: each band of the group, with its own saved calibration
//------------------------------------------------------------------------------
static void dt_multi_reset(void) {
  int n = dt_groups[U.multi_group].count;
  U.multi_n = n > DT_MULTI_MAX ? DT_MULTI_MAX : n;
  for (int i = 0; i < U.multi_n; i++) U.multi_state[i] = 0;
}

//------------------------------------------------------------------------------
// Cable Check: sweep with the HF calibration (long cables, loss at 28 MHz), with
// the VHF/UHF one for short cables (finer) and loss at 146 MHz, and with the
// LoRa one, when there is one, for loss at 868 and 915 MHz
//------------------------------------------------------------------------------
// Loss at every table band, and the band in use, that this sweep covers
static void dt_cable_losses(void) {
  for (int i = 0; i < DT_LOSS_TBL; i++)
    if (dt_loss_tbl[i].f >= frequency0 && dt_loss_tbl[i].f <= frequency1) U.cab_tbl[i] = dt_cable_loss_at(dt_loss_tbl[i].f);
  if (dt_band >= 0) {
    freq_t f = dt_band_center(dt_band);
    if (f >= frequency0 && f <= frequency1) { U.cab_loss_band = dt_cable_loss_at(f); U.cab_band = dt_band; }
  }
}

#ifdef DT_PORT_EXT
static void dt_cable_measure_run(void);
static void dt_cable_measure(void) { dt_ext_hold = true; dt_cable_measure_run(); dt_ext_hold = false; }   // the cable itself, not minus an extension
static void dt_cable_measure_run(void) {
#else
static void dt_cable_measure(void) {
#endif
  int sa = dt_cal_slot_for(3000000, 28000000), sb = dt_cal_slot_for(50000000, 200000000);
  int sc = dt_cal_slot_for(860000000, 930000000);
  if (sc == sa || sc == sb) sc = -1;              // already swept
  U.cab.flags = 0; U.cab_loss_hf = U.cab_loss_vhf = U.cab_loss_band = -1; U.cab_band = -1;
  for (int i = 0; i < DT_LOSS_TBL; i++) U.cab_tbl[i] = -1;
  U.cab_nocal = sa < 0 && sb < 0 && sc < 0;
  if (U.cab_nocal) { U.dirty = true; return; }
  U.cab_busy = 1;
  dt_render();
  dt_cable_t a = {0}, b = {0}, c = {0};
  if (sa >= 0) {
#ifdef DT_DEEPVNA
    if (load_properties(sa) != 0) goto cable_failed;
#else
    load_properties(sa);
#endif
    dt_sweep_now(cal_frequency0, cal_frequency1, SWEEP_POINTS_MAX);
#ifdef DT_DEEPVNA
    if (!dt_sweep_fresh) goto cable_failed;
#endif
    dt_cable_analyze(&a, 3600000, 28000000);
    if (!(a.flags & DT_CABLE_LOADED)) { U.cab_loss_hf = a.loss_hi; dt_cable_losses(); }
  }
  float len_a = DT_C_MPS * 0.66f * a.delay / 2;
  if (sb >= 0) {
#ifdef DT_DEEPVNA
    if (load_properties(sb) != 0) goto cable_failed;
#else
    load_properties(sb);
#endif
    dt_sweep_now(cal_frequency0, cal_frequency1, SWEEP_POINTS_MAX);
#ifdef DT_DEEPVNA
    if (!dt_sweep_fresh) goto cable_failed;
#endif
    dt_cable_analyze(&b, 50000000, 146000000);
    if (!(b.flags & DT_CABLE_LOADED)) { U.cab_loss_vhf = b.loss_hi; dt_cable_losses(); }
  }
  if (sc >= 0) {                                  // LoRa: loss only (too fine to follow long cables)
#ifdef DT_DEEPVNA
    if (load_properties(sc) != 0) goto cable_failed;
#else
    load_properties(sc);
#endif
    dt_sweep_now(cal_frequency0, cal_frequency1, SWEEP_POINTS_MAX);
#ifdef DT_DEEPVNA
    if (!dt_sweep_fresh) goto cable_failed;
#endif
    dt_cable_analyze(&c, 868000000, 915000000);
    if (!(c.flags & DT_CABLE_LOADED)) dt_cable_losses();
  }
  // Short cables: the VHF sweep turns the phase further, so it is finer.
  // Long ones: only the HF sweep can follow the phase without skipping turns.
  bool a_ok = (a.flags & DT_CABLE_VALID) && !(a.flags & DT_CABLE_ALIAS);
  bool b_ok = (b.flags & DT_CABLE_VALID) && !(b.flags & DT_CABLE_ALIAS);
  U.cab = b_ok && (!a_ok || len_a < 15.0f) ? b : a_ok ? a : (a.flags ? a : b.flags ? b : c);
#ifdef DT_DEEPVNA
  goto cable_finish;
cable_failed:
  memset(&U.cab, 0, sizeof U.cab);
  U.cab_nocal = 2;
  U.cab_loss_hf = U.cab_loss_vhf = U.cab_loss_band = -1; U.cab_band = -1;
  for (int i = 0; i < DT_LOSS_TBL; i++) U.cab_tbl[i] = -1;
cable_finish:
#endif
  U.cab_busy = 0;
  last_button = 0;
  if (dt_band >= 0) dt_select_band(dt_band);
  else { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
  U.dirty = true;
  DT_LOG("cable flags %x delay %d ps", U.cab.flags, (int)(U.cab.delay * 1e12f));
}

static void dt_vf_clear(void) {
  DT_CFG_FLAGS &= (uint8_t)~(DT_FLAG_VF_CUSTOM | DT_FLAG_VF_B4);
  DT_CFG_BAND &= (uint8_t)~DT_BAND_VF_MASK;
}

static void dt_vf_save(int hh) {
  if (hh < 0) hh = 0;
  if (hh > 99) hh = 99;
  DT_CFG_THEME = (uint8_t)((DT_CFG_THEME & 0x0F) | ((hh & 0x0F) << 4));
  if (hh & 0x10) DT_CFG_FLAGS |= DT_FLAG_VF_B4; else DT_CFG_FLAGS &= (uint8_t)~DT_FLAG_VF_B4;
  DT_CFG_FLAGS |= DT_FLAG_VF_CUSTOM;
  uint8_t band = (uint8_t)(DT_CFG_BAND & (uint8_t)~DT_BAND_VF_MASK);
  if (hh & 0x20) band |= 0x20;
  if (hh & 0x40) band |= 0x40;
  DT_CFG_BAND = band;
  dt_save_config();
}

static void dt_coax_set(int c) {
  if (c < 0 || c >= DT_COAX_COUNT) return;
  if (!dt_vf_on() && c == DT_COAX_IDX) return;
  dt_vf_clear();
  DT_CFG_THEME = (uint8_t)((DT_CFG_THEME & 0x0F) | (c << 4));
  dt_save_config();
}

static void dt_coax_open(void) {
  if (U.cab_busy) return;
  U.cab_pick = 1;
  U.vf_edit = 0;
  U.cab_pick_sel = dt_vf_on() ? 0 : DT_COAX_IDX;   // the saved nibble is not a cable while custom is on
  U.dirty = true;
}

static void dt_coax_close(void) {
  U.cab_pick = 0;
  U.dirty = true;
}

static void dt_coax_choose(int c) {
  U.cab_pick = 0;
  U.vf_edit = 0;
  dt_coax_set(c);
  U.dirty = true;
}

// Custom velocity factor: the box shows a fixed "0." and two blank digits.
static void dt_vf_open(void) {
  U.vf_edit = 1;
  U.vf_n = 0;
  U.vf_d0 = 0;
  U.vf_d1 = 0;
  U.vf_key = 0;
  U.vf_err = 0;
  U.dirty = true;
}

static void dt_vf_digit(int d) {
  U.vf_err = 0;
  if (U.vf_n >= 2) return;                 // both digits are in: backspace first
  if (U.vf_n == 0) U.vf_d0 = (uint8_t)d;
  else U.vf_d1 = (uint8_t)d;
  U.vf_n++;
  U.dirty = true;
}

static void dt_vf_bs(void) {
  U.vf_err = 0;
  if (U.vf_n > 0) U.vf_n--;
  U.dirty = true;
}

static void dt_vf_commit(void) {
  if (U.vf_n == 0) {                       // nothing typed: keep the cable already chosen
    U.vf_edit = 0;
    U.cab_pick = 0;
    U.vf_err = 0;
    U.dirty = true;
    return;
  }
  if (U.vf_n < 2) { U.vf_err = 1; U.dirty = true; return; }
  if (U.vf_d0 * 10 + U.vf_d1 < DT_VF_MIN) { U.vf_err = 2; U.dirty = true; return; }   // no real coax is that slow
  dt_vf_save(U.vf_d0 * 10 + U.vf_d1);
  U.vf_edit = 0;
  U.cab_pick = 0;
  U.vf_err = 0;
  U.dirty = true;
}

// Keypad order: 1 2 3 / 4 5 6 / 7 8 9 / backspace 0 OK
static void dt_vf_fire(int key) {
  static const int8_t act[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, -1, 0, -2};
  if (key < 0 || key > 11) return;
  U.vf_key = (uint8_t)key;
  int v = act[key];
  if (v >= 0) dt_vf_digit(v);
  else if (v == -1) dt_vf_bs();
  else dt_vf_commit();
}

static void dt_vf_nudge(int dir) {
  int hh = dt_vf_hh() + (dir > 0 ? 1 : -1);
  if (hh < DT_VF_MIN || hh > 99 || hh == dt_vf_hh()) { U.dirty = true; return; }
  dt_vf_save(hh);
  U.dirty = true;
}

#ifndef DT_SCAN_BEGIN       // a port can let a touch or press stop the multi-band scan (LiteVNA 64 does)
#define DT_SCAN_BEGIN()   ((void)0)
#define DT_SCAN_STOPPED() 0
#define DT_SCAN_END()     ((void)0)
#define DT_SCAN_TAKEN(x, y) 0
#endif
static void dt_multi_scan(void) {
  int first = dt_groups[U.multi_group].first;
  int loaded = -1;
  dt_multi_reset();
  U.multi_busy = 1;
  DT_SCAN_BEGIN();
  for (int i = 0; i < U.multi_n; i++) {
    if (DT_SCAN_STOPPED()) break;                    // a touch or press: the rest is not scanned
    int b = first + i, slot = dt_band_cal_slot(b);
    if (slot < 0) { U.multi_state[i] = 2; continue; }
    U.multi_state[i] = 3;
    dt_render();
#ifdef DT_DEEPVNA
    if (slot != loaded && load_properties(slot) != 0) { loaded = -1; U.multi_state[i] = 4; continue; }
    loaded = slot;
#else
    if (slot != loaded) { load_properties(slot); loaded = slot; }
#endif
    dt_sweep_now(dt_band_lo(b), dt_band_hi(b), 51);
    if (DT_SCAN_STOPPED()) { U.multi_state[i] = 0; break; }   // cut short: no reading for this band
#ifdef DT_DEEPVNA
    if (!dt_sweep_fresh) { U.multi_state[i] = 4; continue; }
#endif
    int imin = 0;
    float smin = INFINITY;
    for (int k = 0; k < sweep_points; k++) {
      float s = dt_swr_point(k);
      if (s < smin) { smin = s; imin = k; }
    }
    U.multi_swr[i] = smin;
    U.multi_f[i] = getFrequency(imin);
    U.multi_state[i] = 1;
  }
  DT_SCAN_END();
  U.multi_busy = 0;
  last_button = 0;
  // Back to the band in use, if any, so Antenna Check carries on where it was
  if (dt_band >= 0) dt_select_band(dt_band);
  U.dirty = true;
}

#ifdef DT_LITEVNA
// Which Bands Fit?: one sweep of every band that has a calibration (the RC / FPV copies of the LoRa bands left out),
// the best SWR of each, kept best first; the services of the country are rated first, at their frequency (a range:
// its worst SWR). 12 rows at most. A band without a calibration is not rated, only counted.
static void dt_fit_put(uint8_t id, uint16_t s, uint8_t idx, int from) {       // insert at its place, rows from..; the worst falls off the end
  int n = U.fit_n;
  int at = from;
  while (at < n && U.fit_s[at] <= s) at++;
  if (at >= DT_FIT_MAX) return;
  if (n < DT_FIT_MAX) n++;
  for (int j = n - 1; j > at; j--) { U.fit_s[j] = U.fit_s[j - 1]; U.fit_i[j] = U.fit_i[j - 1]; U.fit_b[j] = U.fit_b[j - 1]; }
  U.fit_s[at] = s; U.fit_i[at] = idx; U.fit_b[at] = id; U.fit_n = (uint8_t)n;
}
// Bands that this region does not have: 1.25m and 33cm (Region 2 only), MURS and GMRS / FRS (USA and Canada). Left out of the
// lists and the scan; the band numbers, and so every saved result and calibration, stay as they are.
static bool dt_band_hidden(int b) {
  if (dt_itu == DT_ITU_R2) return false;
  return b == 12 || b == 14 || b == 20 || b == 22;
}
static void dt_fit_scan(void) {
  int loaded = -1, ns = U.fit_grp ? 0 : dt_svcg_n(0);        // one group: its bands only, in the order of the list
  if (ns > 8) ns = 8;
  U.fit_n = 0; U.fit_nocal = 0; U.fit_top = 0; U.fit_done = 0;
  { int gl = U.fit_grp ? dt_groups[U.fit_grp - 1].first + dt_groups[U.fit_grp - 1].count : DT_BAND_COUNT;
#ifdef DT_BAND_RC_FIRST
    if (!U.fit_grp) gl = DT_BAND_RC_FIRST;
#endif
    int c = ns; for (int b = U.fit_grp ? dt_groups[U.fit_grp - 1].first : 0; b < gl; b++) if (!dt_band_hidden(b)) c++;
    U.fit_all = (uint8_t)c; }
  U.multi_busy = 1;
  DT_SCAN_BEGIN();
  for (int i = 0; i < ns; i++) {                            // the services of group 0 first: each on its own, at its frequency or over its range
    int at = U.fit_n++; U.fit_b[at] = (uint8_t)(0x80 | i); U.fit_s[at] = 0xFFFF; U.fit_i[at] = 0; U.fit_done++;   // no calibration until measured
    if (DT_SCAN_STOPPED()) continue;
    const dt_svc_t *v = dt_svcg_at(0, i);
    freq_t fk = (freq_t)v->khz * 1000, lo = v->lo ? (freq_t)v->lo * 1000 : fk - fk / 100, hi = v->lo ? (freq_t)v->hi * 1000 : fk + fk / 100;
    int slot = dt_cal_slot_for(lo, hi);
    if (slot < 0) continue;
    dt_render();
    if (slot != loaded) { load_properties(slot); loaded = slot; }
    dt_sweep_now(lo, hi, 51);
    if (DT_SCAN_STOPPED()) continue;
    float w = 0, bd = 1e30f;
    for (int k = 0; k < sweep_points; k++) {
      float sw = dt_swr_point(k);
      if (v->lo) { if (sw > w) w = sw; }                   // the worst of the range
      else { freq_t f = getFrequency(k), d = f > fk ? f - fk : fk - f; if ((float)d < bd) { bd = (float)d; w = sw; } }
    }
    U.fit_s[at] = !(w == w) || w > 99.0f ? 9900 : (uint16_t)(w * 100.0f + 0.5f);
  }
#ifdef DT_BAND_RC_FIRST
  int last = DT_BAND_RC_FIRST;
#else
  int last = DT_BAND_COUNT;
#endif
  if (U.fit_grp) last = dt_groups[U.fit_grp - 1].first + dt_groups[U.fit_grp - 1].count;   // the RC / FPV group lies past the end of the all-bands scan
  for (int b = 0; b < last; b++) {
    if (DT_SCAN_STOPPED()) break;
    if (dt_band_hidden(b)) continue;
    if (U.fit_grp && (b < dt_groups[U.fit_grp - 1].first || b >= dt_groups[U.fit_grp - 1].first + dt_groups[U.fit_grp - 1].count)) continue;
    U.fit_done++;
    int slot = dt_band_cal_slot(b);
    if (slot < 0) { U.fit_nocal++; continue; }
    dt_render();
    if (slot != loaded) { load_properties(slot); loaded = slot; }
    dt_sweep_now(dt_band_lo(b), dt_band_hi(b), 51);
    if (DT_SCAN_STOPPED()) break;
    int imin = 0;
    float smin = INFINITY;
    for (int k = 0; k < sweep_points; k++) { float sw = dt_swr_point(k); if (sw < smin) { smin = sw; imin = k; } }
    if (!(smin < 99.0f)) smin = 99.0f;
    uint16_t s = (uint16_t)(smin * 100.0f + 0.5f);
    if (U.fit_grp) {                                         // a group keeps the order of its list
      if (U.fit_n < DT_FIT_MAX) { int at = U.fit_n++; U.fit_b[at] = (uint8_t)b; U.fit_s[at] = s; U.fit_i[at] = (uint8_t)imin; }
    } else dt_fit_put((uint8_t)b, s, (uint8_t)imin, ns);     // best first, after the services
  }
  DT_SCAN_END();
  U.multi_busy = 0;
  last_button = 0;
  if (dt_band >= 0) dt_select_band(dt_band);
  U.sel = 0; U.dirty = true;
}
// One band's sweep: every point where the reactance crosses zero upwards (series resonance) with a resistance under 400 ohm
// (a folded dipole is about 300; a parallel resonance crosses downwards and is never listed). Frequency, R and SWR are
// interpolated between the two points. A hit within 0.2 percent of one already listed (bands that overlap) is the same one.
// The list holds DT_LIST_MAX rows: when it is full the one with the worst SWR makes room, res_tot counts them all.
static void dt_resl_add(uint8_t b, freq_t f, float r, float sw, int tol) {
  for (int i = 0; i < U.res_n; i++) {                        // two hits that close are one: the one with the better SWR stays
    freq_t d = f > U.res_f[i] ? f - U.res_f[i] : U.res_f[i] - f;
    if (d < f / tol) {
      if (sw < U.res_swr[i] && tol != 50) { U.res_f[i] = f; U.res_b[i] = b; U.res_r[i] = (uint16_t)(r + 0.5f); U.res_swr[i] = sw; }
      return;
    }
  }
  U.res_tot++;
  int n = U.res_n;
  if (n >= DT_LIST_MAX) {
    int w = 0;
    for (int i = 1; i < n; i++) if (U.res_swr[i] > U.res_swr[w]) w = i;
    if (U.res_swr[w] <= sw) return;
    n = w;
  } else U.res_n++;
  U.res_f[n] = f; U.res_b[n] = b; U.res_r[n] = (uint16_t)((uint16_t)(r + 0.5f) | (tol == 50 ? 0x8000 : 0)); U.res_swr[n] = sw;   // r bit 15: a dip of the SWR, no resonance
}
// 6cm (5.65-5.85 GHz) is scanned from 5.15 GHz, the start of the 5 GHz WLAN range, where such antennas resonate. Only when a
// calibration covers all of that (it then is the one measured with); otherwise the band as it is, never an uncalibrated reading.
static void dt_res_lo(int b, freq_t *lo, int *slot) {
#ifdef DT_BAND_MW_FIRST
  if (b == DT_BAND_MW_FIRST + 2 && *lo > 5150000000ULL) {
    int sw = dt_cal_slot_for(5150000000ULL, dt_band_hi(b));
    if (sw >= 0) { *lo = 5150000000ULL; *slot = sw; }
  }
#endif
}
static void dt_resl_find(uint8_t b) {
  int cross = 0;
  for (int k = 0; k + 1 < sweep_points; k++) {
    float x0 = reactance(k, measured[0][k]), x1 = reactance(k + 1, measured[0][k + 1]);
    if (!(x0 < 0 && x1 >= 0)) continue;
    float t = -x0 / (x1 - x0);
    float r = resistance(k, measured[0][k]) * (1 - t) + resistance(k + 1, measured[0][k + 1]) * t;
    if (!(r >= 0 && r < 400.0f)) continue;
    float sw = swr(k, measured[0][k]) * (1 - t) + swr(k + 1, measured[0][k + 1]) * t;
    freq_t f0 = getFrequency(k), f1 = getFrequency(k + 1);
    cross++;
    dt_resl_add(b, f0 + (freq_t)((float)(f1 - f0) * t), r, !(sw == sw) || sw > 99.0f ? 99.0f : sw, 100);
  }
  // A good match with no sign change of the reactance anywhere in the band (a wide antenna on a high band): the one deepest SWR dip,
  // when it is 2 or better. A band with a resonance needs none, and ripples are never listed one by one.
  int kb = 0; float sb = 2.0f;
  if (!cross) for (int k = 1; k + 1 < sweep_points; k++) {
    float s0 = swr(k - 1, measured[0][k - 1]), s1 = swr(k, measured[0][k]), s2 = swr(k + 1, measured[0][k + 1]);
    if (s1 <= sb && s1 <= s0 && s1 < s2) { sb = s1; kb = k; }
  }
  if (kb) dt_resl_add(b, getFrequency(kb), resistance(kb, measured[0][kb]), sb, 50);
}
// Resonance List: every band that has its own calibration, one after the other (101 points each), the hits in order of frequency.
static void dt_res_scan(void) {
  int loaded = -1;
  U.res_n = 0; U.res_nocal = 0; U.res_tot = 0;
  U.multi_busy = 1;
  DT_SCAN_BEGIN();
#ifdef DT_BAND_RC_FIRST
  const int last = DT_BAND_RC_FIRST;
#else
  const int last = DT_BAND_COUNT;
#endif
  int done = 0;
  for (int b = 0; b < last; b++) {
    if (DT_SCAN_STOPPED()) break;
    if (dt_band_hidden(b)) continue;
    int slot = dt_band_cal_slot(b);
    if (slot < 0) continue;
    U.res_cur = (uint8_t)b; U.dirty = true;
    dt_render();
    if (slot != loaded) { load_properties(slot); loaded = slot; }
    { freq_t lo = dt_band_lo(b);
      dt_res_lo(b, &lo, &slot);                                // 6cm may start lower, where the loaded calibration reaches
      if (slot != loaded) { load_properties(slot); loaded = slot; }
      dt_sweep_now(lo, dt_band_hi(b), SWEEP_POINTS_MAX); }
    if (DT_SCAN_STOPPED()) break;
    dt_resl_find((uint8_t)b);
    done++;
  }
  DT_SCAN_END();
  U.multi_busy = 0;
  last_button = 0;
  if (!done && !U.res_n) U.res_nocal = 1;                 // no band has a calibration
  for (int i = 1; i < U.res_n; i++)                       // in order of frequency
    for (int j = i; j > 0 && U.res_f[j] < U.res_f[j - 1]; j--) {
      freq_t f = U.res_f[j]; U.res_f[j] = U.res_f[j - 1]; U.res_f[j - 1] = f;
      uint16_t r = U.res_r[j]; U.res_r[j] = U.res_r[j - 1]; U.res_r[j - 1] = r;
      float sw = U.res_swr[j]; U.res_swr[j] = U.res_swr[j - 1]; U.res_swr[j - 1] = sw;
      uint8_t bb = U.res_b[j]; U.res_b[j] = U.res_b[j - 1]; U.res_b[j - 1] = bb;
    }
  if (dt_band >= 0) dt_select_band(dt_band);
  U.sel = 0; U.dirty = true;
}
static void dt_res_open(void) { U.res_n = 0; U.res_nocal = 0; dt_go(V_RES, 0); dt_res_scan(); }
static void dt_fit_open(void) { U.fit_n = 0; U.fit_nocal = 0; U.fit_top = 0; dt_go(V_FIT, 0); dt_fit_scan(); }
static void dt_open_band(int b);
#ifdef DT_LITEVNA
// A screen with no calibration to measure with: on to Calibrate with the range that fits (0 HF ALL, 1 VHF/UHF),
// and when the steps are done, BACK is this screen again
static void dt_cal_from(uint8_t view, uint8_t range) {
  U.cal_ret = (uint8_t)(view
#ifdef DT_PORT_EXT
    | (view == V_CABLE && U.cab_ext ? 0x80 : 0)
#endif
  );
  dt_go(V_CAL_SETUP, range);
}
#endif
static void dt_fit_go(int r) {
#ifdef DT_LITEVNA
  if (r >= U.fit_n) { dt_cal_from(V_FIT, 0); return; }                            // the "not rated" line: calibrate, then back here
#else
  if (r >= U.fit_n) { dt_go(V_CAL_SETUP, 0); return; }                          // the "not rated" line: calibrate
#endif                          // the "not rated" line: calibrate
  uint8_t id = U.fit_b[r];
  if (id & 0x80) dt_goto_freq((freq_t)dt_svcg_at(0, id & 0x7F)->khz * 1000); else dt_open_band(id);
}
#endif

#ifdef DT_S21
//------------------------------------------------------------------------------
// PORT 2 (DT-2.0): Loss / Gain, Filter Check and Choke Check measure what gets
// from PORT 1 to PORT 2. They need a calibration with the THRU step.
//------------------------------------------------------------------------------
// The calibration the PORT 2 screen that is open uses: one with the THRU step (thru 1), or any,
// the one the THRU step would be added to (thru 0). -1: none. Loss / Gain and Filter Check work
// on the band in use; Choke Check on all of HF, 160m to 10m, whatever band is in use.
// Choke Check's group g (0 HF, 1 6m and 2m): its first row, the range it sweeps, its calibration
static int dt_choke_range(int g, freq_t *l, freq_t *h) {
  int a = g ? DT_CHOKE_HF : 0;
  *l = dt_band_lo(DT_CHOKE_FIRST + a);
  *h = dt_band_hi(DT_CHOKE_FIRST + (g ? DT_CHOKE_N : DT_CHOKE_HF) - 1);
  return a;
}
static int dt_choke_slot(int g, int thru) {
  freq_t l, h;
  dt_choke_range(g, &l, &h);
  return dt_s21_slot(l, h, l, h, thru);
}
static int dt_s21_cal(int thru) {
  freq_t l, h, wl, wh;
  if (U.view == V_CHOKE) return dt_choke_slot(U.sel >= DT_CHOKE_HF, thru);
  else {
    // The one that shows most of the wide sweep, so WIDE is wide; only Loss / Gain on the band
    // alone takes the finest one that covers the band (thru 0, the one to add the step to: the wide one).
    l = dt_band_lo(dt_band); h = dt_band_hi(dt_band);
    dt_s21_window(dt_band, !thru || U.view != V_CHART || U.s21_wide, &wl, &wh);
  }
  return dt_s21_slot(l, h, wl, wh, thru);
}
// 0 ready, 1 the band's calibration has no THRU step, 2 nothing calibrated covers the band
static uint8_t dt_s21_need(void) { return dt_s21_cal(1) >= 0 ? 0 : dt_s21_cal(0) >= 0 ? 1 : 2; }

// The live sweep of Loss / Gain for the band in use: the band as Antenna Check sweeps it, or
// wide, as far as the calibration reaches. Without a THRU step the band is left as it is.
static void dt_s21_setup(void) {
  freq_t l, h;
  U.s21_need = dt_s21_need();
  U.have = false; U.dirty = true;
  if (U.s21_need) return;
  load_properties(dt_s21_cal(1));
  dt_s21_window(dt_band, U.s21_wide, &l, &h);
  if (l < cal_frequency0) l = cal_frequency0;
  if (h > cal_frequency1) h = cal_frequency1;
  set_sweep_points(SWEEP_POINTS_MAX);
  set_sweep_frequency(ST_START, l);
  set_sweep_frequency(ST_STOP, h);
}

static void dt_choke_reset(void) {
  U.multi_n = DT_CHOKE_N > DT_MULTI_MAX ? DT_MULTI_MAX : DT_CHOKE_N;
  for (int i = 0; i < U.multi_n; i++) U.multi_state[i] = 0;
}

// Open a PORT 2 screen on the band in use: V_CHART (Loss / Gain), V_FILTER or V_CHOKE
static void dt_s21_open(uint8_t view) {
  if (dt_band < 0 && view != V_CHOKE) { dt_go(V_GROUPS, 0); return; }   // no band yet: pick one first, as the charts do
  if (view == V_CHART) {
    U.chart = DT_CHART_LOSS; U.chart_adv = 1; U.mk_set = 0;
    dt_go(V_CHART, 0);
    dt_s21_setup();
    return;
  }
  dt_go(view, 0);                                  // (first: leaving Loss / Gain puts the band back)
  U.s21_need = dt_s21_need();
  if (view == V_CHOKE) {
    dt_choke_reset();
#ifdef DT_CHOKE_JIG
    U.ck_step = U.ck_jig = U.ck_done = U.ck_err = 0; U.ck_jbad = U.ck_bad = 0;   // the leads may not be the same ones
#endif
  }
  // Filter Check rates the filter for the band in use: a result for another band is not this one's
  else if (U.fl_bl != dt_band_lo(dt_band) || U.fl_bh != dt_band_hi(dt_band)) U.fl_state = 0;
}

// The THRU step. It is added to a calibration that is complete and saved: the three steps just
// done, or an older one that a PORT 2 screen needs it in. PORT 1 joined to PORT 2 with a cable
// is measured over the calibration's own points and the calibration is saved again with it.
// The sweep is put on those points first: cal_collect() starts a new calibration on any other.
static void dt_thru_arm(void) {
  load_properties(U.thru_slot);
  set_sweep_points(cal_sweep_points);
  set_sweep_frequency(ST_START, cal_frequency0);
  set_sweep_frequency(ST_STOP, cal_frequency1);
}
static void dt_thru_open(uint8_t ret) {
  int slot = dt_s21_cal(0);
  if (slot < 0) return;
  dt_go(V_CAL_STEP, 0);
  U.thru_slot = (int8_t)slot; U.thru_ret = ret;
  dt_thru_arm();
  strcpy(dt_cal_name, dt_slot_name(slot));
  U.cal_step = 3; U.cal_done = 7; U.cal_warn = 0; U.cal_busy = 0;
}
// Out of the THRU step: back to the PORT 2 screen that asked for it, or on to the end of the
// calibration steps
static void dt_thru_leave(void) {
  uint8_t v = U.thru_ret;
  U.thru_ret = 0; U.cal_warn = 0;
  if (!v) { dt_go(V_CAL_DONE, 0); return; }
  if (dt_band >= 0) dt_select_band(dt_band);       // the band again as Antenna Check has it
  U.have = false;
  dt_s21_open(v);
}
static void dt_thru_skip(void) {
  load_properties(U.thru_slot);                    // the calibration as it was saved
  dt_thru_leave();
}
static void dt_thru_measure(void) {
  U.cal_busy = 1; U.cal_warn = 0;
  dt_render();                                     // show "measuring" first
  last_button = 0;
  cal_collect(CAL_THRU);
  U.cal_busy = 0;
  // PORT 2 hears next to nothing: the cable is not on both ports. Judged against the reflection
  // tracking term, which is as large as an OPEN reads on this unit at this frequency, so a weak
  // generator (above 900 MHz) is not taken for a missing cable.
  int n = sweep_points, weak = 0;
  for (int i = 0; i < n; i++) {
    const float *t = cal_data[CAL_THRU][i], *e = cal_data[ETERM_ER][i];
    if (t[0] * t[0] + t[1] * t[1] < 1e-3f * (e[0] * e[0] + e[1] * e[1])) weak++;
  }
  if (weak > n / 2) { dt_thru_arm(); U.cal_warn = 6; U.dirty = true; return; }   // not kept
  cal_done();
  dt_cal_repair();
  U.cal_save_bad = caldata_save(U.thru_slot) != 0 || !caldata_verify(U.thru_slot);
  if (U.cal_save_bad) U.thru_ret = 0;              // flash did not keep it: the end of the steps says so
  dt_thru_leave();
}

#ifdef DT_LITEVNA
// The row of Calibrate that holds the band in use: the range that reaches it, else This band only
// (first row with no band yet)
static int dt_cal_sel_for_band(void) {
  if (dt_band < 0) return 0;
  for (int i = 0; i < DT_CAL_WIDE; i++)
    if (dt_band_lo(dt_band) >= dt_cal_ranges[i].lo && dt_band_hi(dt_band) <= dt_cal_ranges[i].hi) return i;
  return DT_CAL_SEL_BAND;
}
#endif

// What a PORT 2 screen cannot work without: the THRU step, or first a calibration for the band
static void dt_s21_fix(uint8_t view) {
  if (U.s21_need == 1) { dt_thru_open(view); return; }
  int sel = view == V_CHOKE ? U.sel >= DT_CHOKE_HF : DT_CAL_SEL_BAND; // Choke Check: HF ALL or VHF/UHF
  for (int i = 0; view != V_CHOKE && i < DT_CAL_WIDE; i++)
    if (dt_band_lo(dt_band) >= dt_cal_ranges[i].lo && dt_band_hi(dt_band) <= dt_cal_ranges[i].hi) { sel = i; break; }
  dt_go(V_CAL_SETUP, sel);
}

// The mean over lo..hi of the sweep in memory, in dB (five points)
static float dt_s21_band_db(freq_t lo, freq_t hi) {
  float s = 0;
  for (int k = 0; k < 5; k++) s += dt_s21_db_at(lo + (freq_t)((uint64_t)(hi - lo) * (unsigned)k / 4));
  return s / 5;
}

// Filter Check: one wide sweep to see what kind of filter it is and what it does to half, twice
// and three times the band's frequency, then a closer one around its edges.
static void dt_filter_measure(void) {
  freq_t wl, wh, bl = dt_band_lo(dt_band), bh = dt_band_hi(dt_band), c = bl / 2 + bh / 2;
  U.s21_need = dt_s21_need();
  if (U.s21_need) { U.dirty = true; return; }
  U.fl_busy = 1;
  dt_render();
  load_properties(dt_s21_cal(1));
  dt_s21_window(dt_band, 1, &wl, &wh);
  if (wl < cal_frequency0) wl = cal_frequency0;
  if (wh > cal_frequency1) wh = cal_frequency1;
  dt_sweep_now(wl, wh, SWEEP_POINTS_MAX);
  dt_filter_analyze(&U.fl, -200.0f);
  U.fl_loss = dt_s21_band_db(bl, bh);
  for (int k = 0; k < 3; k++) {
    freq_t f = k ? c * (freq_t)(k + 1) : c / 2;
    U.fl_blk[k] = f >= wl && f <= wh ? dt_s21_db_at(f) : 1.0f;
  }
  if (U.fl.type >= DT_FILT_BAND) {
    freq_t zl, zh, w = U.fl.f_hi - U.fl.f_lo;
    if (U.fl.type == DT_FILT_LOW)       { zl = U.fl.f_hi - U.fl.f_hi / 3; zh = U.fl.f_hi + U.fl.f_hi / 3; }
    else if (U.fl.type == DT_FILT_HIGH) { zl = U.fl.f_lo - U.fl.f_lo / 3; zh = U.fl.f_lo + U.fl.f_lo / 3; }
    else                                { zl = U.fl.f_lo > w ? U.fl.f_lo - w : 0; zh = U.fl.f_hi + w; }
    if (zl < wl) zl = wl;
    if (zh > wh) zh = wh;
    if (zh > zl + 10000) {
      dt_filter_t z;
      dt_sweep_now(zl, zh, SWEEP_POINTS_MAX);
      dt_filter_analyze(&z, U.fl.peak_db);
      if (z.type == U.fl.type) U.fl = z;
      if (bl >= zl && bh <= zh) U.fl_loss = dt_s21_band_db(bl, bh);
    }
  }
  // Is the band in use inside what passes (for a notch: inside what is blocked)?
  U.fl_inside = U.fl.type == DT_FILT_LOW  ? bh <= U.fl.f_hi :
                U.fl.type == DT_FILT_HIGH ? bl >= U.fl.f_lo :
                U.fl.type == DT_FILT_NOTCH ? bh >= U.fl.f_lo && bl <= U.fl.f_hi :
                                             bl >= U.fl.f_lo && bh <= U.fl.f_hi;
#ifdef DT_LITEVNA
  // Not all of the band is inside, but some of it is: 2, "partly" (a 433 MHz filter on 70cm, 430 to 440)
  if (!U.fl_inside && (U.fl.type == DT_FILT_LOW || U.fl.type == DT_FILT_HIGH || U.fl.type == DT_FILT_BAND))
    if (U.fl.type == DT_FILT_LOW ? bl < U.fl.f_hi : U.fl.type == DT_FILT_HIGH ? bh > U.fl.f_lo : bh >= U.fl.f_lo && bl <= U.fl.f_hi) U.fl_inside = 2;
  // A notch that does not touch the band, but the band is still more than 3 dB under the best the filter
  // does (a module with a loss of its own): 3, so it does not say PASSES beside a big loss
  if (!U.fl_inside && U.fl.type == DT_FILT_NOTCH && U.fl_loss < U.fl.peak_db - 3.0f) U.fl_inside = 3;
#endif
  U.fl_busy = 0; U.fl_state = 1; U.fl_bl = bl; U.fl_bh = bh;
  last_button = 0;
  dt_select_band(dt_band);                         // the band again as Antenna Check has it
  U.have = false; U.dirty = true;
}

// Choke Check: the loss through the choke at the middle of every HF band, from one sweep per
// calibration (as a rule one: HF ALL with the THRU step). A choke between the two center pins is
// an impedance Z in series in a 100 ohm loop, so S21 = 100 / (100 + Z): 30 dB down is about 3 k ohm.
#ifdef DT_CHOKE_JIG
// The jig, kept at each row's point: [0] S21 and [1] S11 with the leads joined, [2] S21 with them apart
static float dt_ck_jig[DT_CHOKE_N][3][2];
static void dt_cdiv(const float *a, const float *b, float *o) {   // o = a / b
  float d = b[0] * b[0] + b[1] * b[1] + 1e-18f;
  float re = (a[0] * b[0] + a[1] * b[1]) / d;
  o[1] = (a[1] * b[0] - a[0] * b[1]) / d; o[0] = re;
}
static const float dt_ck_none[3][2] = {{1, 0}, {0, 0}, {0, 0}};   // no jig measured: nothing taken out
#endif
// step 0: the choke; with DT_CHOKE_JIG, 1: the jig with its leads joined, 2: apart
static void dt_choke_measure(int step) {
  if (!step) {
    dt_choke_reset();
#ifdef DT_CHOKE_JIG
    U.ck_bad = U.ck_jbad;                          // a warning from the reading before goes; what the leads showed stays
#endif
  }
#ifdef DT_CHOKE_JIG
  int unjoined = 0;                                // groups with a row that did not read as joined
  U.ck_err = 0;
#endif
  U.multi_busy = 1;
  dt_render();
  for (int i = 0; i < U.multi_n; i++) {
    int b = DT_CHOKE_FIRST + i;
    freq_t gl, gh;
    int g = i >= DT_CHOKE_HF, s = dt_choke_slot(g, 1);
    if (s < 0) continue;                           // that group has no calibration with the THRU step: "-"
    if (i == dt_choke_range(g, &gl, &gh)) {        // a group's first row: its sweep
      load_properties(s);
      dt_sweep_now(gl, gh, SWEEP_POINTS_MAX);
    }
    freq_t c = dt_band_lo(b) / 2 + dt_band_hi(b) / 2;
    int k = (int)(((uint64_t)(c - gl) * (unsigned)(sweep_points - 1) + (gh - gl) / 2) / (gh - gl));
    float sv[2] = {measured[1][k][0], measured[1][k][1]};
#ifdef DT_CHOKE_JIG
    float (*j)[2] = dt_ck_jig[i];
    if (step) {                                    // keep the jig's point
      float o[2];
      if (step == 1) {
        j[0][0] = sv[0]; j[0][1] = sv[1]; j[1][0] = measured[0][k][0]; j[1][1] = measured[0][k][1];
        j[2][0] = j[2][1] = 0;                     // apart: not yet
        U.ck_jig |= 1 << g;
        U.ck_jbad &= ~(1 << i); U.ck_bad &= ~(1 << i);
        // Joined leads read near 1 after the THRU step. Under 0.3 on the group's lowest row (or 0.05
        // on any) they were not joined, or a choke was still between them: dividing by so little
        // shows a choke as gain. Under 0.3 higher up, the leads are too long for that band
        float jp = sv[0] * sv[0] + sv[1] * sv[1];
        if (!(jp > 0.0025f) || (jp < 0.09f && (i == 0 || i == DT_CHOKE_HF))) unjoined |= 1 << g;
        else if (jp < 0.09f) { U.ck_jbad |= 1 << i; U.ck_bad |= 1 << i; }
      } else {
        dt_cdiv(sv, j[0], o);
        float a = o[0] * o[0] + o[1] * o[1];
        // Over 0.15 (1.7 pF on 2m) the leads couple or resonate: no small admittance beside the choke
        if (a > 0.0225f) { U.ck_jbad |= 1 << i; U.ck_bad |= 1 << i; }
        if (a < 0.49f) { j[2][0] = sv[0]; j[2][1] = sv[1]; }   // 0.7 or more: the leads were still joined
        else if (i == DT_CHOKE_HF) U.ck_err = 2;                // (judged on 6m: long leads can resonate on 2m)
      }
      continue;
    }
    // The choke is in series between the ports, with PORT 2 and the leads (Zl) after it, so its
    // S21 = (50 + Zl) / (50 + Zl + Z). Divided by the joined jig's, s / (1 - s) is (50 + Zl) / Z.
    // What gets across the leads apart is an admittance beside the choke's, so it comes off, and
    // 1 - S11 of the joined jig, 100 / (50 + Zl), leaves y = 100 / Z.
    if (!(U.ck_jig >> g & 1)) j = (float (*)[2])dt_ck_none;
    float y[2], d[2], o[2];
    dt_cdiv(sv, j[0], sv);
    d[0] = 1 - sv[0]; d[1] = -sv[1]; dt_cdiv(sv, d, y);
    dt_cdiv(j[2], j[0], o);
    d[0] = 1 - o[0]; d[1] = -o[1]; dt_cdiv(o, d, o);
    y[0] -= o[0]; y[1] -= o[1];
    d[0] = 1 - j[1][0]; d[1] = -j[1][1];
    sv[0] = y[0] * d[0] - y[1] * d[1]; sv[1] = y[0] * d[1] + y[1] * d[0];
    float p = sv[0] * sv[0] + sv[1] * sv[1] + 1e-12f;
    float zr = 100.0f * sv[0] / p, zi = -100.0f * sv[1] / p;           // Z = 100 / y
    U.multi_swr[i] = -vna_log10f_x_10(((100 + zr) * (100 + zr) + zi * zi) * 1e-4f);   // S21 = 100 / (100 + Z)
    // R below 0: no choke does that, so it is the jig. Not judged under -60 dB, what the H4 cannot
    // tell from nothing: there the sign of R is only noise.
    if (U.multi_swr[i] >= -60.0f && zr < -5 && zr < -0.2f * fabsf(zi)) U.ck_bad |= 1 << i;
#else
    float p = sv[0] * sv[0] + sv[1] * sv[1];
    if (p < 1e-12f) p = 1e-12f;
    U.multi_swr[i] = vna_log10f_x_10(p);
    float zr = 100.0f * (sv[0] / p - 1.0f), zi = 100.0f * sv[1] / p;  // Z = 100 (1 / S21 - 1)
#endif
    U.multi_f[i] = (freq_t)vna_sqrtf(zr * zr + zi * zi);
    U.multi_state[i] = 1;
  }
#ifdef DT_CHOKE_JIG
  U.ck_jig &= ~unjoined;
#endif
  U.multi_busy = 0;
  last_button = 0;
  if (dt_band >= 0) dt_select_band(dt_band);       // the band again as Antenna Check has it
  U.have = false; U.dirty = true;
}
#ifdef DT_CHOKE_JIG
// MEASURE while Choke Check reads its leads: the step in hand, and on to the next if it read as it should
static void dt_choke_leads(void) {
  dt_choke_measure(U.ck_step);
  if (U.ck_step == 1) { if (U.ck_jig >> 1 & 1) U.ck_step = 2; else U.ck_err = 1; }
  else if (!U.ck_err) { U.ck_step = 0; U.ck_done = 1; dt_choke_reset(); }   // (readings from before had the leads in them)
  U.dirty = true;
}
#endif
#endif // DT_S21

//------------------------------------------------------------------------------
// Actions
//------------------------------------------------------------------------------
static int dt_list_len(void) {
  switch (U.view) {
    case V_MENU:      return M_COUNT;
    case V_ADV:       return A_COUNT;
    case V_MULTI:     return U.multi_n;
#ifdef DT_S21
    case V_CHOKE:     return U.multi_n;
#endif
#ifdef DT_CUSTOM_RANGE
#ifdef DT_SCAN_GROUPS
    case V_GROUPS:    return DT_GROUPS + (U.scan_pick || U.band_pick ? 0 : 1) + (!U.scan_pick && dt_pf_nfav() ? 1 : 0);   // and Custom range, not for a scan nor a band pick; and the Favourites
#else
    case V_GROUPS:    return DT_GROUPS + 1;        // and Custom range
#endif
    case V_CUSTOM:    return 3;
#else
    case V_GROUPS:    return DT_GROUPS;
#endif
#ifdef DT_BAND_RC_FIRST
    case V_CHAN:      return 40;                   // the cells of the channel table
#endif
#ifdef DT_LITEVNA
    case V_BANDS:     return U.group == DT_FAVG ? dt_pf_nfav() : dt_gcount(U.group);
#else
    case V_BANDS:     return dt_groups[U.group].count;
#endif
#if defined(DT_LITEVNA) && defined(DT_CAL_SETS)
    case V_CAL_SETUP: return DT_CAL_SAVED_ROW + 1;    // the ranges, This band only, and the way to the saved calibrations
#else
    case V_CAL_SETUP: return dt_band >= 0 ? DT_CAL_PRESETS + 1 : DT_CAL_PRESETS;
#endif
#ifdef DT_LITEVNA
    case V_SETTINGS:  return dt_set_len();
#else
    case V_SETTINGS:  return S_COUNT;
#endif
#ifdef DT_CAL_SETS
    case V_SETS:      return 6;                   // the four sets, the old backup and the whole backup
#endif
    case V_SAVED:     return dt_saved_count();
#ifdef DT_LITEVNA
    case V_NAME:      return DT_NAME_COUNT;
    case V_SVC:       return dt_svc_n() ? dt_svc_n() : 1;
    case V_FIT:       return U.fit_n + (U.fit_nocal ? 1 : 0);
    case V_RES:       return U.res_n ? U.res_n : 1;
#endif
  }
  return 0;
}

//------------------------------------------------------------------------------
// Coax Test (measurement shared with DipStick Lite, in dt_analyzer.c)
//------------------------------------------------------------------------------
#define DT_CX_NOCAL   1
#define DT_CX_LOADED  2
#define DT_CX_LONG    3
#define DT_CX_NOSHORT 4
#define DT_CX_SHORTED 5
static const int16_t dt_cx_steps[3] = {1, 10, 100};   // 0.1, 1, 10 ft or m

static float dt_cx_len_m(void) {
  float v = U.cx_len10 / 10.0f;
  return (DT_CFG_FLAGS & DT_FLAG_METRES) ? v : v / 3.28084f;
}
static void dt_cx_restore(void) {
  U.cx_busy = 0;
  last_button = 0;
  if (dt_band >= 0) dt_select_band(dt_band);
  else { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
  U.dirty = true;
}
#ifdef DT_LITEVNA
_Static_assert(DT_PART_NOCAL == 1 && DT_PART_OK == 2 && DT_PART_RES == 3 && DT_PART_SHORT == 4 && DT_PART_BIG == 5 && DT_PART_SMALL == 6 &&
               DT_PARTF_UNSTEADY == 1 && DT_PARTF_LOSSY == 2 && DT_PARTF_FEW == 4, "dt_screens.c has the part states of dt_part.h");
// Advanced > Coil / Capacitor: the connect page first, as the PORT 2 screens have; START measures
static void dt_part_open(void) {
  memset(&U.part, 0, sizeof U.part);
  dt_go(V_PART, 0);
  U.conn = 3;
}
// Calibrate is done (or left): back to the screen that asked for it, as it opens fresh
static void dt_cal_return(void) {
  uint8_t v = U.cal_ret & 0x7F;
#ifdef DT_PORT_EXT
  uint8_t ext = U.cal_ret >> 7;
#endif
  U.cal_ret = 0;
  switch (v) {
    case V_RES:   dt_res_open(); break;
    case V_FIT:   dt_fit_open(); break;
    case V_PART:  dt_part_open(); break;
    case V_COAXT: dt_go(V_COAXT, 0); break;
    case V_CHART: dt_fault_open(); break;
    case V_CABLE: dt_go(V_CABLE, 0);
#ifdef DT_PORT_EXT
                  U.cab_ext = ext;
#endif
                  break;
    default:      dt_go(V_MENU, M_CHECK); break;
  }
}
// Measure the part on PORT 1: every calibrated range is swept (dt_part_measure), then the band is back as it was
static void dt_part_go(void) {
  if (U.part_busy) return;
  U.part_busy = 1;
  dt_render();
  dt_part_measure(&U.part, &U.part_flo, &U.part_fhi, &U.part_rough);
  U.part_busy = 0;
  last_button = 0;
  if (dt_band >= 0) dt_select_band(dt_band);
  else { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
  U.have = false; U.dirty = true;
}
#endif
static void dt_cx_open(void) {
  U.cx_busy = 1; U.cx_err = 0;
  dt_render();
#ifdef DT_PORT_EXT
  dt_ext_hold = true;
#endif
  int cx_rc = dt_coaxtest_open(&U.cx);
#ifdef DT_PORT_EXT
  dt_ext_hold = false;
#endif
  if (cx_rc < 0 || !(U.cx.flags & DT_CABLE_VALID)) U.cx_err = DT_CX_NOCAL;
  else if (U.cx.flags & DT_CABLE_LOADED) U.cx_err = DT_CX_LOADED;
  else if (U.cx.flags & DT_CABLE_ALIAS) U.cx_err = DT_CX_LONG;
  else if (U.cx.flags & DT_CABLE_SHORT) U.cx_err = DT_CX_SHORTED;
  else U.cx_step = 2;
  dt_cx_restore();
}
static void dt_cx_short(void) {
  U.cx_busy = 1; U.cx_err = 0;
  dt_render();
  dt_cable_t c;
#ifdef DT_PORT_EXT
  dt_ext_hold = true;
#endif
  float z = dt_coaxtest_z0(&c);
#ifdef DT_PORT_EXT
  dt_ext_hold = false;
#endif
#ifdef DT_DEEPVNA
  if (!(z > 0) || !isfinite(z)) U.cx_err = DT_CX_NOSHORT;
#else
  if (z < 0) U.cx_err = DT_CX_NOSHORT;
#endif
  else { U.cx_z0 = z; U.cx_step = 3; }
  dt_cx_restore();
}
// A measured VF that Cable Check can keep (0.30 to 0.99)
static bool dt_cx_vf_ok(void) {
  float lm = dt_cx_len_m();
  if (lm <= 0 || U.cx.delay <= 0 || U.cx_step != 3) return false;
  int hh = (int)(200.0f * lm / (DT_C_MPS * U.cx.delay) + 0.5f);
  return hh >= DT_VF_MIN && hh <= 99;
}
static void dt_cx_use_vf(void) {
  float lm = dt_cx_len_m();
  if (lm <= 0 || U.cx.delay <= 0) return;
  int hh = (int)(200.0f * lm / (DT_C_MPS * U.cx.delay) + 0.5f);
  if (hh < DT_VF_MIN || hh > 99) return;
  dt_vf_save(hh);
  dt_go(V_CABLE, 0);
}

#ifdef DT_DEEPVNA
static void dt_cal_cancel(void) {
  dt_osl_abort();
  U.have = false; U.tune_have = 0; U.cal_busy = 0;
  dt_go(V_CAL_SETUP, U.cal_range);
}
#endif
static void dt_open_check(void);
#ifdef DT_BAND_PICK
static void dt_pick_return(void);
#endif
static void dt_back(void) {
  switch (U.view) {
    // Through dt_open_check(): Calibrate (or a band sent there for want of one) leaves another
    // range swept, and Antenna Check must not show it under this band's name. With no band
    // chosen yet (a first start), the band list, as Antenna Check in this menu opens
    case V_MENU:      if (dt_band >= 0) dt_open_check(); else dt_go(V_GROUPS, 0); break;
    case V_CHECK:     dt_go(V_MENU, M_CHECK); break;
    case V_MULTI:     dt_go(V_MENU, M_MULTI); break;
#ifdef DT_BAND_RC_FIRST
    case V_CHAN:      dt_go(V_CHECK, 0); break;
#endif
#ifdef DT_SCAN_GROUPS
    case V_GROUPS:
#ifdef DT_BAND_PICK
      if (U.band_pick) { dt_pick_return(); break; }
#endif
      if (U.scan_pick == 2) dt_go(V_MULTI, 0);
      else if (U.scan_pick) dt_go(V_MENU, M_MULTI);
      else dt_go(dt_band >= 0 ? V_CHECK : V_MENU, 0);
      break;
#else
    case V_GROUPS:    dt_go(dt_band >= 0 ? V_CHECK : V_MENU, 0); break;
#endif
#ifdef DT_LITEVNA
    case V_BANDS:     dt_go(V_GROUPS, U.group == DT_GROUPS ? 0 : U.group + (dt_pf_nfav() ? 1 : 0)); break;
#else
    case V_BANDS:     dt_go(V_GROUPS, U.group); break;
#endif
#ifdef DT_LITEVNA
    case V_CAL_SETUP: if (U.cal_ret) dt_cal_return(); else dt_go(V_MENU, M_CAL); break;
#else
    case V_CAL_SETUP: dt_go(V_MENU, M_CAL); break;
#endif
    // An abandoned calibration: dt_cal_begin() cleared the one in use, so load the saved one
    // again (as Lite does). Without this the menu said NEEDED and readings were uncalibrated
    // until a band was opened, though the saved calibration was untouched.
    case V_CAL_STEP:
#ifdef DT_S21
      if (U.cal_step == 3) { dt_thru_skip(); break; }   // the THRU step: its way out is SKIP, or BACK to a PORT 2 screen
#endif
#ifdef DT_DEEPVNA
      dt_cal_cancel();
#else
      if (dt_band >= 0) dt_select_band(dt_band);
      else { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
      dt_go(V_CAL_SETUP, U.cal_range);
#endif
      break;
#ifdef DT_LITEVNA
    case V_CAL_DONE:  if (U.cal_ret) dt_cal_return(); else dt_go(V_MENU, M_CHECK); break;
#else
    case V_CAL_DONE:  dt_go(V_MENU, M_CHECK); break;
#endif
#ifdef DT_LITEVNA
    case V_SETTINGS:  if (U.set_g) { int g = U.set_g - 1; dt_go(V_SETTINGS, 0); U.set_g = 0; U.sel = (uint8_t)g; } else dt_go(V_MENU, M_SETTINGS); break;
#else
    case V_SETTINGS:  dt_go(V_MENU, M_SETTINGS); break;
#endif
#ifdef DT_CAL_SETS
    case V_SETS:      if (U.sets_cal) { U.sets_cal = 0; dt_go(V_CAL_SETUP, DT_CAL_SAVED_ROW); } else dt_go(V_SETTINGS, S_SETS); break;
#endif
    case V_ABOUT:     dt_go(V_SETTINGS, S_ABOUT); break;
#ifdef DT_LITEVNA
    case V_SAVED:     dt_go(V_SETTINGS, 0); U.set_g = 0; U.sel = 4; break;   // back to Settings, on its Saved Results row
#else
    case V_SAVED:     dt_go(V_MENU, M_SAVED); break;
#endif
#ifdef DT_LITEVNA
    case V_NAME:      dt_go(V_SAVED, U.name_rec); break;
    case V_NAMEKB:    dt_go(V_NAME, DT_NAME_OWN); break;
#endif
    case V_TUNE:      dt_go(V_MENU, M_TUNE); break;
    case V_KEYPAD:
#ifdef DT_PORT_EXT
      if (U.kp_ext) { dt_go(V_SETTINGS, S_EXT); break; }
#endif
#ifdef DT_CUSTOM_RANGE
      if (U.kp_target >= 2) { dt_go(V_CUSTOM, U.kp_target - 2); break; }
#endif
#ifdef DT_LITEVNA
      if (U.kp_ant) { dt_go(V_ANT, 0); break; }
#endif
      dt_go(U.kp_target ? V_CHECK : V_TUNE, 0); break;
#ifdef DT_CUSTOM_RANGE
#ifdef DT_LITEVNA
    case V_CUSTOM:    dt_go(V_GROUPS, DT_GROUPS + (dt_pf_nfav() ? 1 : 0)); break;
#else
    case V_CUSTOM:    dt_go(V_GROUPS, DT_GROUPS); break;
#endif
#endif
    case V_CHART:                                  // back to the menu it was opened from
#ifdef DT_S21
      if (U.chart == DT_CHART_LOSS) { dt_go(V_ADV, A_LOSS); break; }
#endif
#ifdef DT_LITEVNA
      if (U.chart == DT_CHART_FAULT) { dt_go(V_ADV, A_FAULT); break; }
#endif
      if (U.chart_adv) dt_go(V_ADV, U.chart == DT_CHART_RX ? A_RX : A_SMITH);
      else             dt_go(V_MENU, M_SWR);
      break;
#ifdef DT_S21
    case V_FILTER:    dt_go(V_ADV, A_FILTER); break;
    case V_CHOKE:     dt_go(V_ADV, A_CHOKE); break;
#endif
#ifdef DT_LITEVNA
    case V_PART:      dt_go(V_ADV, A_PART); break;
    case V_ANT:       dt_go(V_ADV, A_ANT); break;
    case V_SVC:       if (U.svc_g) { int g = U.svc_g - 1; U.svc_g = 0; dt_go(V_SVC, (uint8_t)dt_svcgrp_row(g)); } else dt_go(V_ADV, A_SVC); break;
    case V_FIT:       dt_go(V_MENU, M_MULTI); break;
    case V_RES:       dt_go(V_ADV, A_RES); break;
#endif
    case V_ADV:       dt_go(V_MENU, M_ADV); break;
    case V_CABLE:
      if (U.vf_edit) { U.vf_edit = 0; U.vf_err = 0; U.dirty = true; break; }
      if (U.cab_pick) { dt_coax_close(); break; }
#ifdef DT_PORT_EXT
      if (U.cab_ext) { dt_go(V_SETTINGS, S_EXT); break; }
#endif
      dt_go(V_MENU, M_CABLE); break;
    case V_CABLE_TBL: dt_go(V_CABLE, 0); break;
    case V_HELP:      dt_go(U.help_from, U.help_sel); break;
    case V_COAXT:
      if (U.cx_step == 1 || U.cx_step == 2) { U.cx_step--; U.cx_err = 0; U.dirty = true; break; }
      dt_go(V_ADV, A_COAXT); break;
  }
}

// SWR, Smith or R/X chart of the band in use (pick one first if there is none)
static void dt_chart_open(int chart) {
  U.chart = chart; U.mk_set = 0; U.mkb_on = 0;
  if (dt_band < 0) { dt_go(V_GROUPS, 0); return; }
  dt_select_band(dt_band);
  U.have = false;
  dt_go(V_CHART, 0);
}

static void dt_open_check(void) {
#ifdef DT_LITEVNA                                  // the LiteVNA 64 for now, as the Tune band line (#381); the other models later
  U.have = false;                                  // the old sweep's result is not this band's: wait for a new one
#endif
  if (dt_band >= 0) dt_select_band(dt_band);       // reloads the best calibration for the band
  else dt_enter();
  dt_go(V_CHECK, 0);
}

#ifdef DT_BAND_PICK
// BAND on Loss / Gain, Filter Check and the charts: the band list, and back to that screen on the band picked
static void dt_pick_start(void) {
  uint8_t t = U.view + 1;
  int sel = 0;
  for (int i = 0; i < DT_GROUPS; i++)
    if (dt_band >= dt_groups[i].first && dt_band < dt_groups[i].first + dt_groups[i].count) sel = i;
#ifdef DT_LITEVNA
  dt_go(V_GROUPS, (uint8_t)(sel + (dt_pf_nfav() ? 1 : 0)));
#else
  dt_go(V_GROUPS, sel);
#endif
  U.group = sel;
  U.band_pick = t;
}
static void dt_pick_return(void) {                 // the screen again, on the band in use
  uint8_t t = U.band_pick - 1;
  U.band_pick = 0;
  U.have = false; U.cmp_seq = 0;
  if (t == V_FILTER) dt_s21_open(V_FILTER);
  else if (U.chart == DT_CHART_LOSS) dt_s21_open(V_CHART);
  else dt_chart_open(U.chart);
}
#endif
static void dt_open_band(int b) {
  U.cmp_seq = 0;
#ifdef DT_BAND_PICK
  if (U.band_pick) {                               // as the arrows do: a band with no calibration shows NO CAL
    dt_select_band(b);
    U.band_save = 1; U.band_time = chVTGetSystemTimeX();
    dt_pick_return();
    return;
  }
#endif
  if (dt_band_cal_slot(b) < 0) {                   // no calibration covers it: calibrate first
    dt_band = b;
    int sel = DT_CAL_SEL_BAND;
    for (int i = 0; i < DT_CAL_WIDE; i++)
      if (dt_band_lo(b) >= dt_cal_ranges[i].lo && dt_band_hi(b) <= dt_cal_ranges[i].hi) { sel = i; break; }
    dt_go(V_CAL_SETUP, sel);
  } else {
#ifdef DT_LITEVNA
    U.have = false;                                // best SWR, dip and width of the band swept before are not this band's
#endif
    dt_select_band(b);
    dt_go(V_CHECK, 0);
  }
  if (DT_BAND_NUM != dt_band_cfg(b)) { DT_SET_BAND(dt_band_cfg(b)); dt_save_config(); }   // power up on this band next time
}

// BAND up / down on Antenna Check: the next band above or below this one, by
// frequency. A band with no calibration still opens, showing NO CAL and a CAL key. The amateur bands (HF and VHF/UHF) are one chain, so 10m
// steps up to 6m; LoRa and the other services each step among themselves.
static int dt_band_step_target(int dir) {
  if (dt_band < 0) return -1;
  int first, end;
#ifdef DT_CUSTOM_RANGE
  // From the custom range the arrows go to the amateur band above or below it; BAND brings it back
  if (dt_band == DT_BAND_CUSTOM)        { first = DT_BAND_HF_FIRST;   end = DT_BAND_LORA_FIRST; }
  else
#endif
  if (dt_band < DT_BAND_LORA_FIRST)     { first = DT_BAND_HF_FIRST;   end = DT_BAND_LORA_FIRST; }
  else if (dt_band < DT_BAND_SVC_FIRST) { first = DT_BAND_LORA_FIRST; end = DT_BAND_SVC_FIRST; }
#ifdef DT_BAND_MW_FIRST
  else if (dt_band < DT_BAND_MW_FIRST)  { first = DT_BAND_SVC_FIRST;  end = DT_BAND_MW_FIRST; }
#ifdef DT_BAND_RC_FIRST
  else if (dt_band < DT_BAND_RC_FIRST)  { first = DT_BAND_MW_FIRST;   end = DT_BAND_RC_FIRST; }
  else                                  { first = DT_BAND_RC_FIRST;   end = DT_BAND_COUNT; }
#else
  else                                  { first = DT_BAND_MW_FIRST;   end = DT_BAND_COUNT; }
#endif
#else
  else                                  { first = DT_BAND_SVC_FIRST;  end = DT_BAND_COUNT; }
#endif
  freq_t cur = dt_band_lo(dt_band);
  int best = -1;
  for (int b = first; b < end; b++) {
    freq_t f = dt_band_lo(b);
    if (DT_BAND_HIDDEN(b)) continue;                // a band this country does not have is not stepped to
    if (dir > 0 ? f <= cur : f >= cur) continue;
    if (best >= 0 && (dir > 0 ? f >= dt_band_lo(best) : f <= dt_band_lo(best))) continue;
    best = b;
  }
  return best;
}

static void dt_band_step(int dir) {
  int b = dt_band_step_target(dir);
  if (b < 0) return;                               // already at the end
  U.cmp_seq = 0;
  U.have = false;                                  // old band's sweep is not this band's
  dt_select_band(b);
  U.band_save = 1;                                 // remembered for power-up once it has settled
  U.band_time = chVTGetSystemTimeX();
  U.dirty = true;
}

// Antenna Check on a saved result's band, with the saved curve under the live one
static void dt_saved_compare(int i) {
  if (i >= dt_saved_count()) return;
  const dt_saved_t *r = &DT_SAVED_AREA[i];
#ifdef DT_CUSTOM_RANGE
  if (r->band == DT_SAVED_BAND_CUSTOM) {           // saved on a typed range: that range becomes the custom range again
    uint16_t seq = r->seq;
    freq_t f0 = r->f0, f1 = r->f1;                 // (kept: setting the range rewrites the page r points into)
    if (!dt_custom_ok(f0, f1)) return;
    dt_custom_set(f0, f1);
    dt_open_band(DT_BAND_CUSTOM);
    if (U.view == V_CHECK) U.cmp_seq = seq;
    return;
  }
#endif
  dt_open_band(r->band);
  if (U.view == V_CHECK) U.cmp_seq = r->seq;      // not when the band still needs calibrating
}

//------------------------------------------------------------------------------
// SD card: every calibration slot as DIPSTICK/SLOTn.CAL (the same format as the
// NanoVNA-D's SAVE CAL, so stock firmware can load them too). The card's file
// buffers live in spi_buffer, so nothing is drawn while a file is open.
//------------------------------------------------------------------------------
#ifdef __USE_SD_CARD__
#ifndef DT_SD_PROPS_OK    // a port with its own record layout (the LiteVNA 64) says what a valid slot is
#define DT_SD_PROPS_OK(p) ((p)->magic == PROPERTIES_MAGIC && \
                           dt_old_checksum((const uint32_t *)(p), sizeof(properties_t) - 4) == (p)->checksum)
#endif
static void dt_sd_name(char *n, int id) { strcpy(n, "DIPSTICK/SLOT0.CAL"); n[13] = '0' + id; }

// Returns the number of slots written, or -1 with no card
static int dt_sd_backup(void) {
  char name[20];
  if (f_mount(fs_volume, "", 1) != FR_OK) return -1;
  f_mkdir("DIPSTICK");                             // fine if it is already there
  int n = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    const properties_t *p = get_properties(id);
    dt_sd_name(name, id);
    if (!p) { f_unlink(name); continue; }          // empty slot: no stale file
    UINT w = 0;
    if (f_open(fs_file, name, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) continue;
    f_write(fs_file, p, sizeof(properties_t), &w);
    if (f_close(fs_file) == FR_OK && w == sizeof(properties_t)) n++;
  }
  DT_LOG("sd backup %d", n);
  return n;
}

// Each valid DIPSTICK/SLOTn.CAL goes back into slot n; mark != 0 labels them.
// Returns the number restored, or -1 with no card
static int dt_sd_restore(uint8_t mark) {
  char name[20];
  if (f_mount(fs_volume, "", 1) != FR_OK) return -1;
  int n = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    UINT r = 0;
    dt_sd_name(name, id);
    if (f_open(fs_file, name, FA_READ) != FR_OK) continue;
    bool ok = f_size(fs_file) == sizeof(properties_t) &&
              f_read(fs_file, &current_props, sizeof(properties_t), &r) == FR_OK && r == sizeof(properties_t);
    f_close(fs_file);
    ok = ok && DT_SD_PROPS_OK(&current_props) &&
         (current_props._cal_status & CALSTAT_APPLY) && current_props._cal_sweep_points >= 2 &&
         current_props._cal_sweep_points <= SWEEP_POINTS_MAX;
    DT_LOG("sd restore %d: %s", id, ok ? "ok" : "skip");
    if (!ok) continue;
    if (mark) current_props._reserved = mark;
    caldata_save(id);
    n++;
  }
  // Back to a calibration that matches what is on screen
  if (dt_band >= 0) dt_select_band(dt_band);
  else { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
  return n;
}
#else
static int dt_sd_backup(void) { return -1; }
static int dt_sd_restore(uint8_t mark) { (void)mark; return -1; }
#endif

#ifndef DT_SD_HINT        // a port may add a word to the result line (at most DT_SD_HINT_LEN characters)
#define DT_SD_HINT ""
#define DT_SD_HINT_LEN 0
#endif
static void dt_sd_result(int n, const char *what) {
  static char msg[16 + DT_SD_HINT_LEN];
  if (n < 0) { U.sd_msg = "no card"; return; }
  char *p = dt_fmt_uint(msg, n); strcpy(p, what);
#if DT_SD_HINT_LEN
  strcat(p, DT_SD_HINT);
#endif
  U.sd_msg = msg;
}

#ifdef DT_CAL_SETS
// Export: the sweep on the screen as DIPSTICK/EXPnnnn.S1P (Touchstone, S11 as real and imaginary, 50 ohm)
// and EXPnnnn.CSV (MHz, SWR, R, X, return loss). Plain integer arithmetic for the numbers: no printf.
static char *dt_exp_str(char *p, const char *s) { while (*s) *p++ = *s++; return p; }
static char *dt_exp_num(char *p, double v, int dec) {     // v with dec digits after the point, sign first
  if (v < 0) { *p++ = '-'; v = -v; }
  uint64_t sc = 1; for (int i = 0; i < dec; i++) sc *= 10;
  if (v > 9.0e12) v = 9.0e12;
  uint64_t n = (uint64_t)(v * (double)sc + 0.5);
  uint64_t ip = n / sc, fp = n % sc;
  char t[24]; int k = 0;
  do { t[k++] = (char)('0' + ip % 10); ip /= 10; } while (ip);
  while (k) *p++ = t[--k];
  if (dec) { *p++ = '.'; for (uint64_t d = sc / 10; d; d /= 10) { *p++ = (char)('0' + (fp / d) % 10); } }
  return p;
}
static int dt_exp_n;                                       // the number of the files just written
static uint16_t dt_exp_hint[2];                            // the number after the last export (S11, S21): the search starts there
static void dt_exp_name(char *name, int what, int n) {     // DIPSTICK/EXP0007.S1P, or DIPSTICK/EXP0007L.CSV
  static const char dg[] = "0123456789";
  strcpy(name, what ? "DIPSTICK/EXP0000L.CSV" : "DIPSTICK/EXP0000.S1P");
  name[15] = dg[n % 10]; name[14] = dg[(n / 10) % 10]; name[13] = dg[(n / 100) % 10]; name[12] = dg[(n / 1000) % 10];
}
static int dt_export_sd(int what) {                        // what 0: S11 (.S1P + .CSV), 1: S21 (L.CSV). Returns 1 = written, 0 = nothing to export, -1 no card, -2 write failed, -3 the sweep could not be finished
  static const char hex[] = "0123456789";
  char name[28];
  if (f_mount(fs_volume, "", 1) != FR_OK) return -1;
  if (sweep_points < 2 || frequency1 <= frequency0) return 0;
#ifdef DT_S21
  if (what == 1 && !(dt_s21_last.have && dt_s21_last.f0 == frequency0 && dt_s21_last.f1 == frequency1 && dt_s21_last.n == sweep_points)) return 0;
#else
  if (what == 1) return 0;
#endif
  if (!dt_sweep_whole()) return -3;                       // never a sweep that was cut short: new points in front, old ones behind
  f_mkdir("DIPSTICK");
  int n = dt_exp_hint[what ? 1 : 0];                       // where the last export of this kind ended: no need to look at EXP0001..EXP0999 again
  if (n < 1) n = 1;
  if (n > 1) { dt_exp_name(name, what, n - 1); if (f_stat(name, 0) != FR_OK) n = 1; }   // the last one is gone: another card, or deleted: start over (every number is still checked)
  for (; n < 10000; n++) {                                // first number whose files are not there yet, none of the set
    dt_exp_name(name, what, n);
    if (f_stat(name, 0) == FR_OK) continue;
    if (!what) { name[17] = 'C'; name[18] = 'S'; name[19] = 'V'; int ex = f_stat(name, 0) == FR_OK; name[17] = 'S'; name[18] = '1'; name[19] = 'P'; if (ex) continue; }
    break;
  }
  if (n >= 10000) return -2;
  dt_exp_n = n;
  dt_exp_hint[what ? 1 : 0] = (uint16_t)(n + 1);
  char line[96];
  UINT w;
  for (int kind = 0; kind < 2 && what == 0; kind++) {
    if (kind) { name[17] = 'C'; name[18] = 'S'; name[19] = 'V'; }
    if (f_open(fs_file, name, FA_CREATE_NEW | FA_WRITE) != FR_OK) return -2;
    char *p = line;
    if (kind == 0) {
      p = dt_exp_str(p, dt_cal_ok() ? "! DipStick, LiteVNA 64, calibrated S11\n" : "! DipStick, LiteVNA 64, NOT calibrated\n");
      p = dt_exp_str(p, (DT_CFG_FLAGS & DT_FLAG_Z75) ? "# HZ S RI R 75\n" : "# HZ S RI R 50\n");
    } else p = dt_exp_str(p, "MHz,SWR,R_ohm,X_ohm,Return_loss_dB\n");
    f_write(fs_file, line, (UINT)(p - line), &w);
    for (int i = 0; i < sweep_points; i++) {
      float gr, gi, r, x; dt_point(i, &gr, &gi, &r, &x);
      freq_t f = getFrequency(i);
      p = line;
      if (kind == 0) {
        p = dt_exp_num(p, (double)f, 0); *p++ = ' ';
        p = dt_exp_num(p, gr, 6); *p++ = ' ';
        p = dt_exp_num(p, gi, 6); *p++ = '\n';
      } else {
        float sw = dt_swr_point(i); if (!(sw < 999.0f)) sw = 999.0f;
        float m2 = gr * gr + gi * gi, rl = 60.0f;
        if (m2 > 1e-6f) rl = -vna_log10f_x_10(m2);
        p = dt_exp_num(p, (double)f / 1e6, 6); *p++ = ',';
        p = dt_exp_num(p, sw, 2); *p++ = ',';
        p = dt_exp_num(p, r, 2); *p++ = ',';
        p = dt_exp_num(p, x, 2); *p++ = ',';
        p = dt_exp_num(p, rl, 1); *p++ = '\n';
      }
      if (f_write(fs_file, line, (UINT)(p - line), &w) != FR_OK || w != (UINT)(p - line)) { f_close(fs_file); return -2; }
    }
    if (f_close(fs_file) != FR_OK) return -2;
  }
#ifdef DT_S21
  if (what == 1) {
    // Loss / Gain: S21 in dB (the size only: the phase of S21 is not checked on a unit,
    // and S12 and S22 are not measured at all, so there is no S2P file)
    name[15] = hex[n % 10]; name[14] = hex[(n / 10) % 10]; name[13] = hex[(n / 100) % 10]; name[12] = hex[(n / 1000) % 10];
    name[16] = 'L'; name[17] = '.'; name[18] = 'C'; name[19] = 'S'; name[20] = 'V'; name[21] = 0;
    if (f_open(fs_file, name, FA_CREATE_NEW | FA_WRITE) != FR_OK) return -2;
    char *p = dt_exp_str(line, dt_s21_last.thru ? "# S21 in dB, size only, corrected with the THRU step\n" : "# S21 in dB, size only, NOT corrected: no THRU step\n");
    p = dt_exp_str(p, "MHz,S21_dB\n");
    f_write(fs_file, line, (UINT)(p - line), &w);
    for (int i = 0; i < sweep_points; i++) {
      float m2 = measured[1][i][0] * measured[1][i][0] + measured[1][i][1] * measured[1][i][1];
      float db = m2 > 1e-12f ? vna_log10f_x_10(m2) : -120.0f;
      p = dt_exp_num(line, (double)getFrequency(i) / 1e6, 6); *p++ = ',';
      p = dt_exp_num(p, db, 2); *p++ = '\n';
      if (f_write(fs_file, line, (UINT)(p - line), &w) != FR_OK || w != (UINT)(p - line)) { f_close(fs_file); return -2; }
    }
    if (f_close(fs_file) != FR_OK) return -2;
  }
#endif
  DT_LOG("export %d", n);
  return 1;
}
static void dt_export_result(int n, int what) {            // the line under the curve: the file name, or what is wrong
  static char t[40];
  if (n == 1) {
    char *p = dt_exp_str(t, dt_tr("Saved EXP"));
    *p++ = (char)('0' + (dt_exp_n / 1000) % 10); *p++ = (char)('0' + (dt_exp_n / 100) % 10);
    *p++ = (char)('0' + (dt_exp_n / 10) % 10);   *p++ = (char)('0' + dt_exp_n % 10);
    p = dt_exp_str(p, what ? dt_tr("L.CSV to SD") : dt_tr(".S1P + .CSV to SD"));
    *p = 0;
    U.exp_msg = t;
  } else U.exp_msg = n == 0 ? "Nothing to save yet" : n == -1 ? "No SD card in the slot" : n == -3 ? "Sweep not finished, try again" : "The card did not take it";
  U.exp_bad = n != 1;
  U.dirty = true;
}
#endif

#ifdef DT_CAL_SETS
//------------------------------------------------------------------------------
// Cal sets (LiteVNA 64): DIPSTICK/SET1 ... SET4, each with its own SLOTn.CAL files in the same
// format as the old backup. The old DIPSTICK/SLOTn.CAL files are only ever read, never written.
//------------------------------------------------------------------------------
#define DT_SETS 4
static void dt_set_path(char *n, int set, int id) {          // DIPSTICK/SET1/SLOT0.CAL
  strcpy(n, "DIPSTICK/SET1/SLOT0.CAL"); n[12] = (char)('1' + set); n[18] = (char)('0' + id);
}
static void dt_set_dir(char *n, int set) { strcpy(n, "DIPSTICK/SET1"); n[12] = (char)('1' + set); }

// The sum at the end of a slot file, if the file is there and has the right size
static bool dt_set_file_sum(const char *name, uint32_t *sum) {
  UINT r = 0;
  bool ok = false;
  if (f_open(fs_file, name, FA_READ) != FR_OK) return false;
  if (f_size(fs_file) == sizeof(properties_t) && f_lseek(fs_file, offsetof(properties_t, checksum)) == FR_OK &&
      f_read(fs_file, sum, sizeof *sum, &r) == FR_OK && r == sizeof *sum) ok = true;
  f_close(fs_file);
  return ok;
}

#define DT_BK_OLD  "DIPSTICK/ALL.OLD"                          // the good backup waits here for the instant of the swap, then it goes back if the swap fails
#define DT_BK_TMP  "DIPSTICK/ALL.TMP"                          // written first; the good backup is replaced only when this one is whole
#define DT_BK_FILE "DIPSTICK/ALL.DSB"                          // everything in one file, see dt_bk_save
#define DT_BK_MAGIC 0x4B425444u                              // "DTBK"
// What is on the card: per set empty, saved, or the same as the unit now; and the old backup's files
static void dt_sets_scan(void) {
  char name[24];
  for (int i = 0; i < 6; i++) U.set_state[i] = 0;
  U.set_card = f_mount(fs_volume, "", 1) == FR_OK;
  if (!U.set_card) return;
  for (int s = 0; s < DT_SETS; s++) {
    int have = 0;
    bool same = true;
    for (int id = 0; id < SAVEAREA_MAX; id++) {
      uint32_t sum = 0;
      const properties_t *p = get_properties(id);
      dt_set_path(name, s, id);
      bool f = dt_set_file_sum(name, &sum);
      have += f;
      if (f != (p != NULL) || (f && sum != p->checksum)) same = false;
    }
    U.set_state[s] = !have ? 0 : same ? 2 : 1;
  }
  int old = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    dt_sd_name(name, id);
    if (f_open(fs_file, name, FA_READ) == FR_OK) { f_close(fs_file); old++; }
  }
  U.set_state[4] = (uint8_t)old;
  U.set_state[5] = f_open(fs_file, DT_BK_FILE, FA_READ) == FR_OK ? (f_close(fs_file), 1) : 0;
}

// The unit's calibrations into set s; returns the number of slots written, 0 if the unit has none
// (the set is not touched then), -1 with no card
static int dt_sets_save(int s) {
  char name[24];
  int have = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) have += get_properties(id) != NULL;
  if (f_mount(fs_volume, "", 1) != FR_OK) return -1;
  if (!have) return 0;
  f_mkdir("DIPSTICK");
  dt_set_dir(name, s);
  f_mkdir(name);
  int n = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    const properties_t *p = get_properties(id);
    dt_set_path(name, s, id);
    if (!p) { f_unlink(name); continue; }
    UINT w = 0;
    if (f_open(fs_file, name, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) continue;
    f_write(fs_file, p, sizeof(properties_t), &w);
    if (f_close(fs_file) == FR_OK && w == sizeof(properties_t)) n++;
  }
  DT_LOG("set save %d: %d", s, n);
  return n;
}

// A slot file that holds a good calibration goes into current_props
static bool dt_sd_read_cal(const char *name) {
  UINT r = 0;
  if (f_open(fs_file, name, FA_READ) != FR_OK) return false;
  bool ok = f_size(fs_file) == sizeof(properties_t) &&
            f_read(fs_file, &current_props, sizeof(properties_t), &r) == FR_OK && r == sizeof(properties_t);
  f_close(fs_file);
  return ok && DT_SD_PROPS_OK(&current_props) && (current_props._cal_status & CALSTAT_APPLY) &&
         current_props._cal_sweep_points >= 2 && current_props._cal_sweep_points <= SWEEP_POINTS_MAX;
}

// Set s replaces the unit's calibrations: its slots are written, the others cleared. Nothing changes
// unless the set holds at least one good calibration. Returns the number loaded, 0 if none, -1 with no card
static int dt_sets_load(int s) {
  char name[24];
  uint8_t good = 0;
  if (f_mount(fs_volume, "", 1) != FR_OK) return -1;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    dt_set_path(name, s, id);
    if (dt_sd_read_cal(name)) good |= (uint8_t)(1 << id);
  }
  if (!good) return 0;
  int n = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    dt_set_path(name, s, id);
    if ((good >> id & 1) && dt_sd_read_cal(name)) { caldata_save(id); n++; }
    else caldata_clear(id);
  }
  DT_LOG("set load %d: %d", s, n);
  // Back to a calibration that matches what is on screen
  if (dt_band >= 0) dt_select_band(dt_band);
  else { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
  return n;
}


// Everything on the unit in one file, DIPSTICK/ALL.DSB: the settings (theme, band, touch map, port
// extension ...), the saved-results page (results, names, favourites, targets, country) and every
// calibration slot. Nothing about the file is trusted: its length and a checksum over all of it are
// checked before anything in the unit is touched.
static uint32_t dt_bk_crc(uint32_t c, const void *p, uint32_t n) {
  const uint8_t *b = (const uint8_t *)p;
  while (n--) { c ^= *b++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
  return c;
}
static uint32_t dt_bk_c; static bool dt_bk_ok;
static void dt_bk_w(const void *p, uint32_t n) {            // writes and sums
  UINT w = 0;
  if (!dt_bk_ok) return;
  dt_bk_c = dt_bk_crc(dt_bk_c, p, n);
  if (f_write(fs_file, p, n, &w) != FR_OK || w != n) dt_bk_ok = false;
}
static void dt_bk_w32(uint32_t v) { dt_bk_w(&v, 4); }
// Returns the number of calibrations written, -1 with no card, -2 if writing failed
static int dt_bk_save(void) {
  if (f_mount(fs_volume, "", 1) != FR_OK) return -1;
  f_mkdir("DIPSTICK");
  if (f_open(fs_file, DT_BK_TMP, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return -2;
  dt_bk_c = 0xFFFFFFFFu; dt_bk_ok = true;
  uint32_t mask = 0; int n = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) if (get_properties(id)) { mask |= 1u << id; n++; }
  dt_bk_w32(DT_BK_MAGIC); dt_bk_w32(1); dt_bk_w32(sizeof config); dt_bk_w(&config, sizeof config);
  dt_bk_w32(DT_RESULTS_SIZE); dt_bk_w(DT_SAVED_AREA, DT_RESULTS_SIZE);
  dt_bk_w32(mask);
  for (int id = 0; id < SAVEAREA_MAX; id++) if (mask >> id & 1) dt_bk_w(get_properties(id), sizeof(properties_t));
  uint32_t crc = ~dt_bk_c; UINT w = 0;
  if (dt_bk_ok && (f_write(fs_file, &crc, 4, &w) != FR_OK || w != 4)) dt_bk_ok = false;
  if (f_close(fs_file) != FR_OK) dt_bk_ok = false;
  if (!dt_bk_ok) { f_unlink(DT_BK_TMP); return -2; }           // a half file never replaces the good backup
  f_unlink(DT_BK_OLD);
  bool had = f_rename(DT_BK_FILE, DT_BK_OLD) == FR_OK;            // FatFs does not rename over a file that is there
  if (f_rename(DT_BK_TMP, DT_BK_FILE) != FR_OK) { if (had) f_rename(DT_BK_OLD, DT_BK_FILE); f_unlink(DT_BK_TMP); return -2; }   // the old backup is back
  f_unlink(DT_BK_OLD);
  return n;
}
static bool dt_bk_rd(void *p, uint32_t n) { UINT r = 0; return f_read(fs_file, p, n, &r) == FR_OK && r == n; }
// apply 0: only check the file. 1: put it into the unit. Returns the number of calibrations (checked or
// restored), -1 no card, -2 no file, -3 not a good backup (nothing was changed), -4 a write failed on the way
static int dt_bk_load(int apply) {
  uint32_t h[3], len, mask, crc = 0xFFFFFFFFu, last = 0, size;
  uint8_t buf[128];
  if (f_mount(fs_volume, "", 1) != FR_OK) return -1;
  if (f_open(fs_file, DT_BK_FILE, FA_READ) != FR_OK) return -2;
  size = (uint32_t)f_size(fs_file);
  bool ok = size >= 12 + sizeof config + 8 + DT_RESULTS_SIZE + 4 && dt_bk_rd(h, 12) &&
            h[0] == DT_BK_MAGIC && h[1] == 1 && h[2] == sizeof config;
  if (ok) {                                                  // the sum over all but the last four bytes
    ok = f_lseek(fs_file, 0) == FR_OK;
    for (uint32_t left = size - 4; ok && left;) {
      uint32_t k = left < sizeof buf ? left : sizeof buf;
      ok = dt_bk_rd(buf, k); crc = dt_bk_crc(crc, buf, k); left -= k;
    }
    ok = ok && dt_bk_rd(&last, 4) && last == ~crc;
  }
  uint32_t at = 12 + sizeof config;
  ok = ok && f_lseek(fs_file, at) == FR_OK && dt_bk_rd(&len, 4) && len == DT_RESULTS_SIZE;
  at += 4 + DT_RESULTS_SIZE;
  ok = ok && f_lseek(fs_file, at) == FR_OK && dt_bk_rd(&mask, 4) && mask < (1u << SAVEAREA_MAX);
  int slots = 0;
  for (int id = 0; id < SAVEAREA_MAX; id++) slots += mask >> id & 1;
  ok = ok && size == at + 4 + (uint32_t)slots * sizeof(properties_t) + 4;
  if (!ok) { f_close(fs_file); return -3; }
  if (!apply) { f_close(fs_file); return slots; }
  int bad = 0, n = 0;
  ok = f_lseek(fs_file, 12) == FR_OK && dt_bk_rd(&config, sizeof config);          // the settings
  if (ok) {
    config_save();
#ifdef DT_LITEVNA
    if (config._brightness >= 10 && config._brightness <= 100) lcd_setBrightness(config._brightness);   // the restored settings take effect now, not at the next start
    dt_apply_rotation();
#endif
  }
  ok = ok && f_lseek(fs_file, 16 + sizeof config) == FR_OK && dt_bk_rd(spi_buffer, DT_RESULTS_SIZE);
  if (ok) DT_SAVED_WRITE(spi_buffer);                                              // results, names, preferences
  dt_pf_load();
  ok = ok && f_lseek(fs_file, at + 4) == FR_OK;
  for (int id = 0; ok && id < SAVEAREA_MAX; id++) {
    if (!(mask >> id & 1)) { caldata_clear(id); continue; }
    ok = dt_bk_rd(&current_props, sizeof(properties_t));
    if (ok && DT_SD_PROPS_OK(&current_props)) { caldata_save(id); n++; } else bad++;
  }
  f_close(fs_file);
  if (dt_band >= 0) dt_select_band(dt_band);
  else { int sl = dt_any_cal_slot(); if (sl >= 0) load_properties(sl); }
  return ok && !bad ? n : -4;
}
// SAVE and LOAD on the whole-backup row
static void dt_bk_key(int k) {
  static char msg[16];
  U.dirty = true;
  if (!U.set_card) dt_sets_scan();
  if (!U.set_card) { U.set_arm = 0; U.set_msg = "no card"; return; }
  if (k == 1) {
    if (U.set_state[5] && U.set_arm != 1) { U.set_arm = 1; U.set_msg = NULL; return; }
    U.set_arm = 0;
    int n = dt_bk_save();
    if (n == -1) U.set_msg = "no card";
    else if (n < 0) U.set_msg = "write failed";
    else U.set_msg = "saved";
  } else {
    if (!U.set_state[5]) { U.set_arm = 0; U.set_msg = "none"; return; }
    if (U.set_arm != 2) {                                    // the file is checked before it is offered
      int n = dt_bk_load(0);
      if (n < 0) { U.set_arm = 0; U.set_msg = n == -3 ? "file not good" : "no card"; return; }
      U.set_arm = 2; U.set_msg = NULL; return;
    }
    U.set_arm = 0;
    int n = dt_bk_load(1);
    if (n < 0) U.set_msg = n == -4 ? "write failed" : n == -3 ? "file not good" : "no card";
    else { char *p = dt_fmt_uint(msg, n); strcpy(p, " cal, all back"); U.set_msg = msg; }
  }
  dt_sets_scan();
}

static void dt_sets_open(void) {
  dt_sets_scan();
  U.sets_cal = 0;
  U.set_arm = 0; U.set_msg = NULL;
  dt_go(V_SETS, 0);
}

// SAVE (k 1) and LOAD (k 2) on the picked row; each asks once before it replaces anything
static void dt_sets_key(int k) {
  static char msg[16];
  int s = U.sel;
  if (s == 5) { dt_bk_key(k); return; }
  U.dirty = true;
  if (k == 1 && s == 4) { U.set_arm = 0; U.set_msg = "kept as is"; return; }
  if (!U.set_card) dt_sets_scan();
  if (!U.set_card) { U.set_arm = 0; U.set_msg = "no card"; return; }
  if (k == 1) {
    if (U.set_state[s] && U.set_arm != 1) { U.set_arm = 1; U.set_msg = NULL; return; }
    U.set_arm = 0;
    int n = dt_sets_save(s);
    if (n < 0) U.set_msg = "no card";
    else if (!n) U.set_msg = "no cal in unit";
    else { char *p = dt_fmt_uint(msg, n); strcpy(p, dt_tr(" saved")); U.set_msg = msg; }
  } else {
    if (!U.set_state[s]) { U.set_arm = 0; U.set_msg = s == 4 ? "none" : "empty"; return; }
    if (U.set_arm != 2) { U.set_arm = 2; U.set_msg = NULL; return; }
    U.set_arm = 0;
    int n = s == 4 ? dt_sd_restore(0) : dt_sets_load(s);
    if (n < 0) U.set_msg = "no card";
    else if (!n) U.set_msg = "no good cal";
    else { char *p = dt_fmt_uint(msg, n); strcpy(p, dt_tr(" loaded")); U.set_msg = msg; }
  }
  dt_sets_scan();
}
#endif // DT_CAL_SETS

//------------------------------------------------------------------------------
// Tune mode
//------------------------------------------------------------------------------
static void dt_tune_apply(void) {
  U.tune_cal = dt_tune_set(U.tune_f);
  U.tune_have = 0; U.tune_best = 0;               // a new frequency starts a new best
  U.dirty = true;
}

static void dt_tune_open(void) {
  freq_t f = 14200000;
  if (dt_band >= 0) {
    f = dt_target_freq ? dt_target_freq : dt_band_center(dt_band);
    if (U.have && (U.res.flags & DTM_VALID) && !(U.res.flags & DTM_OPEN) &&
        U.res.f_dip >= frequency0 && U.res.f_dip <= frequency1) f = U.res.f_dip;   // start at the dip
  }
  U.tune_step = f >= 100000000 ? 3 : 2;            // 100 kHz on VHF and up, else 10 kHz
  freq_t st = dt_tune_steps[U.tune_step];
  U.tune_f = (f + st / 2) / st * st;
  dt_enter();
  dt_tune_reset();
  dt_tune_apply();
  dt_go(V_TUNE, 0);
}

static void dt_tune_move(int dir) {
  freq_t st = dt_tune_steps[U.tune_step], f = U.tune_f;
  if (dir > 0 && f + st <= FREQUENCY_MAX) f += st;
  if (dir < 0 && f >= FREQUENCY_MIN + st) f -= st;
  if (f != U.tune_f) { U.tune_f = f; dt_tune_apply(); }
}

// Back to a full sweep: the band in use, or the first calibration
static void dt_tune_leave(void) {
  set_sweep_points(SWEEP_POINTS_MAX);
  if (dt_band >= 0) dt_select_band(dt_band);
  else { int s = dt_any_cal_slot(); if (s >= 0) load_properties(s); }
}

// Frequency keypad: digits and one decimal point, then kHz or MHz
static void dt_kp_open(void) {
  U.kp[0] = 0; U.kp_err = NULL; U.kp_target = 0;
#ifdef DT_LITEVNA
  U.kp_ant = 0;
#endif
#ifdef DT_PORT_EXT
  U.kp_ext = 0;
#endif
  dt_go(V_KEYPAD, 0);
}
// The same keypad from Antenna Check: the typed frequency becomes the TARGET (issue #68)
static void dt_kp_open_target(void) {
  U.kp[0] = 0; U.kp_err = NULL; U.kp_target = 1;
#ifdef DT_LITEVNA
  U.kp_ant = 0;
#endif
#ifdef DT_PORT_EXT
  U.kp_ext = 0;
#endif
  dt_go(V_KEYPAD, 0);
}

#ifdef DT_LITEVNA
static void dt_kp_open_ant(void) {                 // Antenna Calculator: type the frequency
  U.kp[0] = 0; U.kp_err = NULL; U.kp_target = 0; U.kp_ant = 1;
#ifdef DT_PORT_EXT
  U.kp_ext = 0;
#endif
  dt_go(V_KEYPAD, 0);
}
#endif

static void dt_kp_press(char c) {
  int n = strlen(U.kp);
  U.kp_err = NULL;
  if (c == '<') { if (n) U.kp[n - 1] = 0; }
  else if (c == '.' ? !strchr(U.kp, '.') && n < DT_KP_LEN : n < DT_KP_LEN) { U.kp[n] = c; U.kp[n + 1] = 0; }
  U.dirty = true;
}

// Typed text times unit (1000 or 1000000) in Hz, 0 if empty or too big
static freq_t dt_kp_value(uint32_t unit) {
  uint64_t whole = 0, frac = 0, div = 1;
  bool point = false, digits = false;
  for (const char *s = U.kp; *s; s++) {
    if (*s == '.') { point = true; continue; }
    digits = true;
    if (!point) whole = whole * 10 + (*s - '0');
    else if (div < 1000000) { frac = frac * 10 + (*s - '0'); div *= 10; }
    if (whole > 100000000ULL) return 0;
  }
  if (!digits) return 0;
  uint64_t hz = whole * unit + frac * unit / div;
#ifdef DT_FREQ64
  return (freq_t)hz;
#else
  return hz > 0xFFFFFFFFULL ? 0 : (freq_t)hz;
#endif
}

#ifndef DT_V2
// What was typed is under 10 kHz. dt_kp_value() gives 0 for a number too big to hold and for a
// typed zero alike, and the zero used to be called "too high".
static bool dt_kp_low(freq_t f) {
  if (f) return f < DT_KP_MIN;
  for (const char *s = U.kp; *s; s++) if (*s > '0') return false;
  return true;
}
#endif

#ifdef DT_CUSTOM_RANGE
// A TARGET typed outside the sweep on screen (DT-2.0): Antenna Check goes there instead of
// refusing it. To the band it belongs to (inside its edges, or the half band each side that is
// swept with it), the nearest if two reach it; with no band there, to a custom range 5% either
// side of it. With no calibration for that, Calibrate opens, as for any band.
static void dt_goto_freq(freq_t f) {
  int best = -1;
  freq_t bd = 0;
  for (int b = 0; b < DT_BAND_COUNT; b++) {
    freq_t lo = dt_band_lo(b), hi = dt_band_hi(b), d = f < lo ? lo - f : f > hi ? f - hi : 0;
    if (!DT_BAND_HIDDEN(b) && d <= (hi - lo) / 2 && (best < 0 || d < bd)) { best = b; bd = d; }
  }
  if (best < 0) {
    freq_t lo = f - f / 20, hi = f + f / 20;
    lo -= lo % 1000; hi += 999; hi -= hi % 1000;   // whole kHz, as the Custom range screen shows them
    if (lo < DT_KP_MIN) lo = DT_KP_MIN;
    if (hi > FREQUENCY_MAX) hi = FREQUENCY_MAX;
    if (hi - lo < DT_CUSTOM_MIN_SPAN) hi = lo + DT_CUSTOM_MIN_SPAN;
    dt_custom_set(lo, hi);
    best = DT_BAND_CUSTOM;
  }
  U.have = false;                                  // what was swept before is not this
  dt_open_band(best);
  if (U.view == V_CHECK) dt_target_freq = f;       // (not while it waits for a calibration)
}
#endif

#ifdef DT_PORT_EXT
//------------------------------------------------------------------------------
// Port extension (Settings): the delay of a cable or adapter between the calibration plane and
// the antenna, taken out of S11. Typed as a delay (ns) or as the cable's length, which the coax
// chosen in Cable Check (its velocity factor) turns into a delay.
//------------------------------------------------------------------------------
#define DT_EXT_MAX_PS 100000u                       // 100 ns: 20 m of 0.66 coax
static float dt_ext_vf(void) { return dt_vf_on() ? dt_vf_hh() / 100.0f : dt_coax[DT_COAX_IDX].vf; }
static void dt_ext_changed(void) {
  dt_save_config();
  dt_sweep_fresh = false; U.have = false;           // what was measured is not what is shown now
}
static void dt_kp_open_ext(void) {
  U.kp[0] = 0; U.kp_err = NULL; U.kp_target = 0; U.kp_ext = 1;
#ifdef DT_LITEVNA
  U.kp_ant = 0;
#endif
  dt_go(V_KEYPAD, 0);
}
// Cable Check's reading of the cable (open at the far end) as the extension: one way is half the round trip
static bool dt_ext_cable_ok(void) {
  return (U.cab.flags & DT_CABLE_VALID) && !(U.cab.flags & DT_CABLE_LOADED) && !(U.cab.flags & DT_CABLE_ALIAS) && U.cab.delay > 0;
}
// USE in Cable Check (opened from the keypad): the reading as the port extension, and back to Settings
static void dt_ext_use_cable(void) {
  if (!dt_ext_cable_ok()) return;
  float ps = U.cab.delay * 0.5e12f;                          // one way is half the round trip
  if (!(ps <= (float)DT_EXT_MAX_PS)) { U.cab_ext = 0; dt_go(V_KEYPAD, 0); U.kp_ext = 1; U.kp_err = "Too long: 100 ns (20 m) at most"; return; }
  dt_ext_set((uint32_t)(ps + 0.5f));
  dt_ext_changed();
  dt_go(V_SETTINGS, S_EXT);
}
// unit: 0 ns, 1 the cable's length (feet or metres, as Cable Check shows them), 2 off, 3 Cable Check's reading
static void dt_ext_enter(int unit) {
  float ps;
  if (unit == 2) ps = 0;
  else if (unit == 3) {
    dt_go(V_CABLE, 0); U.cab_ext = 1;               // measure it there (or take the last reading): USE brings it back here
    return;
  } else {
    if (!U.kp[0]) { dt_go(V_SETTINGS, S_EXT); return; }       // nothing typed: back unchanged
    float v = (float)dt_kp_value(1000) * 0.001f;               // what was typed (dt_kp_value gives it x 1000)
    if (unit == 0) ps = v * 1000.0f;
    else ps = v * ((DT_CFG_FLAGS & DT_FLAG_METRES) ? 1.0f : 0.3048f) * (1e12f / 299792458.0f) / dt_ext_vf();
  }
  if (!(ps <= (float)DT_EXT_MAX_PS)) { U.kp_err = "Too long: 100 ns (20 m) at most"; U.dirty = true; return; }
  dt_ext_set((uint32_t)(ps + 0.5f));
  dt_ext_changed();
  dt_go(V_SETTINGS, S_EXT);
}
// "5.0 ns, 1.0 m": the delay, and the length of the coax chosen in Cable Check that has it
static const char *dt_ext_text(char *b, uint32_t ps) {
  if (!ps) return "off";
  char *p = dt_fmt_fixed(b, ps / 1000.0f, 1); p = dt_cat(p, " ns, ");
  bool ft = !(DT_CFG_FLAGS & DT_FLAG_METRES);
  float len = ps * 1e-12f * 299792458.0f * dt_ext_vf() * (ft ? 3.28084f : 1.0f);
  p = dt_fmt_fixed(p, len, len < 10 ? 2 : 1); dt_cat(p, ft ? " ft" : " m");
  return b;
}
#endif

static void dt_kp_enter(uint32_t unit) {
  freq_t f = dt_kp_value(unit);
#ifdef DT_LITEVNA
  if (U.kp_ant) {                                  // Antenna Calculator: the frequency to work out lengths for
    if (!U.kp[0]) { dt_go(V_ANT, 0); return; }
    if (f < 100000 || f > FREQUENCY_MAX) { U.kp_err = f && f < 100000 ? "Too low: 100 kHz or more" : "Too high for this unit"; U.dirty = true; return; }
    U.ant_f = f;
    dt_go(V_ANT, 0);
    return;
  }
#endif
#ifdef DT_CUSTOM_RANGE
  if (U.kp_target >= 2) {                          // Custom range: its start (2) or its end (3)
    uint8_t row = (uint8_t)(U.kp_target - 2);
    if (!U.kp[0]) { dt_go(V_CUSTOM, row); return; }   // nothing typed: back unchanged
    if (f < DT_KP_MIN || f > FREQUENCY_MAX) {
#ifdef DT_V2
      U.kp_err = f && f < DT_KP_MIN ? "Too low: 10 kHz or more" : "Too high for this unit";
#else
      U.kp_err = dt_kp_low(f) ? "Too low: 10 kHz or more" : DT_TOO_HIGH;
#endif
      U.dirty = true;
      return;
    }
    if (row) U.cu_hi = f; else U.cu_lo = f;
    U.cu_err = 0;
    dt_go(V_CUSTOM, row + 1);                      // from the start on to the end, from the end to Use this range
    return;
  }
#endif
  if (U.kp_target) {                               // Antenna Check's TARGET: anywhere in the sweep on screen
    if (!U.kp[0]) { dt_go(V_CHECK, 0); return; }   // nothing typed: back unchanged
#ifdef DT_CUSTOM_RANGE
    // DT_V2: dt_kp_low() is not built there and the unit is not an H4, as in the Custom range's own check above
#ifdef DT_V2
    if (f < DT_KP_MIN || f > FREQUENCY_MAX) { U.kp_err = f && f < DT_KP_MIN ? "Too low: 10 kHz or more" : "Too high for this unit"; U.dirty = true; return; }
#else
    if (f < DT_KP_MIN || f > FREQUENCY_MAX) { U.kp_err = dt_kp_low(f) ? "Too low: 10 kHz or more" : DT_TOO_HIGH; U.dirty = true; return; }
#endif
    if (f < frequency0 || f > frequency1) { dt_goto_freq(f); return; }
#else
    if (f < frequency0 || f > frequency1) { U.kp_err = "Outside this band's sweep"; U.dirty = true; return; }
#endif
    dt_target_freq = f;
#ifdef DT_LITEVNA
    if (dt_band >= 0 && dt_band < DT_BAND_COUNT) dt_tgt_keep(dt_band, f);   // kept for this band, also after a restart; RESET takes it back
#endif
    dt_go(V_CHECK, 0);
    return;
  }
  if (!U.kp[0]) { dt_go(V_TUNE, 0); return; }      // nothing typed: back unchanged
  if (f < DT_KP_MIN || f > FREQUENCY_MAX) {
#ifdef DT_V2
    U.kp_err = f && f < DT_KP_MIN ? "Too low: 10 kHz or more" : "Too high for this unit";
#else
    U.kp_err = dt_kp_low(f) ? "Too low: 10 kHz or more" : DT_TOO_HIGH;
#endif
    U.dirty = true;
    return;
  }
  U.tune_f = f;
  while (U.tune_step > 0 && dt_tune_steps[U.tune_step] > f / 10) U.tune_step--;   // a step that fits
  dt_go(V_TUNE, 0);
  dt_tune_apply();
}

#ifdef DT_CUSTOM_RANGE
// BANDS > Custom range: the start and the end as rows to type, then "Use this range"
static void dt_custom_open(void) {
  U.cu_lo = dt_custom_lo; U.cu_hi = dt_custom_hi; U.cu_err = 0;
  dt_go(V_CUSTOM, dt_custom_hi ? 2 : 0);           // one is there already: a push opens it as it is
}
static void dt_kp_open_custom(uint8_t row) {       // 0 the start, 1 the end
  U.kp[0] = 0; U.kp_err = NULL; U.kp_target = (uint8_t)(2 + row);
#ifdef DT_LITEVNA
  U.kp_ant = 0;
#endif
#ifdef DT_PORT_EXT
  U.kp_ext = 0;
#endif
  dt_go(V_KEYPAD, 0);
}
static void dt_custom_use(void) {
  U.cu_err = !U.cu_lo || !U.cu_hi ? 1 : U.cu_hi <= U.cu_lo ? 2 : U.cu_hi - U.cu_lo < DT_CUSTOM_MIN_SPAN ? 3 : 0;
  if (U.cu_err) { U.dirty = true; return; }
  dt_custom_set(U.cu_lo, U.cu_hi);
  U.have = false;                                  // what was swept before is not this range
  dt_open_band(DT_BAND_CUSTOM);                    // Antenna Check, or Calibrate when nothing covers the range
}
#endif

// Wait until nothing touches the screen
static void dt_touch_wait_up(void) {
  while (touch_check() != EVT_TOUCH_NONE) chThdSleepMilliseconds(10);
}
// After a tap has been handled. A console command waiting for this thread ends the wait: with a
// touch sent over USB, the `release` that lifts it may be queued behind that command (issue #93).
// Nothing acts on a touch that is still down, only on a new press, so leaving early is safe.
// For the same reason the wait gives up after 2 seconds: a panel that reads pressed for good
// (stuck, or squeezed by its case) no longer freezes the screen, and the jog keeps working
// (suggested by Specter242, pull request #37).
#define DT_TOUCH_WAIT_TICKS 200   // x 10 ms
static void dt_touch(int lx, int ly);
static void dt_touch_wait_up_or_cmd(void) {
  { int tx, ty;                  // the tap that stopped the multi-band scan: carried out now (see dipstick.c)
    while (DT_SCAN_TAKEN(&tx, &ty)) dt_touch(tx, ty); }
  for (int t = 0; t < DT_TOUCH_WAIT_TICKS && touch_check() != EVT_TOUCH_NONE && !dt_console_waiting(); t++)
    chThdSleepMilliseconds(10);
}

static void dt_touch_calibrate(void) {
  // Started by a tap, the finger is still on the row: let it lift first, or the
  // routine takes that same tap as its first point and shows only the second
  // (issue #19)
  dt_touch_wait_up();
  ui_touch_cal_exec();    // turns the screen to landscape and back (ui.c)
}

#ifdef DT_LITEVNA
// The name keyboard. A letter is a capital at the start and after a space or a dash, small otherwise.
static void dt_kb_press(int i) {
  if (i < 0 || i >= DT_KB_COUNT) return;
  U.kb_sel = (uint8_t)i; U.dirty = true;
  if (i == DT_KB_DEL) { if (U.kb_n) U.kb[--U.kb_n] = 0; return; }
  if (i == DT_KB_OK) {                             // keep it (nothing typed: no name), back to the list
    while (U.kb_n && U.kb[U.kb_n - 1] == ' ') U.kb[--U.kb_n] = 0;
    dt_name_set(U.name_rec, U.kb);
    dt_go(V_SAVED, U.name_rec);
    return;
  }
  if (U.kb_n >= DT_NAME_LEN) return;
  char c = i == DT_KB_SPACE ? ' ' : dt_kb_chars[i];
  if (c == ' ' && (!U.kb_n || U.kb[U.kb_n - 1] == ' ')) return;            // no space first or twice
  if (c >= 'A' && c <= 'Z') {
    char b = U.kb_n ? U.kb[U.kb_n - 1] : ' ';
    if (!(b == ' ' || b == '-')) c = (char)(c - 'A' + 'a');
  }
  U.kb[U.kb_n++] = c; U.kb[U.kb_n] = 0;
}
// The key under a tap (portrait x, y), or -1
static int dt_kb_key_at(int x, int y) {
  if (y < DT_KB_Y || y >= DT_KB_Y + 5 * DT_KB_ROW_H) return -1;
  int r = (y - DT_KB_Y) / DT_KB_ROW_H;
  if (r < 4) return r * DT_KB_COLS + x * DT_KB_COLS / DT_W;
  return x < DT_W * 2 / 5 ? DT_KB_SPACE : x < DT_W * 7 / 10 ? DT_KB_DEL : DT_KB_OK;
}
#endif

static void dt_select(void) {
#if defined(DT_LITEVNA) && defined(DT_S21)
  if (U.conn) { uint8_t c = U.conn; U.conn = 0; U.dirty = true; if (c == 3) dt_part_go(); return; }   // START
#endif
  switch (U.view) {
  case V_HELP: dt_back(); break;
#ifdef DT_LITEVNA
  case V_PART: dt_part_go(); break;               // jog push: AGAIN
  case V_ANT: dt_goto_freq(U.ant_f); break;       // jog push: CHECK
  case V_SVC: dt_svc_go(U.sel); break;            // a tap or the jog: that service's frequency
  case V_RES: if (U.sel < U.res_n) dt_goto_freq(U.res_f[U.sel]); else if (U.res_nocal) dt_cal_from(V_RES, 0); break;   // a tap or the jog: Antenna Check at that frequency
  case V_FIT: dt_fit_go(U.sel); break;            // a tap or the jog: that band or service in Antenna Check
#endif
  case V_CABLE_TBL: dt_back(); break;
  case V_MENU:
    switch (U.sel) {
      case M_CHECK:    if (dt_band >= 0) dt_open_check(); else dt_go(V_GROUPS, 0); break;
#ifdef DT_LITEVNA
      case M_MULTI:    dt_fit_open(); break;                // one list for the band scan and the rating of the bands
#elif defined(DT_SCAN_GROUPS)
      case M_MULTI:    dt_scan_groups(1); break;
#else
      case M_MULTI:    dt_multi_reset(); dt_go(V_MULTI, 0); dt_multi_scan(); break;
#endif
      case M_TUNE:     dt_tune_open(); break;
      case M_CABLE:    dt_go(V_CABLE, 0); break;
#ifndef DT_LITEVNA
      case M_SAVED:    U.del_armed = 0; { int n = dt_saved_count(); dt_go(V_SAVED, n ? n - 1 : 0); } break;
#endif
#ifdef DT_LITEVNA
      case M_CAL:      dt_go(V_CAL_SETUP, dt_cal_sel_for_band()); break;   // the range of the band in use is marked, as CAL on Antenna Check does
#else
      case M_CAL:      dt_go(V_CAL_SETUP, 0); break;
#endif
      case M_SETTINGS: dt_go(V_SETTINGS, 0);
#ifdef DT_LITEVNA
                       U.set_g = 0;                // the four groups first
#endif
                       break;
      case M_SWR:      U.chart_adv = 0; dt_chart_open(DT_CHART_SWR); break;
      case M_ADV:      dt_go(V_ADV, 0); break;
    }
    break;
  case V_ADV:
#ifdef DT_LITEVNA
    if (U.sel == A_PART) { dt_part_open(); break; }
    if (U.sel == A_FAULT) { dt_fault_open(); break; }
    if (U.sel == A_ANT) { dt_ant_open(); break; }
    if (U.sel == A_SVC) { U.svc_g = 0; dt_go(V_SVC, 0); break; }
    if (U.sel == A_RES) { dt_res_open(); break; }
#endif
    if (U.sel == A_COAXT) { U.cx_step = 0; U.cx_err = 0; if (!U.cx_lstep) U.cx_lstep = 1; dt_go(V_COAXT, 0); }
#ifdef DT_LITEVNA
    else if (U.sel <= A_RX) { U.chart_adv = 1; dt_chart_open(DT_CHART_SMITH + U.sel - A_SMITH); }
#else
    else if (U.sel < A_COAXT) { U.chart_adv = 1; dt_chart_open(DT_CHART_SMITH + U.sel - A_SMITH); }
#endif
#ifdef DT_S21
    else if (U.sel == A_LOSS)   { dt_s21_open(V_CHART); DT_CONN_SET(1); }
    else if (U.sel == A_FILTER) dt_s21_open(V_FILTER);
    else if (U.sel == A_CHOKE)  { dt_s21_open(V_CHOKE); DT_CONN_SET(2); }
#endif
    break;
#ifdef DT_S21
  case V_FILTER:                                   // jog push: the main key
    if (U.fl_busy) break;
    if (U.s21_need) dt_s21_fix(V_FILTER); else dt_filter_measure();
    break;
  case V_CHOKE:                                    // a band's row: Loss / Gain there, wide
    if (U.multi_busy || U.s21_need || U.sel >= U.multi_n) break;
#ifdef DT_CHOKE_JIG
    if (U.ck_step) break;
#endif
    dt_select_band(DT_CHOKE_FIRST + U.sel);
    U.s21_wide = 1;
    dt_s21_open(V_CHART);
    break;
#endif
#ifndef DT_LITEVNA
  case V_MULTI:
    if (U.sel < U.multi_n) dt_open_band(dt_groups[U.multi_group].first + U.sel);
    break;
#endif
#ifdef DT_CUSTOM_RANGE
  case V_CUSTOM:
    if (U.sel < 2) dt_kp_open_custom(U.sel);
    else dt_custom_use();
    break;
#endif
  case V_GROUPS: {
#if defined(DT_SCAN_GROUPS) && !defined(DT_LITEVNA)
    if (U.scan_pick) {                             // scan this group
      U.multi_group = U.sel;
      dt_multi_reset(); dt_go(V_MULTI, 0); dt_multi_scan();
      break;
    }
#endif
#ifdef DT_LITEVNA
    if (dt_pf_nfav()) { if (U.sel == 0) { U.group = DT_FAVG; dt_go(V_BANDS, 0); break; } U.sel--; }   // the Favourites are the first row; below it the rows as they were
#endif
#ifdef DT_CUSTOM_RANGE
    if (U.sel == DT_GROUPS) { dt_custom_open(); break; }
#endif
#ifdef DT_LITEVNA
    if (U.sel >= DT_GROUPS) break;                  // a row that is not there (never read dt_groups[] past its end)
#endif
    U.group = U.sel;
    int sel = 0;
#ifdef DT_LITEVNA
    { int gi = dt_gindex(U.group, dt_band); if (gi >= 0) sel = gi; }
#else
    if (dt_band >= dt_groups[U.group].first && dt_band < dt_groups[U.group].first + dt_groups[U.group].count)
      sel = dt_band - dt_groups[U.group].first;
#endif
    dt_go(V_BANDS, sel);
    break;
  }
#ifdef DT_LITEVNA
  case V_BANDS:     dt_open_band(U.group == DT_FAVG ? dt_pf.fav[U.sel < dt_pf_nfav() ? U.sel : 0] : dt_gband(U.group, U.sel)); break;
#else
  case V_BANDS:     dt_open_band(dt_groups[U.group].first + U.sel); break;
#endif
#ifdef DT_BAND_RC_FIRST
  case V_CHAN:
    { int cb = U.sel / 8 < 5 ? U.sel / 8 : 0, ci = U.sel % 8;
      freq_t f = (freq_t)dt_fpv_ch[cb][ci] * 1000000;
      dt_ch_pick = (uint8_t)(cb * 8 + ci); dt_ch_pick_f = f;   // the row shows this channel while the target stays on it
      if (f >= frequency0 && f <= frequency1) { dt_target_freq = f; dt_go(V_CHECK, 0); }
      else dt_goto_freq(f); }                          // outside this band's sweep: the band that has it
    break;
#endif
  case V_CAL_SETUP:
#if defined(DT_LITEVNA) && defined(DT_CAL_SETS)
    if (U.sel == DT_CAL_SAVED_ROW) { dt_sets_open(); U.sets_cal = 1; break; }
#endif
#ifdef DT_CAL_EVERYTHING
    U.clr_armed = 0;
#endif
    dt_cal_start(U.sel); break;
  case V_CAL_STEP:  if (!U.cal_busy) dt_cal_measure(); break;
  case V_CAL_DONE:  dt_open_check(); break;
  case V_SETTINGS:
#ifdef DT_LITEVNA
    if (!U.set_g) { if (U.sel == 4) { U.del_armed = 0; int n = dt_saved_count(); dt_go(V_SAVED, n ? n - 1 : 0); return; } if (U.sel < 4) { int g = U.sel; U.set_g = (uint8_t)(g + 1); U.sel = dt_set_lo[g]; U.dirty = true; } return; }   // a group opens
#endif
    switch (U.sel) {
#ifdef DT_LITEVNA
      case S_THEME:  DT_CFG_THEME = (DT_CFG_THEME & 0xF0) | dt_theme_code[(DT_THEME_IDX + 1) % DT_THEME_COUNT]; break;
#else
      case S_THEME:  DT_CFG_THEME = (DT_CFG_THEME & 0xF0) | ((DT_THEME_IDX + 1) % DT_THEME_COUNT); break;
#endif
      case S_BRIGHT: config._brightness = config._brightness >= 100 ? 25 : config._brightness + 25 - config._brightness % 25;
#if defined(__LCD_BRIGHTNESS__) || defined(DT_LITEVNA)
                     lcd_setBrightness(config._brightness);
#endif
                     break;
      case S_SCREEN: DT_CFG_FLAGS ^= DT_FLAG_ROT_ALT; dt_apply_rotation(); break;
      case S_JOG:    DT_CFG_FLAGS ^= DT_FLAG_JOG_REV; break;
#ifdef DT_LITEVNA
      case S_LANG:   DT_LANG_TOGGLE(); dt_lang = DT_LANG_ON ? 1 : 0; break;
#endif
      case S_TOUCH:  dt_touch_calibrate(); break;
      case S_REF:    DT_CFG_FLAGS ^= DT_FLAG_Z75; break;
#ifdef DT_PORT_EXT
      case S_EXT:    dt_kp_open_ext(); return;
#endif
      case S_ITU: {
#ifdef DT_LITEVNA
        int r = dt_ctry[(dt_country() + 1) % DT_CTRY_N].itu;
        dt_country_set((dt_country() + 1) % DT_CTRY_N);
#else
        int r = dt_itu >= DT_ITU_R3 ? DT_ITU_R1 : dt_itu + 1;
        dt_itu_store(r);
        dt_itu_apply(r);
#endif
        (void)r;
#ifdef DT_LITEVNA
        if (dt_band >= 0 && DT_BAND_HIDDEN(dt_band)) dt_band = dt_band_shown(dt_band);   // the band is not this country's: the nearest one that is
#endif
        if (dt_band >= 0) dt_select_band(dt_band);   // refresh sweep to the region's band edges
        break;
      }
      case S_GEN:    if (++config._band_mode >= 3) config._band_mode = 0;
                     si5351_set_band_mode(config._band_mode); break;
      case S_DFU:
        if (!U.dfu_armed) { U.dfu_armed = 1; U.dirty = true; return; }   // first press asks
#ifdef __DFU_SOFTWARE_MODE__
        ui_enter_dfu();
#endif
        return;
#ifdef DT_CAL_SETS
      case S_AVG: { unsigned n = DT_AVG_N; n = n >= 8 ? 1 : n * 2;      // off, 2, 4, 8 and round again; the average starts over
                    config._reserved[3] = (uint8_t)(0xA0 | DT_AVG_KEEP() | (n == 8 ? 3 : n == 4 ? 2 : n == 2 ? 1 : 0)); dt_avg_have = 0; break; }
      case S_SETS:    dt_sets_open(); return;
#else
      case S_BACKUP:  U.sd_armed = 0; { int n = dt_sd_backup(); dt_sd_result(n, dt_tr(" saved")); } U.dirty = true; return;
      case S_RESTORE:
        if (!U.sd_armed) { U.sd_armed = 1; U.sd_msg = NULL; U.dirty = true; return; }   // first press asks
        U.sd_armed = 0; { int n = dt_sd_restore(0); dt_sd_result(n, dt_tr(" restored")); } U.dirty = true; return;
#endif
      case S_ABOUT:  dt_go(V_ABOUT, 0); return;
    }
    dt_save_config();
    U.dirty = true;
    break;
  case V_ABOUT: dt_back(); break;
  case V_SAVED: dt_saved_compare(U.sel); break;
#ifdef DT_LITEVNA
  case V_NAME:
    if (U.sel == DT_NAME_OWN) {                    // the keyboard, with the name there is now to change
      const char *cur = dt_saved_name(DT_SAVED_AREA[U.name_rec].seq);
      memset(U.kb, 0, sizeof U.kb);
      if (cur) strncpy(U.kb, cur, DT_NAME_LEN);
      U.kb_n = (uint8_t)strlen(U.kb); U.kb_sel = 0;
      dt_go(V_NAMEKB, 0);
    } else {                                       // No name, or a ready-made one: kept, back to the list
      dt_name_set(U.name_rec, U.sel == DT_NAME_NONE ? NULL : dt_name_list[U.sel]);
      dt_go(V_SAVED, U.name_rec);
    }
    break;
  case V_NAMEKB: dt_kb_press(U.kb_sel); break;      // jog push: the key it is on
#endif
#ifdef DT_CAL_SETS
  case V_SETS:  U.dirty = true; break;               // a tap or the jog picks the row; SAVE and LOAD act on it
#endif
  case V_TUNE:  U.tune_step = (U.tune_step + 1) % DT_TUNE_STEPS; U.dirty = true; break;   // jog push: next step
  case V_CHART:
#ifdef DT_S21
    if (U.chart == DT_CHART_LOSS) {                // jog push: the band, or wide
#ifdef DT_BAND_PICK
      dt_pick_start();
#else
      if (!U.s21_need) { U.s21_wide ^= 1; U.mk_set = 0; dt_s21_setup(); }
#endif
      break;
    }
#endif
#ifdef DT_LITEVNA
    if (U.chart == DT_CHART_FAULT) { U.fault_zoom ^= 1; U.mk_set = 0; U.dirty = true; break; }   // jog push: zoom in or out
#endif
    U.chart = (U.chart + 1) % DT_CHART_COUNT; U.dirty = true; break;          // jog push: next chart
  case V_CABLE:
    if (U.vf_edit) dt_vf_fire(U.vf_key);
    else if (U.cab_pick) dt_coax_choose(U.cab_pick_sel);
    else dt_cable_measure();
    break;
  case V_KEYPAD:
#ifdef DT_PORT_EXT
    if (U.kp_ext) { dt_ext_enter(1); break; }      // jog push: the length
#endif
    dt_kp_enter(1000000); break;                   // jog push: MHz
  case V_COAXT:                                    // jog push: the main key
    if (U.cx_busy) break;
    if (U.cx_step == 0) { U.cx_step = 1; U.dirty = true; }
    else if (U.cx_step == 1) dt_cx_open();
    else if (U.cx_step == 2) dt_cx_short();
    else dt_back();
    break;
  }
}

// Where the jog sets a value rather than moving through a list: a frequency, a marker, a
// length or a custom velocity factor. dt_move() takes +1 as both "down the list" and "more",
// which made the wheel that moves a list up lower a value (issue #315). On these screens the
// jog's direction is turned round, so rolling the wheel up moves a list up and a value up.
// The keys (-, +, UP, DOWN) call dt_move() directly and are not affected.
static bool dt_jog_sets_value(void) {
  switch (U.view) {
  case V_TUNE: case V_CHECK: case V_CHART: return true;
  case V_COAXT: return U.cx_step == 0;
  case V_CABLE: return !U.vf_edit && !U.cab_pick && dt_vf_on();
  default: return false;
  }
}

static void dt_move(int dir) {
#ifdef DT_LITEVNA
  if (U.view == V_BANDS) U.exp_msg = NULL;        // the "favourites are full" line goes when the cursor moves
#endif
#if defined(DT_LITEVNA) && defined(DT_S21)
  if (U.conn) return;
#endif
  if (U.view == V_TUNE) { dt_tune_move(dir); return; }
#ifdef DT_LITEVNA
  if (U.view == V_NAMEKB) {                        // the jog walks the keys, row after row
    U.kb_sel = (uint8_t)((U.kb_sel + DT_KB_COUNT + (dir > 0 ? 1 : -1)) % DT_KB_COUNT); U.dirty = true;
    return;
  }
#endif
#ifdef DT_LITEVNA
  if (U.view == V_ANT) {                           // jog: the wire factor, one percent at a time
    int v = (U.ant_vf ? U.ant_vf : 95) + (dir > 0 ? 1 : -1);
    U.ant_vf = (uint8_t)(v < 80 ? 80 : v > 100 ? 100 : v); U.dirty = true;
    return;
  }
#endif
  if (U.view == V_COAXT) {                         // jog sets the real length
    if (U.cx_step != 0) return;
    int v = U.cx_len10 + (dir > 0 ? 1 : -1) * dt_cx_steps[U.cx_lstep % 3];
    if (v < 0) v = 0;
    if (v > 9999) v = 9999;
    U.cx_len10 = (int16_t)v; U.dirty = true;
    return;
  }
  if (U.view == V_CABLE && U.vf_edit) {            // jog walks the keypad; push activates the key
    U.vf_key = (uint8_t)((U.vf_key + 12 + (dir > 0 ? 1 : -1)) % 12);
    U.dirty = true;
    return;
  }
  if (U.view == V_CABLE && U.cab_pick) {           // jog moves the highlight; SELECT saves it
    U.cab_pick_sel = (U.cab_pick_sel + DT_COAX_COUNT + (dir > 0 ? 1 : -1)) % DT_COAX_COUNT;
    U.dirty = true;
    return;
  }
  if (U.view == V_CABLE && dt_vf_on()) { dt_vf_nudge(dir); return; }   // don't wipe a typed VF by stepping cables
  if (U.view == V_CABLE) {                         // list closed: jog still steps the coax type
    int c = (DT_COAX_IDX + (dir > 0 ? 1 : DT_COAX_COUNT - 1)) % DT_COAX_COUNT;
    dt_coax_set(c);
    U.dirty = true;
    return;
  }
#if DT_SMALL
  if (U.view == V_HELP) {                          // 2.8": jog turns the help pages
    int p = U.sel + dir, n = dt_help_pages(dt_help_text(U.help_from));
    if (p >= 0 && p < n) { U.sel = (uint8_t)p; U.dirty = true; }
    return;
  }
#endif
  if (U.view == V_CHART) {                         // jog moves the marker
    int mk = U.mk + dir;
    if (mk >= 0 && mk < DT_CHART_MAX) U.mk = mk;
    U.mk_set = 1; U.dirty = true;
    return;
  }
  if (U.view == V_CHECK) {                         // jog nudges the target frequency
    freq_t span = dt_band >= 0 ? dt_band_hi(dt_band) - dt_band_lo(dt_band) : frequency1 - frequency0;
    freq_t step = span / 50 ? span / 50 : 1;
    freq_t t = dt_target_freq ? dt_target_freq : get_sweep_frequency(ST_CENTER);
    if (dir > 0 && t + step <= frequency1) t += step;
    if (dir < 0 && t >= frequency0 + step) t -= step;
    dt_target_freq = t;
    U.dirty = true;
    return;
  }
#ifdef DT_LITEVNA
  if (U.view == V_CAL_STEP && U.cal_step < 3) {    // jog picks the part to measure next
    if (U.cal_busy) return;
    U.cal_step = (uint8_t)((U.cal_step + 3 + (dir > 0 ? 1 : 2)) % 3);
    U.cal_warn = 0; U.dirty = true;
    return;
  }
#endif
  int n = dt_list_len();
  if (!n) return;
  U.del_armed = 0; U.sd_armed = 0; U.sd_msg = NULL; U.dfu_armed = 0; U.cal_armed = 0; DT_SETS_RESET
#ifdef DT_CAL_EVERYTHING
  U.clr_armed = 0;
#endif
#ifdef DT_LITEVNA
  { int off = dt_set_off(); U.sel = (uint8_t)(off + (U.sel - off + n + (dir > 0 ? 1 : -1)) % n); }   // inside a Settings group
#else
  U.sel = (U.sel + n + (dir > 0 ? 1 : -1)) % n;
#endif
  U.dirty = true;
}

// Soft key k pressed on the current view
static void dt_key(int k) {
#ifdef DT_LITEVNA
  if (dt_kmap_on && k >= 0 && k < 5) k = dt_kmap[k];   // keys that are not drawn any more: the numbers keep their old meaning
#endif
#if defined(DT_LITEVNA) && defined(DT_S21)
  if (U.conn) { uint8_t c = U.conn; if (k == 0) dt_back(); else { U.conn = 0; U.dirty = true; if (c == 3) dt_part_go(); } return; }   // BACK, START
#endif
  switch (U.view) {
#ifdef DT_LITEVNA
  case V_RES:                                      // BACK, SCAN, OPEN
    if (U.multi_busy) break;
    if (k == 0) dt_back();
    if (k == 1) dt_res_scan();
    if (k == 2 && U.res_nocal) dt_cal_from(V_RES, 0);
    if (k == 3) dt_select();
    break;
  case V_FIT:                                      // BACK, SCAN, OPEN
    if (U.multi_busy) break;
    if (k == 0) dt_back();
    if (k == 1) dt_fit_scan();
    if (k == 2) { U.fit_grp = (uint8_t)((U.fit_grp + 1) % (DT_GROUPS + 1)); dt_fit_open(); }   // all, then each group in turn
    if (k == 3 && U.fit_n + (U.fit_nocal ? 1 : 0) > DT_FIT_WIN) {          // PAGE: the next rows, round to the first again
      int total = U.fit_n + (U.fit_nocal ? 1 : 0), nt = U.fit_top + DT_FIT_WIN;
      U.fit_top = (uint8_t)(nt >= total ? 0 : nt); U.sel = U.fit_top; U.dirty = true;
    } else if (k == 3 || k == 4) dt_select();
    break;
  case V_ANT:                                      // BACK, FREQ, FACTOR, CHECK
    if (k == 0) dt_back();
    if (k == 1) dt_kp_open_ant();
    if (k == 2) { static const uint8_t st[] = {90, 92, 95, 97, 100}; int i = 0; while (i < 4 && st[i] <= U.ant_vf) i++; U.ant_vf = st[i == 4 && st[4] <= U.ant_vf ? 0 : i]; U.dirty = true; }
    if (k == 3) dt_goto_freq(U.ant_f);
    break;
  case V_PART:                                     // BACK, AGAIN (CAL with no calibration)
    if (k == 0) dt_back(); else if (k == 2 && U.part.state == DT_PART_NOCAL) dt_cal_from(V_PART, 0); else dt_part_go();
    break;
#endif
  case V_CHECK:                                    // MENU, down, BAND or CLEAR, up, SAVE or CAL
    if (k == 0) dt_go(V_MENU, M_CHECK);
#ifdef DT_LITEVNA
    if (k == 1) dt_hold_toggle();
    if (k == 2 && dt_hold) { dt_export_result(dt_export_sd(0), 0); break; }   // TO SD
#else
    if (k == 1) dt_band_step(-1);
#endif
    if (k == 2) {
      if (U.cmp_seq) { U.cmp_seq = 0; U.dirty = true; }   // CLEAR the saved curve
      else dt_go(V_GROUPS, 0);
    }
    if (k == 3) dt_band_step(1);
    if (k == 4) {
      if (!dt_cal_ok()) {                           // CAL: calibrate this band's range
        int sel = dt_band >= 0 ? DT_CAL_SEL_BAND : 0;
        for (int i = 0; dt_band >= 0 && i < DT_CAL_WIDE; i++)
          if (dt_band_lo(dt_band) >= dt_cal_ranges[i].lo && dt_band_hi(dt_band) <= dt_cal_ranges[i].hi) { sel = i; break; }
        dt_go(V_CAL_SETUP, sel);
      } else {                                      // SAVE, then show it in the list
        int i = dt_saved_add();
        if (i >= 0) { U.del_armed = 0; dt_go(V_SAVED, i); }
      }
    }
    break;
#ifndef DT_LITEVNA
  case V_MULTI:
    if (U.multi_busy) break;
    if (k == 0) dt_back();
#ifdef DT_SCAN_GROUPS
    if (k == 1) dt_scan_groups(2);
#else
    if (k == 1) { U.multi_group = (U.multi_group + 1) % DT_GROUPS; dt_multi_reset(); U.sel = 0; U.dirty = true; dt_multi_scan(); }
#endif
    if (k == 2) dt_multi_scan();
    if (k == 3) dt_select();
    break;
#endif
#ifdef DT_CAL_EVERYTHING
  case V_CAL_SETUP:                                // MENU, UP, DOWN, START; on a row calibrated here: ..., CLEAR, START
    if (k == 0) dt_back();
    else if (k == 1 || k == 2) dt_move(k == 1 ? -1 : 1);
    else if (k == 3 && !U.cal_armed && U.sel < DT_CAL_PRESETS + (dt_band >= 0) && dt_cal_row_slot(U.sel) >= 0) dt_cal_clear();
    else dt_select();
    break;
#endif
  case V_CAL_STEP:
    if (U.cal_busy) break;
#ifdef DT_S21
    if (U.cal_step == 3) { if (k == 0) dt_thru_skip(); else dt_thru_measure(); break; }   // SKIP, MEASURE
#endif
    if (k == 0) dt_back();
#ifdef DT_DEEPVNA
    else if (U.cal_warn == 6) dt_cal_measure();
    else if (U.cal_warn == 7) dt_cal_redo_open();
#endif
#ifdef DT_LITEVNA
    else if (U.cal_warn == 5 || U.cal_warn == 8) dt_cal_redo_open();
#else
    else if (U.cal_warn == 5) dt_cal_redo_open();
#endif
    else if (U.cal_warn && k == 1) dt_cal_advance();
    else if (U.cal_warn == 4) dt_cal_redo_open();
    else dt_cal_measure();
    break;
  case V_CAL_DONE:
#ifdef DT_LITEVNA
    if (k == 0 && U.cal_ret) dt_cal_return();
    else
#endif
    if (k == 0) dt_go(V_MENU, M_CHECK);
    if (k == 1) dt_cal_begin(U.cal_range);
    if (k == 2) dt_open_check();
    break;
  case V_ABOUT:
    dt_back();
    break;
#ifdef DT_CAL_SETS
  case V_SETS:                                       // BACK, SAVE, LOAD
    if (k == 0) { dt_back(); break; }
    dt_sets_key(k);
    break;
#endif
#ifdef DT_LITEVNA
  case V_NAMEKB:                                   // BACK, DEL, CLEAR, OK
    if (k == 0) dt_back();
    if (k == 1) dt_kb_press(DT_KB_DEL);
    if (k == 2) { memset(U.kb, 0, sizeof U.kb); U.kb_n = 0; U.dirty = true; }
    if (k == 3) dt_kb_press(DT_KB_OK);
    break;
#endif
  case V_SAVED:
    if (!dt_saved_count() || k == 0) { dt_back(); break; }
    if (k == 1) {
      if (!U.del_armed) U.del_armed = 1;            // first press asks, second deletes
      else {
        U.del_armed = 0;
        dt_saved_delete(U.sel);
        int n = dt_saved_count();
        if (U.sel >= n) U.sel = n ? n - 1 : 0;
      }
      U.dirty = true;
    }
#ifdef DT_LITEVNA
    if (k == 2) {                                   // NAME: the list of names, on the one in use
      U.name_rec = U.sel; U.del_armed = 0;
      const char *cur = dt_saved_name(DT_SAVED_AREA[U.sel].seq);
      int sel = DT_NAME_OWN;                       // no name yet, or one typed: the keyboard row; a ready-made one: that row
      for (int i = 2; cur && i < DT_NAME_COUNT; i++) if (!strcmp(cur, dt_name_list[i])) sel = i;
      dt_go(V_NAME, sel);
    }
    if (k == 3) dt_saved_compare(U.sel);
#else
    if (k == 2) dt_saved_compare(U.sel);
#endif
    break;
  case V_TUNE:
    if (k == 0) dt_go(V_MENU, M_TUNE);
    if (k == 1) { U.tune_step = (U.tune_step + 1) % DT_TUNE_STEPS; U.dirty = true; }
    if (k == 2) dt_tune_move(-1);
    if (k == 3) dt_tune_move(1);
    if (k == 4) dt_kp_open();
    break;
#ifdef DT_S21
  case V_FILTER:                                   // BACK, CHART, MEASURE (or BACK and THRU / CAL)
    if (U.fl_busy) break;
    if (k == 0) dt_back();
    else if (U.s21_need) dt_s21_fix(V_FILTER);
    else if (k == 1) { U.s21_wide = 1; dt_s21_open(V_CHART); }
#ifdef DT_BAND_PICK
    else if (k == 3) dt_pick_start();
#endif
    else dt_filter_measure();
    break;
  case V_CHOKE:                                    // BACK, UP, DOWN, MEASURE (or BACK and THRU / CAL)
    if (U.multi_busy) break;
#ifdef DT_CHOKE_JIG
    if (U.ck_step && !U.s21_need) {                // reading the leads: BACK gives it up, MEASURE takes the step
      if (k == 0) { U.ck_step = U.ck_jig = U.ck_err = 0; U.dirty = true; }
      else if (k == 1) dt_choke_leads();
      break;
    }
#endif
    if (k == 0) dt_back();
    else if (k < 3) dt_move(k == 1 ? -1 : 1);
    else if (U.s21_need) dt_s21_fix(V_CHOKE);
#ifdef DT_CHOKE_JIG
    else if (U.sel >= DT_CHOKE_HF && !U.ck_done) { U.ck_step = 1; U.ck_err = 0; U.dirty = true; }
    else dt_choke_measure(0);
#else
    else dt_choke_measure(0);
#endif
    break;
#endif
  case V_CHART:
#ifdef DT_S21
    if (U.chart == DT_CHART_LOSS) {                // BACK, down, up, FILTER, WIDE or BAND (or BACK and THRU / CAL)
      if (k == 0) dt_back();
      else if (U.s21_need) dt_s21_fix(V_CHART);
#if defined(DT_LITEVNA) && defined(DT_BAND_PICK)
      else if (k == 2 && dt_hold) dt_export_result(dt_export_sd(1), 1);   // TO SD: S21 as a CSV
      else if (k == 2) dt_pick_start();
      else if (k == 1) dt_hold_toggle();
#else
      else if (k == 1 || k == 2) { dt_band_step(k == 1 ? -1 : 1); U.mk_set = 0; dt_s21_setup(); }
#endif
#ifdef DT_LITEVNA
      else if (k == 3 && dt_hold) { dt_ref21_toggle(); U.dirty = true; }
#endif
      else if (k == 3) dt_s21_open(V_FILTER);
      else { U.s21_wide ^= 1; U.mk_set = 0; dt_s21_setup(); }
      break;
    }
#endif
#ifdef DT_LITEVNA
    if (U.chart == DT_CHART_FAULT) {               // BACK, HOLD, ZOOM
      if (k == 0) dt_back();
      if (k == 1) dt_hold_toggle();
      if (k == 2) { U.fault_zoom ^= 1; U.mk_set = 0; U.dirty = true; }
      if (k == 3 && U.fault_nocal) dt_cal_from(V_CHART, 1);
      break;
    }
#endif
    if (k == 0) dt_back();
#if defined(DT_LITEVNA) && defined(DT_BAND_PICK)
    if (k == 1) dt_hold_toggle();
    if (k == 2) { if (U.mkb_on) U.mkb_on = 0; else { U.mkb = U.mk; U.mkb_on = 1; U.mk_set = 1; } U.dirty = true; }   // B where A is now; A stays where the jog leaves it
#else
    if (k == 1) { dt_band_step(-1); U.mk_set = 0; }
#endif
#if defined(DT_LITEVNA) && defined(DT_BAND_PICK)
#else
    if (k == 2) { dt_band_step(1); U.mk_set = 0; }
#endif
    if (k == 3) { U.chart = (U.chart + 1) % DT_CHART_COUNT; U.dirty = true; }
#ifdef DT_BAND_PICK
    if (k == 4 && dt_hold) dt_export_result(dt_export_sd(0), 0);   // TO SD
    else if (k == 4) dt_pick_start();
#endif
    break;
  case V_CABLE:
    if (U.cab_busy) break;
    if (U.vf_edit) {
      if (k == 0) { U.vf_edit = 0; U.vf_err = 0; U.dirty = true; }
      if (k == 1) dt_vf_commit();
      break;
    }
    if (U.cab_pick) {
      if (k == 0) dt_coax_close();
      if (k == 1) dt_vf_open();
      if (k == 2) dt_coax_choose(U.cab_pick_sel);
      break;
    }
#ifdef DT_PORT_EXT
    if (U.cab_ext) {                               // CANCEL, COAX, M / FT, USE, MEASURE
      if (k == 0) dt_go(V_SETTINGS, S_EXT);        // the old value stays
      if (k == 3 && U.cab_nocal == 1) dt_cal_from(V_CABLE, 0);
      else if (k == 3 && dt_ext_cable_ok()) dt_ext_use_cable();
      else if (k == 3) dt_cable_measure();               // the key reads MEASURE while there is nothing to use
      else if (k == 1) dt_coax_open();
      else if (k == 2) { DT_CFG_FLAGS ^= DT_FLAG_METRES; dt_save_config(); U.dirty = true; }
      else if (k == 4) dt_cable_measure();
      break;
    }
#endif
    if (k == 0) dt_go(V_MENU, M_CABLE);
    if (k == 1) dt_coax_open();
    if (k == 2) { DT_CFG_FLAGS ^= DT_FLAG_METRES; dt_save_config(); U.dirty = true; }
#ifdef DT_LITEVNA
    if (k == 3 && U.cab_nocal == 1) dt_cal_from(V_CABLE, 0);
    else
#endif
    if (k == 3) dt_go(V_CABLE_TBL, 0);
    if (k == 4) dt_cable_measure();
    break;
  case V_CABLE_TBL:
    if (k == 0) dt_back();
    break;
  case V_KEYPAD:
    if (k == 0) dt_back();
#ifdef DT_PORT_EXT
    else if (U.kp_ext) {                           // BACK, OFF, CABLE, NS, FT (or M)
      if (k == 1) dt_ext_enter(2);
      if (k == 2) dt_ext_enter(3);
      if (k == 3) dt_ext_enter(0);
      if (k == 4) dt_ext_enter(1);
    }
#endif
#ifdef DT_CUSTOM_RANGE
    else if (U.kp_target >= 2) {                   // Custom range: BACK, kHz, MHz
      if (k == 1) dt_kp_enter(1000);
#ifdef DT_FREQ64
      if (k == 2) dt_kp_enter(1000000);
      if (k == 3) dt_kp_enter(1000000000);         // GHz
#else
      if (k == 2) dt_kp_enter(1000000);
#endif
    }
#endif
    else if (U.kp_target) {                        // BACK, RESET, kHz, MHz (with GHz: BACK, RESET, kHz, GHz, MHz)
      if (k == 1) {
#ifdef DT_LITEVNA
        if (dt_band >= 0 && dt_band < DT_BAND_COUNT) dt_tgt_keep(dt_band, 0);   // the kept target goes too
#endif
        dt_mode_apply(); dt_go(V_CHECK, 0);
      }
      if (k == 2) dt_kp_enter(1000);
#ifdef DT_FREQ64
      if (k == 3) dt_kp_enter(1000000);
      if (k == 4) dt_kp_enter(1000000000);         // GHz
#else
      if (k == 3) dt_kp_enter(1000000);
#endif
    } else {                                       // BACK, kHz, MHz
      if (k == 1) dt_kp_enter(1000);
#ifdef DT_FREQ64
      if (k == 2) dt_kp_enter(1000000);
      if (k == 3) dt_kp_enter(1000000000);         // GHz
#else
      if (k == 2) dt_kp_enter(1000000);
#endif
    }
    break;
  case V_HELP:
    if (k == 0) dt_back();
#if DT_SMALL
    if (k == 1) { U.sel = (uint8_t)((U.sel + 1) % dt_help_pages(dt_help_text(U.help_from))); U.dirty = true; }   // MORE, round to the first
#endif
    break;
  case V_COAXT:
    if (U.cx_busy) break;
    if (U.cx_step == 0) {                          // BACK, STEP, -, +, NEXT
      if (k == 0) dt_back();
      if (k == 1) { U.cx_lstep = (U.cx_lstep + 1) % 3; U.dirty = true; }
      if (k == 2) dt_move(-1);
      if (k == 3) dt_move(1);
      if (k == 4) dt_select();
    } else if (U.cx_step < 3) {
      if (k == 0) dt_back();
      if (k == 1) dt_select();
#ifdef DT_LITEVNA
      if (k == 2 && U.cx_err == 1) dt_cal_from(V_COAXT, 0);
#endif
    } else {
      bool use = dt_cx_vf_ok();                    // BACK, M or FT, AGAIN, USE VF
      if (k == 0) dt_go(V_ADV, A_COAXT);
      if (k == 2) { U.cx_step = 0; U.dirty = true; }
      if (k == 1) {                                // units: keep the length the same
        float lm = dt_cx_len_m();
        DT_CFG_FLAGS ^= DT_FLAG_METRES; dt_save_config();
        float v = (DT_CFG_FLAGS & DT_FLAG_METRES) ? lm : lm * 3.28084f;
        U.cx_len10 = (int16_t)(v * 10.0f + 0.5f);
        U.dirty = true;
      }
      if (k == 3 && use) dt_cx_use_vf();
    }
    break;
#ifdef DT_LITEVNA
  case V_BANDS:                                    // BACK, FAV, (DOWN), SELECT
    if (k == 0) dt_back();
    if (k == 1) {
      int n = dt_list_len();
      if (n) {
        int b = U.group == DT_FAVG ? dt_pf.fav[U.sel < n ? U.sel : 0] : dt_gband(U.group, U.sel);
        U.exp_msg = NULL; U.exp_bad = 0;
        if (!dt_fav_toggle(b)) { U.exp_msg = "Favourites are full (8). Take one off with UNFAV first."; U.exp_bad = 1; }
        if (U.group == DT_FAVG) { int m = dt_pf_nfav(); if (!m) { dt_go(V_GROUPS, U.band_pick ? DT_GROUPS - 1 : DT_GROUPS); break; } if (U.sel >= m) U.sel = (uint8_t)(m - 1); }
        U.dirty = true;
      }
    }
    if (k == 2) dt_move(1);
    if (k == 3) dt_select();
    break;
#endif
  default:                                         // lists: BACK or MENU, UP, DOWN, SELECT
    if (k == 0) dt_back();
    if (k == 1) dt_move(-1);
    if (k == 2) dt_move(1);
    if (k == 3) dt_select();
    break;
  }
}

//------------------------------------------------------------------------------
// Input
//------------------------------------------------------------------------------
// Landscape touch coordinates (from the touch calibration) to portrait screen coordinates
static void dt_touch_to_portrait(int lx, int ly, int *x, int *y) {
  if (DT_CFG_FLAGS & DT_FLAG_ROT_ALT) { *x = ly; *y = LCD_WIDTH - 1 - lx; }
  else                                { *x = LCD_HEIGHT - 1 - ly; *y = lx; }
}

static void dt_help_open(void) {
  if (!dt_help_text(U.view)) return;
  U.help_from = U.view; U.help_sel = U.sel;
  dt_go(V_HELP, 0);
}

#ifdef DT_LITEVNA
// HOLD: stop sweeping and keep the last sweep on the screen, so a reading can be read in peace (or a photo taken).
// Only with a sweep on the screen; whatever changes what is swept, or leaving the screen, ends it.
static void dt_hold_toggle(void) {
  if (!dt_hold && !U.have) return;
  U.exp_msg = NULL;
  dt_hold ^= 1; dt_avg_have = 0;                 // at once; a sweep a press cut short is finished by the main loop (dipstick.c). An average from before the pause is not this antenna's
  U.dirty = true;
}
#endif
static void dt_touch(int lx, int ly) {
  int x, y;
  dt_touch_to_portrait(lx, ly, &x, &y);
#ifdef DT_LITEVNA
  {                                                // the help button is small: the whole title, and a little below the bar where nothing else sits there
    int below = (U.view == V_CHECK || U.view == V_CHART || U.view == V_TUNE) ? 14 : 0;
    int tx = 200;                                  // the title, the "?" and the empty stretch after them (the status cells start at 220)
    if (y < DT_STATUS_H + below && x < tx) { dt_help_open(); return; }
  }
#else
  if (y < DT_STATUS_H && x < DT_W / 2) { dt_help_open(); return; }   // tap the title: help
#endif
  if (y >= DT_KEYS_Y) {
    dt_build_model();                              // key layout for this view
    int k = dt_key_at(&M, x);
    if (k >= 0) dt_key(k);
    return;
  }
  if (DT_CONN_ON) return;                          // the connect page has only its two keys
#ifdef DT_LITEVNA
  if (U.view == V_NAMEKB) { dt_kb_press(dt_kb_key_at(x, y)); return; }
  if (U.view == V_ANT) { if (y < DT_STATUS_H + 90) dt_kp_open_ant(); return; }       // a tap on the frequency types a new one
#endif
#ifdef DT_BAND_RC_FIRST
  if (U.view == V_CHAN) {                          // a tap on a cell: that channel
    int cell = dt_chan_at(x, y);
    if (cell >= 0) { U.sel = (uint8_t)cell; dt_select(); }
    return;
  }
#endif
#if !defined(DT_V2) || defined(DT_LITEVNA)
  // Calibration steps: a tap on the highlighted step measures, as MEASURE and the jog push do.
  // The row carries a "now" arrow and looks like a button; a tap on it used to do nothing, and
  // a calibration that was tapped through instead of measured was never made.
#ifdef DT_LITEVNA
  // Any part may come next: a tap on another row picks it (a warning belonged to the one before);
  // a tap on the picked row measures it, as before
  if (U.view == V_CAL_STEP && U.cal_step < 3 && y >= DT_CAL_ROWS_Y && y < DT_CAL_ROWS_Y + 3 * DT_CAL_ROW_H) {
    if (U.cal_busy) return;
    int row = (y - DT_CAL_ROWS_Y) / DT_CAL_ROW_H;
    if (row != U.cal_step) { U.cal_step = (uint8_t)row; U.cal_warn = 0; U.dirty = true; return; }
    if (U.cal_warn == 4 || U.cal_warn == 5 || U.cal_warn == 8) dt_cal_redo_open(); else dt_cal_measure();
    return;
  }
#else
  if (U.view == V_CAL_STEP && y >= DT_CAL_ROWS_Y + U.cal_step * DT_CAL_ROW_H && y < DT_CAL_ROWS_Y + (U.cal_step + 1) * DT_CAL_ROW_H) {
    if (U.cal_busy) return;
    if (U.cal_warn == 4 || U.cal_warn == 5) dt_cal_redo_open(); else dt_cal_measure();
    return;
  }
#endif
#endif
#ifdef DT_S21
  int row_h = U.view == V_CHOKE ? DT_CHOKE_ROW_H : U.view == V_MENU || U.view == V_ADV ? DT_MENU_ROW_H : DT_LIST_ROW_H;
#else
  int row_h = U.view == V_MENU || U.view == V_ADV ? DT_MENU_ROW_H : DT_LIST_ROW_H;
#endif
#ifdef DT_LITEVNA
  if ((U.view == V_MENU || U.view == V_ADV || U.view == V_SETTINGS) && M.sect_n && y >= DT_STATUS_H) {   // captions between the groups of rows
    int rh = dt_list_rows_h(&M, DT_SECT_ROW_H);                // as build_list draws the rows
    int yy = DT_STATUS_H;
    for (int i = 0; i < M.n_items; i++) {
      int top = yy;                                           // a tap on a caption counts for the row under it
      for (int s = 0; s < M.sect_n; s++) if (M.sect_at[s] == i) yy += DT_SECT_H;
      yy += rh;
      if (y >= top && y < yy) {
        if (i != U.sel) { U.del_armed = 0; U.sd_armed = 0; U.sd_msg = NULL; U.dfu_armed = 0; U.cal_armed = 0; DT_SETS_RESET
#ifdef DT_CAL_EVERYTHING
          U.clr_armed = 0;
#endif
        }
        U.sel = i; dt_select(); return;
      }
    }
    return;
  }
#endif
  if (dt_list_len() && y >= DT_STATUS_H) {
    // A long list is drawn with tighter rows (build_list): use the same height
    // here, or taps further down the list land on the row above
#ifdef DT_LITEVNA
    row_h = dt_list_rows_h(&M, row_h);                           // with the tighter rows of note_tight too
#else
    if (dt_list_len() * row_h > DT_KEYS_Y - DT_STATUS_H) row_h = (DT_KEYS_Y - DT_STATUS_H) / dt_list_len();
#endif
    int i = (y - DT_STATUS_H) / row_h;
    if (i < dt_list_len() && DT_FIT_ROW_OK(i)) {
#if !defined(DT_V2) || defined(DT_LITEVNA)             // the H4 first; the ports get it with their next builds
      if (i + DT_SET_OFF() + DT_FIT_OFF() != U.sel) {               // a tap on another row: "press again" does not follow it (#228)
        U.del_armed = 0; U.sd_armed = 0; U.sd_msg = NULL; U.dfu_armed = 0; U.cal_armed = 0; DT_SETS_RESET
#ifdef DT_CAL_EVERYTHING
        U.clr_armed = 0;
#endif
      }
#endif
#ifdef DT_LITEVNA
      U.sel = (uint8_t)(i + dt_set_off() + DT_FIT_OFF()); dt_select();
#else
      U.sel = i; dt_select();
#endif
    }
    return;
  }
  if (U.view == V_ABOUT) {                       // easter egg: 5 taps on the screen
    if (U.about_taps < 5 && ++U.about_taps == 5) U.dirty = true;
    return;
  }
#ifdef DT_LITEVNA
#endif
  if (U.view == V_CHECK && y < DT_STATUS_H + 100) dt_go(V_MENU, M_CHECK);   // tap the SWR to open the menu
  if (U.view == V_CHECK && y >= DT_CHECK_TARGET_Y && y < DT_CHECK_TARGET_Y + DT_CHECK_ROW_H) {   // tap TARGET: type it
    dt_kp_open_target();
    return;                                        // this tap is not also a key on the keypad
  }
  if (U.view == V_CHECK && y >= DT_CHECK_MODE_Y && y < DT_CHECK_MODE_Y + DT_CHECK_MODE_H) {   // tap MODE: next band-plan segment
#ifdef DT_BAND_RC_FIRST
    if (dt_is_fpv58(dt_band)) { dt_chan_open(); return; }
#endif
    dt_mode_cycle(1);
    U.dirty = true;
  }
#ifdef DT_LITEVNA
  if (U.view == V_CHART && y >= DT_STATUS_H && y < DT_CHART_Y) { dt_hold_toggle(); return; }                            // tap the marker card: the same
#endif
  if (U.view == V_TUNE && y < DT_STATUS_H + 100) dt_go(V_MENU, M_TUNE);
  if (U.view == V_TUNE && y >= DT_STATUS_H + 100 && y < DT_STATUS_H + 100 + DT_CHECK_ROW_H) {   // tap FREQUENCY: type it
    dt_kp_open();
    return;                                        // this tap is not also a key on the keypad (#292)
  }
  if (U.view == V_CABLE && !U.cab_busy) {
    if (U.vf_edit) {
      int vk = dt_vf_key_at(x, y);
      if (vk >= 0) dt_vf_fire(vk);
      return;
    }
    if (U.cab_pick) {
      dt_build_model();
      int hit = dt_coax_hit(&M, x, y);
      if (hit >= 0) dt_coax_choose(hit);             // tap a cable
      else if (hit < -1) dt_coax_close();            // tap the length card, or beside the box
      return;
    }
    if (y >= DT_CABLE_COAX_Y && y < DT_CABLE_COAX_Y + DT_CHECK_ROW_H) { dt_coax_open(); return; }
  }
  if (U.view == V_KEYPAD) { char c = dt_kp_key_at(x, y); if (c) dt_kp_press(c); }
  if (U.view == V_CHART) {                         // tap the chart: marker there
    dt_build_model();
    int i = dt_chart_hit(&M, x, y);
    if (i >= 0) { U.mk = i; U.mk_set = 1; U.dirty = true; }
  }
}

// Jog held up or down: keep moving until it is let go. Starts after 0.4 s,
// then about 8 steps a second, speeding up the longer it is held. The screen
// updates every step; sweeps wait until the jog is released.
#define DT_HOLD_DELAY   MS2ST(400)
static void dt_jog_hold(int d) {
  if (U.view == V_CABLE && !U.cab_pick) return;    // each saved coax or custom VF step: no repeat. The list and keypad may scroll.
  systime_t t0 = chVTGetSystemTimeX(), last = t0;
  int n = 0;
  if (U.dirty) dt_render();
  while (get_buttons() & (BUTTON_UP | BUTTON_DOWN)) {
    chThdSleepMilliseconds(10);
    systime_t now = chVTGetSystemTimeX();
    if (now - t0 < DT_HOLD_DELAY) continue;
    if (now - last < (n < 8 ? MS2ST(120) : MS2ST(60))) continue;
    last = now;
    int steps = n < 24 ? 1 : n < 48 ? 3 : 8;      // faster after 2 s, faster still after 4 s
    for (int i = 0; i < steps; i++) dt_move(d);
    n++;
    if (U.dirty) dt_render();
  }
  last_button = get_buttons();                     // the release is not a new press
  last_button_down_ticks = chVTGetSystemTimeX();
}

static void dt_ui_input(void) {
  if (operation_requested & OP_LEVER) {
    uint16_t status = btn_check();
    if (status & EVT_BUTTON_SINGLE_CLICK) {
      if (btn_wait_release() == EVT_BUTTON_DOWN_LONG) dt_back();
#ifdef DT_BAND_RC_FIRST
      else if (U.view == V_CHECK && dt_is_fpv58(dt_band)) dt_chan_open();   // jog push: pick a video channel
#endif
      else if (U.view == V_CHECK) { dt_mode_cycle(1); U.dirty = true; }   // jog push: next MODE (hold or MENU: back)
#ifdef DT_DEEPVNA
      else if (U.view == V_CAL_STEP && U.cal_warn == 7) dt_cal_redo_open();
#endif
#ifdef DT_LITEVNA
      else if (U.view == V_CAL_STEP && (U.cal_warn == 4 || U.cal_warn == 5 || U.cal_warn == 8)) dt_cal_redo_open();
#else
      else if (U.view == V_CAL_STEP && (U.cal_warn == 4 || U.cal_warn == 5)) dt_cal_redo_open();
#endif
      else if (U.view == V_CAL_STEP && U.cal_warn) dt_cal_measure();
      else dt_select();
    }
    // The jog's UP/DOWN are for the landscape screen. Turned on its side with the
    // ports on top, rolling the wheel up sends DOWN, so swap them; the flipped
    // screen turns the H4 over and swaps them back. Settings > Jog reverses both.
    int d = (status & EVT_UP) ? 1 : (status & EVT_DOWN) ? -1 : 0;
    if (DT_CFG_FLAGS & DT_FLAG_ROT_ALT) d = -d;
    if (DT_CFG_FLAGS & DT_FLAG_JOG_REV) d = -d;
    if (d && dt_jog_sets_value()) d = -d;          // up the list = up the value (issue #315)
    if (d) { dt_move(d); dt_jog_hold(d); }
  }
  if (operation_requested & OP_TOUCH) {
    int status = touch_check();
    if (status == EVT_TOUCH_PRESSED) {
      int lx, ly;
      touch_position(&lx, &ly);
      dt_touch(lx, ly);
      dt_touch_wait_up_or_cmd();   // (not "until RELEASED": a routine run by the tap may have seen the release already)
    }
  }
  if (U.dirty && U.active) dt_render();
}
#endif // __DT_UI__
