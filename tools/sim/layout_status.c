// The status bar with every cell it can have at once: each title, each band, CAL OK / NO CAL / STARTER,
// 75 ohm, EXT x.x ns, the battery from 5 to 100 %. Reports text over text, text across a line, text off the screen.
// Build: see tools/sim/README or the line in the L-tests notes (dt_screens.c with DT_PORT_EXT, no UI).
#include <stdio.h>
#include <string.h>
#include "dt_screens.h"
#include "dt_gfx.h"
int dt_gfx_inspect(int i, int *x, int *y, int *w, int *h, const char **s);
int main(void) {
  static const char *titles[] = {"ABOUT","ADVANCED","ANTENNA CHECK","BANDS","CABLE LOSS","CAL SETS","CALIBRATE","CHOKE CHECK","COAX TEST","COIL / CAPACITOR","CUSTOM RANGE","FILTER CHECK","FPV CHANNELS","HELP","MAIN MENU","MULTI-BAND SCAN","NAME THIS RESULT","PORT EXTENSION","SAVED RESULTS","SETTINGS","TUNE","SWR CHART","SMITH CHART","R + jX CHART","LOSS / GAIN","COMPARE #65535","HF","VHF / UHF","LoRa / ISM","Other services","Microwave","RC / FPV"};
  static const char *bands[] = {NULL,"160m","80m","60m","40m","30m","20m","17m","15m","12m","10m","6m","2m","1.25m","70cm","33cm","23cm","LoRa 433","LoRa 868","LoRa 915","Airband","MURS","Marine","GMRS/FRS","CB","ADS-B 978","ADS-B 1090","13cm","9cm","6cm","5.8G WLAN","RC 433","RC 868","RC 915","FPV 1.3G","FPV 2.4G","FPV 5.8G","Custom"};
  static const char *exts[] = {NULL, "EXT 0.5 ns", "EXT -12.5 ns", "EXT 100.0 ns", "EXT -100.0 ns"};
  static uint32_t mem[(8020 + 400 * 20 + 16 * 400) / 4 + 4096];
  int bad = 0, n = 0;
  for (int th = 0; th < DT_THEME_COUNT; th += 4)
  for (unsigned t = 0; t < sizeof titles / sizeof *titles; t++)
  for (unsigned b = 0; b < sizeof bands / sizeof *bands; b++)
  for (int cal = -1; cal <= 2; cal++) for (int z = 0; z < 2; z++) for (int e = 0; e < 5; e++) for (int help = 0; help < 2; help++)
  for (int bat = 0; bat < 3; bat++) {
    static dt_model_t m; memset(&m, 0, sizeof m);
    m.screen = DT_SCR_LIST; m.theme = (uint8_t)th; m.title = titles[t]; m.band = bands[b]; m.cal = (int8_t)cal; m.z75 = (uint8_t)z;
    m.help = (uint8_t)help; m.battery = bat == 0 ? -1 : bat == 1 ? 5 : 100;
#ifdef DT_PORT_EXT
    m.ext_txt = exts[e];
#else
    if (e) continue;
#endif
    dt_gfx_set_memory(mem, sizeof mem);
    dt_screen_build(&m);
    int cnt = dt_gfx_prim_count(); n++;
    // only the bar: items in y < DT_STATUS_H
    struct { int x, y, w, h; const char *s; } tx[40]; int nt = 0;
    int vx[20], nv = 0;
    for (int i = 0; i < cnt; i++) {
      int x, y, w, h; const char *s; int k = dt_gfx_inspect(i, &x, &y, &w, &h, &s);
      if (y >= DT_STATUS_H) continue;
      if (k == 1 && nt < 40) { tx[nt].x = x; tx[nt].y = y; tx[nt].w = w; tx[nt].h = h; tx[nt].s = s; nt++; }
      else if (k == 0 && w <= 2 && h >= 15 && nv < 20) vx[nv++] = x;
    }
    for (int i = 0; i < nt; i++) {
      int bad1 = 0;
      if (tx[i].x < 0 || tx[i].x + tx[i].w > DT_DW) bad1 = 1;
      for (int j = i + 1; j < nt; j++)
        if (tx[i].x < tx[j].x + tx[j].w && tx[j].x < tx[i].x + tx[i].w && tx[i].y < tx[j].y + tx[j].h && tx[j].y < tx[i].y + tx[i].h) bad1 = 2;
      for (int k = 0; k < nv; k++) if (vx[k] > tx[i].x + 1 && vx[k] < tx[i].x + tx[i].w - 1) bad1 = 3;
      if (bad1) { bad++; if (bad <= 25) printf("  STATUS %s: \"%s\" band %s cal %d 75ohm %d ext %s help %d bat %d\n", bad1 == 1 ? "off screen" : bad1 == 2 ? "text over text" : "line through text", tx[i].s, bands[b] ? bands[b] : "-", cal, z, exts[e], help, bat); }
    }
  }
  printf("status bar: %d screens built, %d problems\n", n, bad);
  return bad != 0;
}
