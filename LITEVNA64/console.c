/*
 * DipStick for the LiteVNA 64: the USB console (a serial port, plain text).
 * AetherVNA's usb.c hands each line typed to console_line(). Only what a
 * DipStick user or tester needs is here; AetherVNA's measurement commands
 * belong to AetherVNA's own firmware.
 * GPL v3 or later, like DipStick and AetherVNA.
 */
#include "aether/hw.h"
#include "board.h"

#ifndef DT_BUILD
#define DT_BUILD "unknown"
#endif

static int streq(const char *a, const char *b) { while (*a && *a == *b) a++, b++; return *a == *b; }

void console_line(char *line)
{
    while (*line == ' ') line++;
    char *e = line;
    while (*e && *e != ' ') e++;
    char *args = *e ? e + 1 : e;
    *e = 0;
    (void)args;
    if (!*line) return;
    if (streq(line, "help")) {
        con_puts("version     what is running\r\n"
                 "capture     the screen as text (AetherVNA's host/screenshot.py makes a PNG)\r\n"
                 "shot        the screen as a BMP on the microSD card (SCREENS folder)\r\n"
                 "erase       forget every DipStick setting and calibration\r\n"
                 "bootloader  restart ready for a firmware file\r\n"
                 "reset       restart\r\n");
    }
#ifdef DT_PERF
    else if (streq(line, "perf")) {                  // timing of the last screen draws (test build)
        extern uint8_t dt_gfx_skip_on; extern uint8_t lcd_pix_div; extern uint8_t lcd_pix16;
        extern int dipstick_perf_get(int, uint32_t *);
        if (streq(args, "off")) { dt_gfx_skip_on = 0; con_puts("every band is sent\r\n"); return; }
        if (streq(args, "on")) { dt_gfx_skip_on = 1; con_puts("only changed bands are sent\r\n"); return; }
        if (streq(args, "spi2")) { lcd_pix_div = 0; con_puts("panel at core/2 (48 MHz)\r\n"); return; }
        if (streq(args, "pix8")) { lcd_pix16 = 0; con_puts("pixels as 8-bit frames\r\n"); return; }
        if (streq(args, "pix16")) { lcd_pix16 = 1; con_puts("pixels as 16-bit frames\r\n"); return; }
        if (streq(args, "spi4")) { lcd_pix_div = 1; con_puts("panel at core/4 (24 MHz)\r\n"); return; }
        if (streq(args, "spi8")) { lcd_pix_div = 2; con_puts("panel at core/8 (12 MHz)\r\n"); return; }
        con_puts(dt_gfx_skip_on ? "only changed bands are sent; " : "every band is sent; ");
        con_puts(lcd_pix_div == 0 ? "panel 48 MHz, " : lcd_pix_div == 1 ? "panel 24 MHz, " : "panel 12 MHz, "); con_puts(lcd_pix16 ? "16-bit frames\r\n" : "8-bit frames\r\n");
        con_puts("view  build_us  total_us  spi_us  sent  skipped   (newest first)\r\n");
        uint32_t v[6];
        for (int i = 0; dipstick_perf_get(i, v); i++) {
            for (int k = 0; k < 6; k++) { con_udec(v[k]); con_puts(k == 5 ? "\r\n" : "  "); }
        }
    }
#endif
#ifdef DT_DIAG
    else if (streq(line, "diag")) { extern void dipstick_diag_print(void); dipstick_diag_print(); }
#endif
    else if (streq(line, "version")) con_puts("DipStick for LiteVNA 64 " DT_BUILD " " __DATE__ " " __TIME__ " (hardware layer: AetherVNA)\r\n");
    else if (streq(line, "capture")) dipstick_screenshot();
    else if (streq(line, "shot")) {
        char n[16]; int r = dipstick_screenshot_sd(n);
        if (r == 1) { con_puts("saved SCREENS/"); con_puts(n); con_puts("\r\n"); }
        else con_puts(r == -1 ? "error: no card\r\n" : r == -2 ? "error: the menu is not showing\r\n" : "error: could not write the file\r\n");
    }
    else if (streq(line, "erase")) { dipstick_erase_all(); con_puts("erased; restart to begin afresh\r\n"); }
    else if (streq(line, "bootloader") || streq(line, "reset")) {
        if (jog_pressed()) { con_puts("error: the jog is pressed; a reset now would start the ROM bootloader\r\n"); return; }
        if (streq(line, "bootloader")) { con_puts("entering bootloader\r\n"); enter_bootloader(); }
        con_flush(); SCB_AIRCR = 0x05FA0004;
    }
#ifdef LV_INFO_ONLY
    else if (streq(line, "dump")) {                  // info file only: dump <hex address> <hex length>, flash and option bytes, read only
        uint32_t v[2] = {0, 0};
        for (int i = 0; i < 2; i++) {
            while (*args == ' ') args++;
            for (; *args && *args != ' '; args++) {
                char c = *args; uint32_t d = c >= '0' && c <= '9' ? (uint32_t)(c - '0') : c >= 'a' && c <= 'f' ? (uint32_t)(c - 'a' + 10) : c >= 'A' && c <= 'F' ? (uint32_t)(c - 'A' + 10) : 0;
                v[i] = (v[i] << 4) | d;
            }
        }
        uint32_t a = v[0], end = v[0] + v[1];
        int in_flash = a >= 0x08000000u && end <= 0x08100000u && end >= a, in_ob = a >= 0x1FFFF800u && end <= 0x1FFFF830u && end >= a;
        if (!in_flash && !in_ob) { con_puts("error: outside the flash and the option bytes\r\n"); return; }
        static const char hex[] = "0123456789abcdef";
        while (a < end) {
            char out[70]; int n = 0;
            for (int i = 0; i < 32 && a < end; i++, a++) { uint8_t b = *(volatile uint8_t *)a; out[n++] = hex[b >> 4]; out[n++] = hex[b & 15]; }
            out[n++] = '\r'; out[n++] = '\n'; out[n] = 0;
            con_puts(out); con_flush(); wdt_feed();
        }
        con_puts("end\r\n");
    }
#endif
    else { con_puts(line); con_puts("?\r\n"); }
}
