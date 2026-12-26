/*
 * DipStick for the LiteVNA 64: the screen as a BMP file on the microSD card.
 * The screen is drawn again with the panel muted (lcd_capture_sink), and what
 * is drawn goes to SCREENS/SHOTnnnn.BMP through bmp.c. FatFs gets its own
 * work area here: the drawing band (spi_buffer) is busy while the screen is drawn.
 * Blocks for a few seconds; called from DipStick's own loop only.
 * GPL v3 or later, like DipStick and AetherVNA.
 */
#include "aether/hw.h"
#include "board.h"
#include "bmp.h"
#include "FatFs/ff.h"

static FATFS sfs;
static FIL   sfil;
static uint16_t next_no = 1;

char shot_fast_fail[16];                      /* "" or what went wrong with the fast way when the old way had to take over: "write 1" */
static char why[16];                         /* the step that failed last, and FatFs' number: "seek 6" */

static void fail(const char *step, int code)
{
    int i = 0;
    while (step[i] && i < 8) { why[i] = step[i]; i++; }
    why[i++] = ' ';
    if (code >= 10) why[i++] = (char)('0' + code / 10 % 10);
    why[i++] = (char)('0' + code % 10);
    why[i] = 0;
}

static int at(void *ctx, uint32_t off, const void *p, uint32_t n)
{
    (void)ctx;
    UINT w = 0;
    FRESULT r;
    if (f_tell(&sfil) != off && (r = f_lseek(&sfil, off)) != FR_OK) { fail("seek", r); return 0; }
    if ((r = f_write(&sfil, p, n, &w)) != FR_OK) { fail("write", r); return 0; }
    if (w != n) { fail("full", 0); return 0; }       /* the card is full */
    return 1;
}

/* One try: the file at path, the screen drawn into it. old_way 1 = bottom-up with a black picture first (the way up to max26). */
static int try_save(void (*render)(void), const char *path, int old_way)
{
    FRESULT r = f_open(&sfil, path, FA_CREATE_NEW | FA_WRITE);
    if (r != FR_OK) { fail("open", r); return 0; }
    int ok = bmp_begin2(at, 0, LV_W, LV_H, old_way);
    if (!ok && !why[0]) fail("start", 0);
    if (ok) {
        lv_capture_sink(bmp_win, bmp_run);
        render();
        lv_capture_sink(0, 0);
    }
    ok = bmp_end() && ok;
    r = f_close(&sfil);
    if (r != FR_OK && ok) { fail("close", r); ok = 0; }
    if (!ok) f_unlink(path);
    return ok;
}

/* Returns 1 (saved; name is "SHOT0007.BMP"), 0 (failed; name says where: "write 1"), -1 (no card). render() draws the whole screen.
   The fast way goes first; if it fails the old way is tried once, and shot_fast_fail says what the fast one ran into. */
int shot_save(void (*render)(void), char *name)
{
    shot_fast_fail[0] = 0;
    if (f_mount(&sfs, "", 1) != FR_OK) return -1;
    f_mkdir("SCREENS");
    char path[24] = "SCREENS/SHOT0000.BMP";
    FILINFO fi;
    for (; next_no < 10000; next_no++) {
        uint16_t n = next_no;
        for (int i = 3; i >= 0; i--) { path[12 + i] = (char)('0' + n % 10); n /= 10; }
        if (f_stat(path, &fi) == FR_NO_FILE) break;
    }
    if (next_no >= 10000) { fail("numbers", 0); for (int i = 0; i < 16; i++) name[i] = why[i]; return 0; }
    why[0] = 0;
    int ok = try_save(render, path, 0);
    if (!ok) {
        for (int i = 0; i < 16; i++) shot_fast_fail[i] = why[i];
        why[0] = 0;
        ok = try_save(render, path, 1);
    }
    if (!ok) { for (int i = 0; i < 16; i++) name[i] = why[i]; return 0; }
    for (int i = 0; i < 12; i++) name[i] = path[8 + i];
    name[12] = 0;
    next_no++;
    return 1;
}
