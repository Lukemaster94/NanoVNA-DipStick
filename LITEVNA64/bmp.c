/* DipStick for the LiteVNA 64: BMP writer for the screen capture (see bmp.h). GPL v3 or later. */
#include "bmp.h"

#define HDR 66                                /* 14 file header + 40 info header + 12 channel masks */
static bmp_write_fn W; static void *ctx;
static int pw, ph, ok, hoff, up;              /* up: the old way, a file that runs bottom-up, pixels from byte 66 */
static int wx0, wy0, wx1, wy1, cx, cy;        /* the window and where the next pixel goes */
static uint16_t row[BMP_MAX_W]; static int rx0, rn;   /* the part of the row waiting to be written */
static uint8_t seen[(BMP_MAX_H + 7) / 8];     /* rows that got their first pixels (or their zeros) */

static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
uint32_t bmp_size(int w, int h) { return BMP_HEAD + (uint32_t)w * 2 * h; }

static void wr(uint32_t off, const void *p, uint32_t n) { if (ok && !W(ctx, off, p, n)) ok = 0; }
static uint32_t row_off(int y) { return (uint32_t)hoff + (uint32_t)(up ? ph - 1 - y : y) * pw * 2; }

static void zeros(uint32_t off, uint32_t n)   /* n bytes of black, from a small block on the stack */
{
    uint16_t z[160] = {0};
    while (n && ok) { uint32_t k = n < sizeof z ? n : (uint32_t)sizeof z; wr(off, z, k); off += k; n -= k; }
}
static void zero_row(int y) { zeros(row_off(y), (uint32_t)pw * 2); }

/* Fast way: no black picture first. A row is made black only when the panel does not cover all of it at its first
   draw, or never touches it. A gap must not show noise, so none is left. The old way wrote every byte twice. */
static void row_flush(void)
{
    if (rn && cy >= 0 && cy < ph && !(seen[cy >> 3] & (1 << (cy & 7)))) {
        seen[cy >> 3] |= (uint8_t)(1 << (cy & 7));
        if (rx0 != 0 || rn != pw) zero_row(cy);                     /* a part of the row: the rest is black */
    }
    if (rn && cy >= 0 && cy < ph) wr(row_off(cy) + (uint32_t)rx0 * 2, row, (uint32_t)rn * 2);
    rn = 0;
}

int bmp_begin2(bmp_write_fn wf, void *c, int w, int h, int old_way)
{
    uint8_t hd[HDR] = {0};
    W = wf; ctx = c; pw = w; ph = h; ok = 1; rn = 0; cx = cy = wx0 = wy0 = wx1 = wy1 = 0;
    up = old_way; hoff = old_way ? HDR : BMP_HEAD;
    if (w < 1 || w > BMP_MAX_W || h < 1 || h > BMP_MAX_H) return ok = 0;
    for (unsigned i = 0; i < sizeof seen; i++) seen[i] = 0;
    hd[0] = 'B'; hd[1] = 'M'; put32(hd + 2, (uint32_t)hoff + (uint32_t)w * 2 * h); put32(hd + 10, (uint32_t)hoff);
    put32(hd + 14, 40); put32(hd + 18, (uint32_t)w); put32(hd + 22, old_way ? (uint32_t)h : (uint32_t)-h);   /* a negative height: the first row in the file is the top one */
    hd[26] = 1; hd[28] = 16; put32(hd + 30, 3);                      /* one plane, 16 bits, BI_BITFIELDS */
    put32(hd + 34, (uint32_t)w * 2 * h); put32(hd + 38, 0x0EC4); put32(hd + 42, 0x0EC4);
    put32(hd + 54, 0xF800); put32(hd + 58, 0x07E0); put32(hd + 62, 0x001F);   /* R, G, B masks: RGB565 */
    wr(0, hd, HDR);
    if (!old_way) zeros(HDR, BMP_HEAD - HDR);                         /* the rest of the first sector */
    else {
        for (int y = 0; y < h && ok; y++) zero_row(y);                /* black, so a gap is not noise */
        for (unsigned i = 0; i < sizeof seen; i++) seen[i] = 0xFF;
    }
    return ok;
}
int bmp_begin(bmp_write_fn wf, void *c, int w, int h) { return bmp_begin2(wf, c, w, h, 0); }

void bmp_win(int x0, int y0, int x1, int y1)
{
    row_flush();
    wx0 = cx = x0; wy0 = cy = y0; wx1 = x1; wy1 = y1;
}

void bmp_run(uint16_t c, uint32_t n)
{
    while (n) {
        if (cy > wy1) return;                                       /* more than the window holds */
        if (!rn) rx0 = cx;
        int k = wx1 - cx + 1;
        if ((uint32_t)k > n) k = (int)n;
        for (int i = 0; i < k; i++) if (cx + i >= 0 && cx + i < pw && rn < BMP_MAX_W && cx + i - rx0 == rn) row[rn++] = c;
        cx += k; n -= (uint32_t)k;
        if (cx > wx1) { row_flush(); cx = wx0; cy++; }
    }
}

int bmp_end(void)
{
    row_flush();
    for (int y = 0; y < ph && ok; y++) if (!(seen[y >> 3] & (1 << (y & 7)))) zero_row(y);   /* rows the screen never drew; the last one also gives the file its full size */
    return ok;
}
