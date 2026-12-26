// Averaging of the sweeps (Settings > Averaging), the arithmetic only: the same code runs in the firmware (dipstick.c sweep())
// and in the host test (tools/sim/avg_test.c).
//
// The average of the last N sweeps: the first sweep after a change is taken as it is, the second is averaged 1 : 1, the
// third 1 : 2 ... from the Nth on every new sweep counts 1/N (a running average). Whenever a block of 8 points lies far
// from the average (an antenna plugged in, a hand taken away, something retuned), the average starts over at once.
#ifndef DT_AVG_H
#define DT_AVG_H
#include <stdint.h>

#define DT_AVG_BLOCK  8
#define DT_AVG_JUMP   (DT_AVG_BLOCK * 0.0016f)   // summed |reading - average|^2 over a block: rms 0.04 in the reflection factor, about 8 x the noise seen on a unit

// weight of the next reading: cnt = sweeps already in the average (0: none, the reading replaces what was there)
static inline float dt_avg_weight(uint8_t have, uint8_t cnt, unsigned n) {
  if (!have || n < 2 || cnt == 0) return 1.0f;
  unsigned m = (unsigned)cnt + 1;
  return 1.0f / (float)(m < n ? m : n);
}
// feed one point's difference to the average (reading minus average, real and imaginary); returns 1 when the block that ends
// at this point lies too far away: the average must start over from here
static inline int dt_avg_jump(float *acc, int i, float dr, float di) {
  *acc += dr * dr + di * di;
  if ((i % DT_AVG_BLOCK) != DT_AVG_BLOCK - 1) return 0;
  int j = *acc > DT_AVG_JUMP;
  *acc = 0;
  return j;
}
// One sweep's averaging state (dipstick.c sweep() and tools/sim/avg_test.c use the same code).
// k: weight of the reading (1 = it replaces what is there); acc, acc21: the block sums of S11 and of S21.
typedef struct { float k, acc, acc21; uint8_t restart; } dt_avg_t;
static inline void dt_avg_begin(dt_avg_t *a, uint8_t have, uint8_t cnt, unsigned n, int on) {
  a->k = on ? dt_avg_weight(have, cnt, n) : 1.0f; a->acc = a->acc21 = 0; a->restart = 0;
}
// Feed point i: dr, di = S11 reading minus average; with s21 also the S21 difference (an absolute difference, so noise on a deep
// S21 stays small and does not restart it, while 3 dB -> 20 dB is a jump of 0.6). Returns 1 when a block lies too far from the
// average: the half-averaged part of the sweep is then useless, so the caller starts the sweep over from point 0 with k = 1
// (a fresh sweep, never half old and half new). It cannot happen again in that sweep because k is 1 from then on.
static inline int dt_avg_point(dt_avg_t *a, int i, float dr, float di, int s21, float dr2, float di2) {
  if (a->k >= 1.0f) return 0;
  int j = dt_avg_jump(&a->acc, i, dr, di);
  if (s21 && dt_avg_jump(&a->acc21, i, dr2, di2)) j = 1;
  if (j) { a->k = 1.0f; a->restart = 1; a->acc = a->acc21 = 0; }
  return j;
}
#endif
