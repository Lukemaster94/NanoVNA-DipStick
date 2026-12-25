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
#endif
