// Host test of the averaging arithmetic (LITEVNA64/dt_avg.h): how fast it settles after a change, and that noise does not restart it.
// cc -O1 -o /tmp/avg_test tools/sim/avg_test.c -lm && /tmp/avg_test
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../../LITEVNA64/dt_avg.h"
#define NP 201
static float meas[NP][2];
static unsigned rs = 1;
static float rnd(float s) { float a = 0; for (int i = 0; i < 12; i++) { rs = rs * 1103515245u + 12345u; a += ((rs >> 16) & 0x7fff) / 32768.0f; } return (a - 6.0f) * s; }
static float meas2[NP][2];                                       // S21 (PORT 2 screens)
static int have, cnt, restarts;
// as dipstick.c sweep(): the same dt_avg.h code; truth21 NULL = an S11-only sweep
static void sweep_once(const float *truth, const float *truth21, float sigma, unsigned n) {
  if (!have) cnt = 0;
  dt_avg_t av; dt_avg_begin(&av, (uint8_t)have, (uint8_t)cnt, n, 1);
  for (int i = 0; i < NP; i++) {
    float d0 = truth[2 * i] + rnd(sigma), d1 = truth[2 * i + 1] + rnd(sigma), t0 = 0, t1 = 0;
    if (truth21) { t0 = truth21[2 * i] + rnd(sigma); t1 = truth21[2 * i + 1] + rnd(sigma); }
    if (dt_avg_point(&av, i, d0 - meas[i][0], d1 - meas[i][1], truth21 != NULL, t0 - meas2[i][0], t1 - meas2[i][1])) { i = -1; continue; }
    if (truth21) {
      meas2[i][0] = av.k < 1.0f ? meas2[i][0] + (t0 - meas2[i][0]) * av.k : t0;
      meas2[i][1] = av.k < 1.0f ? meas2[i][1] + (t1 - meas2[i][1]) * av.k : t1;
    }
    meas[i][0] = av.k < 1.0f ? meas[i][0] + (d0 - meas[i][0]) * av.k : d0;
    meas[i][1] = av.k < 1.0f ? meas[i][1] + (d1 - meas[i][1]) * av.k : d1;
  }
  if (av.restart) { restarts++; cnt = 0; }
  have = 1; if (cnt < 250) cnt++;
}
static float err(const float *truth) { float e = 0; for (int i = 0; i < NP; i++) e += hypotf(meas[i][0] - truth[2 * i], meas[i][1] - truth[2 * i + 1]); return e / NP; }
int main(void) {
  static float A[2 * NP], B[2 * NP];
  int bad = 0;
  for (int i = 0; i < NP; i++) { A[2 * i] = 0.1f; A[2 * i + 1] = 0.05f; B[2 * i] = 0.5f; B[2 * i + 1] = -0.3f; }
  const unsigned ns[3] = {2, 4, 8};
  const float sigmas[3] = {0.003f, 0.005f, 0.01f};
  for (int si = 0; si < 3; si++) for (int ni = 0; ni < 3; ni++) {
    unsigned n = ns[ni]; float sg = sigmas[si];
    have = 0; restarts = 0;
    for (int s = 0; s < 400; s++) sweep_once(A, NULL, sg, n);
    int r0 = restarts;
    // 1: the same antenna, 4000 sweeps, noise only: how often does it restart by mistake
    for (int s = 0; s < 4000; s++) sweep_once(A, NULL, sg, n);
    int falsel = restarts - r0;
    // 2: plugged into another antenna: sweeps until the reading is within 3 sigma-ish of it
    sweep_once(B, NULL, sg, n); int settled = 1;
    while (err(B) > 0.02f && settled < 40) { sweep_once(B, NULL, sg, n); settled++; }
    // 3: a small change (Gamma by 0.02): this one is averaged in as usual
    float C[2 * NP]; for (int i = 0; i < NP; i++) { C[2 * i] = B[2 * i] + 0.02f; C[2 * i + 1] = B[2 * i + 1]; }
    int r1 = restarts; int small = 1; sweep_once(C, NULL, sg, n); while (err(C) > 0.012f && small < 60) { sweep_once(C, NULL, sg, n); small++; }
    printf("N=%u noise %.3f: %d false restarts in 4000 sweeps; a new antenna reads right after %d sweep(s); a 0.02 change after %d (%s)\n", n, sg, falsel, settled, small, restarts == r1 ? "no restart" : "restarted");
    if (settled > 2 || falsel > 40) bad++;
  }
  // PORT 2: S11 is a good 50 ohm all the time, only S21 changes (a 3 dB pad, then a 20 dB pad); and a mid-sweep jump
  {
    static float S11[2 * NP], P3[2 * NP], P20[2 * NP], P40[2 * NP];
    for (int i = 0; i < NP; i++) { S11[2 * i] = 0.02f; P3[2 * i] = 0.708f; P20[2 * i] = 0.1f; P40[2 * i] = 0.01f; }
    for (int ni = 0; ni < 3; ni++) {
      unsigned n = ns[ni];
      have = 0; restarts = 0;
      for (int s = 0; s < 300; s++) sweep_once(S11, P40, 0.005f, n);
      int r0 = restarts; for (int s = 0; s < 4000; s++) sweep_once(S11, P40, 0.005f, n);
      int falsel = restarts - r0;
      sweep_once(S11, P3, 0.005f, n); int st = 1;      // 40 dB -> 3 dB, S11 unchanged
      while (st < 40) { float e = 0; for (int i = 0; i < NP; i++) e += fabsf(meas2[i][0] - 0.708f); if (e / NP < 0.01f) break; sweep_once(S11, P3, 0.005f, n); st++; }
      sweep_once(S11, P20, 0.005f, n); int st2 = 1;    // 3 dB -> 20 dB
      while (st2 < 40) { float e = 0; for (int i = 0; i < NP; i++) e += fabsf(meas2[i][0] - 0.1f); if (e / NP < 0.01f) break; sweep_once(S11, P20, 0.005f, n); st2++; }
      printf("PORT 2, N=%u: %d false restarts in 4000 sweeps on a 40 dB S21; 40 -> 3 dB reads right after %d sweep(s), 3 -> 20 dB after %d\n", n, falsel, st, st2);
      if (falsel > 40 || st > 2 || st2 > 2) bad++;
    }
    // the jump is only seen in the middle of a sweep: B is 0.03 from A (too little to notice) up to point 100, far from it after that.
    // The sweep starts over, so no point of it is still mostly the old average (without the restart the first 100 stay 87.5 % old at N = 8)
    static float A2[2 * NP], B2[2 * NP];
    for (int i = 0; i < NP; i++) { A2[2 * i] = 0.1f; A2[2 * i + 1] = 0.05f; B2[2 * i] = i < 100 ? 0.13f : 0.6f; B2[2 * i + 1] = i < 100 ? 0.05f : -0.3f; }
    for (int ni = 0; ni < 3; ni++) {
      unsigned n = ns[ni];
      have = 0; restarts = 0; for (int s = 0; s < 300; s++) sweep_once(A2, NULL, 0.003f, n);
      int r0 = restarts; sweep_once(B2, NULL, 0.003f, n);
      float e = err(B2);
      printf("a jump seen only at point ~107, N=%u: %d restart(s), error against the new antenna after that sweep %.4f\n", n, restarts - r0, e);
      if (restarts - r0 != 1 || e > 0.01f) bad++;
    }
  }
  printf(bad ? "FAILED\n" : "ok\n");
  return bad != 0;
}
