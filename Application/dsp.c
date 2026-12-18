/**
 * @file dsp.c
 * @brief DSP C File (RMS level + FFT dominant frequency, adapted from Lab 11).
 * @author Amos von Wyl, 2026
 */
#include "dsp.h"
#include "main.h"
#include <math.h>

#if defined(__has_include) && __has_include("arm_math.h")
#define USE_CMSIS_DSP 1
#include "arm_math.h"
#else
#define USE_CMSIS_DSP 0
#endif

#if USE_CMSIS_DSP
static arm_rfft_fast_instance_f32 S;
static float in_buf[INPUT_SIZE];
static float fft_buf[INPUT_SIZE];
#else
static float fft_re[INPUT_SIZE];
static float fft_im[INPUT_SIZE];

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// In-place iterative radix-2 Cooley-Tukey FFT (fallback when CMSIS-DSP is not linked)
static void fft_radix2(float *re, float *im, uint32_t n) {
  for (uint32_t i = 1, j = 0; i < n; i++) {
    uint32_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float tr = re[i]; re[i] = re[j]; re[j] = tr;
      float ti = im[i]; im[i] = im[j]; im[j] = ti;
    }
  }

  for (uint32_t len = 2; len <= n; len <<= 1) {
    float ang = -2.0f * (float)M_PI / (float)len;
    float wlen_r = cosf(ang);
    float wlen_i = sinf(ang);
    for (uint32_t i = 0; i < n; i += len) {
      float wr = 1.0f;
      float wi = 0.0f;
      uint32_t half = len >> 1;
      for (uint32_t j = 0; j < half; j++) {
        uint32_t u = i + j;
        uint32_t v = u + half;
        float vr = re[v] * wr - im[v] * wi;
        float vi = re[v] * wi + im[v] * wr;
        re[v] = re[u] - vr;
        im[v] = im[u] - vi;
        re[u] += vr;
        im[u] += vi;
        float next_wr = wr * wlen_r - wi * wlen_i;
        wi = wr * wlen_i + wi * wlen_r;
        wr = next_wr;
      }
    }
  }
}
#endif

void dsp_init(void) {
#if USE_CMSIS_DSP
  arm_rfft_fast_init_f32(&S, INPUT_SIZE);
#endif
}

// Algorithm 1 (Simple): Time-domain RMS and peak (DFSDM bits 31:8)
void dsp_compute_level(const int32_t *blk, uint32_t n, audio_level_t *out) {
  int64_t sum = 0;
  for (uint32_t i = 0; i < n; i++) sum += (blk[i] >> 8);
  int32_t mean = (int32_t)(sum / (int32_t)n);

  float acc = 0.0f;
  int32_t peak = 0;
  int32_t minimum = 100000000;
  for (uint32_t i = 0; i < n; i++) {
    int32_t x = (blk[i] >> 8) - mean;
    acc += (float)x * (float)x;
    int32_t ax = (x < 0) ? -x : x;
    if (ax > peak) peak = ax;
    if (ax < minimum) minimum = ax;
  }

  out->rms = (int32_t)sqrtf(acc / (float)n);
  out->peak = peak;
  out->minimum = minimum;
}

// Algorithm 2 (Complex): FFT dominant frequency (adapted from Lab 11 dsp.c)
int32_t dsp_compute_freq(const int32_t *blk, uint32_t n) {
  if (n > INPUT_SIZE) n = INPUT_SIZE;

  // Remove DC offset before FFT
  int64_t sum = 0;
  for (uint32_t i = 0; i < n; i++) sum += (blk[i] >> 8);
  int32_t mean = (int32_t)(sum / (int32_t)n);

  float res = FS / (float)n;
  uint32_t min_bin = (uint32_t)(50.0f / res); // Skip DC and <50 Hz rumble
  if (min_bin < 1) min_bin = 1;

#if USE_CMSIS_DSP
  for (uint32_t i = 0; i < n; i++) {
    in_buf[i] = (float)((blk[i] >> 8) - mean);
  }

  arm_rfft_fast_f32(&S, in_buf, fft_buf, 0);
  arm_cmplx_mag_f32(fft_buf, fft_buf, n / 2);

  for (uint32_t i = 0; i < min_bin; i++) fft_buf[i] = 0.0f;

  uint32_t maxindex = 0;
  float maxval = 0.0f;
  arm_max_f32(fft_buf, n / 2, &maxval, &maxindex);
  return (int32_t)((float)maxindex * res);
#else
  for (uint32_t i = 0; i < n; i++) {
    fft_re[i] = (float)((blk[i] >> 8) - mean);
    fft_im[i] = 0.0f;
  }

  fft_radix2(fft_re, fft_im, n);

  uint32_t maxindex = min_bin;
  float maxval2 = -1.0f;
  for (uint32_t i = min_bin; i < (n / 2); i++) {
    float mag2 = fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i];
    if (mag2 > maxval2) {
      maxval2 = mag2;
      maxindex = i;
    }
  }
  return (int32_t)((float)maxindex * res);
#endif
}
