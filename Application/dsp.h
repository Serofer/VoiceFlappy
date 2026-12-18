/**
 * @file dsp.h
 * @brief DSP Exercise & VoiceFlappy Signal Processing.
 * @author Amos von Wyl 2026
 */
#ifndef DSP_H_
#define DSP_H_

#include <stdint.h>

#define INPUT_SIZE 2048
#define FS         16447.0f // 80 MHz / 32 / (38 * 4)

typedef struct {
  int32_t  rms;
  int32_t  peak;
  int32_t  minimum;
  int32_t  freq_hz;
  uint32_t cycles_rms;
  uint32_t cycles_fft;
} audio_level_t;

void    dsp_init(void);
void    dsp_compute_level(const int32_t *blk, uint32_t n, audio_level_t *out);
int32_t dsp_compute_freq(const int32_t *blk, uint32_t n);

#endif /* DSP_H_ */
