/**
 * @file dsp.h
 * @brief DSP Exercise.
 * @author Amos von Wyl 2026
 */
#ifndef DSP_H_
#define DSP_H_

#include <math.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    int32_t rms;
    int32_t peak;
    int32_t minimum;
} audio_level_t;

void task(void);

void dump_waveform(int32_t *buf, size_t len);
void dump_fft_mag(float *buf, size_t len, uint32_t max_idx, uint32_t fs);
void dsp_compute_level(const int32_t *blk, uint32_t n, audio_level_t *out);

#endif /* DSP_H_ */
