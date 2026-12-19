/**
 * @file dsp.c
 * @brief DSP C File (RMS level + FFT dominant frequency, adapted from Lab 11).
 * @author Amos von Wyl, 2026
 */
#include "dsp.h"
#include "main.h"
#include <math.h>
#include <stdio.h>

#include "arm_math.h"

#define INPUT_SIZE 2048
#define FS         16300

#define F_MIN    120      // Lowest calibrated voice frequency [Hz]
#define F_MAX    500      // Highest calibrated voice frequency [Hz]

static arm_rfft_fast_instance_f32 S;

static float IN_Buffer[INPUT_SIZE] = {0};
static float FFT_Buffer[INPUT_SIZE] = {0};



void dsp_init(void) {
  arm_rfft_fast_init_f32(&S, INPUT_SIZE);
}



// Algorithm 1 (Simple): Time-domain RMS and peak 
void dsp_compute_level(const int32_t *samples, uint32_t n, audio_level_t *out) {
  // Compute mean to remove DC offset 
  int64_t sum = 0;
  for (uint32_t i = 0; i < n; i++) { 
    sum += samples[i];
  }

  int32_t mean = (int32_t)(sum / (int32_t)n);

  float acc = 0.0f;
  int32_t peak = 0;
  int32_t minimum = 100000000; // Really large number for initialization
  for (uint32_t i = 0; i < n; i++) {
    int32_t centered = samples[i] - mean;
    acc += (float)centered * (float)centered;
    centered = (centered < 0) ? -centered : centered;
    if (centered > peak) peak = centered;
    if (centered < minimum) minimum = centered;
  }

  out->rms = (int32_t)sqrtf(acc / (float)n);
  out->peak = peak;
  out->minimum = minimum;
}

// Algorithm 2 (Complex): FFT dominant frequency (adapted from Lab 11 dsp.c)
int32_t dsp_compute_freq(const int32_t *samples, uint32_t n) {
  // === Find dominant frequency using CMSIS DSP: ============================


  // Convert the microphone data from the samples array to floats.
  for (int i = 0; i < INPUT_SIZE; i++) {
      IN_Buffer[i] = (float)samples[i];
    }

  // Save time when RFFT started:
    uint32_t cmsis_fft_start = DWT->CYCCNT;

    // Compute the RFFT of 'IN_buffer' , and store the result in 'FFT_Buffer'
    arm_rfft_fast_f32(&S, IN_Buffer, FFT_Buffer, 0); 

    // Save time when RFFT finished:
    uint32_t cmsis_fft_stop = DWT->CYCCNT;

    // Calculate the number of DWT cycles the KISS RFFT took:
    uint32_t duration_cmsis = cmsis_fft_stop - cmsis_fft_start;

    // Convert complex samples to real samples by taking the magnitude:
    // Note that the FFT_Buffer only contains INPUT_SIZE/2 complex values, which
    // requires INPUT_SIZE floats.
    arm_cmplx_mag_f32(FFT_Buffer, FFT_Buffer, INPUT_SIZE / 2);
  

    // Find the value and index of the largest value, ignoring the first (DC offset):
    uint32_t maxindex_cmsis;
    float maxval_cmsis;
    
    FFT_Buffer[0] = 0; // Ignore DC offset.
    // After computing the complex magnitude, the FFT_Buffer contains INPUT_SIZE/2
    // real values (which occupy the first INPUT_SIZE/2 floats).
    arm_max_f32(FFT_Buffer, (INPUT_SIZE / 2), &maxval_cmsis, &maxindex_cmsis);
    

    // Convert index to a frequency:
    float res = ((1.0 * FS) / INPUT_SIZE);
    int f_max_cmsis = (int)maxindex_cmsis * res;

    return f_max_cmsis;

}
