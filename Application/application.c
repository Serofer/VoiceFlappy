/**
 * @file application.c
 * @brief Voice amplitude measurement: DFSDM (PDM mic) -> DMA -> RTOS tasks -> printf.
 *        Based on the LAB08 BasicLogging project.
 */

#include "application.h"

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "main.h"

#include "FreeRTOS.h"
#include "portmacro.h"
#include "projdefs.h"
#include "semphr.h"
#include "stm32l4xx_hal_def.h"
#include "stm32l4xx_hal_uart.h"
#include "task.h"
/*
#include "arm_math.h"
#include "kiss_fftr.h"
*/
#include "ssd1309_driver.h"
#include "dsp.h"

// ==== Static Variables =======================================================

#define STACK_SIZE 512      // in words (= 2 KB)
#define AUDIO_BUF_LEN 2048 
#define RMS_FULL_SCALE 640000

#define INPUT_SIZE 2048


// Definitions for the "Sprites"
#define BIRD_X   16
#define BIRD_W   16
#define BIRD_H   16
#define PIPE_W   10
#define GAP_H    24

#define HIT_MARGIN 2

// Control mode: 0 = voice volume (RMS), 1 = voice pitch (FFT frequency)
#define USE_PITCH_CONTROL 1

// Audio values
#define RMS_MIN  5000     // Tune from your UART rms= idle noise
#define RMS_MAX  150000   // Tune from your UART rms= speaking volume
#define F_MIN    120      // Lowest calibrated voice frequency [Hz]
#define F_MAX    500      // Highest calibrated voice frequency [Hz]

// Bird Bitmap 16x16 pixels
static const uint8_t bird_bmp[] = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xc0, 0x18, 0x20, 0x30, 0x30, 0x60, 0x90, 
	0xcc, 0x1c, 0x90, 0x12, 0xde, 0x3c, 0x40, 0xe0, 0x3f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// ---- Audio task ----
TaskHandle_t audio_task = 0;
StaticTask_t audio_task_tcb = {0};
StackType_t audio_task_stack[STACK_SIZE];

// ---- Print task ----
TaskHandle_t print_task = 0;
StaticTask_t print_task_tcb = {0};
StackType_t print_task_stack[STACK_SIZE];

//---- Display task ---
TaskHandle_t display_task = 0;
StaticTask_t display_task_tcb = {0};
StackType_t display_task_stack[STACK_SIZE];

// ---- UART TX done semaphore + logging mutex (from the logging lab) ----
StaticSemaphore_t sem_buffer = {0};
SemaphoreHandle_t sem_uart = 0;

StaticSemaphore_t mutex_buffer = {0};
SemaphoreHandle_t mutex_uart = 0;

extern DFSDM_Filter_HandleTypeDef hdfsdm1_filter0;

static int32_t audio_buf[AUDIO_BUF_LEN];    // DMA fills this
static audio_level_t g_level = {0};         // shared between audio and print/disp tasks

StaticSemaphore_t audio_sem_buffer = {0};
SemaphoreHandle_t audio_sem = 0;            // ISR -> audio task: "a half buffer is full"

StaticSemaphore_t level_mutex_buffer = {0};
SemaphoreHandle_t level_mutex = 0;          // protects g_level


// ==== RTOS Logging ===========================================================

int rtos_log(char *msg, TickType_t timeout) {
  int err = pdTRUE;

  if (xSemaphoreTake(mutex_uart, timeout) != err) return -1;

  if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)msg, strlen(msg)) != HAL_OK) {
    xSemaphoreGive(mutex_uart);
    return -1;
  }

  if (xSemaphoreTake(sem_uart, timeout) != err) {
    HAL_UART_AbortTransmit_IT(&huart2);
    xSemaphoreGive(mutex_uart);
    return -1;
  }

  xSemaphoreGive(mutex_uart);
  return 0;
}

int rtos_logf(char *fmt, TickType_t timeout, ...) {
  int err = pdTRUE;

  if (xSemaphoreTake(mutex_uart, timeout) != err) {
    return -1;
  }

  va_list args;
  va_start(args, timeout); // last named argument is "timeout"
  vprintf(fmt, args);
  va_end(args);
  fflush(stdout);

  xSemaphoreGive(mutex_uart);
  return 0;
}

int _write(int file, char *ptr, int len) {
  (void)file;

  if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)ptr, len) != HAL_OK) return 0;

  if (xSemaphoreTake(sem_uart, 10 * len) != pdTRUE) {
    HAL_UART_AbortTransmit_IT(&huart2);
    return 0;
  }
  return len;
}

// ==== Callbacks (run in interrupt context!) ==================================

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart == &huart2) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(sem_uart, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}
/*
// DMA has filled the FIRST half of audio_buf.
void HAL_DFSDM_FilterRegConvHalfCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  UNUSED(hdfsdm_filter);
  BaseType_t woken = pdFALSE;
  ready_half = 0;
  xSemaphoreGiveFromISR(audio_sem, &woken);
  portYIELD_FROM_ISR(woken);
}
*/
// DMA has filled audio_buf.
void HAL_DFSDM_FilterRegConvCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  UNUSED(hdfsdm_filter);
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(audio_sem, &woken);
  portYIELD_FROM_ISR(woken);
}


// ==== FreeRTOS Idle Hook (Sleep Mode) ========================================

void vApplicationIdleHook(void) {
  __WFI(); // CPU sleeps whenever all tasks are blocked on DMA or vTaskDelay
}

// ==== Audio task =============================================================

void audio_task_entry(void *args) {
  UNUSED(args);

  // Inform tonbandgeraet that the RTOS has started running:
  tband_freertos_scheduler_started();

  dsp_init();

  // Enable DWT cycle counter for algorithm profiling (from Lab 11)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  while (1) {
    // Acquire microphone data
    if (HAL_DFSDM_FilterRegularStart_DMA(&hdfsdm1_filter0, audio_buf, AUDIO_BUF_LEN) != HAL_OK) {
      Error_Handler();
    }
    // Sleep until the ISR says the buffer is ready:
    if (xSemaphoreTake(audio_sem, portMAX_DELAY) != pdTRUE) continue;

    if (HAL_DFSDM_FilterRegularStop_DMA(&hdfsdm1_filter0) != HAL_OK) {
      Error_Handler();
    }

    audio_level_t lvl = {0};

    // Algorithm 1 (Simple): RMS
    uint32_t t0 = DWT->CYCCNT;
    dsp_compute_level(audio_buf, AUDIO_BUF_LEN, &lvl);
    lvl.cycles_rms = DWT->CYCCNT - t0;

    // Algorithm 2 (Complex): FFT dominant frequency
    uint32_t t1 = DWT->CYCCNT;
    lvl.freq_hz = dsp_compute_freq(audio_buf, AUDIO_BUF_LEN);
    lvl.cycles_fft = DWT->CYCCNT - t1;

    if (xSemaphoreTake(level_mutex, portMAX_DELAY) == pdTRUE) {
      g_level = lvl;
      xSemaphoreGive(level_mutex);
    }
  }
}

// ==== Print task =============================================================

void print_task_entry(void *args) {
  UNUSED(args);

  while (1) {
    audio_level_t l = {0};
    if (xSemaphoreTake(level_mutex, portMAX_DELAY) == pdTRUE) {
      l = g_level;
      xSemaphoreGive(level_mutex);
    }

    rtos_logf("rms=%ld freq=%ldHz cyc_rms=%lu cyc_fft=%lu\r\n", portMAX_DELAY,
              (long)l.rms, (long)l.freq_hz,
              (unsigned long)l.cycles_rms, (unsigned long)l.cycles_fft);
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ==== Display ================================================================

static void disp_task_entry(void *args) {
  UNUSED(args);
  // Check that communication with display works
  if (ssd1309_check_communication() != SSD1309_OK) {
    rtos_logf("display not found on I2C\r\n", portMAX_DELAY);
    vTaskDelete(0);
  }
  //Initialize the display
  if (ssd1309_init() != SSD1309_OK) {
    rtos_logf("display init failed\r\n", portMAX_DELAY);
    vTaskDelete(0);
  }
/*
  // Turn entire display ON (command 0xA5, ignores GDDRAM):
  if (ssd1309_all_on(1) != SSD1309_OK) {
    rtos_logf("display all_on failed\r\n", portMAX_DELAY);
  }
  vTaskDelay(pdMS_TO_TICKS(2000));
  ssd1309_clear();
  if (ssd1309_update() != SSD1309_OK) {
    rtos_logf("display clear failed\r\n", portMAX_DELAY);
  }*/
  
  int pipe_x = 90;
  int gap_y = 20;
  float smooth = 0.0f;

  int score = 0;
  uint8_t pipe_scored  = 0;

  while (1) {
    // Read the volume and frequency values from microphone
    int32_t rms = 0;
    int32_t freq = 0;
    if (xSemaphoreTake(level_mutex, portMAX_DELAY) == pdTRUE) {
      rms = g_level.rms;
      freq = g_level.freq_hz;
      xSemaphoreGive(level_mutex);
    }

#if USE_PITCH_CONTROL
    float norm = 0.0f;
    if (rms > RMS_MIN) {
      norm = (float)(freq - F_MIN) / (float)(F_MAX - F_MIN);
    }
#else
    (void)freq;
    float norm = (float)(rms - RMS_MIN) / (float)(RMS_MAX - RMS_MIN);
#endif
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    smooth = 0.7f * smooth + 0.3f * norm;
    int bird_y = (int)((1.0f - smooth) * (SSD1309_HEIGHT - BIRD_H));

    // Move pipe
    pipe_x -= 2;
    if (pipe_x + PIPE_W < 0) {
      pipe_x = SSD1309_WIDTH;
      gap_y = 8 + (xTaskGetTickCount() % (SSD1309_HEIGHT - GAP_H - 16));
      pipe_scored = 0;
    }

    if (!pipe_scored && (pipe_x + PIPE_W) < BIRD_X) {
      score++;
      pipe_scored = 1;
      rtos_logf("Score: %d\r\n", portMAX_DELAY, score);
    }

    // Collision
    bool x_overlap = (BIRD_X + BIRD_W - HIT_MARGIN > pipe_x) &&
                 (BIRD_X + HIT_MARGIN < pipe_x + PIPE_W);
    bool y_hit     = (bird_y + HIT_MARGIN < gap_y) ||
                 (bird_y + BIRD_H - HIT_MARGIN > gap_y + GAP_H);

    if (x_overlap && y_hit) {
      // For now (before adding the Dead Screen): flash LED + reset game
      rtos_logf("GAME OVER! Final score: %d\r\n", portMAX_DELAY, score);
      HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
      vTaskDelay(pdMS_TO_TICKS(1000));
      HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
      pipe_x = SSD1309_WIDTH;
      score = 0;
      pipe_scored = 0;
}

    // Set display
    ssd1309_clear();
    ssd1309_draw_rect(pipe_x, 0, PIPE_W, gap_y, 1);
    ssd1309_draw_rect(pipe_x, gap_y + GAP_H, PIPE_W, SSD1309_HEIGHT - (gap_y + GAP_H), 1);
    ssd1309_draw_bitmap(BIRD_X, bird_y, BIRD_W, BIRD_H, bird_bmp);

    for (int i = 0; i < score && i < 20; i++) {
  ssd1309_draw_rect(SSD1309_WIDTH - 4 - i * 5, 2, 3, 5, 1);
}

    ssd1309_update();
    vTaskDelay(pdMS_TO_TICKS(33));
  }
}

// ==== Entry Point ============================================================

int app_main(void) {

  //set priorities
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 5, 0);
  HAL_NVIC_SetPriority(DFSDM1_FLT0_IRQn, 5, 0);

  // Start tracer acquisition:
  tband_gather_system_metadata();
  if (tband_trigger_snapshot() != 0) return 1;

  // ---- Semaphores and mutexes FIRST (the ISRs and tasks use them) ----
  sem_uart = xSemaphoreCreateCountingStatic(1, 0, &sem_buffer);
  if (sem_uart == 0) return -1;
  tband_freertos_counting_semaphore_name(sem_uart, "Sem UART");

  mutex_uart = xSemaphoreCreateMutexStatic(&mutex_buffer);
  if (mutex_uart == 0) return -1;
  tband_freertos_mutex_name(mutex_uart, "UART mutex");

  audio_sem = xSemaphoreCreateCountingStatic(1, 0, &audio_sem_buffer);
  if (audio_sem == 0) return -1;
  tband_freertos_counting_semaphore_name(audio_sem, "Sem Audio");

  level_mutex = xSemaphoreCreateMutexStatic(&level_mutex_buffer);
  if (level_mutex == 0) return -1;
  tband_freertos_mutex_name(level_mutex, "Level mutex");

  // ---- Audio task (higher priority: must keep up with the DMA) ----
  audio_task = xTaskCreateStatic(audio_task_entry, "audio", STACK_SIZE, 0, 3,
                                 audio_task_stack, &audio_task_tcb);
  if (audio_task == 0) return 1;

  // ---- Print task ----
  print_task = xTaskCreateStatic(print_task_entry, "print", STACK_SIZE, 0, 2,
                                 print_task_stack, &print_task_tcb);
  if (print_task == 0) return 1;

  // ---- Display task ---
  display_task = xTaskCreateStatic(disp_task_entry, "disp", STACK_SIZE, 0, 1, display_task_stack, &display_task_tcb);

  if(display_task == 0) return -1;

  vTaskStartScheduler(); // never returns
  return 0;
}