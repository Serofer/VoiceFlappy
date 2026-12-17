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

#include "main.h"

#include "FreeRTOS.h"
#include "portmacro.h"
#include "projdefs.h"
#include "semphr.h"
#include "stm32l4xx_hal_def.h"
#include "stm32l4xx_hal_uart.h"
#include "task.h"

#include "ssd1309.h"

// ==== Static Variables =======================================================

#define STACK_SIZE 512      // in words (= 2 KB)
#define AUDIO_BUF_LEN 1024  // int32 samples; each half = 512 samples (~13 ms at 39 kHz)
#define RMS_FULL_SCALE 640000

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

// ---- Audio data ----
typedef struct {
  int32_t rms;
  int32_t peak;
} audio_level_t;

static int32_t audio_buf[AUDIO_BUF_LEN];    // DMA fills this (circular)
static volatile uint8_t ready_half = 0;     // 0 = first half ready, 1 = second half
static audio_level_t g_level = {0};         // shared between audio and print task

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

// DMA has filled the FIRST half of audio_buf.
void HAL_DFSDM_FilterRegConvHalfCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  UNUSED(hdfsdm_filter);
  BaseType_t woken = pdFALSE;
  ready_half = 0;
  xSemaphoreGiveFromISR(audio_sem, &woken);
  portYIELD_FROM_ISR(woken);
}

// DMA has filled the SECOND half of audio_buf.
void HAL_DFSDM_FilterRegConvCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  UNUSED(hdfsdm_filter);
  BaseType_t woken = pdFALSE;
  ready_half = 1;
  xSemaphoreGiveFromISR(audio_sem, &woken);
  portYIELD_FROM_ISR(woken);
}

// ==== Audio processing =======================================================

// DFSDM data register: result in bits 31:8, channel number in bits 7:0 -> shift by 8.
static void process_block(const int32_t *blk, uint32_t n) {
  // Remove DC offset (mean):
  int64_t sum = 0;
  for (uint32_t i = 0; i < n; i++) sum += (blk[i] >> 8);
  int32_t mean = (int32_t)(sum / (int32_t)n);

  // RMS and peak of the AC part:
  float acc = 0.0f;
  int32_t peak = 0;
  for (uint32_t i = 0; i < n; i++) {
    int32_t x = (blk[i] >> 8) - mean;
    acc += (float)x * (float)x;
    int32_t ax = (x < 0) ? -x : x;
    if (ax > peak) peak = ax;
  }

  if (xSemaphoreTake(level_mutex, portMAX_DELAY) == pdTRUE) {
    g_level.rms = (int32_t)sqrtf(acc / (float)n);
    g_level.peak = peak;
    xSemaphoreGive(level_mutex);
  }
}

// ==== Audio task =============================================================

void audio_task_entry(void *args) {
  UNUSED(args);

  // Inform tonbandgeraet that the RTOS has started running:
  tband_freertos_scheduler_started();

  // Start DFSDM: continuous conversion, DMA writes into audio_buf (circular).
  if (HAL_DFSDM_FilterRegularStart_DMA(&hdfsdm1_filter0, audio_buf, AUDIO_BUF_LEN) != HAL_OK) {
    Error_Handler();
  }

  while (1) {
    // Sleep until the ISR says a half buffer is ready:
    if (xSemaphoreTake(audio_sem, portMAX_DELAY) != pdTRUE) continue;

    const int32_t *blk = (ready_half == 0) ? &audio_buf[0] : &audio_buf[AUDIO_BUF_LEN / 2];
    process_block(blk, AUDIO_BUF_LEN / 2);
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

    rtos_logf("rms=%ld peak=%ld\r\n", portMAX_DELAY, (long)l.rms, (long)l.peak);
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ==== Display ================================================================

static void disp_task_entry(void *args) {
  UNUSED(args);
  if (ssd1309_init() != 0) {
    rtos_logf("display init failed\r\n", portMAX_DELAY);
    vTaskDelete(0);
  }
  while (1) {
    int32_t rms = 0;
    if (xSemaphoreTake(level_mutex, portMAX_DELAY) == pdTRUE) {
      rms = g_level.rms;
      xSemaphoreGive(level_mutex);
    }
    int w = (int)((int64_t)rms * SSD1309_W / RMS_FULL_SCALE);
    if (w > SSD1309_W) w = SSD1309_W;

    ssd1309_clear();
    ssd1309_rect(0, 24, w, 16, 1);
    ssd1309_update();
    vTaskDelay(pdMS_TO_TICKS(50));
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