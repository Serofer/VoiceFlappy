/**
 * @file ssd1309.c
 * @brief Minimal SSD1309 128x64 I2C driver (framebuffer + interrupt-driven transfer).
 */

#include "ssd1309.h"

#include <string.h>

#include "main.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"


extern I2C_HandleTypeDef hi2c1;

/* 7-bit address 0x3C, shifted for HAL. Some modules use 0x3D -> (0x3D << 1). */
#define SSD1309_ADDR (0x3C << 1)

static uint8_t fb[SSD1309_W * SSD1309_H / 8]; /* fb[page * 128 + x], bit = y & 7 */

static StaticSemaphore_t done_buf;
static SemaphoreHandle_t done_sem = 0;
static volatile int tx_error = 0;

/* ---- I2C completion callbacks (interrupt context) ---- */

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c) {
  if (hi2c == &hi2c1 && done_sem != 0) {
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(done_sem, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
  if (hi2c == &hi2c1 && done_sem != 0) {
    BaseType_t woken = pdFALSE;
    tx_error = 1;
    xSemaphoreGiveFromISR(done_sem, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

/* ---- Low-level transfer ----
 * ctrl = 0x00: all following bytes are commands.
 * ctrl = 0x40: all following bytes are display data. */
static int tx(uint8_t ctrl, uint8_t *data, uint16_t len) {
  tx_error = 0;
  if (HAL_I2C_Mem_Write_IT(&hi2c1, SSD1309_ADDR, ctrl, I2C_MEMADD_SIZE_8BIT, data, len) != HAL_OK) {
    return -1;
  }
  if (xSemaphoreTake(done_sem, pdMS_TO_TICKS(200)) != pdTRUE) {
    HAL_I2C_Master_Abort_IT(&hi2c1, SSD1309_ADDR);
    return -1;
  }
  return tx_error ? -1 : 0;
}

/* ---- Public API ---- */

int ssd1309_init(void) {
  static uint8_t init_cmds[] = {
      0xFD, 0x12,       /* unlock commands */
      0xAE,             /* display off */
      0xD5, 0x80,       /* clock divide / oscillator */
      0xA8, 0x3F,       /* multiplex ratio: 64 rows */
      0xD3, 0x00,       /* display offset */
      0x40,             /* start line 0 */
      0xA1,             /* segment remap (use 0xA0 if image is mirrored horizontally) */
      0xC8,             /* COM scan direction (use 0xC0 if image is upside down) */
      0xDA, 0x12,       /* COM pins config */
      0x81, 0x7F,       /* contrast */
      0xD9, 0xF1,       /* pre-charge */
      0xDB, 0x40,       /* VCOMH level */
      0xA4,             /* output follows RAM */
      0xA6,             /* normal (not inverted) */
      0x20, 0x00,       /* horizontal addressing mode */
      0xAF              /* display on */
  };

  if (done_sem == 0) {
    done_sem = xSemaphoreCreateBinaryStatic(&done_buf); /* starts empty */
    if (done_sem == 0) return -1;
  }

  vTaskDelay(pdMS_TO_TICKS(100)); /* let the display power up */

  if (tx(0x00, init_cmds, sizeof(init_cmds)) != 0) return -1;

  ssd1309_clear();
  return ssd1309_update();
}

void ssd1309_clear(void) {
  memset(fb, 0, sizeof(fb));
}

void ssd1309_pixel(int x, int y, int on) {
  if (x < 0 || x >= SSD1309_W || y < 0 || y >= SSD1309_H) return;
  uint16_t idx = (uint16_t)((y >> 3) * SSD1309_W + x);
  uint8_t mask = (uint8_t)(1u << (y & 7));
  if (on) fb[idx] |= mask;
  else fb[idx] &= (uint8_t)~mask;
}

void ssd1309_rect(int x, int y, int w, int h, int on) {
  for (int j = y; j < y + h; j++) {
    for (int i = x; i < x + w; i++) {
      ssd1309_pixel(i, j, on);
    }
  }
}

int ssd1309_update(void) {
  static uint8_t window_cmds[] = {
      0x21, 0, SSD1309_W - 1, /* column range */
      0x22, 0, 7              /* page range */
  };
  if (tx(0x00, window_cmds, sizeof(window_cmds)) != 0) return -1;
  return tx(0x40, fb, sizeof(fb));
}