/**
 * @file ssd1309_driver.c
 * @brief SSD1309 Display Driver
 * @author Amos von Wyl, 2026
 */

#include "ssd1309_driver.h"

#include "main.h"
#include "stm32l4xx_hal_i2c.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;

#define SSD1309_FB_BYTES ((SSD1309_WIDTH*SSD1309_HEIGHT) / 8)
uint8_t frame_buffer[SSD1309_FB_BYTES]; // Frame Buffer for the pixels

/**
 * @brief Verify that communication with the SSD1309 display is functional.
 *
 * Check via HAL_I2C_IsDeviceReady().
 *
 * @return SSD1309_OK if communication works, SSD1309_ERROR otherwise.
 */
SSD1309_Status ssd1309_check_communication(void) {
  if (HAL_I2C_IsDeviceReady(&hi2c1, (SSD1309_I2C_ADDR_7B << 1), 2, 100) != HAL_OK) {
    return SSD1309_ERROR;
  }
  return SSD1309_OK;
}

 // Writes the either Commands or Data (according to ctrl) to the display
SSD1309_Status ssd1309_write(uint8_t ctrl, uint8_t *data, uint16_t len) {
  if (HAL_I2C_Mem_Write(&hi2c1, (SSD1309_I2C_ADDR_7B << 1), ctrl, I2C_MEMADD_SIZE_8BIT, data, len, 100) != HAL_OK) {
    return SSD1309_ERROR;
  }
  return SSD1309_OK;
}

// Turns display on or off
SSD1309_Status ssd1309_set_display(uint8_t on) {
  uint8_t cmd = on ? SSD1309_CMD_ON : SSD1309_CMD_OFF;
  return ssd1309_write(SSD1309_BYTE_CMD, &cmd, 1);
}

// Turns all pixels on (just for testing)
SSD1309_Status ssd1309_all_on(uint8_t on) {
  uint8_t cmd = on ? SSD1309_CMD_ALL_ON : SSD1309_CMD_RAM;
  return ssd1309_write(SSD1309_BYTE_CMD, &cmd, 1);
}
// Updates the GDDRAM (not neccessarily the pixels)
SSD1309_Status ssd1309_update() {
  uint8_t window_cmd[] = {
    SSD1309_CMD_COL_ADDR, 0x00, (uint8_t)(SSD1309_WIDTH- 1), // x direction
    SSD1309_CMD_PAGE_ADDR, 0x00, (uint8_t)((SSD1309_HEIGHT/8) - 1) // y direction
  };
  // reset cursor to position 0, 0
  if (ssd1309_write(SSD1309_BYTE_CMD, window_cmd, sizeof(window_cmd)) != SSD1309_OK) {
    return SSD1309_ERROR;
  }
  return ssd1309_write(SSD1309_BYTE_DATA, frame_buffer, sizeof(frame_buffer));
}

// Clear the Buffer
void ssd1309_clear(void) {
  memset(frame_buffer, 0, sizeof(frame_buffer));
}

// Set the framebuffer pixel value according to "on" (0 or 1)
void ssd1309_set_pixel(int x, int y, uint8_t on) {
  if (x < 0 || x >= SSD1309_WIDTH || y < 0 || y >= SSD1309_HEIGHT) {
    return;
  }
  uint16_t index = (y/8) * SSD1309_WIDTH + x;
  uint8_t bit = 1 << (y%8);
  if (on) {
    frame_buffer[index] |= bit; // Set to 1
  }
  else {
    frame_buffer[index] &= ~bit; // Set to 0
  }
}

// Draw a Rectangle 
void ssd1309_draw_rect(int x, int y, int w, int h, uint8_t on) {
  for (int dy = 0; dy < h; dy++) {
    for (int dx = 0; dx < w; dx++) {
      ssd1309_set_pixel(x + dx, y + dy, on);
    }
  }
}

void ssd1309_draw_bitmap(int x, int y, int w, int h, const uint8_t *bmp) {
  int bytes_per_row = (w + 7) / 8;
  for (int dy = 0; dy < h; dy++) {
    for (int dx = 0; dx < w; dx++) {
      uint8_t byte = bmp[dy * bytes_per_row + (dx / 8)];
      if (byte & (0x80 >> (dx % 8))) {
        ssd1309_set_pixel(x + dx, y + dy, 1);
      }
    }
  }
}


/**
 * @brief Initialize and turn on the SSD1309 display.
 *
 * Sends the startup command sequence using the command control byte (0x00):
 * unlock commands, display off, clock divide/oscillator, multiplex ratio (64 rows),
 * display offset, start line, segment remap / COM scan direction, COM pins config,
 * contrast, pre-charge, VCOMH level, normal display, horizontal addressing mode,
 * and display on. Clears the framebuffer and performs an initial update.
 *
 * @return SSD1309_OK if initialization succeeded, SSD1309_ERROR otherwise.
 */

SSD1309_Status ssd1309_init() {
  uint8_t init_cmd[] = { 
  0xFD, 0x12,                  // Unlock OLED driver 
  SSD1309_CMD_OFF,                 // Display OFF during setup
  SSD1309_CMD_RAM,                // Output is via RAM
  SSD1309_CMD_NORMAL,                           // Normal display
  0xA1,
  0xC8,                         // Remap Segment for correct orientation
  SSD1309_CMD_MEM_MODE, 0x00,// 0x20, 0x00: Horizontal addressing mode
  SSD1309_CMD_ON                  // 0xAF: Display ON
};
HAL_Delay(100);

  if (ssd1309_write(SSD1309_BYTE_CMD, init_cmd, sizeof(init_cmd)) != SSD1309_OK) {
    return SSD1309_ERROR;
  }
  ssd1309_clear();
  return ssd1309_update();
}