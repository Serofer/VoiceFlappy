/**
 * @file stts22h_driver.h
 * @brief STTS22H Temperature Sensor Driver
 * @author Philipp Schilk, 2023
 */
#ifndef SSD1309_DRIVER_H_
#define SSD1309_DRIVER_H_

#include <stdbool.h>
#include <stdint.h>
#define TODO 0 // This stops from 'TODO's in the code from throwing compiler errors.

// ===== General ===============================================================

#define SSD1309_I2C_ADDR_7B 0x3C // I2C Address (7-bit format)
#define SSD1309_WIDTH       128
#define SSD1309_HEIGHT      64

// ===== I2C Control Bytes =====================================================

#define SSD1309_BYTE_CMD    0x00 // Select Command
#define SSD1309_BYTE_DATA   0x40 // Send Data

// ===== I2C Command Bytes ======================================================

#define SSD1309_CMD_OFF       0xAE // Display OFF
#define SSD1309_CMD_ON        0xAF // Display ON 

#define SSD1309_CMD_ALL_ON    0xA5 // Entire Display ON
#define SSD1309_CMD_RAM       0xA4 // Display Contents of GDDRAM
#define SSD1309_CMD_MEM_MODE  0x20 //Select Memory Addressing mode, 0x00 = Horizontal Mode
#define SSD1309_CMD_COL_ADDR  0x21 // Set Column Address
#define SSD1309_CMD_PAGE_ADDR 0x22 // Set Page Address

// For initialization
#define SSD1309_CMD_NORMAL    0xA6 // Normal Display
#define SSD1309_CMD_CONTRAST  0x81 // Set Contrast Control
#define SSD1309_CMD_NOP       0xE3 // No Operation
#define SSD1309_CMD_MUX_RATIO 0xA8 // Set Multiplex Ratio
#define SSD1309_CMD_UNLOCK    0xFD // Unlock Driver Interface (RESET)

// ===== Types =================================================================

typedef enum {
  SSD1309_OK = 0,
  SSD1309_ERROR = 1
} SSD1309_Status;

// ===== Functions =============================================================

/**
 * @brief Verify that communication with the SSD1309 display is functional.
 *
 * Check via HAL_I2C_IsDeviceReady().
 *
 * @return SSD1309_OK if communication works, SSD1309_ERROR otherwise.
 */
SSD1309_Status ssd1309_check_communication(void);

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
SSD1309_Status ssd1309_init(void);

/**
 * @brief Clear Display
 *
 * @note This only clears the local buffer.
 */
void ssd1309_clear(void);

/**
 * @brief Turn all pixels of Display on as Test if driver works
 */
SSD1309_Status ssd1309_all_on(uint8_t on);


/**
 * @brief Can Turn Display on or off
 */
SSD1309_Status ssd1309_set_display(uint8_t on);

/**
 * @brief Set or clear a single pixel in the local framebuffer.
 *
 * Maps (x, y) to the SSD1309 page layout:
 *   - index = (y / 8) * SSD1309_WIDTH + x
 *   - bit   = 1 << (y % 8)
 *
 * Out-of-bounds coordinates should be ignored safely.
 *
 * @param x  Horizontal pixel coordinate (0 to SSD1309_WIDTH - 1).
 * @param y  Vertical pixel coordinate (0 to SSD1309_HEIGHT - 1).
 * @param on 1 to turn pixel ON, 0 to turn pixel OFF.
 */
void ssd1309_set_pixel(int x, int y, uint8_t on);

/**
 * @brief Draw a filled rectangle into the local framebuffer.
 *
 * Loops over [x, x + w) and [y, y + h) calling ssd1309_set_pixel().
 *
 * @param x  Top-left X coordinate.
 * @param y  Top-left Y coordinate.
 * @param w  Width in pixels.
 * @param h  Height in pixels.
 * @param on 1 to fill ON, 0 to clear OFF.
 */
void ssd1309_draw_rect(int x, int y, int w, int h, uint8_t on);

/**
 * @brief Draw a 1-bit horizontal-packed bitmap into the local framebuffer.
 */
void ssd1309_draw_bitmap(int x, int y, int w, int h, const uint8_t *bitmap);




/**
 * @brief Push the entire local framebuffer (1024 bytes) to the display GDDRAM.
 *
 * First sends the column (0..127) and page (0..7) window commands using control
 * byte 0x00, then transmits the full framebuffer array using control byte 0x40.
 *
 * @return SSD1309_OK if the transfer succeeded, SSD1309_ERROR otherwise.
 */
SSD1309_Status ssd1309_update(void);

#endif /* SSD1309_DRIVER_H_ */