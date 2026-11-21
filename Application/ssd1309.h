#ifndef SSD1309_H
#define SSD1309_H

#include <stdint.h>

#define SSD1309_W 128
#define SSD1309_H 64

/* Call once from a task (the scheduler must be running). Returns 0 on success. */
int ssd1309_init(void);

/* Drawing: only changes the RAM framebuffer, nothing is visible until update(). */
void ssd1309_clear(void);
void ssd1309_pixel(int x, int y, int on);
void ssd1309_rect(int x, int y, int w, int h, int on); /* filled rectangle */

/* Send the framebuffer to the display. Returns 0 on success. */
int ssd1309_update(void);

#endif /* SSD1309_H */