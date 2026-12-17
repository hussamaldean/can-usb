/*
 * oled.h - SSD1306 128x64 status display on I2C1 (PB6 SCL, PB7 SDA), u8g2
 *
 * 7-bit address 0x3C (0x78 on the wire). The display is optional: without it
 * the adapter works as before, and a display plugged in later is found within
 * a couple of seconds.
 */
#ifndef OLED_H
#define OLED_H

#define OLED_I2C_ADDR_7BIT 0x3Cu

void oled_init(void); /* after MX_I2C1_Init(); blocks ~100 ms if a display is found */
void oled_poll(void); /* main loop; sends at most one 128-byte row per call       */

#endif /* OLED_H */
