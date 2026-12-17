/*
 * oled_ui.h - status screen layout for the 128x64 SSD1306 (u8g2)
 *
 * Hardware independent: it only draws into the u8g2 buffer, so it can also be
 * compiled on a PC to preview the screen.
 *
 * Two-colour panels: rows 0..15 are yellow, rows 16..63 blue. The title bar
 * stays inside the yellow band; all live data is in the blue area.
 */
#ifndef OLED_UI_H
#define OLED_UI_H

#include <stdint.h>
#include "u8g2.h"

typedef struct
{
  /* CAN */
  uint8_t  can_open;
  uint8_t  can_mode;     /* 0 normal, 1 listen-only, 2 loopback        */
  uint8_t  bitrate_idx;  /* 0..8 = 10k .. 1M                            */
  uint8_t  state;        /* 0 active, 1 warning, 2 passive, 3 bus-off   */
  uint8_t  tec, rec, lec;
  uint32_t can_tx, can_rx, can_lost;
  /* RS485 */
  uint32_t rs_baud;
  char     rs_parity;    /* 'N', 'E', 'O' */
  uint8_t  rs_stop;
  uint32_t rs_tx, rs_rx; /* bytes */
  uint32_t rs_errors;    /* framing + parity + noise + overrun + dropped */
  /* PC */
  uint8_t  host_active;
} oled_status_t;

void oled_ui_draw(u8g2_t *u8g2, const oled_status_t *st);

#endif /* OLED_UI_H */
