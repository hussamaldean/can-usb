/*
 * oled_ui.c - status screen layout (see oled_ui.h)
 *
 *   +----------------------------+  yellow
 *   | CAN-USB             PC (*) |
 *   +----------------------------+  blue
 *   | CAN 500k NORMAL     ACTIVE |
 *   | TX 12345   RX 67890  L 0   |
 *   | TEC 0  REC 0     ERR -     |
 *   |----------------------------|
 *   | 485 9600 8N1        ERR 0  |
 *   | TX 1234B   RX 5678B        |
 *   +----------------------------+
 */
#include "oled_ui.h"

static const char *const bitrate_text[9] = {
  "10k", "20k", "50k", "100k", "125k", "250k", "500k", "800k", "1M"
};
static const char *const mode_text[3]  = { "NORMAL", "LISTEN", "LOOPBK" };
static const char *const state_text[4] = { "ACTIVE", "WARNING", "PASSIVE", "BUS-OFF" };
/* bxCAN last error code; 0 and 7 mean "nothing new" */
static const char *const lec_text[8]   = { "-", "STUFF", "FORM", "ACK", "BIT1", "BIT0", "CRC", "-" };

/* ---- tiny string helpers (no printf: keeps flash use down) ------------- */
static char *put_str(char *p, const char *s)
{
  while (*s) *p++ = *s++;
  *p = 0;
  return p;
}

static char *put_u32(char *p, uint32_t v)
{
  char tmp[10];
  uint8_t n = 0;
  do { tmp[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
  while (n) *p++ = tmp[--n];
  *p = 0;
  return p;
}

/* 0..99999 as is, then 123k, then 12.3M style without the decimal: 123M */
static char *put_count(char *p, uint32_t v)
{
  if (v < 100000u) return put_u32(p, v);
  if (v < 100000000u) { p = put_u32(p, v / 1000u); return put_str(p, "k"); }
  p = put_u32(p, v / 1000000u);
  return put_str(p, "M");
}

static void text_right(u8g2_t *u, u8g2_uint_t right, u8g2_uint_t y, const char *s)
{
  u8g2_uint_t w = u8g2_GetStrWidth(u, s);
  u8g2_DrawStr(u, (u8g2_uint_t)(right - w), y, s);
}

/* white box with black text, for states that need attention */
static void text_right_inverted(u8g2_t *u, u8g2_uint_t right, u8g2_uint_t y, const char *s)
{
  u8g2_uint_t w = u8g2_GetStrWidth(u, s);
  u8g2_DrawBox(u, (u8g2_uint_t)(right - w - 2), (u8g2_uint_t)(y - 7), (u8g2_uint_t)(w + 3), 9);
  u8g2_SetDrawColor(u, 0);
  u8g2_DrawStr(u, (u8g2_uint_t)(right - w), y, s);
  u8g2_SetDrawColor(u, 1);
}

void oled_ui_draw(u8g2_t *u, const oled_status_t *st)
{
  char line[32];
  char *p;

  u8g2_ClearBuffer(u);
  u8g2_SetDrawColor(u, 1);
  u8g2_SetFontMode(u, 0);

  /* ---- title bar (yellow, rows 0..15) ---------------------------------- */
  u8g2_SetFont(u, u8g2_font_7x13B_tr);
  u8g2_DrawStr(u, 0, 12, "CAN-USB");
  u8g2_SetFont(u, u8g2_font_6x10_tr);
  u8g2_DrawStr(u, 100, 11, "PC");
  if (st->host_active) u8g2_DrawDisc(u, 121, 7, 4, U8G2_DRAW_ALL);
  else                 u8g2_DrawCircle(u, 121, 7, 4, U8G2_DRAW_ALL);

  u8g2_SetFont(u, u8g2_font_5x8_tr);

  /* ---- CAN ------------------------------------------------------------- */
  p = put_str(line, "CAN ");
  p = put_str(p, bitrate_text[st->bitrate_idx < 9u ? st->bitrate_idx : 6u]);
  p = put_str(p, " ");
  p = put_str(p, st->can_open ? mode_text[st->can_mode < 3u ? st->can_mode : 0u] : "CLOSED");
  u8g2_DrawStr(u, 0, 25, line);
  if (st->can_open)
  {
    const char *s = state_text[st->state & 3u];
    if (st->state >= 2u) text_right_inverted(u, 127, 25, s);
    else                 text_right(u, 127, 25, s);
  }

  p = put_str(line, "TX ");
  p = put_count(p, st->can_tx);
  u8g2_DrawStr(u, 0, 34, line);
  p = put_str(line, "RX ");
  p = put_count(p, st->can_rx);
  u8g2_DrawStr(u, 50, 34, line);
  if (st->can_lost)
  {
    p = put_str(line, "L ");
    p = put_count(p, st->can_lost);
    text_right(u, 127, 34, line);
  }

  p = put_str(line, "TEC ");
  p = put_u32(p, st->tec);
  p = put_str(p, " REC ");
  p = put_u32(p, st->rec);
  u8g2_DrawStr(u, 0, 43, line);
  if (st->can_open)
  {
    p = put_str(line, "ERR ");
    p = put_str(p, lec_text[st->lec & 7u]);
    text_right(u, 127, 43, line);
  }

  /* dotted separator */
  for (u8g2_uint_t x = 0; x < 128; x += 2) u8g2_DrawPixel(u, x, 46);

  /* ---- RS485 ----------------------------------------------------------- */
  p = put_str(line, "485 ");
  p = put_u32(p, st->rs_baud);
  p = put_str(p, " 8");
  *p++ = st->rs_parity;
  *p++ = (char)('0' + st->rs_stop);
  *p = 0;
  u8g2_DrawStr(u, 0, 54, line);
  p = put_str(line, "ERR ");
  p = put_count(p, st->rs_errors);
  if (st->rs_errors) text_right_inverted(u, 127, 54, line);
  else               text_right(u, 127, 54, line);

  p = put_str(line, "TX ");
  p = put_count(p, st->rs_tx);
  p = put_str(p, "B");
  u8g2_DrawStr(u, 0, 63, line);
  p = put_str(line, "RX ");
  p = put_count(p, st->rs_rx);
  p = put_str(p, "B");
  u8g2_DrawStr(u, 50, 63, line);
}
