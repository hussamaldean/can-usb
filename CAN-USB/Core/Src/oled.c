/*
 * oled.c - SSD1306 status display driver glue (u8g2 + HAL I2C)
 *
 * The bridge must not stall: sending a whole 1 KB frame at 400 kHz blocks for
 * about 25 ms. So the screen is redrawn into RAM every OLED_REFRESH_MS, and
 * only the 8-pixel rows (tiles) that changed are sent, one row per
 * oled_poll() call (about 3 ms each, blocking I2C).
 */
#include "oled.h"
#include "oled_ui.h"
#include "app.h"
#include "rs485.h"
#include "i2c.h"
#include "main.h"
#include <string.h>

#define OLED_ADDR_8BIT   (OLED_I2C_ADDR_7BIT << 1)
#define OLED_REFRESH_MS  200u   /* 5 screen updates per second          */
#define OLED_RETRY_MS    2000u  /* look for a missing display this often */
#define OLED_I2C_TIMEOUT 10u    /* ms per I2C transfer                   */
#define OLED_ROWS        8u     /* 64 px / 8                             */

static u8g2_t   u8g2;
static uint8_t  present;          /* display answered and is initialised  */
static uint8_t  i2c_failed;       /* set by the byte callback on an error */
static uint32_t next_try;
static uint32_t next_frame;
static uint8_t  row;              /* next row to send, OLED_ROWS = idle    */
static uint8_t  dirty;            /* bit n: row n must be sent             */
static uint32_t row_hash[OLED_ROWS];

/* ------------------------------------------------------------------------ */
/* u8x8 callbacks                                                           */
/* ------------------------------------------------------------------------ */
static uint8_t byte_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
  /* u8x8 never sends more than 32 bytes between START and END_TRANSFER */
  static uint8_t buf[32];
  static uint8_t n;

  switch (msg)
  {
    case U8X8_MSG_BYTE_SEND:
    {
      const uint8_t *data = (const uint8_t *)arg_ptr;
      while (arg_int-- > 0u && n < sizeof(buf)) buf[n++] = *data++;
      break;
    }
    case U8X8_MSG_BYTE_INIT:
    case U8X8_MSG_BYTE_SET_DC:
      break;
    case U8X8_MSG_BYTE_START_TRANSFER:
      n = 0;
      break;
    case U8X8_MSG_BYTE_END_TRANSFER:
      if (!i2c_failed &&
          HAL_I2C_Master_Transmit(&hi2c1, u8x8_GetI2CAddress(u8x8), buf, n, OLED_I2C_TIMEOUT) != HAL_OK)
      {
        i2c_failed = 1; /* skip the rest of this frame; recover in oled_poll() */
      }
      break;
    default:
      return 0;
  }
  return 1;
}

static uint8_t gpio_delay_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
  (void)u8x8;
  (void)arg_ptr;
  switch (msg)
  {
    case U8X8_MSG_GPIO_AND_DELAY_INIT:
      break;
    case U8X8_MSG_DELAY_MILLI:
      HAL_Delay(arg_int);
      break;
    case U8X8_MSG_DELAY_10MICRO:
      for (volatile uint32_t i = 0; i < 48u * arg_int; i++) { }
      break;
    case U8X8_MSG_DELAY_100NANO:
    case U8X8_MSG_DELAY_NANO:
      __NOP();
      break;
    default:
      return 1; /* no GPIO lines to drive on I2C */
  }
  return 1;
}

/* ------------------------------------------------------------------------ */
/* helpers                                                                  */
/* ------------------------------------------------------------------------ */
static void i2c_recover(void)
{
  /* An F103 I2C peripheral can stay BUSY after a glitch: reset it. */
  (void)HAL_I2C_DeInit(&hi2c1);
  (void)HAL_I2C_Init(&hi2c1);
}

static int display_start(void)
{
  if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_ADDR_8BIT, 2, OLED_I2C_TIMEOUT) != HAL_OK) return -1;

  i2c_failed = 0;
  u8g2_InitDisplay(&u8g2); /* sends the SSD1306 init sequence, display off */
  u8g2_SetPowerSave(&u8g2, 0);
  if (i2c_failed) return -1;

  memset(row_hash, 0, sizeof(row_hash));
  dirty = 0xFFu; /* first frame: send everything */
  row = OLED_ROWS;
  next_frame = HAL_GetTick();
  return 0;
}

static void gather(oled_status_t *s)
{
  app_status_t a;
  rs485_config_t c;
  rs485_stats_t r;

  app_get_status(&a);
  rs485_get_config(&c);
  rs485_get_stats(&r);

  s->can_open    = a.can_open;
  s->can_mode    = a.can_mode;
  s->bitrate_idx = a.bitrate_idx;
  s->state       = a.state;
  s->tec = a.tec;
  s->rec = a.rec;
  s->lec = a.lec;
  s->can_tx   = a.can_tx;
  s->can_rx   = a.can_rx;
  s->can_lost = a.can_lost;
  s->rs_baud   = c.baud;
  s->rs_parity = c.parity;
  s->rs_stop   = c.stop;
  s->rs_tx = r.tx_bytes;
  s->rs_rx = r.rx_bytes;
  s->rs_errors = (uint32_t)r.framing + r.parity + r.noise + r.overrun + r.dropped;
  s->host_active = a.host_active;
}

/* FNV-1a over one 128-byte tile row of the frame buffer */
static uint32_t hash_row(const uint8_t *p)
{
  uint32_t h = 2166136261u;
  for (uint16_t i = 0; i < 128u; i++) h = (h ^ p[i]) * 16777619u;
  return h | 1u; /* never 0, so a cleared hash always differs */
}

/* ------------------------------------------------------------------------ */
/* Public                                                                   */
/* ------------------------------------------------------------------------ */
void oled_init(void)
{
  u8g2_Setup_ssd1306_i2c_128x64_noname_f(&u8g2, U8G2_R0, byte_cb, gpio_delay_cb);
  u8g2_SetI2CAddress(&u8g2, OLED_ADDR_8BIT);
  present = (uint8_t)(display_start() == 0);
  next_try = HAL_GetTick() + OLED_RETRY_MS;
}

void oled_poll(void)
{
  uint32_t now = HAL_GetTick();

  if (!present)
  {
    if ((int32_t)(now - next_try) < 0) return;
    next_try = now + OLED_RETRY_MS;
    if (i2c_failed) i2c_recover();
    present = (uint8_t)(display_start() == 0);
    return;
  }

  if (row >= OLED_ROWS)
  {
    /* idle: time for a new frame? */
    if ((int32_t)(now - next_frame) < 0) return;
    next_frame = now + OLED_REFRESH_MS;

    oled_status_t st;
    gather(&st);
    oled_ui_draw(&u8g2, &st);

    const uint8_t *fb = u8g2_GetBufferPtr(&u8g2);
    for (uint8_t r = 0; r < OLED_ROWS; r++)
    {
      uint32_t h = hash_row(fb + 128u * r);
      if (h != row_hash[r])
      {
        row_hash[r] = h;
        dirty |= (uint8_t)(1u << r);
      }
    }
    row = 0;
  }

  /* send the next changed row */
  while (row < OLED_ROWS && !(dirty & (1u << row))) row++;
  if (row >= OLED_ROWS) return;

  u8g2_UpdateDisplayArea(&u8g2, 0, row, 16, 1);
  if (i2c_failed)
  {
    present = 0; /* display gone or bus stuck: recover and retry later */
    next_try = now + OLED_RETRY_MS;
    return;
  }
  dirty &= (uint8_t)~(1u << row);
  row++;
}
