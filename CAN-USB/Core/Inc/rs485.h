/*
 * rs485.h - half-duplex RS485 port on USART2 (PA2 TX, PA3 RX, PA0 DE)
 */
#ifndef RS485_H
#define RS485_H

#include <stdint.h>

#define RS485_CHUNK_MAX 64u /* bytes per received chunk / per write command */

typedef struct
{
  uint32_t baud;
  char parity;  /* 'N', 'E' or 'O' */
  uint8_t stop; /* 1 or 2 */
} rs485_config_t;

typedef struct
{
  uint16_t framing;   /* framing errors  */
  uint16_t parity;    /* parity errors   */
  uint16_t noise;     /* noise errors    */
  uint16_t overrun;   /* UART overruns   */
  uint16_t dropped;   /* chunks dropped because the PC link was too slow */
  uint32_t tx_bytes;  /* bytes sent on the bus      */
  uint32_t rx_bytes;  /* bytes received from the bus */
} rs485_stats_t;

void rs485_init(void);
void rs485_service(void); /* call from the main loop */

int  rs485_configure(const rs485_config_t *cfg); /* 0 = ok */
void rs485_get_config(rs485_config_t *cfg);
void rs485_get_stats(rs485_stats_t *st);

/* Queue bytes for transmission. 0 = queued, 1 = no room yet. */
int rs485_write(const uint8_t *data, uint16_t len);

/* Pop one received chunk (up to RS485_CHUNK_MAX bytes). Returns its length,
 * 0 if none. ts = HAL tick (ms, mod 60000) when the chunk ended. */
uint16_t rs485_read_chunk(uint8_t *buf, uint16_t *ts);

/* Called from the HAL UART callbacks in app.c */
void rs485_on_rx_event(uint16_t pos);
void rs485_on_tx_cplt(void);
void rs485_on_error(void);

#endif /* RS485_H */
