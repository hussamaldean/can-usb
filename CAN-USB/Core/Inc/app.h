/*
 * app.h - USB(UART) <-> CAN bridge using the SLCAN protocol
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>

void app_init(void); /* call once after the MX_*_Init() functions */
void app_poll(void); /* call continuously from the main loop      */

/* Snapshot for the status display */
typedef struct
{
  uint8_t  can_open;
  uint8_t  can_mode;      /* 0 normal, 1 listen-only, 2 loopback        */
  uint8_t  bitrate_idx;   /* SLCAN S0..S8                               */
  uint8_t  tec, rec;      /* error counters                             */
  uint8_t  lec;           /* last error code 0..7                       */
  uint8_t  state;         /* 0 active, 1 warning, 2 passive, 3 bus-off  */
  uint32_t can_tx;        /* frames sent (completed)                    */
  uint32_t can_rx;        /* frames received                            */
  uint32_t can_lost;      /* frames dropped (queue full / FIFO overrun) */
  uint8_t  host_active;   /* a PC command arrived in the last 3 s       */
} app_status_t;

void app_get_status(app_status_t *st);

#endif /* APP_H */
