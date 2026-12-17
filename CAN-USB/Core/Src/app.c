/*
 * app.c - UART (CH340/CP2102 to the PC) <-> bxCAN bridge, SLCAN protocol
 *
 * Hardware: STM32F103C8, bxCAN on PB8 (RX) / PB9 (TX), USART1 on PA9/PA10 @ 2 Mbaud.
 * CAN timing tables assume PCLK1 = 24 MHz (HSE 8 MHz x6 = 48 MHz, APB1 /2).
 *
 * Commands (each ends with CR, 0x0D). Reply: CR = OK, BEL (0x07) = error.
 *   Sn      set bitrate (channel closed): 0=10k 1=20k 2=50k 3=100k 4=125k
 *           5=250k 6=500k 7=800k 8=1M          (default 6 = 500k)
 *   O       open, normal mode
 *   L       open, listen-only (silent) mode
 *   l       open, loopback mode (extension; frames still appear on CAN_TX,
 *           no ACK needed, own frames come back as received frames)
 *   C       close (aborts pending transmissions)
 *   tiiildd.. / Tiiiiiiiildd.. / riiil / Riiiiiiiil   transmit; reply z / Z
 *   Zn      timestamps off (0) / on (1)
 *   F       status flags (Lawicel), latched flags cleared on read
 *   E       extension: "Ettrrls" TEC, REC, last error code, state
 *           (state 0 = active, 1 = warning, 2 = passive, 3 = bus-off)
 *   V / v / N   hardware+software version / firmware info / serial number
 *   M / m / X / Q   accepted for compatibility, ignored
 *
 * RS485 extension (USART2, half duplex, DE on PA0):
 *   Ub<baud><parity><stop>  configure, e.g. Ub9600N1, Ub19200E1, Ub115200N2
 *   U?                      current configuration, reply "Ub9600N1"
 *   Uw<hex bytes>           send 1..64 bytes, e.g. Uw0103000A0001A408; reply "u"
 *   Us                      error counters, reply "Us" + 5 x 4 hex digits:
 *                           framing, parity, noise, overrun, dropped chunks
 * Device -> PC:
 *   y<tttt><hex bytes>      received RS485 data (one line per idle-separated
 *                           chunk, max 64 bytes), tttt = ms timestamp
 */
#include "app.h"
#include "main.h"
#include "can.h"
#include "usart.h"
#include "slcan.h"
#include "rs485.h"
#include "oled.h"
#include <stdlib.h>
#include <string.h>

extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;

#define FW_VERSION_STR "V1010\r"
#define FW_INFO_STR    "vSTM32F103 slcan 1.0\r"
#define SERIAL_STR     "NF103\r"

#define REPLY_OK  "\r"
#define REPLY_ERR "\a"

/* How long a transmit command waits for a free mailbox before it fails (ms). */
#define TX_WAIT_MS 50u

/* Longest command: "Uw" + 64 bytes as hex = 130 characters. */
#define CMD_MAX_LINE (2u + 2u * RS485_CHUNK_MAX + 4u)

/* ------------------------------------------------------------------------ */
/* CAN bit timing, PCLK1 = 24 MHz                                           */
/* ------------------------------------------------------------------------ */
typedef struct
{
  uint16_t prescaler;
  uint32_t bs1;
  uint32_t bs2;
} can_timing_t;

/* bit = (1 + BS1 + BS2) tq, tq = prescaler / 24 MHz */
static const can_timing_t can_timing[9] = {
  { 150, CAN_BS1_13TQ, CAN_BS2_2TQ }, /* 10 kbit/s,  16 tq, SP 87.5 % */
  {  75, CAN_BS1_13TQ, CAN_BS2_2TQ }, /* 20 kbit/s,  16 tq, SP 87.5 % */
  {  30, CAN_BS1_13TQ, CAN_BS2_2TQ }, /* 50 kbit/s,  16 tq, SP 87.5 % */
  {  15, CAN_BS1_13TQ, CAN_BS2_2TQ }, /* 100 kbit/s, 16 tq, SP 87.5 % */
  {  12, CAN_BS1_13TQ, CAN_BS2_2TQ }, /* 125 kbit/s, 16 tq, SP 87.5 % */
  {   6, CAN_BS1_13TQ, CAN_BS2_2TQ }, /* 250 kbit/s, 16 tq, SP 87.5 % */
  {   3, CAN_BS1_13TQ, CAN_BS2_2TQ }, /* 500 kbit/s, 16 tq, SP 87.5 % */
  {   2, CAN_BS1_12TQ, CAN_BS2_2TQ }, /* 800 kbit/s, 15 tq, SP 86.7 % */
  {   2, CAN_BS1_9TQ,  CAN_BS2_2TQ }, /* 1 Mbit/s,   12 tq, SP 83.3 % */
};
#define CAN_PCLK1_HZ 24000000u

/* ------------------------------------------------------------------------ */
/* State                                                                    */
/* ------------------------------------------------------------------------ */
static uint8_t  can_is_open;
static uint8_t  bitrate_idx = 6;
static uint8_t  timestamps_on;
static uint32_t tx_blocked_since;
static uint8_t  tx_blocked;
static uint8_t  can_mode;                 /* 0 normal, 1 listen, 2 loopback */

/* statistics for the status display */
static volatile uint32_t stat_can_tx, stat_can_rx, stat_can_lost;
static volatile uint32_t host_last_cmd;
static volatile uint8_t  host_seen;
#define HOST_ACTIVE_MS 3000u

/* Lawicel F flags, latched */
#define FLAG_RXQ_FULL   0x01u
#define FLAG_TXQ_FULL   0x02u
#define FLAG_ERR_WARN   0x04u
#define FLAG_OVERRUN    0x08u
#define FLAG_ERR_PASV   0x20u
#define FLAG_BUS_ERR    0x80u
static volatile uint8_t status_flags;

/* --- UART receive: circular DMA + idle-line events ---------------------- */
#define UART_RX_DMA_SIZE 256u
static uint8_t  uart_rx_dma[UART_RX_DMA_SIZE];
static uint16_t uart_rx_last;

static char    line_acc[CMD_MAX_LINE];
static uint8_t line_pos;
static uint8_t line_too_long;

/* --- command queue (ISR -> main loop) ----------------------------------- */
#define CMD_QUEUE_LEN 24u
#define CMD_BAD_LEN   0xFFu /* marks a line that was too long */
static char             cmd_buf[CMD_QUEUE_LEN][CMD_MAX_LINE];
static uint8_t           cmd_len[CMD_QUEUE_LEN];
static uint8_t           rs485_blocked;
static uint32_t          rs485_blocked_since;
static volatile uint16_t cmd_head, cmd_tail;
static volatile uint8_t  cmd_dropped;

/* --- CAN receive queue (ISR -> main loop) ------------------------------- */
#define RXQ_LEN 64u
static slcan_frame_t     rxq[RXQ_LEN];
static uint16_t          rxq_ts[RXQ_LEN];
static volatile uint16_t rxq_head, rxq_tail;

/* --- UART transmit ring (main loop -> DMA) ------------------------------ */
#define UART_TX_SIZE 2048u
static uint8_t           uart_tx[UART_TX_SIZE];
static uint16_t          uart_tx_head;          /* written by main loop only */
static volatile uint16_t uart_tx_tail;          /* advanced in TX complete   */
static volatile uint16_t uart_tx_chunk;
static volatile uint8_t  uart_tx_busy;

/* ------------------------------------------------------------------------ */
/* UART transmit                                                            */
/* ------------------------------------------------------------------------ */
static uint16_t uart_tx_free(void)
{
  uint16_t used = (uint16_t)((uart_tx_head + UART_TX_SIZE - uart_tx_tail) % UART_TX_SIZE);
  return (uint16_t)(UART_TX_SIZE - 1u - used);
}

/* Queue bytes for the PC. Returns 0 if there is no room (nothing queued). */
static int uart_write(const void *data, uint16_t len)
{
  const uint8_t *p = (const uint8_t *)data;
  if (len > uart_tx_free()) return 0;
  for (uint16_t i = 0; i < len; i++)
  {
    uart_tx[uart_tx_head] = p[i];
    uart_tx_head = (uint16_t)((uart_tx_head + 1u) % UART_TX_SIZE);
  }
  return 1;
}

static void uart_puts(const char *s)
{
  (void)uart_write(s, (uint16_t)strlen(s));
}

/* Start a DMA transfer of the next contiguous block, if idle. Main loop only. */
static void uart_kick(void)
{
  if (uart_tx_busy) return;
  uint16_t head = uart_tx_head;
  uint16_t tail = uart_tx_tail;
  if (head == tail) return;

  uint16_t n = (head > tail) ? (uint16_t)(head - tail) : (uint16_t)(UART_TX_SIZE - tail);
  uart_tx_chunk = n;
  uart_tx_busy = 1;
  if (HAL_UART_Transmit_DMA(&huart1, &uart_tx[tail], n) != HAL_OK)
  {
    uart_tx_busy = 0;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    rs485_on_tx_cplt();
    return;
  }
  if (huart->Instance != USART1) return;
  uart_tx_tail = (uint16_t)((uart_tx_tail + uart_tx_chunk) % UART_TX_SIZE);
  uart_tx_busy = 0;
}

/* ------------------------------------------------------------------------ */
/* UART receive                                                             */
/* ------------------------------------------------------------------------ */
static void cmd_push(const char *s, uint8_t len)
{
  uint16_t next = (uint16_t)((cmd_head + 1u) % CMD_QUEUE_LEN);
  if (next == cmd_tail)
  {
    cmd_dropped = 1;
    return;
  }
  if (len != CMD_BAD_LEN) memcpy(cmd_buf[cmd_head], s, len);
  cmd_len[cmd_head] = len;
  __DMB();
  cmd_head = next;
}

static void rx_byte(uint8_t c)
{
  if (c == '\r')
  {
    if (line_too_long)       cmd_push(NULL, CMD_BAD_LEN);
    else if (line_pos > 0u)  cmd_push(line_acc, line_pos);
    host_last_cmd = HAL_GetTick();
    host_seen = 1;
    line_pos = 0;
    line_too_long = 0;
  }
  else if (c == '\n')
  {
    /* ignore LF so "CR LF" terminated input also works */
  }
  else if (line_pos < CMD_MAX_LINE)
  {
    line_acc[line_pos++] = (char)c;
  }
  else
  {
    line_too_long = 1;
  }
}

static void uart_rx_start(void)
{
  uart_rx_last = 0;
  line_pos = 0;
  line_too_long = 0;
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_dma, UART_RX_DMA_SIZE) == HAL_OK)
  {
    /* half-transfer events are not needed; idle + full events are enough */
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
  }
}

/* Size = position in the circular buffer up to which data has arrived. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART2)
  {
    rs485_on_rx_event(Size);
    return;
  }
  if (huart->Instance != USART1) return;

  if (Size != uart_rx_last)
  {
    if (Size > uart_rx_last)
    {
      for (uint16_t i = uart_rx_last; i < Size; i++) rx_byte(uart_rx_dma[i]);
    }
    else
    {
      for (uint16_t i = uart_rx_last; i < UART_RX_DMA_SIZE; i++) rx_byte(uart_rx_dma[i]);
      for (uint16_t i = 0; i < Size; i++) rx_byte(uart_rx_dma[i]);
    }
    uart_rx_last = Size;
  }
  if (uart_rx_last >= UART_RX_DMA_SIZE) uart_rx_last = 0;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    rs485_on_error();
    return;
  }
  if (huart->Instance != USART1) return;
  /* Overrun/framing errors can stop the DMA reception: restart it. */
  if (huart->RxState == HAL_UART_STATE_READY)
  {
    uart_rx_start();
  }
}

/* ------------------------------------------------------------------------ */
/* CAN                                                                      */
/* ------------------------------------------------------------------------ */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
  CAN_RxHeaderTypeDef hdr;
  uint8_t data[8];

  while (HAL_CAN_GetRxFifoFillLevel(h, CAN_RX_FIFO0) > 0u)
  {
    if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &hdr, data) != HAL_OK) break;

    uint16_t next = (uint16_t)((rxq_head + 1u) % RXQ_LEN);
    if (next == rxq_tail)
    {
      status_flags |= FLAG_RXQ_FULL;
      stat_can_lost++;
      continue; /* drop: the PC link cannot keep up */
    }

    slcan_frame_t *f = &rxq[rxq_head];
    f->ext = (hdr.IDE == CAN_ID_EXT);
    f->rtr = (hdr.RTR == CAN_RTR_REMOTE);
    f->id  = f->ext ? hdr.ExtId : hdr.StdId;
    f->dlc = (uint8_t)(hdr.DLC > 8u ? 8u : hdr.DLC);
    memcpy(f->data, data, 8);
    rxq_ts[rxq_head] = (uint16_t)(HAL_GetTick() % 60000u);
    __DMB();
    rxq_head = next;
    stat_can_rx++;
  }
}

/* A mailbox finished: the frame went out and was ACKed (or looped back). */
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *h) { (void)h; stat_can_tx++; }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *h) { (void)h; stat_can_tx++; }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *h) { (void)h; stat_can_tx++; }

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *h)
{
  if (h->ErrorCode & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1))
  {
    status_flags |= FLAG_OVERRUN;
    stat_can_lost++;
  }
  (void)HAL_CAN_ResetError(h);
}

static void can_close(void)
{
  if (HAL_CAN_GetState(&hcan) == HAL_CAN_STATE_LISTENING)
  {
    (void)HAL_CAN_AbortTxRequest(&hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    (void)HAL_CAN_DeactivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN |
                                                CAN_IT_TX_MAILBOX_EMPTY);
    (void)HAL_CAN_Stop(&hcan);
  }
  can_is_open = 0;
  tx_blocked = 0;
  rxq_tail = rxq_head; /* discard anything not yet sent to the PC */
}

static int can_open(uint32_t mode)
{
  CAN_FilterTypeDef filter = {0};
  const can_timing_t *t = &can_timing[bitrate_idx];

  if (HAL_RCC_GetPCLK1Freq() != CAN_PCLK1_HZ) return -1; /* timing table would be wrong */

  can_close();

  hcan.Init.Prescaler            = t->prescaler;
  hcan.Init.Mode                 = mode;
  hcan.Init.SyncJumpWidth        = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1             = t->bs1;
  hcan.Init.TimeSeg2             = t->bs2;
  hcan.Init.TimeTriggeredMode    = DISABLE;
  hcan.Init.AutoBusOff           = ENABLE;  /* recover from bus-off automatically  */
  hcan.Init.AutoWakeUp           = DISABLE;
  hcan.Init.AutoRetransmission   = ENABLE;  /* retry on lost arbitration / no ACK  */
  hcan.Init.ReceiveFifoLocked    = DISABLE;
  hcan.Init.TransmitFifoPriority = ENABLE;  /* send in the order the PC queued them */
  if (HAL_CAN_Init(&hcan) != HAL_OK) return -1;

  /* accept every frame into FIFO0 */
  filter.FilterBank           = 0;
  filter.FilterMode           = CAN_FILTERMODE_IDMASK;
  filter.FilterScale          = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh         = 0;
  filter.FilterIdLow          = 0;
  filter.FilterMaskIdHigh     = 0;
  filter.FilterMaskIdLow      = 0;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation     = ENABLE;
  filter.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) return -1;

  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN |
                                           CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
    return -1;

  /* Fails (timeout) in normal/listen mode if CAN_RX never sees 11 recessive
   * bits: transceiver unpowered, not wired, or bus held dominant. */
  if (HAL_CAN_Start(&hcan) != HAL_OK) return -1;

  rxq_tail = rxq_head;
  can_mode = (mode == CAN_MODE_SILENT) ? 1u : (mode == CAN_MODE_LOOPBACK) ? 2u : 0u;
  can_is_open = 1;
  return 0;
}

/* 0 = sent, 1 = mailboxes full (retry later), -1 = error */
static int can_send(const slcan_frame_t *f)
{
  CAN_TxHeaderTypeDef hdr = {0};
  uint32_t mailbox;

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0u) return 1;

  hdr.IDE   = f->ext ? CAN_ID_EXT : CAN_ID_STD;
  hdr.StdId = f->ext ? 0u : f->id;
  hdr.ExtId = f->ext ? f->id : 0u;
  hdr.RTR   = f->rtr ? CAN_RTR_REMOTE : CAN_RTR_DATA;
  hdr.DLC   = f->dlc;
  hdr.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan, &hdr, (uint8_t *)f->data, &mailbox) != HAL_OK) return -1;
  return 0;
}

static void update_error_flags(void)
{
  uint32_t esr = hcan.Instance->ESR;
  if (esr & CAN_ESR_EWGF) status_flags |= FLAG_ERR_WARN;
  if (esr & CAN_ESR_EPVF) status_flags |= FLAG_ERR_PASV;
  if (esr & CAN_ESR_BOFF) status_flags |= FLAG_BUS_ERR;
}

/* ------------------------------------------------------------------------ */
/* Command handling                                                         */
/* ------------------------------------------------------------------------ */

/* RS485 commands. Returns 1 when finished, 0 to retry later. */
static int handle_rs485_command(const char *c, uint8_t len)
{
  char out[32];
  size_t n;

  if (len < 2u)
  {
    uart_puts(REPLY_ERR);
    return 1;
  }

  switch (c[1])
  {
    case 'b':
    {
      /* Ub<baud><N|E|O><1|2> */
      rs485_config_t cfg;
      char num[9];
      uint8_t digits = (uint8_t)(len - 4u);
      if (len < 5u || digits > 7u)
      {
        uart_puts(REPLY_ERR);
        return 1;
      }
      for (uint8_t i = 0; i < digits; i++)
      {
        if (c[2 + i] < '0' || c[2 + i] > '9')
        {
          uart_puts(REPLY_ERR);
          return 1;
        }
        num[i] = c[2 + i];
      }
      num[digits] = 0;
      cfg.baud   = (uint32_t)strtoul(num, NULL, 10);
      cfg.parity = c[len - 2u];
      cfg.stop   = (uint8_t)(c[len - 1u] - '0');
      uart_puts(rs485_configure(&cfg) == 0 ? REPLY_OK : REPLY_ERR);
      return 1;
    }

    case '?':
    {
      rs485_config_t cfg;
      char num[12];
      rs485_get_config(&cfg);
      uint32_t v = cfg.baud;
      uint8_t k = 0;
      do { num[k++] = (char)('0' + v % 10u); v /= 10u; } while (v && k < sizeof(num));
      n = 0;
      out[n++] = 'U';
      out[n++] = 'b';
      while (k) out[n++] = num[--k];
      out[n++] = cfg.parity;
      out[n++] = (char)('0' + cfg.stop);
      out[n++] = '\r';
      (void)uart_write(out, (uint16_t)n);
      return 1;
    }

    case 'w':
    {
      uint8_t data[RS485_CHUNK_MAX];
      uint8_t count = (uint8_t)((len - 2u) / 2u);
      uint32_t v;
      if (((len - 2u) & 1u) || count == 0u || count > RS485_CHUNK_MAX)
      {
        uart_puts(REPLY_ERR);
        return 1;
      }
      for (uint8_t i = 0; i < count; i++)
      {
        if (slcan_hex(&c[2u + 2u * i], 2, &v) != 0)
        {
          uart_puts(REPLY_ERR);
          return 1;
        }
        data[i] = (uint8_t)v;
      }
      if (rs485_write(data, count) != 0)
      {
        /* TX buffer full: wait for it to drain, then give up */
        if (!rs485_blocked)
        {
          rs485_blocked = 1;
          rs485_blocked_since = HAL_GetTick();
        }
        if ((HAL_GetTick() - rs485_blocked_since) < 1000u) return 0;
        rs485_blocked = 0;
        uart_puts(REPLY_ERR);
        return 1;
      }
      rs485_blocked = 0;
      uart_puts("u\r");
      return 1;
    }

    case 's':
    {
      rs485_stats_t st;
      rs485_get_stats(&st);
      n = 0;
      out[n++] = 'U';
      out[n++] = 's';
      n += slcan_put_hex(&out[n], st.framing, 4);
      n += slcan_put_hex(&out[n], st.parity, 4);
      n += slcan_put_hex(&out[n], st.noise, 4);
      n += slcan_put_hex(&out[n], st.overrun, 4);
      n += slcan_put_hex(&out[n], st.dropped, 4);
      out[n++] = '\r';
      (void)uart_write(out, (uint16_t)n);
      return 1;
    }

    default:
      uart_puts(REPLY_ERR);
      return 1;
  }
}

/* Returns 1 when the command is finished, 0 to keep it queued and retry. */
static int handle_command(const char *c, uint8_t len)
{
  char out[16];

  if (len == CMD_BAD_LEN)
  {
    uart_puts(REPLY_ERR);
    return 1;
  }

  switch (c[0])
  {
    case 'S':
      if (len == 2u && !can_is_open && c[1] >= '0' && c[1] <= '8')
      {
        bitrate_idx = (uint8_t)(c[1] - '0');
        uart_puts(REPLY_OK);
      }
      else uart_puts(REPLY_ERR);
      return 1;

    case 'O':
    case 'L':
    case 'l':
    {
      uint32_t mode = (c[0] == 'O') ? CAN_MODE_NORMAL
                    : (c[0] == 'L') ? CAN_MODE_SILENT
                                    : CAN_MODE_LOOPBACK;
      if (len == 1u && !can_is_open && can_open(mode) == 0) uart_puts(REPLY_OK);
      else
      {
        if (!can_is_open) can_close();
        uart_puts(REPLY_ERR);
      }
      return 1;
    }

    case 'C':
      can_close();
      uart_puts(REPLY_OK);
      return 1;

    case 't':
    case 'T':
    case 'r':
    case 'R':
    {
      slcan_frame_t f;
      if (!can_is_open || slcan_parse_frame(c, len, &f) != 0)
      {
        uart_puts(REPLY_ERR);
        return 1;
      }
      int r = can_send(&f);
      if (r == 1)
      {
        /* all 3 mailboxes busy: wait a little, then give up */
        if (!tx_blocked)
        {
          tx_blocked = 1;
          tx_blocked_since = HAL_GetTick();
        }
        if ((HAL_GetTick() - tx_blocked_since) < TX_WAIT_MS) return 0;
        status_flags |= FLAG_TXQ_FULL;
        tx_blocked = 0;
        uart_puts(REPLY_ERR);
        return 1;
      }
      tx_blocked = 0;
      if (r == 0) uart_puts(f.ext ? "Z\r" : "z\r");
      else        uart_puts(REPLY_ERR);
      return 1;
    }

    case 'Z':
      if (len == 2u && (c[1] == '0' || c[1] == '1'))
      {
        timestamps_on = (uint8_t)(c[1] == '1');
        uart_puts(REPLY_OK);
      }
      else uart_puts(REPLY_ERR);
      return 1;

    case 'F':
    {
      if (can_is_open) update_error_flags();
      uint8_t fl = status_flags;
      status_flags = 0;
      out[0] = 'F';
      slcan_put_hex(&out[1], fl, 2);
      out[3] = '\r';
      (void)uart_write(out, 4);
      return 1;
    }

    case 'E':
    {
      uint32_t esr = can_is_open ? hcan.Instance->ESR : 0u;
      uint32_t tec = (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
      uint32_t rec = (esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos;
      uint32_t lec = (esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos;
      uint32_t st  = (esr & CAN_ESR_BOFF) ? 3u : (esr & CAN_ESR_EPVF) ? 2u : (esr & CAN_ESR_EWGF) ? 1u : 0u;
      out[0] = 'E';
      slcan_put_hex(&out[1], tec, 2);
      slcan_put_hex(&out[3], rec, 2);
      slcan_put_hex(&out[5], lec, 1);
      slcan_put_hex(&out[6], st, 1);
      out[7] = '\r';
      (void)uart_write(out, 8);
      return 1;
    }

    case 'U':
      return handle_rs485_command(c, len);

    case 'V': uart_puts(FW_VERSION_STR); return 1;
    case 'v': uart_puts(FW_INFO_STR);    return 1;
    case 'N': uart_puts(SERIAL_STR);     return 1;

    case 'M': /* acceptance code: accept everything, ignore */
    case 'm': /* acceptance mask */
    case 'X': /* auto poll        */
    case 'Q': /* auto startup     */
      uart_puts(REPLY_OK);
      return 1;

    default:
      uart_puts(REPLY_ERR);
      return 1;
  }
}

/* ------------------------------------------------------------------------ */
/* Public                                                                   */
/* ------------------------------------------------------------------------ */
void app_get_status(app_status_t *st)
{
  uint32_t esr = can_is_open ? hcan.Instance->ESR : 0u;
  st->can_open    = can_is_open;
  st->can_mode    = can_mode;
  st->bitrate_idx = bitrate_idx;
  st->tec   = (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
  st->rec   = (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
  st->lec   = (uint8_t)((esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos);
  st->state = (esr & CAN_ESR_BOFF) ? 3u : (esr & CAN_ESR_EPVF) ? 2u : (esr & CAN_ESR_EWGF) ? 1u : 0u;
  st->can_tx   = stat_can_tx;
  st->can_rx   = stat_can_rx;
  st->can_lost = stat_can_lost;
  st->host_active = (uint8_t)(host_seen && (HAL_GetTick() - host_last_cmd) < HOST_ACTIVE_MS);
}

void app_init(void)
{
  /* The bridge needs TX DMA in normal mode and RX DMA in circular mode,
   * whatever the .ioc says. */
  if (hdma_usart1_tx.Init.Mode != DMA_NORMAL)
  {
    (void)HAL_DMA_DeInit(&hdma_usart1_tx);
    hdma_usart1_tx.Init.Mode = DMA_NORMAL;
    if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK) Error_Handler();
  }
  if (hdma_usart1_rx.Init.Mode != DMA_CIRCULAR)
  {
    (void)HAL_DMA_DeInit(&hdma_usart1_rx);
    hdma_usart1_rx.Init.Mode = DMA_CIRCULAR;
    if (HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK) Error_Handler();
  }

  can_close();
  rs485_init();
  uart_rx_start();
  oled_init();
}

void app_poll(void)
{
  char line[SLCAN_MAX_LINE];

  /* restart UART reception if it ever stopped */
  if (huart1.RxState == HAL_UART_STATE_READY) uart_rx_start();

  /* received CAN frames -> PC */
  while (rxq_tail != rxq_head)
  {
    uint16_t i = rxq_tail;
    size_t n = slcan_format_frame(&rxq[i], timestamps_on, rxq_ts[i], line);
    if (!uart_write(line, (uint16_t)n)) break; /* PC link busy, try next loop */
    rxq_tail = (uint16_t)((i + 1u) % RXQ_LEN);
  }

  /* received RS485 data -> PC: y<tttt><hex>\r */
  {
    static uint8_t  pend[RS485_CHUNK_MAX];
    static uint16_t pend_len, pend_ts;
    for (;;)
    {
      if (pend_len == 0u) pend_len = rs485_read_chunk(pend, &pend_ts);
      if (pend_len == 0u) break;
      char out[1u + 4u + 2u * RS485_CHUNK_MAX + 1u];
      size_t n = 0;
      out[n++] = 'y';
      n += slcan_put_hex(&out[n], pend_ts, 4);
      for (uint16_t i = 0; i < pend_len; i++) n += slcan_put_hex(&out[n], pend[i], 2);
      out[n++] = '\r';
      if (!uart_write(out, (uint16_t)n)) break; /* PC link busy, keep it for later */
      pend_len = 0;
    }
  }

  /* PC commands */
  if (cmd_dropped)
  {
    cmd_dropped = 0;
    uart_puts(REPLY_ERR);
  }
  while (cmd_tail != cmd_head)
  {
    if (uart_tx_free() < 32u) break; /* keep room for the reply */
    uint16_t i = cmd_tail;
    if (!handle_command(cmd_buf[i], cmd_len[i])) break; /* retry later */
    cmd_tail = (uint16_t)((i + 1u) % CMD_QUEUE_LEN);
  }

  rs485_service();
  uart_kick();
  oled_poll();
}
