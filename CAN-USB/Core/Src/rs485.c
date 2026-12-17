/*
 * rs485.c - half-duplex RS485 port on USART2 (PA2 TX, PA3 RX, PA0 DE)
 *
 * DE (PA0) is driven high before a transmission starts and released in the
 * UART transmission-complete callback, i.e. after the last stop bit has left
 * the shift register. Tie the transceiver's DE and /RE together on PA0.
 *
 * Reception uses circular DMA with idle-line detection, so every pause on the
 * line (for example the 3.5-character gap between Modbus RTU frames) ends a
 * chunk. Chunks are passed to the PC with a millisecond timestamp.
 */
#include "rs485.h"
#include "main.h"
#include "usart.h"
#include <string.h>

extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;

#define RS485_UART (&huart2)

/* --- receive -------------------------------------------------------------- */
#define RX_DMA_SIZE 256u
static uint8_t  rx_dma[RX_DMA_SIZE];
static uint16_t rx_last;

#define CHUNK_QUEUE_LEN 32u
typedef struct
{
  uint8_t  len;
  uint16_t ts;
  uint8_t  data[RS485_CHUNK_MAX];
} chunk_t;
static chunk_t           chunks[CHUNK_QUEUE_LEN];
static volatile uint16_t chunk_head, chunk_tail;
static uint8_t           open_chunk; /* 1 while chunks[chunk_head] is being filled */

/* --- transmit ------------------------------------------------------------- */
#define TX_SIZE 1024u
static uint8_t           tx_buf[TX_SIZE];
static volatile uint16_t tx_head;      /* written by main loop        */
static volatile uint16_t tx_tail;      /* advanced in TX complete ISR */
static volatile uint16_t tx_chunk;
static volatile uint8_t  tx_busy;

static rs485_config_t cfg;
static volatile rs485_stats_t stats;

static inline void de_on(void)  { HAL_GPIO_WritePin(DE_GPIO_Port, DE_Pin, GPIO_PIN_SET); }
static inline void de_off(void) { HAL_GPIO_WritePin(DE_GPIO_Port, DE_Pin, GPIO_PIN_RESET); }

/* ------------------------------------------------------------------------ */
static void chunk_close(void)
{
  if (!open_chunk) return;
  chunks[chunk_head].ts = (uint16_t)(HAL_GetTick() % 60000u);
  __DMB();
  chunk_head = (uint16_t)((chunk_head + 1u) % CHUNK_QUEUE_LEN);
  open_chunk = 0;
}

static void chunk_put(uint8_t b)
{
  stats.rx_bytes++;
  if (!open_chunk)
  {
    uint16_t next = (uint16_t)((chunk_head + 1u) % CHUNK_QUEUE_LEN);
    if (next == chunk_tail)
    {
      stats.dropped++;
      return;
    }
    chunks[chunk_head].len = 0;
    open_chunk = 1;
  }
  chunk_t *c = &chunks[chunk_head];
  c->data[c->len++] = b;
  if (c->len >= RS485_CHUNK_MAX) chunk_close();
}

static void rx_start(void)
{
  rx_last = 0;
  open_chunk = 0;
  if (HAL_UARTEx_ReceiveToIdle_DMA(RS485_UART, rx_dma, RX_DMA_SIZE) == HAL_OK)
  {
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
  }
}

void rs485_on_rx_event(uint16_t pos)
{
  if (pos != rx_last)
  {
    if (pos > rx_last)
    {
      for (uint16_t i = rx_last; i < pos; i++) chunk_put(rx_dma[i]);
    }
    else
    {
      for (uint16_t i = rx_last; i < RX_DMA_SIZE; i++) chunk_put(rx_dma[i]);
      for (uint16_t i = 0; i < pos; i++) chunk_put(rx_dma[i]);
    }
    rx_last = pos;
  }
  if (rx_last >= RX_DMA_SIZE) rx_last = 0;

  /* An idle line ends the chunk. A buffer-full event (pos == size) does
   * not, so a long burst keeps filling the same chunk. */
  if (RS485_UART->RxEventType == HAL_UART_RXEVENT_IDLE) chunk_close();
}

void rs485_on_error(void)
{
  uint32_t e = RS485_UART->ErrorCode;
  if (e & HAL_UART_ERROR_FE)  stats.framing++;
  if (e & HAL_UART_ERROR_PE)  stats.parity++;
  if (e & HAL_UART_ERROR_NE)  stats.noise++;
  if (e & HAL_UART_ERROR_ORE) stats.overrun++;

  if (RS485_UART->RxState == HAL_UART_STATE_READY)
  {
    chunk_close();
    rx_start();
  }
  if (RS485_UART->gState == HAL_UART_STATE_READY && tx_busy)
  {
    /* transmission was aborted by the error handling */
    tx_busy = 0;
    de_off();
  }
}

/* ------------------------------------------------------------------------ */
/* Start DMA on the next contiguous block. Caller ensures data is pending. */
static void tx_start_block(void)
{
  uint16_t head = tx_head;
  uint16_t tail = tx_tail;
  uint16_t n = (head > tail) ? (uint16_t)(head - tail) : (uint16_t)(TX_SIZE - tail);
  tx_chunk = n;
  if (HAL_UART_Transmit_DMA(RS485_UART, &tx_buf[tail], n) != HAL_OK)
  {
    tx_busy = 0;
    de_off();
  }
}

void rs485_on_tx_cplt(void)
{
  stats.tx_bytes += tx_chunk;
  tx_tail = (uint16_t)((tx_tail + tx_chunk) % TX_SIZE);
  if (tx_tail != tx_head)
  {
    /* more data (ring wrapped or queued meanwhile): keep DE asserted */
    tx_start_block();
  }
  else
  {
    de_off();
    tx_busy = 0;
  }
}

int rs485_write(const uint8_t *data, uint16_t len)
{
  uint16_t used = (uint16_t)((tx_head + TX_SIZE - tx_tail) % TX_SIZE);
  if (len > (uint16_t)(TX_SIZE - 1u - used)) return 1;

  uint16_t h = tx_head;
  for (uint16_t i = 0; i < len; i++)
  {
    tx_buf[h] = data[i];
    h = (uint16_t)((h + 1u) % TX_SIZE);
  }
  __DMB();
  tx_head = h;
  return 0;
}

uint16_t rs485_read_chunk(uint8_t *buf, uint16_t *ts)
{
  if (chunk_tail == chunk_head) return 0;
  chunk_t *c = &chunks[chunk_tail];
  uint16_t n = c->len;
  memcpy(buf, c->data, n);
  *ts = c->ts;
  __DMB();
  chunk_tail = (uint16_t)((chunk_tail + 1u) % CHUNK_QUEUE_LEN);
  return n;
}

void rs485_service(void)
{
  if (RS485_UART->RxState == HAL_UART_STATE_READY) rx_start();

  if (!tx_busy && tx_head != tx_tail)
  {
    tx_busy = 1;
    de_on();
    tx_start_block();
  }
}

/* ------------------------------------------------------------------------ */
int rs485_configure(const rs485_config_t *c)
{
  if (c->baud < 300u || c->baud > 1000000u) return -1;
  if (c->parity != 'N' && c->parity != 'E' && c->parity != 'O') return -1;
  if (c->stop != 1u && c->stop != 2u) return -1;

  (void)HAL_UART_Abort(RS485_UART);
  de_off();
  tx_busy = 0;
  tx_tail = tx_head;
  chunk_close();

  UART_InitTypeDef *in = &RS485_UART->Init;
  in->BaudRate   = c->baud;
  /* with parity, the STM32 word length includes the parity bit */
  in->WordLength = (c->parity == 'N') ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B;
  in->Parity     = (c->parity == 'N') ? UART_PARITY_NONE
                 : (c->parity == 'E') ? UART_PARITY_EVEN : UART_PARITY_ODD;
  in->StopBits   = (c->stop == 2u) ? UART_STOPBITS_2 : UART_STOPBITS_1;
  in->Mode       = UART_MODE_TX_RX;
  in->HwFlowCtl  = UART_HWCONTROL_NONE;
  in->OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(RS485_UART) != HAL_OK) return -1;

  cfg = *c;
  rx_start();
  return 0;
}

void rs485_get_config(rs485_config_t *c) { *c = cfg; }

void rs485_get_stats(rs485_stats_t *st)
{
  __disable_irq();
  st->framing = stats.framing;
  st->parity  = stats.parity;
  st->noise   = stats.noise;
  st->overrun = stats.overrun;
  st->dropped = stats.dropped;
  st->tx_bytes = stats.tx_bytes;
  st->rx_bytes = stats.rx_bytes;
  __enable_irq();
}

void rs485_init(void)
{
  /* TX DMA must be normal mode, RX DMA circular, whatever the .ioc says */
  if (hdma_usart2_tx.Init.Mode != DMA_NORMAL)
  {
    (void)HAL_DMA_DeInit(&hdma_usart2_tx);
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) Error_Handler();
  }
  if (hdma_usart2_rx.Init.Mode != DMA_CIRCULAR)
  {
    (void)HAL_DMA_DeInit(&hdma_usart2_rx);
    hdma_usart2_rx.Init.Mode = DMA_CIRCULAR;
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) Error_Handler();
  }

  de_off();

  /* start with what CubeMX configured */
  cfg.baud   = RS485_UART->Init.BaudRate;
  cfg.parity = (RS485_UART->Init.Parity == UART_PARITY_EVEN) ? 'E'
             : (RS485_UART->Init.Parity == UART_PARITY_ODD)  ? 'O' : 'N';
  cfg.stop   = (RS485_UART->Init.StopBits == UART_STOPBITS_2) ? 2u : 1u;
  rx_start();
}
