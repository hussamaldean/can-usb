/*
 * slcan.c - Lawicel / SLCAN ASCII protocol helpers (hardware independent)
 */
#include "slcan.h"

static int hex_val(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

int slcan_hex(const char *s, size_t n, uint32_t *out)
{
  uint32_t v = 0;
  for (size_t i = 0; i < n; i++)
  {
    int d = hex_val(s[i]);
    if (d < 0) return -1;
    v = (v << 4) | (uint32_t)d;
  }
  *out = v;
  return 0;
}

size_t slcan_put_hex(char *out, uint32_t v, size_t n)
{
  static const char digits[] = "0123456789ABCDEF";
  for (size_t i = 0; i < n; i++)
  {
    out[n - 1 - i] = digits[v & 0xF];
    v >>= 4;
  }
  return n;
}

int slcan_parse_frame(const char *line, size_t len, slcan_frame_t *f)
{
  size_t id_len;
  uint32_t v;

  if (len < 1) return -1;

  switch (line[0])
  {
    case 't': f->ext = 0; f->rtr = 0; id_len = 3; break;
    case 'T': f->ext = 1; f->rtr = 0; id_len = 8; break;
    case 'r': f->ext = 0; f->rtr = 1; id_len = 3; break;
    case 'R': f->ext = 1; f->rtr = 1; id_len = 8; break;
    default: return -1;
  }

  if (len < 1 + id_len + 1) return -1;

  if (slcan_hex(&line[1], id_len, &v) != 0) return -1;
  if (f->ext ? (v > 0x1FFFFFFFu) : (v > 0x7FFu)) return -1;
  f->id = v;

  if (slcan_hex(&line[1 + id_len], 1, &v) != 0 || v > 8) return -1;
  f->dlc = (uint8_t)v;

  size_t pos = 2 + id_len;
  if (f->rtr)
  {
    if (len != pos) return -1;
    return 0;
  }

  if (len != pos + 2u * f->dlc) return -1;
  for (uint8_t i = 0; i < f->dlc; i++)
  {
    if (slcan_hex(&line[pos + 2u * i], 2, &v) != 0) return -1;
    f->data[i] = (uint8_t)v;
  }
  return 0;
}

size_t slcan_format_frame(const slcan_frame_t *f, int with_ts, uint16_t ts, char *out)
{
  size_t n = 0;

  if (f->rtr) out[n++] = f->ext ? 'R' : 'r';
  else        out[n++] = f->ext ? 'T' : 't';

  n += slcan_put_hex(&out[n], f->id, f->ext ? 8 : 3);
  out[n++] = (char)('0' + (f->dlc > 8 ? 8 : f->dlc));

  if (!f->rtr)
  {
    for (uint8_t i = 0; i < f->dlc && i < 8; i++)
      n += slcan_put_hex(&out[n], f->data[i], 2);
  }

  if (with_ts) n += slcan_put_hex(&out[n], ts, 4);

  out[n++] = '\r';
  return n;
}
