/*
 * slcan.h - Lawicel / SLCAN ASCII protocol helpers (hardware independent)
 *
 * Frame commands (host -> device and device -> host):
 *   tiiildd..        standard data frame   (iii = 11-bit id, l = dlc, dd = data)
 *   Tiiiiiiiildd..   extended data frame   (iiiiiiii = 29-bit id)
 *   riiil            standard remote frame
 *   Riiiiiiiil       extended remote frame
 * Device -> host frames may carry a 4-hex-digit millisecond timestamp (Z1).
 */
#ifndef SLCAN_H
#define SLCAN_H

#include <stdint.h>
#include <stddef.h>

#define SLCAN_MAX_LINE 32 /* longest line: T + 8 id + 1 dlc + 16 data + 4 ts + CR = 31 */

typedef struct
{
  uint32_t id;
  uint8_t ext;  /* 1 = 29-bit identifier */
  uint8_t rtr;  /* 1 = remote frame      */
  uint8_t dlc;  /* 0..8                  */
  uint8_t data[8];
} slcan_frame_t;

/* Parse a frame command (t/T/r/R) without the trailing CR.
 * Returns 0 on success, -1 if the line is malformed. */
int slcan_parse_frame(const char *line, size_t len, slcan_frame_t *f);

/* Format a frame into out (at least SLCAN_MAX_LINE bytes), CR included.
 * Returns the number of bytes written. */
size_t slcan_format_frame(const slcan_frame_t *f, int with_ts, uint16_t ts, char *out);

/* Parse n hex digits. Returns 0 on success, -1 on a non-hex character. */
int slcan_hex(const char *s, size_t n, uint32_t *out);

/* Append v as n upper-case hex digits. Returns n. */
size_t slcan_put_hex(char *out, uint32_t v, size_t n);

#endif /* SLCAN_H */
