# CAN + RS485 Tester

Tk GUI for the STM32F103 CAN + RS485 adapter (`../CAN-USB`). It has two tabs, **CAN** and **RS485**, and both share one serial connection.

## Run

```bash
cd tools
/usr/local/bin/python3.14 -m venv .venv      # once (needs a Python with Tk)
.venv/bin/pip install -r requirements.txt     # once
.venv/bin/python can_tester.py
```

## Use

1. Pick the CH340/CP2102 port (`/dev/cu.usbserial-*` or `/dev/cu.wchusbserial*`), UART baud 115200 (must match USART1 in CubeMX; a CP2102 tops out at 921600).
2. Pick the CAN bitrate and mode:
   - **Loopback**: needs no other node. The frame still appears on the CAN_TX pin and on the bus,
     and it also shows up as RX in the log. Start here.
   - **Normal**: needs at least one other node on the bus to ACK. Without one, the frame
     repeats forever (each attempt ends in an error frame), and *Last error* shows "ACK error".
   - **Listen-only**: receive only, never drives the bus.
3. Choose a scope preset or type an ID and data, then **Send once** or **Start periodic**.
4. The waveform panel shows the exact bits to expect, including stuff bits (orange), the CRC,
   the bit time and the frame length.

## Scope tips

- Probe **PB9 (CAN_TX)** for the logic-level view (idle high, dominant = low), or **CANH-CANL**
  (math channel or a differential probe) for the bus view.
- Trigger on the falling edge of CAN_TX (the SOF bit).
- Bit time = 1 / bitrate (2.000 µs at 500 kbit/s). Measure a run of several equal bits to check it.
- Set the bitrate panel in the tool to match before comparing.

## RS485 tab

Hardware: USART2 **PA2 = TX → DI**, **PA3 = RX ← RO**, **PA0 = DE**. Tie the transceiver's DE and /RE
together on PA0, using a 3.3 V part such as the MAX3485 or SP3485. The firmware raises DE before sending and drops it
in the transmission-complete interrupt, after the last stop bit.

- **Port settings:** baud 300 to 1,000,000, parity N/E/O, 1 or 2 stop bits. Applied on connect and with **Apply**.
- **Send:** hex or ASCII (with an optional CR/LF ending), an optional Modbus CRC, once or periodically.
- **Modbus RTU builder:** functions 01–06. It fills the send box with a complete frame, including the CRC.
- **Received data:** each idle-separated burst appears as one log row with a device timestamp, hex, ASCII and,
  when the CRC is valid, a Modbus decode.
- **Error counters:** framing, parity, noise and overrun errors, plus chunks dropped because the PC link was too slow.
- **Expected waveform:** the start, data (LSB first), parity and stop bits, plus the DE window, to check on the scope.
  Probe PA2 and PA0, or A−B. Vendors disagree on which line is called "A", so if every byte arrives
  with framing errors, swap A and B.

## OLED status display (firmware)

SSD1306 128x64 on I2C1 (PB6 SCL, PB7 SDA, address 0x3C, 400 kHz), drawn with
u8g2 (`CAN-USB/Drivers/csrc`). Yellow band: title and PC indicator (filled dot
= a command arrived in the last 3 s). Blue area: CAN bitrate, mode and bus
state (PASSIVE / BUS-OFF shown inverted), TX/RX frame counts, lost frames (L),
TEC/REC and last error; RS485 settings, error total and TX/RX byte counts.

The screen refreshes 5 times a second and only changed 8-pixel rows are sent,
one row (~3 ms) per main-loop pass, so CAN/RS485 traffic is not held up. The
display is optional: without it the adapter runs as before, and one plugged in
later is picked up within 2 s. Preview: `hardware/oled_status_preview.png`.

## Protocol

Standard Lawicel/SLCAN, so it also works with `slcand` (Linux SocketCAN), python-can
(`interface="slcan"`) and SavvyCAN. Two extensions: `l` opens in loopback mode, and `E` returns
`Ettrrls` (TX error count, RX error count, last error code, error state).

RS485 commands (ignored by standard SLCAN tools):

| Command | Meaning | Reply |
|---|---|---|
| `Ub9600N1` | baud, parity N/E/O, stop bits 1/2 | CR or BEL |
| `U?` | current settings | `Ub9600N1` |
| `Uw0103000A0001A408` | send 1–64 bytes, written as hex | `u` |
| `Us` | error counters | `Us` + framing, parity, noise, overrun, dropped (4 hex digits each) |
| (from device) | received data | `y<tttt><hex>`, where tttt is the ms timestamp |
