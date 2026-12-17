# CAN-USB: DIY CAN + RS485 to USB adapter

A USB adapter for CAN 2.0A/B and RS485 built from off-the-shelf modules around an
STM32F103C8 (Blue Pill). It speaks **SLCAN** over a USB-serial bridge, so it works with
`slcand` / SocketCAN and python-can, and adds a few `U` commands for RS485. A 128x64
SSD1306 OLED shows live status.

![OLED status screen](hardware/oled_status_preview.png)

## Repository layout

| Folder | Contents |
|---|---|
| [`CAN-USB/`](CAN-USB) | STM32CubeIDE / STM32CubeMX firmware project (`CAN-USB.ioc`) |
| [`tools/`](tools) | Python Tk tester with CAN and RS485 tabs ([README](tools/README.md)) |
| [`hardware/kicad/`](hardware/kicad) | KiCad 10 schematic (modules, no PCB) |
| [`hardware/CAN-USB_schematic.pdf`](hardware/CAN-USB_schematic.pdf) | Schematic exported from KiCad |

## Hardware (modules)

| Module | Connects to |
|---|---|
| STM32F103C8 Blue Pill | MCU |
| CP2102 USB-UART | USART1: PA9 (TX) → RXD, PA10 (RX) ← TXD; its 5V powers the board |
| SN65HVD230 CAN module | PB9 → CTX, PB8 ← CRX (bxCAN, remap 2) |
| MAX485 RS485 module (5 V) | PA2 → DI, PA0 → DE + /RE, RO → level shifter → PA3 |
| BSS138 level shifter | RO (5 V) → PA3 (3.3 V); PA3 is not 5 V tolerant |
| SSD1306 128x64 I2C OLED | I2C1: PB6 (SCL), PB7 (SDA), address 0x3C |

Module pin order varies between sellers: wire by the names printed on each board.

## Firmware

- Open `CAN-USB/` in STM32CubeIDE (File → Import → Existing Projects) and build.
- USART1 (PC link) runs at **115200** by default. A CP2102 handles up to 921600; change it
  in CubeMX and pick the same rate in the tester.
- Flash over the UART bootloader (BOOT0 = 1, then back to 0 and reset) or over SWD.
- The u8g2 library is in `CAN-USB/Drivers/csrc` (BSD-2-Clause, © olikraus).

### Protocol summary

Standard SLCAN commands (`S`, `O`, `L`, `C`, `t`, `T`, `r`, `R`, `F`, `E`, `Z`, `V`, `v`, `N`) plus:

| Command | Meaning |
|---|---|
| `Ub9600N1` | Set RS485 baud, parity (N/E/O) and stop bits (1/2) |
| `U?` | Read RS485 settings |
| `Uw<hex>` | Send up to 64 bytes on RS485 |
| `Us` | RS485 error counters |
| `y<timestamp><hex>` | RS485 data received (adapter → PC) |

Full details are in [tools/README.md](tools/README.md).

## Tester

```bash
cd tools
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python can_tester.py
```

Needs a Python build with Tk.

## Licenses

- STM32 HAL and CMSIS: see `CAN-USB/Drivers/*/LICENSE.txt` (BSD-3-Clause / Apache-2.0).
- u8g2: BSD-2-Clause (see the header of `CAN-USB/Drivers/csrc/u8g2.h`).
