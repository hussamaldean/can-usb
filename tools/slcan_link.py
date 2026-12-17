"""Serial link to the STM32F103 SLCAN firmware (Lawicel protocol)."""

import collections
import threading
import time
from dataclasses import dataclass, field

import serial

BITRATES = {
    10_000: "S0", 20_000: "S1", 50_000: "S2", 100_000: "S3", 125_000: "S4",
    250_000: "S5", 500_000: "S6", 800_000: "S7", 1_000_000: "S8",
}
MODES = {"Normal": "O", "Listen-only": "L", "Loopback": "l"}

LEC_TEXT = {
    0: "No error", 1: "Stuff error", 2: "Form error", 3: "ACK error (no node ACKed)",
    4: "Bit recessive error", 5: "Bit dominant error", 6: "CRC error", 7: "Set by software",
}
STATE_TEXT = {0: "Error active", 1: "Error warning", 2: "Error passive", 3: "Bus-off"}


@dataclass
class CanFrame:
    can_id: int
    ext: bool = False
    rtr: bool = False
    dlc: int = 0
    data: bytes = b""
    dev_ts: int | None = None      # device timestamp in ms (0..59999)
    host_ts: float = field(default_factory=time.time)

    def to_slcan(self):
        if self.ext:
            s = ("R" if self.rtr else "T") + f"{self.can_id:08X}"
        else:
            s = ("r" if self.rtr else "t") + f"{self.can_id:03X}"
        s += f"{self.dlc:d}"
        if not self.rtr:
            s += self.data[: self.dlc].hex().upper()
        return s


def parse_frame(line):
    """Parse 't/T/r/R...' (with or without a 4-digit timestamp). None if bad."""
    try:
        kind = line[0]
        ext = kind in "TR"
        rtr = kind in "rR"
        id_len = 8 if ext else 3
        can_id = int(line[1 : 1 + id_len], 16)
        dlc = int(line[1 + id_len], 16)
        if dlc > 8:
            return None
        pos = 2 + id_len
        n_data = 0 if rtr else dlc * 2
        data = bytes.fromhex(line[pos : pos + n_data]) if n_data else b""
        rest = line[pos + n_data :]
        ts = None
        if len(rest) == 4:
            ts = int(rest, 16)
        elif rest:
            return None
        return CanFrame(can_id, ext, rtr, dlc, data, ts)
    except (ValueError, IndexError):
        return None


class _Pending:
    def __init__(self, cmd):
        self.cmd = cmd
        self.done = threading.Event()
        self.reply = None


class SlcanLink:
    """Talks to the firmware. Events are delivered through on_event(kind, payload):

    ("rx", CanFrame)            frame received from the bus
    ("rs485", (ts, bytes))      data received on RS485 (ts = device ms)
    ("reply", (cmd, reply))     reply to a command: "OK", "ERR", "z", "Z", "F..", "E..", ...
    ("unsolicited", reply)      reply with no matching command
    ("disconnected", reason)    serial port failed
    """

    def __init__(self, on_event):
        self.on_event = on_event
        self.ser = None
        self._thread = None
        self._stop = threading.Event()
        self._pending = collections.deque()
        self._lock = threading.Lock()

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def connect(self, port, baud=2_000_000):
        self.disconnect()
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.ser.reset_input_buffer()
        self._stop.clear()
        self._pending.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.ser.write(b"\r\r\r")  # flush any partial command on the device

    def disconnect(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1)
            self._thread = None
        if self.ser:
            try:
                self.ser.close()
            except serial.SerialException:
                pass
            self.ser = None
        for p in list(self._pending):
            p.done.set()
        self._pending.clear()

    # --- commands -----------------------------------------------------
    def send(self, cmd):
        """Send a command without waiting. Returns the pending handle."""
        if not self.connected:
            raise serial.SerialException("not connected")
        p = _Pending(cmd)
        with self._lock:
            self._pending.append(p)
            self.ser.write(cmd.encode("ascii") + b"\r")
        return p

    def request(self, cmd, timeout=0.5):
        """Send a command and wait for its reply. Returns the reply or None on timeout."""
        p = self.send(cmd)
        if not p.done.wait(timeout):
            with self._lock:
                try:
                    self._pending.remove(p)
                except ValueError:
                    pass
            return None
        return p.reply

    def send_frame(self, frame):
        return self.send(frame.to_slcan())

    def open_channel(self, bitrate, mode="Normal"):
        """Close, set the bitrate, enable timestamps and open. Returns (ok, message)."""
        self.request("C")
        for cmd in (BITRATES[bitrate], "Z1", MODES[mode]):
            r = self.request(cmd)
            if r != "OK":
                hint = ""
                if cmd in ("O", "L"):
                    hint = (" - bxCAN could not sync: check the transceiver power/wiring "
                            "(CAN_RX must idle high), or use Loopback mode")
                return False, f"'{cmd}' failed ({r or 'no reply'}){hint}"
        return True, "open"

    def close_channel(self):
        return self.request("C") == "OK"

    # --- RS485 ---------------------------------------------------------
    def rs485_config(self, baud, parity="N", stop=1, timeout=0.5):
        """Configure the RS485 port. parity: N/E/O, stop: 1/2. Returns True on OK."""
        return self.request(f"Ub{int(baud)}{parity}{int(stop)}", timeout) == "OK"

    def rs485_write(self, data):
        """Send bytes on RS485 (split into 64-byte commands). Returns the pending handles."""
        data = bytes(data)
        return [self.send("Uw" + data[i:i + 64].hex().upper()) for i in range(0, len(data), 64)]

    # --- reader thread -------------------------------------------------
    def _reply(self, text):
        with self._lock:
            p = self._pending.popleft() if self._pending else None
        if p is None:
            self.on_event("unsolicited", text)
            return
        p.reply = text
        p.done.set()
        self.on_event("reply", (p.cmd, text))

    def _reader(self):
        buf = bytearray()
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(4096)
            except (serial.SerialException, OSError, TypeError) as e:
                if not self._stop.is_set():
                    self.on_event("disconnected", str(e))
                return
            if not chunk:
                continue
            for b in chunk:
                if b == 0x07:           # BEL = error reply
                    buf.clear()
                    self._reply("ERR")
                elif b == 0x0D:         # CR = end of line
                    line = buf.decode("ascii", "replace")
                    buf.clear()
                    if line[:1] == "y":
                        try:
                            ts = int(line[1:5], 16)
                            payload = bytes.fromhex(line[5:])
                            self.on_event("rs485", (ts, payload))
                        except ValueError:
                            self.on_event("unsolicited", line)
                    elif line and line[0] in "tTrR":
                        f = parse_frame(line)
                        if f:
                            self.on_event("rx", f)
                        else:
                            self.on_event("unsolicited", line)
                    else:
                        self._reply(line if line else "OK")
                elif b != 0x0A:
                    buf.append(b)
