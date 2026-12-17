"""RS485 tab of the CAN tester."""

import csv
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import serial

import rs485_bits as rb

BAUDS = ["1200", "2400", "4800", "9600", "19200", "38400", "57600", "115200",
         "230400", "460800", "921600", "1000000"]
PARITY = {"None": "N", "Even": "E", "Odd": "O"}
ENDINGS = {"None": b"", "CR": b"\r", "LF": b"\n", "CR+LF": b"\r\n"}
MAX_LOG_ROWS = 5000


def printable(data):
    return "".join(chr(b) if 32 <= b < 127 else "·" for b in data)


class Rs485Panel(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, padding=6)
        self.app = app
        self.link = app.link
        self.counters = {"tx_bytes": 0, "rx_bytes": 0, "tx_err": 0}
        self.periodic_stop = threading.Event()
        self.periodic_thread = None
        self.paused = False
        self.t0 = time.time()

        self.columnconfigure(0, weight=3)
        self.columnconfigure(1, weight=2)
        self.rowconfigure(3, weight=1)

        self._build_config()
        self._build_tx()
        self._build_status()
        self._build_wave()
        self._build_log()
        self.update_wave()

    # ------------------------------------------------------------------ UI
    def _build_config(self):
        f = ttk.LabelFrame(self, text="RS485 port (USART2: PA2 TX, PA3 RX, PA0 DE)", padding=6)
        f.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 6))
        ttk.Label(f, text="Baud").pack(side="left")
        self.baud_var = tk.StringVar(value="9600")
        cb = ttk.Combobox(f, textvariable=self.baud_var, values=BAUDS, width=9)
        cb.pack(side="left", padx=4)
        ttk.Label(f, text="Parity").pack(side="left", padx=(10, 0))
        self.parity_var = tk.StringVar(value="None")
        cp = ttk.Combobox(f, textvariable=self.parity_var, values=list(PARITY), width=6, state="readonly")
        cp.pack(side="left", padx=4)
        ttk.Label(f, text="Stop bits").pack(side="left", padx=(10, 0))
        self.stop_var = tk.StringVar(value="1")
        cs = ttk.Combobox(f, textvariable=self.stop_var, values=["1", "2"], width=3, state="readonly")
        cs.pack(side="left", padx=4)
        for w in (cb, cp, cs):
            w.bind("<<ComboboxSelected>>", lambda e: self.update_wave())
        self.baud_var.trace_add("write", lambda *a: self.update_wave())
        ttk.Button(f, text="Apply", command=self.apply_config).pack(side="left", padx=10)
        self.cfg_label = ttk.Label(f, text="Adapter: -", foreground="gray")
        self.cfg_label.pack(side="left", padx=6)

    def _build_tx(self):
        f = ttk.LabelFrame(self, text="Transmit", padding=6)
        f.grid(row=1, column=0, sticky="nsew", padx=(0, 6))

        r0 = ttk.Frame(f)
        r0.pack(fill="x")
        self.fmt_var = tk.StringVar(value="hex")
        ttk.Radiobutton(r0, text="Hex", value="hex", variable=self.fmt_var, command=self.update_wave).pack(side="left")
        ttk.Radiobutton(r0, text="ASCII", value="ascii", variable=self.fmt_var, command=self.update_wave).pack(side="left", padx=6)
        ttk.Label(r0, text="Line ending").pack(side="left", padx=(12, 0))
        self.ending_var = tk.StringVar(value="None")
        ce = ttk.Combobox(r0, textvariable=self.ending_var, values=list(ENDINGS), width=6, state="readonly")
        ce.pack(side="left", padx=4)
        ce.bind("<<ComboboxSelected>>", lambda e: self.update_wave())
        self.crc_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(r0, text="Append Modbus CRC", variable=self.crc_var, command=self.update_wave).pack(side="left", padx=10)

        r1 = ttk.Frame(f)
        r1.pack(fill="x", pady=4)
        self.data_var = tk.StringVar(value="01 03 00 00 00 0A C5 CD")
        ttk.Entry(r1, textvariable=self.data_var, width=48).pack(side="left", fill="x", expand=True)
        self.data_var.trace_add("write", lambda *a: self.update_wave())
        ttk.Button(r1, text="Send once", command=self.send_once).pack(side="left", padx=6)

        r2 = ttk.Frame(f)
        r2.pack(fill="x", pady=(2, 0))
        ttk.Label(r2, text="Period (ms)").pack(side="left")
        self.period_var = tk.StringVar(value="500")
        ttk.Entry(r2, textvariable=self.period_var, width=6).pack(side="left", padx=4)
        ttk.Label(r2, text="Count (0 = ∞)").pack(side="left", padx=(8, 0))
        self.count_var = tk.StringVar(value="0")
        ttk.Entry(r2, textvariable=self.count_var, width=6).pack(side="left", padx=4)
        self.periodic_btn = ttk.Button(r2, text="Start periodic", command=self.toggle_periodic)
        self.periodic_btn.pack(side="left", padx=6)

        mb = ttk.LabelFrame(f, text="Modbus RTU request builder", padding=4)
        mb.pack(fill="x", pady=(8, 0))
        ttk.Label(mb, text="Slave").pack(side="left")
        self.mb_slave = tk.StringVar(value="1")
        ttk.Entry(mb, textvariable=self.mb_slave, width=4).pack(side="left", padx=3)
        self.mb_func = tk.StringVar(value="03 Read Holding Registers")
        ttk.Combobox(mb, textvariable=self.mb_func, values=list(rb.MODBUS_FUNCTIONS), width=24,
                     state="readonly").pack(side="left", padx=3)
        ttk.Label(mb, text="Addr").pack(side="left")
        self.mb_addr = tk.StringVar(value="0")
        ttk.Entry(mb, textvariable=self.mb_addr, width=6).pack(side="left", padx=3)
        ttk.Label(mb, text="Qty/Value").pack(side="left")
        self.mb_val = tk.StringVar(value="10")
        ttk.Entry(mb, textvariable=self.mb_val, width=6).pack(side="left", padx=3)
        ttk.Button(mb, text="Build", command=self.build_modbus).pack(side="left", padx=4)

    def _build_status(self):
        f = ttk.LabelFrame(self, text="RS485 status", padding=6)
        f.grid(row=1, column=1, sticky="nsew")
        self.status_vars = {}
        rows = [("tx", "TX bytes / rejected"), ("rx", "RX bytes"), ("fe", "Framing errors"),
                ("pe", "Parity errors"), ("ne", "Noise errors"), ("ore", "Overruns"),
                ("drop", "Dropped chunks")]
        for i, (k, label) in enumerate(rows):
            ttk.Label(f, text=label + ":").grid(row=i, column=0, sticky="w")
            v = tk.StringVar(value="-")
            ttk.Label(f, textvariable=v, width=16).grid(row=i, column=1, sticky="w")
            self.status_vars[k] = v
        ttk.Label(f, text="Framing/parity errors usually mean a\nbaud or parity mismatch, or A/B swapped.",
                  foreground="gray").grid(row=len(rows), column=0, columnspan=2, sticky="w", pady=(6, 0))

    def _build_wave(self):
        f = ttk.LabelFrame(self, text="Expected waveform (compare with your scope)", padding=6)
        f.grid(row=2, column=0, columnspan=2, sticky="ew", pady=6)
        self.wave_info = ttk.Label(f, text="")
        self.wave_info.pack(fill="x")
        cf = ttk.Frame(f)
        cf.pack(fill="x")
        self.canvas = tk.Canvas(cf, height=135, background="white", highlightthickness=0)
        xs = ttk.Scrollbar(cf, orient="horizontal", command=self.canvas.xview)
        self.canvas.configure(xscrollcommand=xs.set)
        self.canvas.pack(fill="x")
        xs.pack(fill="x")

    def _build_log(self):
        f = ttk.LabelFrame(self, text="RS485 traffic", padding=6)
        f.grid(row=3, column=0, columnspan=2, sticky="nsew")
        f.rowconfigure(1, weight=1)
        f.columnconfigure(0, weight=1)
        bar = ttk.Frame(f)
        bar.grid(row=0, column=0, columnspan=2, sticky="ew")
        ttk.Button(bar, text="Clear", command=self.clear_log).pack(side="left")
        self.pause_btn = ttk.Button(bar, text="Pause", command=self.toggle_pause)
        self.pause_btn.pack(side="left", padx=4)
        self.autoscroll_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="Auto-scroll", variable=self.autoscroll_var).pack(side="left", padx=4)
        ttk.Button(bar, text="Save CSV…", command=self.save_csv).pack(side="left", padx=4)

        cols = ("time", "dev_ts", "dir", "len", "hex", "ascii", "note")
        heads = {"time": "Time (s)", "dev_ts": "Dev ms", "dir": "Dir", "len": "Len",
                 "hex": "Hex", "ascii": "ASCII", "note": "Note"}
        widths = {"time": 90, "dev_ts": 70, "dir": 45, "len": 45, "hex": 300, "ascii": 150, "note": 280}
        self.tree = ttk.Treeview(f, columns=cols, show="headings", height=10)
        for c in cols:
            self.tree.heading(c, text=heads[c])
            self.tree.column(c, width=widths[c], anchor="w", stretch=(c in ("hex", "note")))
        self.tree.tag_configure("tx", foreground="#1f5fbf")
        self.tree.tag_configure("rx", foreground="#1a7f37")
        self.tree.tag_configure("err", foreground="#c0392b")
        self.tree.tag_configure("info", foreground="#666666")
        ys = ttk.Scrollbar(f, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=ys.set)
        self.tree.grid(row=1, column=0, sticky="nsew")
        ys.grid(row=1, column=1, sticky="ns")

    # ------------------------------------------------------------ helpers
    def config_tuple(self):
        baud = int(self.baud_var.get())
        if not 300 <= baud <= 1_000_000:
            raise ValueError("baud must be 300..1000000")
        return baud, PARITY[self.parity_var.get()], int(self.stop_var.get())

    def build_payload(self):
        text = self.data_var.get()
        if self.fmt_var.get() == "hex":
            t = text.replace(",", " ").replace("0x", "").replace("0X", "").split()
            if len(t) == 1 and len(t[0]) > 2:
                if len(t[0]) % 2:
                    raise ValueError("odd number of hex digits")
                t = [t[0][i:i + 2] for i in range(0, len(t[0]), 2)]
            try:
                data = bytes(int(x, 16) for x in t)
            except ValueError:
                raise ValueError("data must be hex bytes, e.g. 01 03 00 00") from None
        else:
            data = text.encode("latin-1", "replace") + ENDINGS[self.ending_var.get()]
        if self.crc_var.get():
            data = rb.with_crc(data)
        if not data:
            raise ValueError("nothing to send")
        if len(data) > 1024:
            raise ValueError("max 1024 bytes per send")
        return data

    def log(self, direction, data=None, ts=None, note="", tag=None):
        if self.paused and direction in ("RX", "TX"):
            return
        t = f"{time.time() - self.t0:10.4f}"
        if data is not None:
            hx = " ".join(f"{b:02X}" for b in data)
            values = (t, "" if ts is None else str(ts), direction, len(data), hx, printable(data), note)
        else:
            values = (t, "", direction, "", "", "", note)
        self.tree.insert("", "end", values=values, tags=(tag or direction.lower(),))
        kids = self.tree.get_children()
        if len(kids) > MAX_LOG_ROWS:
            self.tree.delete(*kids[: len(kids) - MAX_LOG_ROWS])
        if self.autoscroll_var.get():
            self.tree.yview_moveto(1.0)

    # ------------------------------------------------------------ waveform
    def update_wave(self):
        c = self.canvas
        c.delete("all")
        try:
            baud, parity, stop = self.config_tuple()
            data = self.build_payload()
        except (ValueError, KeyError) as e:
            self.wave_info.configure(text=f"Invalid: {e}", foreground="#c0392b")
            return
        shown = data[:16]
        bits = rb.uart_bits(shown, parity, stop)
        bit_us = 1e6 / baud
        nbits = rb.char_bits(parity, stop)
        total_ms = len(data) * nbits * bit_us / 1000
        self.wave_info.configure(
            foreground="#333",
            text=(f"{len(data)} bytes • {nbits} bits/char (1 start, 8 data LSB first"
                  f"{', 1 parity' if parity != 'N' else ''}, {stop} stop) • bit {bit_us:.2f} µs • "
                  f"char {nbits * bit_us:.1f} µs • message {total_ms:.3f} ms (back-to-back)"
                  + (" • showing first 16 bytes" if len(data) > 16 else "")
                  + "  |  Top: PA2/TX (≈ A−B with A = non-inverting, as on MAX3485). Bottom: DE (PA0)."))

        w, x0 = 12, 50
        hi, lo = 28, 60
        de_hi, de_lo = 92, 112
        c.create_text(4, (hi + lo) / 2, text="TX", anchor="w")
        c.create_text(4, (de_hi + de_lo) / 2, text="DE", anchor="w")
        # idle before
        x = x0 - 2 * w
        c.create_line(x, hi, x0, hi, width=2)
        prev_y = hi
        prev_byte = -1
        for i, (v, label, bi) in enumerate(bits):
            x = x0 + i * w
            if bi != prev_byte:
                c.create_line(x, 12, x, lo + 8, fill="#999999", dash=(2, 2))
                c.create_text(x + 2, 8, text=f"0x{shown[bi]:02X}", anchor="w", font=("TkDefaultFont", 9))
                prev_byte = bi
            fill = {"S": "#fcbba1", "P": "#fdae6b", "T": "#c7e9c0"}.get(label, "#deebf7")
            c.create_rectangle(x, hi - 4, x + w, lo + 4, fill=fill, outline="")
            y = hi if v else lo
            if y != prev_y:
                c.create_line(x, prev_y, x, y, width=2)
            c.create_line(x, y, x + w, y, width=2)
            prev_y = y
            c.create_text(x + w / 2, lo + 14, text=label[0] if label in ("S", "P", "T") else str(v),
                          font=("TkFixedFont", 8), fill="#555555")
        end = x0 + len(bits) * w
        if prev_y != hi:
            c.create_line(end, prev_y, end, hi, width=2)
        c.create_line(end, hi, end + 2 * w, hi, width=2)
        # DE: high for the whole transmission
        c.create_line(x0 - 2 * w, de_lo, x0 - 4, de_lo, x0 - 4, de_hi, end, de_hi, end, de_lo,
                      end + 2 * w, de_lo, width=2, fill="#8e44ad")
        c.create_text(end + 4, de_hi - 8, text="DE drops after the last stop bit", anchor="w",
                      font=("TkDefaultFont", 8), fill="#8e44ad")
        c.configure(scrollregion=(0, 0, end + 260, 135))

    # ------------------------------------------------------------ actions
    def apply_config(self, quiet=False):
        if not self.link.connected:
            if not quiet:
                messagebox.showwarning("RS485", "Connect to the adapter first")
            return False
        try:
            baud, parity, stop = self.config_tuple()
        except ValueError as e:
            messagebox.showerror("RS485", str(e))
            return False
        ok = self.link.rs485_config(baud, parity, stop)
        txt = f"Ub{baud}{parity}{stop}"
        if ok:
            self.cfg_label.configure(text=f"Adapter: {baud} 8{parity}{stop} ✓", foreground="#1a7f37")
            self.log("--", note=f"RS485 configured {baud} baud, 8{parity}{stop}", tag="info")
        else:
            self.cfg_label.configure(text=f"Adapter rejected {txt}", foreground="#c0392b")
            self.log("--", note=f"RS485 config {txt} failed", tag="err")
        return ok

    def send_bytes(self, data):
        try:
            self.link.rs485_write(data)
        except serial.SerialException as e:
            self.app.events.put(("disconnected", str(e)))
            return False
        self.app.events.put(("rs485_tx", data))
        return True

    def send_once(self):
        if not self.link.connected:
            messagebox.showwarning("RS485", "Connect to the adapter first")
            return
        try:
            data = self.build_payload()
        except ValueError as e:
            messagebox.showerror("RS485", str(e))
            return
        self.send_bytes(data)

    def toggle_periodic(self):
        if self.periodic_thread and self.periodic_thread.is_alive():
            self.stop_periodic()
            return
        if not self.link.connected:
            messagebox.showwarning("RS485", "Connect to the adapter first")
            return
        try:
            data = self.build_payload()
            period = max(1, int(self.period_var.get())) / 1000
            count = int(self.count_var.get())
        except ValueError as e:
            messagebox.showerror("RS485", str(e))
            return
        self.periodic_stop.clear()
        self.periodic_thread = threading.Thread(target=self._periodic, args=(data, period, count), daemon=True)
        self.periodic_thread.start()
        self.periodic_btn.configure(text="Stop periodic")

    def stop_periodic(self):
        self.periodic_stop.set()
        self.periodic_btn.configure(text="Start periodic")

    def _periodic(self, data, period, count):
        n = 0
        nxt = time.perf_counter()
        while not self.periodic_stop.is_set() and (count == 0 or n < count):
            if not self.send_bytes(data):
                break
            n += 1
            nxt += period
            d = nxt - time.perf_counter()
            if d > 0:
                self.periodic_stop.wait(d)
            else:
                nxt = time.perf_counter()
        self.app.events.put(("rs485_periodic_done", n))

    def build_modbus(self):
        try:
            frame = rb.modbus_request(int(self.mb_slave.get(), 0), rb.MODBUS_FUNCTIONS[self.mb_func.get()],
                                      int(self.mb_addr.get(), 0), int(self.mb_val.get(), 0))
        except (ValueError, KeyError) as e:
            messagebox.showerror("RS485", f"Modbus request: {e}")
            return
        self.fmt_var.set("hex")
        self.crc_var.set(False)
        self.data_var.set(" ".join(f"{b:02X}" for b in frame))

    def clear_log(self):
        self.tree.delete(*self.tree.get_children())
        self.t0 = time.time()

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.configure(text="Resume" if self.paused else "Pause")

    def save_csv(self):
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if not path:
            return
        with open(path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(self.tree["columns"])
            for iid in self.tree.get_children():
                w.writerow(self.tree.item(iid, "values"))

    # ------------------------------------------------------------ events
    def on_rx(self, ts, data):
        self.counters["rx_bytes"] += len(data)
        self.log("RX", data, ts, rb.describe_modbus(data))

    def on_tx(self, data):
        self.counters["tx_bytes"] += len(data)
        self.log("TX", data, note=rb.describe_modbus(data))

    def on_reply(self, cmd, reply):
        if cmd.startswith("Uw"):
            if reply != "u":
                self.counters["tx_err"] += 1
                self.log("TX", note=f"Adapter rejected RS485 data ({reply})", tag="err")
        elif cmd == "Us" and reply.startswith("Us") and len(reply) == 22:
            vals = [int(reply[2 + 4 * i: 6 + 4 * i], 16) for i in range(5)]
            for k, v in zip(("fe", "pe", "ne", "ore", "drop"), vals):
                self.status_vars[k].set(str(v))
        elif cmd.startswith("Ub") and reply != "OK":
            pass  # reported by apply_config

    def refresh_counters(self):
        self.status_vars["tx"].set(f"{self.counters['tx_bytes']} / {self.counters['tx_err']}")
        self.status_vars["rx"].set(str(self.counters["rx_bytes"]))
