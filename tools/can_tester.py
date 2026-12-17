"""CAN + RS485 tester for the STM32F103 SLCAN adapter.

Run:  .venv/bin/python can_tester.py
"""

import csv
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import serial
import serial.tools.list_ports

import can_bits
from rs485_panel import Rs485Panel
from slcan_link import BITRATES, LEC_TEXT, MODES, STATE_TEXT, CanFrame, SlcanLink

MAX_LOG_ROWS = 5000

FIELD_COLORS = {
    "SOF": "#f6d55c", "ID": "#9ecae1", "SRR": "#c6dbef", "IDE": "#c6dbef",
    "RTR": "#fdae6b", "r0": "#d9d9d9", "r1": "#d9d9d9", "DLC": "#a1d99b",
    "DATA": "#e5f5e0", "CRC": "#dadaeb", "CRC DEL": "#f0f0f0", "ACK": "#fcbba1",
    "ACK DEL": "#f0f0f0", "EOF": "#f7f7f7", "IFS": "#ffffff",
}


def parse_hex_bytes(text):
    text = text.replace(",", " ").replace("0x", "").replace("0X", "").strip()
    if not text:
        return b""
    parts = text.split()
    if len(parts) == 1 and len(parts[0]) > 2:   # "112233" style
        s = parts[0]
        if len(s) % 2:
            raise ValueError("odd number of hex digits")
        parts = [s[i:i + 2] for i in range(0, len(s), 2)]
    data = bytes(int(p, 16) for p in parts)
    if len(data) > 8:
        raise ValueError("max 8 data bytes")
    return data


class App(ttk.Frame):
    def __init__(self, root):
        super().__init__(root, padding=6)
        self.root = root
        self.events = queue.Queue()
        self.link = SlcanLink(lambda kind, payload: self.events.put((kind, payload)))
        self.channel_open = False
        self.periodic_stop = threading.Event()
        self.periodic_thread = None
        self.paused = False
        self.counters = {"tx_ok": 0, "tx_err": 0, "rx": 0}
        self.rx_times = []
        self.t0 = time.time()

        root.title("CAN + RS485 Tester - STM32F103")
        root.minsize(1000, 760)
        self.grid(sticky="nsew")
        root.columnconfigure(0, weight=1)
        root.rowconfigure(0, weight=1)

        self._build_connection()
        self.notebook = ttk.Notebook(self)
        self.notebook.grid(row=1, column=0, sticky="nsew")
        self.can_tab = ttk.Frame(self.notebook, padding=6)
        self.notebook.add(self.can_tab, text="CAN")
        self._build_tx()
        self._build_status()
        self._build_bitview()
        self._build_log()
        self.can_tab.columnconfigure(0, weight=3)
        self.can_tab.columnconfigure(1, weight=2)
        self.can_tab.rowconfigure(2, weight=1)

        self.rs485 = Rs485Panel(self.notebook, self)
        self.notebook.add(self.rs485, text="RS485")

        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)

        self.refresh_ports()
        self.update_bitview()
        self.after(30, self.process_events)
        self.after(500, self.poll_status)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------------------------------------------------ UI
    def _build_connection(self):
        f = ttk.LabelFrame(self, text="Connection", padding=6)
        f.grid(row=0, column=0, sticky="ew", pady=(0, 6))

        ttk.Label(f, text="Port").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(f, textvariable=self.port_var, width=28)
        self.port_cb.grid(row=0, column=1, padx=4)
        ttk.Button(f, text="↻", width=3, command=self.refresh_ports).grid(row=0, column=2)

        ttk.Label(f, text="UART baud").grid(row=0, column=3, padx=(12, 0))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(f, textvariable=self.baud_var, width=9,
                     values=["115200", "460800", "921600", "1000000", "2000000"]).grid(row=0, column=4, padx=4)

        ttk.Label(f, text="CAN bitrate").grid(row=0, column=5, padx=(12, 0))
        self.bitrate_var = tk.StringVar(value="500000")
        cb = ttk.Combobox(f, textvariable=self.bitrate_var, width=8, state="readonly",
                          values=[str(b) for b in BITRATES])
        cb.grid(row=0, column=6, padx=4)
        cb.bind("<<ComboboxSelected>>", lambda e: self.update_bitview())

        ttk.Label(f, text="Mode").grid(row=0, column=7, padx=(12, 0))
        self.mode_var = tk.StringVar(value="Loopback")
        ttk.Combobox(f, textvariable=self.mode_var, width=11, state="readonly",
                     values=list(MODES)).grid(row=0, column=8, padx=4)

        self.connect_btn = ttk.Button(f, text="Connect + Open", command=self.toggle_connection)
        self.connect_btn.grid(row=0, column=9, padx=(12, 0))

        self.conn_label = ttk.Label(f, text="Disconnected", foreground="gray")
        self.conn_label.grid(row=1, column=0, columnspan=10, sticky="w", pady=(4, 0))

    def _build_tx(self):
        f = ttk.LabelFrame(self.can_tab, text="Transmit", padding=6)
        f.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        ttk.Label(f, text="ID (hex)").grid(row=0, column=0, sticky="w")
        self.id_var = tk.StringVar(value="123")
        ttk.Entry(f, textvariable=self.id_var, width=10).grid(row=0, column=1, sticky="w")
        self.ext_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="Extended (29-bit)", variable=self.ext_var,
                        command=self.update_bitview).grid(row=0, column=2, sticky="w", padx=6)
        self.rtr_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="RTR", variable=self.rtr_var,
                        command=self.update_bitview).grid(row=0, column=3, sticky="w")

        ttk.Label(f, text="Data (hex)").grid(row=1, column=0, sticky="w", pady=4)
        self.data_var = tk.StringVar(value="11 22 33 44 55 66 77 88")
        ttk.Entry(f, textvariable=self.data_var, width=30).grid(row=1, column=1, columnspan=2, sticky="ew", pady=4)
        ttk.Label(f, text="DLC").grid(row=1, column=3, sticky="e")
        self.dlc_var = tk.StringVar(value="auto")
        ttk.Combobox(f, textvariable=self.dlc_var, width=5, state="readonly",
                     values=["auto"] + [str(i) for i in range(9)]).grid(row=1, column=4, sticky="w", padx=4)

        for v in (self.id_var, self.data_var, self.dlc_var):
            v.trace_add("write", lambda *a: self.update_bitview())

        ttk.Button(f, text="Send once", command=self.send_once).grid(row=2, column=0, sticky="w", pady=4)

        pf = ttk.Frame(f)
        pf.grid(row=3, column=0, columnspan=5, sticky="w", pady=(4, 0))
        ttk.Label(pf, text="Period (ms)").pack(side="left")
        self.period_var = tk.StringVar(value="100")
        ttk.Entry(pf, textvariable=self.period_var, width=6).pack(side="left", padx=4)
        ttk.Label(pf, text="Count (0 = ∞)").pack(side="left", padx=(8, 0))
        self.count_var = tk.StringVar(value="0")
        ttk.Entry(pf, textvariable=self.count_var, width=6).pack(side="left", padx=4)
        self.incr_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(pf, text="Increment byte 0", variable=self.incr_var).pack(side="left", padx=8)
        self.periodic_btn = ttk.Button(pf, text="Start periodic", command=self.toggle_periodic)
        self.periodic_btn.pack(side="left", padx=4)

        pr = ttk.Frame(f)
        pr.grid(row=4, column=0, columnspan=5, sticky="w", pady=(8, 0))
        ttk.Label(pr, text="Scope presets:").pack(side="left")
        presets = [
            ("0x555 / 55…", "555", False, "55 55 55 55 55 55 55 55"),
            ("0x2AA / AA…", "2AA", False, "AA AA AA AA AA AA AA AA"),
            ("0x000 / 00 (stuffing)", "000", False, "00 00 00 00 00 00 00 00"),
            ("0x7FF / FF (stuffing)", "7FF", False, "FF FF FF FF FF FF FF FF"),
            ("Ext 0x18DAF110", "18DAF110", True, "02 10 03"),
        ]
        for text, cid, ext, data in presets:
            ttk.Button(pr, text=text,
                       command=lambda c=cid, e=ext, d=data: self.apply_preset(c, e, d)).pack(side="left", padx=2)

        rf = ttk.Frame(f)
        rf.grid(row=5, column=0, columnspan=5, sticky="ew", pady=(8, 0))
        ttk.Label(rf, text="Raw command").pack(side="left")
        self.raw_var = tk.StringVar()
        e = ttk.Entry(rf, textvariable=self.raw_var, width=24)
        e.pack(side="left", padx=4)
        e.bind("<Return>", lambda ev: self.send_raw())
        ttk.Button(rf, text="Send", command=self.send_raw).pack(side="left")
        ttk.Label(rf, text="(e.g. V, F, E, t1232AABB)", foreground="gray").pack(side="left", padx=6)

    def _build_status(self):
        f = ttk.LabelFrame(self.can_tab, text="Bus status", padding=6)
        f.grid(row=0, column=1, sticky="nsew")
        self.status_vars = {}
        rows = [("state", "State"), ("tec", "TX error counter"), ("rec", "RX error counter"),
                ("lec", "Last error"), ("tx", "TX ok / failed"), ("rx", "RX frames"),
                ("rate", "RX rate"), ("fw", "Firmware")]
        for i, (key, label) in enumerate(rows):
            ttk.Label(f, text=label + ":").grid(row=i, column=0, sticky="w")
            v = tk.StringVar(value="-")
            ttk.Label(f, textvariable=v, width=34).grid(row=i, column=1, sticky="w")
            self.status_vars[key] = v
        ttk.Button(f, text="Reset counters", command=self.reset_counters).grid(row=len(rows), column=0, pady=(6, 0), sticky="w")

    def _build_bitview(self):
        f = ttk.LabelFrame(self.can_tab, text="Expected waveform of the TX frame (compare with your scope)", padding=6)
        f.grid(row=1, column=0, columnspan=2, sticky="ew", pady=6)

        top = ttk.Frame(f)
        top.pack(fill="x")
        self.view_var = tk.StringVar(value="tx")
        ttk.Radiobutton(top, text="MCU CAN_TX pin (idle high, dominant = low)", value="tx",
                        variable=self.view_var, command=self.update_bitview).pack(side="left")
        ttk.Radiobutton(top, text="CANH − CANL differential (dominant = high)", value="diff",
                        variable=self.view_var, command=self.update_bitview).pack(side="left", padx=10)
        self.bit_info = ttk.Label(f, text="", foreground="#333")
        self.bit_info.pack(fill="x", pady=(4, 2))

        cf = ttk.Frame(f)
        cf.pack(fill="x")
        self.canvas = tk.Canvas(cf, height=120, background="white", highlightthickness=0)
        xs = ttk.Scrollbar(cf, orient="horizontal", command=self.canvas.xview)
        self.canvas.configure(xscrollcommand=xs.set)
        self.canvas.pack(fill="x")
        xs.pack(fill="x")

    def _build_log(self):
        f = ttk.LabelFrame(self.can_tab, text="CAN traffic", padding=6)
        f.grid(row=2, column=0, columnspan=2, sticky="nsew")
        f.rowconfigure(1, weight=1)
        f.columnconfigure(0, weight=1)

        bar = ttk.Frame(f)
        bar.grid(row=0, column=0, columnspan=2, sticky="ew")
        ttk.Button(bar, text="Clear", command=self.clear_log).pack(side="left")
        self.pause_btn = ttk.Button(bar, text="Pause", command=self.toggle_pause)
        self.pause_btn.pack(side="left", padx=4)
        self.autoscroll_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="Auto-scroll", variable=self.autoscroll_var).pack(side="left", padx=4)
        self.show_tx_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="Show TX", variable=self.show_tx_var).pack(side="left", padx=4)
        ttk.Button(bar, text="Save CSV…", command=self.save_csv).pack(side="left", padx=4)

        cols = ("time", "dev_ts", "dir", "id", "type", "dlc", "data", "note")
        self.tree = ttk.Treeview(f, columns=cols, show="headings", height=10)
        widths = {"time": 90, "dev_ts": 70, "dir": 45, "id": 90, "type": 75, "dlc": 40, "data": 230, "note": 260}
        heads = {"time": "Time (s)", "dev_ts": "Dev ms", "dir": "Dir", "id": "ID", "type": "Type",
                 "dlc": "DLC", "data": "Data", "note": "Note"}
        for c in cols:
            self.tree.heading(c, text=heads[c])
            self.tree.column(c, width=widths[c], anchor="w", stretch=(c in ("data", "note")))
        self.tree.tag_configure("tx", foreground="#1f5fbf")
        self.tree.tag_configure("rx", foreground="#1a7f37")
        self.tree.tag_configure("err", foreground="#c0392b")
        self.tree.tag_configure("info", foreground="#666666")
        ys = ttk.Scrollbar(f, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=ys.set)
        self.tree.grid(row=1, column=0, sticky="nsew")
        ys.grid(row=1, column=1, sticky="ns")

    # ------------------------------------------------------------- helpers
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        # on macOS prefer the call-out device
        ports.sort(key=lambda d: (not ("usbserial" in d or "wchusbserial" in d or "usbmodem" in d), d))
        self.port_cb["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def log(self, direction, frame=None, note="", tag=None):
        if self.paused and direction in ("RX", "TX"):
            return
        if direction == "TX" and not self.show_tx_var.get():
            return
        t = f"{time.time() - self.t0:10.4f}"
        if frame is not None:
            idtxt = f"0x{frame.can_id:08X}" if frame.ext else f"0x{frame.can_id:03X}"
            typ = ("EXT" if frame.ext else "STD") + (" RTR" if frame.rtr else "")
            data = "" if frame.rtr else " ".join(f"{b:02X}" for b in frame.data[: frame.dlc])
            dev = "" if frame.dev_ts is None else str(frame.dev_ts)
            values = (t, dev, direction, idtxt, typ, frame.dlc, data, note)
        else:
            values = (t, "", direction, "", "", "", "", note)
        self.tree.insert("", "end", values=values, tags=(tag or direction.lower(),))
        children = self.tree.get_children()
        if len(children) > MAX_LOG_ROWS:
            self.tree.delete(*children[: len(children) - MAX_LOG_ROWS])
        if self.autoscroll_var.get():
            self.tree.yview_moveto(1.0)

    def build_frame(self):
        """Read the TX form. Raises ValueError with a readable message."""
        ext = self.ext_var.get()
        rtr = self.rtr_var.get()
        try:
            can_id = int(self.id_var.get().strip().replace("0x", "").replace("0X", "") or "0", 16)
        except ValueError:
            raise ValueError("ID must be hex") from None
        limit = 0x1FFFFFFF if ext else 0x7FF
        if not 0 <= can_id <= limit:
            raise ValueError(f"ID must be ≤ 0x{limit:X}")
        data = parse_hex_bytes(self.data_var.get())
        dlc_txt = self.dlc_var.get()
        dlc = len(data) if dlc_txt == "auto" else int(dlc_txt)
        if not rtr and dlc > len(data):
            data = data + bytes(dlc - len(data))
        return CanFrame(can_id, ext, rtr, dlc, data[:dlc] if not rtr else b"")

    def apply_preset(self, cid, ext, data):
        self.ext_var.set(ext)
        self.rtr_var.set(False)
        self.dlc_var.set("auto")
        self.id_var.set(cid)
        self.data_var.set(data)

    # --------------------------------------------------------- bit viewer
    def update_bitview(self):
        c = self.canvas
        c.delete("all")
        try:
            fr = self.build_frame()
        except ValueError as e:
            self.bit_info.configure(text=f"Invalid frame: {e}", foreground="#c0392b")
            return
        bitrate = int(self.bitrate_var.get())
        bits = can_bits.frame_bits(fr.can_id, fr.ext, fr.rtr, fr.dlc, fr.data)
        s = can_bits.summary(bits, bitrate)
        self.bit_info.configure(
            foreground="#333",
            text=(f"{s['bits']} bits incl. {s['stuff_bits']} stuff bits  •  bit time "
                  f"{s['bit_time_us']:.3f} µs  •  frame (SOF→EOF) {s['frame_us']:.1f} µs  •  "
                  f"SLCAN: {fr.to_slcan()}  •  orange = stuff bit; ACK slot shown recessive "
                  f"(another node drives it dominant on the bus)"))

        w, x0, top, hi, lo = 14, 10, 30, 50, 95
        diff = self.view_var.get() == "diff"
        prev_field = None
        prev_y = None
        tick_every = 10
        for i, b in enumerate(bits):
            x = x0 + i * w
            color = "#ffb347" if b.stuff else FIELD_COLORS.get(b.field, "#eeeeee")
            c.create_rectangle(x, top, x + w, lo + 5, fill=color, outline="")
            if b.field != prev_field:
                c.create_line(x, top - 12, x, lo + 5, fill="#999999", dash=(2, 2))
                c.create_text(x + 2, top - 6, text=b.field, anchor="w", font=("TkDefaultFont", 9))
                prev_field = b.field
            level_high = (b.value == 1) if not diff else (b.value == 0)
            y = hi if level_high else lo
            if prev_y is not None and prev_y != y:
                c.create_line(x, prev_y, x, y, width=2)
            c.create_line(x, y, x + w, y, width=2)
            prev_y = y
            c.create_text(x + w / 2, lo + 14, text=str(b.value), font=("TkFixedFont", 8),
                          fill="#c0392b" if b.stuff else "#555555")
            if i % tick_every == 0:
                us = i * s["bit_time_us"]
                c.create_line(x, lo + 22, x, lo + 27, fill="#333")
                c.create_text(x, lo + 34, text=f"{us:.0f}µs", font=("TkDefaultFont", 8))
        c.configure(scrollregion=(0, 0, x0 + len(bits) * w + 20, 140))

    # ------------------------------------------------------------ actions
    def toggle_connection(self):
        if self.link.connected:
            self.disconnect()
            return
        port = self.port_var.get()
        if not port:
            messagebox.showerror("CAN Tester", "Select a serial port")
            return
        try:
            self.link.connect(port, int(self.baud_var.get()))
        except (serial.SerialException, ValueError) as e:
            messagebox.showerror("CAN Tester", f"Cannot open {port}:\n{e}")
            return
        ver = self.link.request("V")
        info = self.link.request("v")
        if ver is None:
            self.link.disconnect()
            messagebox.showerror("CAN Tester", "No reply from the adapter.\nCheck the port and the UART baud rate.")
            return
        self.status_vars["fw"].set(f"{ver} {info or ''}".strip())
        ok, msg = self.link.open_channel(int(self.bitrate_var.get()), self.mode_var.get())
        if not ok:
            self.conn_label.configure(text=f"Connected to {port}, channel NOT open: {msg}", foreground="#c0392b")
            self.log("--", note=msg, tag="err")
        else:
            self.channel_open = True
            self.conn_label.configure(
                text=f"Connected to {port} • {int(self.bitrate_var.get()) // 1000} kbit/s • {self.mode_var.get()} mode",
                foreground="#1a7f37")
            self.log("--", note=f"Channel open ({self.mode_var.get()}, {self.bitrate_var.get()} bit/s)", tag="info")
        self.rs485.apply_config(quiet=True)
        self.connect_btn.configure(text="Close + Disconnect")

    def disconnect(self):
        self.stop_periodic()
        self.rs485.stop_periodic()
        self.rs485.cfg_label.configure(text="Adapter: -", foreground="gray")
        if self.link.connected:
            try:
                self.link.close_channel()
            except serial.SerialException:
                pass
        self.link.disconnect()
        self.channel_open = False
        self.connect_btn.configure(text="Connect + Open")
        self.conn_label.configure(text="Disconnected", foreground="gray")

    def send_frame(self, fr):
        try:
            self.link.send_frame(fr)
        except serial.SerialException as e:
            self.events.put(("disconnected", str(e)))
            return False
        self.events.put(("tx", fr))
        return True

    def send_once(self):
        if not self.channel_open:
            messagebox.showwarning("CAN Tester", "Connect and open the channel first")
            return
        try:
            fr = self.build_frame()
        except ValueError as e:
            messagebox.showerror("CAN Tester", str(e))
            return
        self.send_frame(fr)

    def send_raw(self):
        cmd = self.raw_var.get().strip()
        if not cmd or not self.link.connected:
            return
        try:
            self.link.send(cmd)
            self.log("CMD", note=cmd, tag="info")
        except serial.SerialException as e:
            self.events.put(("disconnected", str(e)))

    def toggle_periodic(self):
        if self.periodic_thread and self.periodic_thread.is_alive():
            self.stop_periodic()
            return
        if not self.channel_open:
            messagebox.showwarning("CAN Tester", "Connect and open the channel first")
            return
        try:
            fr = self.build_frame()
            period = max(1, int(self.period_var.get())) / 1000.0
            count = int(self.count_var.get())
        except ValueError as e:
            messagebox.showerror("CAN Tester", str(e))
            return
        self.periodic_stop.clear()
        incr = self.incr_var.get()
        self.periodic_thread = threading.Thread(target=self._periodic, args=(fr, period, count, incr), daemon=True)
        self.periodic_thread.start()
        self.periodic_btn.configure(text="Stop periodic")

    def stop_periodic(self):
        self.periodic_stop.set()
        self.periodic_btn.configure(text="Start periodic")

    def _periodic(self, fr, period, count, incr):
        n = 0
        next_t = time.perf_counter()
        while not self.periodic_stop.is_set() and (count == 0 or n < count):
            data = fr.data
            if incr and not fr.rtr and fr.dlc > 0:
                data = bytes([(fr.data[0] + n) & 0xFF]) + fr.data[1:]
            f = CanFrame(fr.can_id, fr.ext, fr.rtr, fr.dlc, data)
            if not self.send_frame(f):
                break
            n += 1
            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0:
                self.periodic_stop.wait(delay)
            else:
                next_t = time.perf_counter()
        self.events.put(("periodic_done", n))

    def reset_counters(self):
        self.counters = {"tx_ok": 0, "tx_err": 0, "rx": 0}
        self.rx_times.clear()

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
    def process_events(self):
        handled = 0
        try:
            while handled < 500:
                kind, payload = self.events.get_nowait()
                handled += 1
                if kind == "rx":
                    self.counters["rx"] += 1
                    self.rx_times.append(time.time())
                    self.log("RX", payload)
                elif kind == "tx":
                    self.log("TX", payload, note="queued")
                elif kind == "rs485":
                    self.rs485.on_rx(*payload)
                elif kind == "rs485_tx":
                    self.rs485.on_tx(payload)
                elif kind == "rs485_periodic_done":
                    self.rs485.periodic_btn.configure(text="Start periodic")
                    self.rs485.log("--", note=f"Periodic TX finished, {payload} messages queued", tag="info")
                elif kind == "reply":
                    cmd, reply = payload
                    if cmd[:1] == "U":
                        self.rs485.on_reply(cmd, reply)
                    elif cmd[:1] in "tTrR":
                        if reply in ("z", "Z"):
                            self.counters["tx_ok"] += 1
                        else:
                            self.counters["tx_err"] += 1
                            self.log("TX", note=f"Adapter rejected {cmd} ({reply}): mailboxes full / bus problem", tag="err")
                    elif cmd == "E":
                        self.show_status(reply)
                    elif cmd not in ("V", "v", "C", "Z1") and not cmd.startswith("S"):
                        self.log("CMD", note=f"{cmd} → {reply}", tag="err" if reply == "ERR" else "info")
                elif kind == "unsolicited":
                    self.log("--", note=f"Unexpected from adapter: {payload!r}", tag="err")
                elif kind == "periodic_done":
                    self.periodic_btn.configure(text="Start periodic")
                    self.log("--", note=f"Periodic TX finished, {payload} frames queued", tag="info")
                elif kind == "disconnected":
                    self.log("--", note=f"Serial error: {payload}", tag="err")
                    self.disconnect()
        except queue.Empty:
            pass

        now = time.time()
        self.rx_times = [t for t in self.rx_times if now - t < 1.0]
        self.status_vars["tx"].set(f"{self.counters['tx_ok']} / {self.counters['tx_err']}")
        self.status_vars["rx"].set(str(self.counters["rx"]))
        self.status_vars["rate"].set(f"{len(self.rx_times)} frames/s")
        self.rs485.refresh_counters()
        self.after(30, self.process_events)

    def show_status(self, reply):
        if not reply or not reply.startswith("E") or len(reply) != 7:
            return
        tec = int(reply[1:3], 16)
        rec = int(reply[3:5], 16)
        lec = int(reply[5], 16)
        st = int(reply[6], 16)
        self.status_vars["tec"].set(str(tec))
        self.status_vars["rec"].set(str(rec))
        self.status_vars["lec"].set(LEC_TEXT.get(lec, str(lec)))
        self.status_vars["state"].set(STATE_TEXT.get(st, str(st)))

    def poll_status(self):
        if self.link.connected:
            try:
                if self.channel_open:
                    self.link.send("E")
                self.link.send("Us")
            except serial.SerialException:
                pass
        self.after(500, self.poll_status)

    def on_close(self):
        self.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
