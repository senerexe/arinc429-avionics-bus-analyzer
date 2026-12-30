"""Live Hardware ARINC 429 Bus Analyzer, Primary Flight Display (PFD) & ATA-34 BITE/TSM GUI.

Connects to the Arduino ARINC 429 Transmitter over USB Serial (115200 baud),
decodes raw 32-bit ARINC 429 words bit-by-bit in real time, drives an Airbus-style PFD
with failure flags, inspects 32-bit binary frames, and runs live ATA-34 BITE/TSM diagnostics.
"""

from __future__ import annotations
import csv
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import ttk

import numpy as np
import serial
import serial.tools.list_ports
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import Polygon

_ROOT = Path(__file__).resolve().parent
if not (_ROOT / "src").exists() and (_ROOT.parent / "src").exists():
    _ROOT = _ROOT.parent
sys.path.insert(0, str(_ROOT))

from src.arinc429 import Arinc429Word, BiteFault, decode_arinc429_word, diagnose_bite, parse_serial_frame

BG_DARK = "#0b0f14"
BG_PANEL = "#141a22"
BG_CTRL = "#1d2430"
BORDER = "#2d3748"
TXT = "#e6edf3"
MUTED = "#8b949e"
CYAN = "#39c5cf"
AMBER = "#f0b429"
GREEN = "#3fb950"
RED = "#f85149"


class Arinc429AnalyzerApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("ARINC 429 Avionics Bus Analyzer | PFD & ATA-34 BITE / TSM Diagnostics")
        self.root.geometry("1420x860")
        self.root.configure(bg=BG_DARK)

        # Serial & Thread state
        self.ser: serial.Serial | None = None
        self.rx_thread: threading.Thread | None = None
        self.rx_stop = threading.Event()
        self.rx_queue: queue.Queue[list[Arinc429Word]] = queue.Queue(maxsize=200)
        self.connected = False
        self.demo_mode = False
        self.demo_t0 = time.monotonic()

        # Live telemetry & BITE stats
        self.last_rx_time = 0.0
        self.latest_words: dict[str, Arinc429Word] = {}
        self.rx_count = 0
        self.parity_err_count = 0
        self.ssm_fault_count = 0
        self.rate_times: list[float] = []
        self.last_fault_keys: set[str] = set()

        # Plot histories
        self.t_start = time.monotonic()
        self.hist_t: list[float] = []
        self.hist_alt: list[float] = []
        self.hist_roll: list[float] = []
        self.hist_pitch: list[float] = []

        # CSV Bus Recorder
        self.recording = False
        self.csv_file = None
        self.csv_writer = None

        self._build_ui()
        self._build_plots()
        self._refresh_ports()
        self._schedule_update()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        # Top Header & Connection Bar
        top = tk.Frame(self.root, bg=BG_PANEL, height=54, highlightthickness=1, highlightbackground=BORDER)
        top.pack(fill=tk.X, padx=8, pady=(8, 4))

        tk.Label(
            top, text="  ARINC 429 BUS ANALYZER  |  ADIRU-1 & ATA-34 BITE/TSM",
            bg=BG_PANEL, fg=CYAN, font=("Consolas", 12, "bold"),
        ).pack(side=tk.LEFT, pady=10)

        self.lbl_status = tk.Label(
            top, text="  DISCONNECTED  ", bg="#30363d", fg=MUTED,
            font=("Consolas", 10, "bold"), padx=12, pady=4,
        )
        self.lbl_status.pack(side=tk.RIGHT, padx=10, pady=10)

        # Controls Bar
        ctrl = tk.Frame(self.root, bg=BG_CTRL, height=48, highlightthickness=1, highlightbackground=BORDER)
        ctrl.pack(fill=tk.X, padx=8, pady=(0, 6))

        tk.Label(ctrl, text="COM Port:", bg=BG_CTRL, fg=MUTED, font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(10, 4))
        self.port_var = tk.StringVar()
        self.cb_port = ttk.Combobox(ctrl, textvariable=self.port_var, width=22, state="readonly")
        self.cb_port.pack(side=tk.LEFT, padx=4, pady=8)

        tk.Button(
            ctrl, text="↻", command=self._refresh_ports, bg="#30363d", fg=TXT,
            font=("Segoe UI", 9, "bold"), width=3, relief=tk.FLAT, cursor="hand2",
        ).pack(side=tk.LEFT, padx=2)

        self.btn_connect = tk.Button(
            ctrl, text="🔌 Connect Arduino", command=self._toggle_connect, bg="#238636", fg="white",
            font=("Segoe UI", 9, "bold"), padx=12, relief=tk.FLAT, cursor="hand2",
        )
        self.btn_connect.pack(side=tk.LEFT, padx=(8, 6), pady=8)

        self.btn_demo = tk.Button(
            ctrl, text="▶ Demo Mode (No HW)", command=self._toggle_demo, bg="#1f6feb", fg="white",
            font=("Segoe UI", 9, "bold"), padx=10, relief=tk.FLAT, cursor="hand2",
        )
        self.btn_demo.pack(side=tk.LEFT, padx=4, pady=8)

        self.btn_rec = tk.Button(
            ctrl, text="⏺ Record Bus CSV", command=self._toggle_record, bg="#30363d", fg=TXT,
            font=("Segoe UI", 9, "bold"), padx=10, relief=tk.FLAT, cursor="hand2",
        )
        self.btn_rec.pack(side=tk.LEFT, padx=(12, 4), pady=8)

        self.lbl_stats = tk.Label(
            ctrl, text="RX: 0 frames | Rate: 0.0 Hz | Parity Err: 0 | SSM FW: 0",
            bg=BG_CTRL, fg=AMBER, font=("Consolas", 9, "bold"),
        )
        self.lbl_stats.pack(side=tk.RIGHT, padx=14)

        # Main Split Area
        body = tk.Frame(self.root, bg=BG_DARK)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        # Left Column: PFD + Strip Chart
        left = tk.Frame(body, bg=BG_PANEL, width=520, highlightthickness=1, highlightbackground=BORDER)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=False, padx=(0, 6))
        left.pack_propagate(False)
        self.left_frame = left

        # Right Column: 32-bit Word Inspector (Top) + ATA-34 BITE/TSM Panel (Bottom)
        right = tk.Frame(body, bg=BG_DARK)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # Top-Right: ARINC 429 Word Table
        tbl_card = tk.Frame(right, bg=BG_PANEL, highlightthickness=1, highlightbackground=BORDER, padx=10, pady=8)
        tbl_card.pack(fill=tk.X, pady=(0, 6))

        tk.Label(
            tbl_card,
            text="LIVE 32-BIT ARINC 429 BUS MONITOR   [P | SSM | DATA (19-bit BNR) | SDI | LABEL (8-bit)]",
            bg=BG_PANEL, fg=CYAN, font=("Consolas", 10, "bold"),
        ).pack(anchor="w", pady=(0, 6))

        style = ttk.Style()
        style.theme_use("clam")
        style.configure(
            "Avionics.Treeview",
            background=BG_DARK, foreground=TXT, fieldbackground=BG_DARK,
            rowheight=30, font=("Consolas", 9),
        )
        style.configure(
            "Avionics.Treeview.Heading",
            background=BG_CTRL, foreground=AMBER, font=("Consolas", 9, "bold"),
        )

        cols = ("label", "param", "value", "sdi", "ssm", "parity", "hex", "binary")
        self.tree = ttk.Treeview(tbl_card, columns=cols, show="headings", height=5, style="Avionics.Treeview")
        headings = [
            ("label", "LBL (Oct)", 74),
            ("param", "Parameter", 145),
            ("value", "Decoded Value", 110),
            ("sdi", "SDI", 72),
            ("ssm", "SSM", 58),
            ("parity", "Odd Parity", 82),
            ("hex", "Raw HEX", 86),
            ("binary", "32-Bit Binary Word", 285),
        ]
        for col, text, w in headings:
            self.tree.heading(col, text=text)
            self.tree.column(col, width=w, anchor="center" if col not in ("param", "binary") else "w")

        self.tree.tag_configure("ok", background="#0f1d17", foreground=GREEN)
        self.tree.tag_configure("fault", background="#3b1215", foreground="#ff7b72")
        self.tree.pack(fill=tk.X)

        # Bottom-Right: ATA-34 BITE & TSM Diagnostics Panel
        bite_card = tk.Frame(right, bg=BG_PANEL, highlightthickness=1, highlightbackground=BORDER, padx=10, pady=8)
        bite_card.pack(fill=tk.BOTH, expand=True)

        tk.Label(
            bite_card, text="ATA-34 BITE (BUILT-IN TEST EQUIPMENT) & TSM TROUBLESHOOTING PANEL",
            bg=BG_PANEL, fg=AMBER, font=("Consolas", 10, "bold"),
        ).pack(anchor="w", pady=(0, 6))

        self.lbl_bite_banner = tk.Label(
            bite_card, text="  SYSTEM STATUS: AWAITING ARINC 429 BUS CONNECTION  ",
            bg=BG_CTRL, fg=MUTED, font=("Consolas", 10, "bold"), anchor="w", padx=10, pady=8,
        )
        self.lbl_bite_banner.pack(fill=tk.X, pady=(0, 8))

        self.txt_tsm = tk.Text(
            bite_card, bg=BG_DARK, fg=TXT, font=("Consolas", 9),
            height=9, relief=tk.FLAT, wrap=tk.WORD, padx=8, pady=6,
        )
        self.txt_tsm.pack(fill=tk.X, pady=(0, 8))
        self.txt_tsm.insert(tk.END, "No active faults. Press D2 (Parity), D3 (SSM FW), or Joystick SW (Bus Timeout) on Arduino to test BITE/TSM isolation.\n")
        self.txt_tsm.config(state=tk.DISABLED)

        tk.Label(bite_card, text="BITE EVENT LOG (ECAM / MCDU FAULT HISTORY)", bg=BG_PANEL, fg=MUTED, font=("Consolas", 9, "bold")).pack(anchor="w")
        self.txt_log = tk.Text(
            bite_card, bg=BG_DARK, fg="#c9d1d9", font=("Consolas", 8),
            relief=tk.FLAT, wrap=tk.WORD, padx=8, pady=4,
        )
        self.txt_log.pack(fill=tk.BOTH, expand=True)
        self.txt_log.config(state=tk.DISABLED)

    def _build_plots(self) -> None:
        self.fig = Figure(figsize=(5.1, 7.3), dpi=100, facecolor=BG_PANEL)
        self.ax_pfd = self.fig.add_subplot(211, facecolor="#1d4e89")
        self.ax_strip = self.fig.add_subplot(212, facecolor=BG_DARK)

        # Primary Flight Display (PFD)
        self.ax_pfd.set_xlim(-1.4, 1.4)
        self.ax_pfd.set_ylim(-1.05, 1.05)
        self.ax_pfd.set_aspect("equal")
        self.ax_pfd.set_xticks([]); self.ax_pfd.set_yticks([])
        self.ax_pfd.set_title("Primary Flight Display (PFD — ADIRU-1)", color=TXT, fontsize=10, pad=6)

        self.sky_poly = Polygon([[-4, 0], [4, 0], [4, 4], [-4, 4]], closed=True, facecolor="#1967d2", edgecolor="none")
        self.gnd_poly = Polygon([[-4, 0], [4, 0], [4, -4], [-4, -4]], closed=True, facecolor="#7c4d2b", edgecolor="none")
        self.ax_pfd.add_patch(self.sky_poly)
        self.ax_pfd.add_patch(self.gnd_poly)
        self.horizon_line, = self.ax_pfd.plot([-3, 3], [0, 0], color="white", lw=1.8)

        # Pitch ladder lines (+10, -10, +20, -20 deg)
        self.pitch_lines = []
        for deg in (-20, -10, 10, 20):
            ln, = self.ax_pfd.plot([], [], color="white", lw=1.0, alpha=0.8)
            self.pitch_lines.append((deg, ln))

        # Fixed aircraft symbol
        self.ax_pfd.plot([-0.42, -0.12, 0.0, 0.12, 0.42], [0, 0, -0.07, 0, 0], color=AMBER, lw=2.6)
        self.pfd_spd_txt = self.ax_pfd.text(-1.32, 0.0, "SPD\n--- kt", color=CYAN, fontsize=9, family="monospace", fontweight="bold", va="center",
                                            bbox=dict(boxstyle="round,pad=0.3", facecolor="#0d1117cc", edgecolor=CYAN))
        self.pfd_alt_txt = self.ax_pfd.text(1.32, 0.0, "ALT\n----- ft", color=GREEN, fontsize=9, family="monospace", fontweight="bold", va="center", ha="right",
                                            bbox=dict(boxstyle="round,pad=0.3", facecolor="#0d1117cc", edgecolor=GREEN))
        self.pfd_att_txt = self.ax_pfd.text(0.0, 0.90, "ROLL: +0.0°   PITCH: +0.0°", color="white", ha="center", fontsize=8.5, family="monospace", fontweight="bold")
        self.pfd_flag_txt = self.ax_pfd.text(0.0, -0.58, "", color="#ffffff", ha="center", va="center", fontsize=11, family="monospace", fontweight="bold",
                                             bbox=dict(boxstyle="round,pad=0.35", facecolor="#b91c1c", edgecolor="#fca5a5"))
        self.pfd_flag_txt.set_visible(False)

        # Bottom Strip Chart: Roll/Pitch + Altitude
        self.ax_strip.set_title("Live Bus Telemetry History (Roll / Pitch & Altitude)", color=TXT, fontsize=9.5, pad=4)
        self.ax_strip.set_xlabel("Time (s)", color=MUTED, fontsize=8)
        self.ax_strip.set_ylabel("Angle (deg)", color=CYAN, fontsize=8)
        self.ax_strip.tick_params(colors=MUTED, labelsize=8)
        self.ax_strip.grid(True, color=BORDER, ls="--", alpha=0.5)
        self.ax_strip.set_ylim(-50, 50)
        self.ln_roll, = self.ax_strip.plot([], [], color=CYAN, lw=1.5, label="Roll (325)")
        self.ln_pitch, = self.ax_strip.plot([], [], color=AMBER, lw=1.5, label="Pitch (324)")

        self.ax_alt = self.ax_strip.twinx()
        self.ax_alt.set_ylabel("Altitude (ft)", color=GREEN, fontsize=8)
        self.ax_alt.tick_params(axis="y", colors=GREEN, labelsize=8)
        self.ax_alt.set_ylim(0, 36000)
        self.ln_alt, = self.ax_alt.plot([], [], color=GREEN, lw=1.4, ls="--", label="Alt (203)")

        self.ax_strip.legend(loc="upper left", facecolor=BG_CTRL, edgecolor=BORDER, labelcolor=TXT, fontsize=7.5)
        self.fig.tight_layout(pad=1.2)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.left_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _refresh_ports(self) -> None:
        ports = list(serial.tools.list_ports.comports())
        items = [f"{p.device} - {p.description[:28]}" for p in ports]
        self.cb_port["values"] = items
        if items:
            # Prefer Arduino / CH340 / USB Serial if present
            best = next((it for it in items if any(k in it.upper() for k in ("ARDUINO", "CH340", "USB", "UNO", "MEGA"))), items[0])
            self.port_var.set(best)
        else:
            self.port_var.set("No COM ports found")

    def _log_event(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self.txt_log.config(state=tk.NORMAL)
        self.txt_log.insert("1.0", f"[{ts}] {msg}\n")
        self.txt_log.config(state=tk.DISABLED)

    def _toggle_connect(self) -> None:
        if self.connected:
            self._disconnect()
            return
        if self.demo_mode:
            self._toggle_demo()
        sel = self.port_var.get()
        if not sel or sel.startswith("No COM"):
            self._log_event("ERROR: No valid COM port selected.")
            return
        port_name = sel.split(" - ")[0].strip()
        try:
            self.ser = serial.Serial(port_name, 115200, timeout=0.1)
            self.rx_stop.clear()
            self.rx_thread = threading.Thread(target=self._serial_worker, daemon=True)
            self.rx_thread.start()
            self.connected = True
            self.last_rx_time = time.monotonic()
            self.btn_connect.config(text="⏹ Disconnect", bg="#da3633")
            self.lbl_status.config(text=f"  CONNECTED: {port_name}  ", bg="#1b4332", fg=GREEN)
            self._log_event(f"Connected to ARINC 429 Arduino LRU on {port_name} @ 115200 baud.")
        except Exception as exc:
            self._log_event(f"Connection failed ({port_name}): {exc}")

    def _disconnect(self) -> None:
        self.rx_stop.set()
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.connected = False
        self.btn_connect.config(text="🔌 Connect Arduino", bg="#238636")
        self.lbl_status.config(text="  DISCONNECTED  ", bg="#30363d", fg=MUTED)
        self._log_event("Disconnected from serial port.")

    def _toggle_demo(self) -> None:
        if self.connected:
            self._disconnect()
        self.demo_mode = not self.demo_mode
        self.demo_t0 = time.monotonic()
        self.last_rx_time = time.monotonic()
        self.btn_demo.config(text="⏹ Stop Demo" if self.demo_mode else "▶ Demo Mode (No HW)", bg="#9e6a03" if self.demo_mode else "#1f6feb")
        self.lbl_status.config(text="  DEMO MODE (SYNTHETIC A429)  " if self.demo_mode else "  DISCONNECTED  ",
                               bg="#3b2f0b" if self.demo_mode else "#30363d", fg=AMBER if self.demo_mode else MUTED)

    def _toggle_record(self) -> None:
        if self.recording:
            self.recording = False
            if self.csv_file:
                self.csv_file.close()
                self.csv_file = None
            self.btn_rec.config(text="⏺ Record Bus CSV", bg="#30363d", fg=TXT)
            self._log_event("Stopped CSV bus recording.")
        else:
            out_dir = _ROOT / "outputs"
            out_dir.mkdir(parents=True, exist_ok=True)
            fname = out_dir / f"arinc429_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            self.csv_file = fname.open("w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["timestamp", "label_oct", "parameter", "value", "unit", "sdi", "ssm", "parity_ok", "raw_hex"])
            self.recording = True
            self.btn_rec.config(text="⏹ Stop Recording", bg="#da3633", fg="white")
            self._log_event(f"Recording ARINC 429 bus log -> {fname.name}")

    def _serial_worker(self) -> None:
        while not self.rx_stop.is_set() and self.ser is not None:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="ignore").strip()
                words = parse_serial_frame(line)
                if words:
                    try:
                        self.rx_queue.put_nowait(words)
                    except queue.Full:
                        pass
            except Exception:
                time.sleep(0.05)

    def _generate_demo_words(self) -> list[Arinc429Word]:
        t = time.monotonic() - self.demo_t0
        roll = 24.0 * np.sin(0.6 * t)
        pitch = 10.0 * np.sin(0.4 * t)
        alt = 14000.0 + 3500.0 * np.sin(0.25 * t)
        ias = 245.0 - 2.0 * pitch

        def pack(lbl, val, scale):
            d19 = int(round(val / scale)) & 0x7FFFF
            w = (lbl & 0xFF) | (0b01 << 8) | (d19 << 10) | (0b11 << 29)
            if w.bit_count() % 2 == 0:
                w |= (1 << 31)
            return decode_arinc429_word(w)

        return [
            pack(0o203, alt, 1.0),
            pack(0o324, pitch, 180.0 / 262144.0),
            pack(0o325, roll, 180.0 / 262144.0),
            pack(0o206, ias, 1024.0 / 262144.0),
        ]

    def _process_words(self, words: list[Arinc429Word]) -> None:
        now = time.monotonic()
        self.last_rx_time = now
        self.rx_count += 1
        self.rate_times.append(now)
        self.rate_times = [ts for ts in self.rate_times if now - ts <= 2.0]

        for w in words:
            self.latest_words[w.label_octal] = w
            if not w.parity_ok:
                self.parity_err_count += 1
            if w.ssm == 0b00:
                self.ssm_fault_count += 1
            if self.recording and self.csv_writer is not None:
                self.csv_writer.writerow([
                    datetime.now().isoformat(timespec="milliseconds"),
                    w.label_octal, w.name, f"{w.value:.2f}", w.unit,
                    w.sdi_name, w.ssm_code, w.parity_ok, f"0x{w.raw_word:08X}",
                ])

        t_rel = now - self.t_start
        self.hist_t.append(t_rel)
        self.hist_alt.append(self.latest_words["203"].value if "203" in self.latest_words else 0.0)
        self.hist_pitch.append(self.latest_words["324"].value if "324" in self.latest_words else 0.0)
        self.hist_roll.append(self.latest_words["325"].value if "325" in self.latest_words else 0.0)
        if len(self.hist_t) > 250:
            for buf in (self.hist_t, self.hist_alt, self.hist_pitch, self.hist_roll):
                buf.pop(0)

    def _refresh_ui(self) -> None:
        now = time.monotonic()
        active = self.connected or self.demo_mode
        bus_timeout = active and (now - self.last_rx_time > 0.55)
        words_list = [self.latest_words[k] for k in ("203", "324", "325", "206") if k in self.latest_words]
        faults: list[BiteFault] = diagnose_bite(words_list, bus_timeout) if active else []

        # Update Word Table
        for item in self.tree.get_children():
            self.tree.delete(item)
        for w in words_list:
            tag = "ok" if (w.is_valid and not bus_timeout) else "fault"
            self.tree.insert("", tk.END, tags=(tag,), values=(
                w.label_octal, w.name, f"{w.value:8.2f} {w.unit}",
                w.sdi_name, f"{w.ssm_code} ({w.ssm:02b})",
                "OK (ODD)" if w.parity_ok else "ERR (EVEN)",
                f"0x{w.raw_word:08X}", w.binary_grouped,
            ))

        # Stats bar
        rate_hz = len(self.rate_times) / 2.0 if active else 0.0
        self.lbl_stats.config(
            text=f"RX: {self.rx_count} frames | Rate: {rate_hz:4.1f} Hz | Parity Err: {self.parity_err_count} | SSM FW: {self.ssm_fault_count}"
        )

        # BITE / TSM Panel
        cur_keys = {f.ata_code + ":" + f.title for f in faults}
        for f in faults:
            key = f.ata_code + ":" + f.title
            if key not in self.last_fault_keys:
                self._log_event(f"[{f.severity}] {f.ata_code} | {f.title}")
        if self.last_fault_keys and not cur_keys and active:
            self._log_event("[CLEARED] All ARINC 429 bus parameters returned to NORMAL (SSM=11, Odd Parity OK).")
        self.last_fault_keys = cur_keys

        if active:
            if faults:
                self.lbl_status.config(text="  BITE FAULT ACTIVE!  ", bg="#6e1419", fg="#ff7b72")
                self.lbl_bite_banner.config(
                    text=f"  [CRITICAL] {len(faults)} ACTIVE ARINC 429 FAULT(S) — SEE TSM ACTION BELOW  ",
                    bg="#5a1418", fg="#ff7b72",
                )
                self.txt_tsm.config(state=tk.NORMAL)
                self.txt_tsm.delete("1.0", tk.END)
                for f in faults:
                    self.txt_tsm.insert(tk.END, f"► [{f.ata_code}] {f.title}\n")
                    self.txt_tsm.insert(tk.END, f"  Suspected LRU : {f.lru}\n")
                    self.txt_tsm.insert(tk.END, f"  Action        : {f.tsm_action}\n\n")
                self.txt_tsm.config(state=tk.DISABLED)
            else:
                self.lbl_status.config(text="  BUS: NORMAL (ADIRU-1)  ", bg="#1b4332", fg=GREEN)
                self.lbl_bite_banner.config(
                    text="  BITE STATUS: ALL LABELS VALID (SSM = 11 NORMAL | ODD PARITY OK)  ",
                    bg="#132a1e", fg=GREEN,
                )
                self.txt_tsm.config(state=tk.NORMAL)
                self.txt_tsm.delete("1.0", tk.END)
                self.txt_tsm.insert(tk.END, "ATA-34 ADIRU-1 Bus Nominal.\nHardware test buttons on Arduino:\n  • D2 : Inject Odd Parity Error (Label 203)\n  • D3 : Inject SSM = 00 Failure Warning\n  • D4 (Joystick SW) : Simulate ADIRU-1 Bus Timeout\n")
                self.txt_tsm.config(state=tk.DISABLED)

        # Update PFD Attitude & Failure Flags
        roll = self.latest_words["325"].value if "325" in self.latest_words else 0.0
        pitch = self.latest_words["324"].value if "324" in self.latest_words else 0.0
        alt = self.latest_words["203"].value if "203" in self.latest_words else 0.0
        ias = self.latest_words["206"].value if "206" in self.latest_words else 0.0

        p_shift = np.clip(pitch / 35.0, -0.85, 0.85)
        r_rad = np.deg2rad(-roll)
        c, s = np.cos(r_rad), np.sin(r_rad)
        R2 = np.array([[c, -s], [s, c]])
        xf = lambda pts: (R2 @ (pts + np.array([0.0, -p_shift])).T).T

        self.sky_poly.set_xy(xf(np.array([[-4, 0], [4, 0], [4, 4], [-4, 4]])))
        self.gnd_poly.set_xy(xf(np.array([[-4, 0], [4, 0], [4, -4], [-4, -4]])))
        hl = xf(np.array([[-3.0, 0], [3.0, 0]]))
        self.horizon_line.set_data(hl[:, 0], hl[:, 1])
        for deg, ln in self.pitch_lines:
            y0 = deg / 35.0
            hw = 0.28 if abs(deg) == 20 else 0.18
            seg = xf(np.array([[-hw, y0], [hw, y0]]))
            ln.set_data(seg[:, 0], seg[:, 1])

        self.pfd_att_txt.set_text(f"ROLL: {roll:+5.1f}°   PITCH: {pitch:+5.1f}°")
        self.pfd_spd_txt.set_text(f"SPD\n{ias:5.1f} kt")
        self.pfd_alt_txt.set_text(f"ALT\n{alt:6.0f} ft")

        if faults:
            flag = "BUS TIMEOUT — ADIRU 1" if bus_timeout else ("PARITY ERR — ALT" if any("PARITY" in f.title for f in faults) else "ATT / ALT FAIL (SSM=FW)")
            self.pfd_flag_txt.set_text(flag)
            self.pfd_flag_txt.set_visible(True)
        else:
            self.pfd_flag_txt.set_visible(False)

        # Strip chart update
        if self.hist_t:
            self.ln_roll.set_data(self.hist_t, self.hist_roll)
            self.ln_pitch.set_data(self.hist_t, self.hist_pitch)
            self.ln_alt.set_data(self.hist_t, self.hist_alt)
            tmax = max(10.0, self.hist_t[-1])
            self.ax_strip.set_xlim(max(0.0, tmax - 15.0), tmax)

        self.canvas.draw_idle()

    def _schedule_update(self) -> None:
        if self.demo_mode:
            self._process_words(self._generate_demo_words())
        else:
            while not self.rx_queue.empty():
                try:
                    self._process_words(self.rx_queue.get_nowait())
                except queue.Empty:
                    break
        self._refresh_ui()
        self.root.after(50, self._schedule_update)

    def _on_close(self) -> None:
        self._disconnect()
        if self.csv_file:
            self.csv_file.close()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    Arinc429AnalyzerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
