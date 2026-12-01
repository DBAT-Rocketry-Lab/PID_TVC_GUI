#!/usr/bin/env python3
"""TVC bench console (Tkinter, Wi-Fi or USB serial). Bench testing only."""
import json
import math
import queue
import socket
import threading
import time
import tkinter as tk
from tkinter import ttk, font as tkfont

import serial
from serial.tools import list_ports

BAUD = 115200
POLL_MS = 50
STALE_S = 1.5          # no telemetry for this long -> data considered stale
NET_HOST = "tvc-esp32.local"   # or the IP address the ESP32 reports
NET_PORT = 3333
PING_S = 0.5           # keep-alive; the ESP32 disarms after 2 s of silence
NET_LOST_S = 5.0       # Wi-Fi: nothing received for this long -> disconnect

GREEN, GREY, AMBER, RED, BLUE, SLATE = (
    "#2e7d32", "#78909c", "#ef8f00", "#c62828", "#1565c0", "#455a64")

# Legacy = single-char commands + CSV telemetry. JSON = newer firmware (auto-detected).
COMMANDS = {
    "legacy": {"zero": "z", "arm": "a", "disarm": "d"},
    "json": {"zero": "CALIBRATE\n", "arm": "ARM\n", "disarm": "DISARM\n"},
}


def num(x):
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return None
    return float(x) if math.isfinite(x) else None


def fmt(v, d):
    if v is None or not math.isfinite(v):
        return "—"
    return f"{v:+.{d}f}"


class TcpLink:
    """Wi-Fi connection exposing the few serial.Serial methods the app uses."""

    in_waiting = 1024      # recv() returns whatever is available, up to this

    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=4.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.5)

    def read(self, n):
        try:
            data = self.sock.recv(n)
        except socket.timeout:
            return b""
        if not data:
            raise OSError("connection closed by ESP32")
        return data

    def write(self, data):
        self.sock.sendall(data)

    def flush(self):
        pass

    def close(self):
        self.sock.close()


class Reader(threading.Thread):
    """Background reader (serial or Wi-Fi): splits lines into a queue."""

    def __init__(self, ser, q):
        super().__init__(daemon=True)
        self.ser, self.q = ser, q
        self.halt = threading.Event()

    def run(self):
        buf = bytearray()
        while not self.halt.is_set():
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError, ValueError) as e:
                if not self.halt.is_set():
                    self.q.put(("disconnect", str(e)))
                return
            if not chunk:
                continue
            buf.extend(chunk)
            while True:
                i = buf.find(b"\n")
                if i < 0:
                    break
                line = bytes(buf[:i]).decode("utf-8", "replace").strip()
                del buf[:i + 1]
                if line:
                    self.q.put(("line", line))
            if len(buf) > 4096:       # runaway line without newline
                buf.clear()


class App:
    def __init__(self, root):
        self.root = root
        root.title("TVC Bench Console")
        root.resizable(False, False)
        self.ser = None
        self.reader = None
        self.q = queue.Queue()
        self.port_map = {}
        self.wifi = False          # True while connected over Wi-Fi
        self.last_rx = 0.0
        self.last_ping = 0.0
        self.reset_state()
        self.build_ui()
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.poll()

    # ------------------------------------------------------------ state
    def reset_state(self):
        self.proto = "legacy"
        self.calibrated = False
        self.calibrating = False
        self.cal_failed = False
        self.fault = False
        self.armed = False
        self.cal_detail = ""
        self.tel = {}
        self.last_tel = 0.0
        self.bad = 0

    # --------------------------------------------------------------- UI
    def build_ui(self):
        bold = tkfont.nametofont("TkDefaultFont").copy()
        bold.configure(weight="bold")
        mono = tkfont.nametofont("TkFixedFont").copy()
        mono.configure(size=14, weight="bold")
        self.bold = bold

        # status badges
        sf = ttk.Frame(self.root, padding=(8, 8, 8, 0))
        sf.grid(row=0, column=0, sticky="ew")
        self.b_conn = self.make_badge(sf)
        self.b_cal = self.make_badge(sf)
        self.b_arm = self.make_badge(sf)
        for i, b in enumerate((self.b_conn, self.b_cal, self.b_arm)):
            b.grid(row=0, column=i, padx=(0 if i == 0 else 4, 0), sticky="ew")
            sf.columnconfigure(i, weight=1)

        # connection
        cf = ttk.LabelFrame(self.root, text="Connection", padding=8)
        cf.grid(row=1, column=0, sticky="ew", padx=8, pady=(8, 4))
        self.mode_var = tk.StringVar(value="wifi")
        self.rb_wifi = ttk.Radiobutton(cf, text="Wi-Fi", value="wifi",
                                       variable=self.mode_var)
        self.rb_usb = ttk.Radiobutton(cf, text="USB serial", value="usb",
                                      variable=self.mode_var)
        self.rb_wifi.grid(row=0, column=0, sticky="w")
        self.rb_usb.grid(row=0, column=1, sticky="w")
        ttk.Label(cf, text="ESP32 address").grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.host_var = tk.StringVar(value=NET_HOST)
        self.host_entry = ttk.Entry(cf, textvariable=self.host_var)
        self.host_entry.grid(row=1, column=1, columnspan=2, sticky="ew", pady=(6, 0))
        ttk.Label(cf, text="USB port").grid(row=2, column=0, sticky="w", pady=(6, 0))
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(cf, textvariable=self.port_var,
                                    state="readonly", width=34)
        self.port_cb.grid(row=2, column=1, columnspan=2, sticky="ew", pady=(6, 0))
        self.btn_refresh = ttk.Button(cf, text="Refresh", command=self.refresh_ports)
        self.btn_connect = ttk.Button(cf, text="Connect", command=self.connect)
        self.btn_disconnect = ttk.Button(cf, text="Disconnect",
                                         command=lambda: self.disconnect())
        for i, b in enumerate((self.btn_refresh, self.btn_connect, self.btn_disconnect)):
            b.grid(row=3, column=i, sticky="ew", pady=(6, 0), padx=(0 if i == 0 else 4, 0))
            cf.columnconfigure(i, weight=1)

        # calibration / zeroing
        zf = ttk.LabelFrame(self.root, text="Calibration / zeroing", padding=8)
        zf.grid(row=2, column=0, sticky="ew", padx=8, pady=4)
        self.btn_zero = ttk.Button(zf, text="ZERO", command=self.on_zero)
        self.btn_zero.grid(row=0, column=0, sticky="w")
        ttk.Label(zf, text="Available only while disarmed.").grid(
            row=0, column=1, sticky="w", padx=8)
        self.lbl_cal = ttk.Label(zf, text="", wraplength=380, justify="left")
        self.lbl_cal.grid(row=1, column=0, columnspan=2, sticky="w", pady=(6, 0))
        ttk.Label(zf, text="Keep the IMU stationary with its Z-axis pointing UP "
                           "before zeroing.", foreground=AMBER, font=bold,
                  wraplength=380, justify="left").grid(
            row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))

        # arming
        af = ttk.LabelFrame(self.root, text="Arming", padding=8)
        af.grid(row=3, column=0, sticky="ew", padx=8, pady=4)
        self.btn_arm = ttk.Button(af, text="ARM", command=self.on_arm)
        self.btn_disarm = ttk.Button(af, text="DISARM", command=self.on_disarm)
        self.btn_arm.grid(row=0, column=0, sticky="ew")
        self.btn_disarm.grid(row=0, column=1, sticky="ew", padx=(4, 0))
        af.columnconfigure(0, weight=1)
        af.columnconfigure(1, weight=1)
        ttk.Label(af, text="ARM is enabled only after successful calibration. "
                           "Never armed automatically.",
                  wraplength=380, justify="left").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(6, 0))

        # telemetry
        tf = ttk.LabelFrame(self.root, text="Telemetry", padding=8)
        tf.grid(row=4, column=0, sticky="ew", padx=8, pady=4)
        ttk.Label(tf, text="PITCH", font=bold, anchor="e").grid(row=0, column=1, sticky="e")
        ttk.Label(tf, text="ROLL", font=bold, anchor="e").grid(row=0, column=2, sticky="e")
        self.row_lbl, self.val = {}, {}
        labels = {"angle": "Angle (°)", "rate": "Rate (°/s)",
                  "defl": "Gimbal Δ (°)", "tau": "Torque (N·m)"}
        for r, key in enumerate(("angle", "rate", "defl", "tau"), start=1):
            self.row_lbl[key] = ttk.Label(tf, text=labels[key])
            self.row_lbl[key].grid(row=r, column=0, sticky="w", pady=2)
            for c, ax in enumerate(("p", "r"), start=1):
                v = ttk.Label(tf, text="—", font=mono, width=10, anchor="e")
                v.grid(row=r, column=c, sticky="e", padx=(12, 0))
                self.val[(key, ax)] = v
        self.lbl_hint = ttk.Label(tf, text="", foreground=AMBER, font=bold,
                                  wraplength=380, justify="left")
        self.lbl_hint.grid(row=5, column=0, columnspan=3, sticky="w", pady=(6, 0))
        tf.columnconfigure(0, weight=1)

        # status bar
        bf = ttk.Frame(self.root, padding=(8, 4, 8, 8))
        bf.grid(row=5, column=0, sticky="ew")
        self.lbl_status = tk.Label(bf, text="Not connected.", anchor="w",
                                   justify="left", wraplength=300)
        self.lbl_status.grid(row=0, column=0, sticky="w")
        self.lbl_bad = ttk.Label(bf, text="", foreground=GREY)
        self.lbl_bad.grid(row=0, column=1, sticky="e")
        bf.columnconfigure(0, weight=1)

    def make_badge(self, parent):
        return tk.Label(parent, text="", width=15, fg="white", bg=GREY,
                        font=self.bold, pady=5)

    @staticmethod
    def set_badge(label, text, color):
        if label.cget("text") != text or label.cget("bg") != color:
            label.configure(text=text, bg=color)

    @staticmethod
    def enable(btn, on):
        btn.state(["!disabled"] if on else ["disabled"])

    def set_status(self, text, color="black"):
        self.lbl_status.configure(text=text, fg=color)

    # ------------------------------------------------------------ ports
    def refresh_ports(self):
        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        self.port_map = {f"{p.device} - {p.description}": p.device for p in ports}
        names = list(self.port_map)
        self.port_cb["values"] = names
        if self.port_var.get() not in self.port_map:
            self.port_var.set(names[0] if names else "")

    def connect(self):
        if self.ser is not None:
            return
        wifi = self.mode_var.get() == "wifi"
        if wifi:
            dev = self.host_var.get().strip()
            if not dev:
                self.set_status("Enter the ESP32 address.", RED)
                return
            self.set_status(f"Connecting to {dev}…")
            self.root.update_idletasks()
        else:
            dev = self.port_map.get(self.port_var.get())
            if not dev:
                self.set_status("No port selected.", RED)
                return
        try:
            if wifi:
                ser = TcpLink(dev, NET_PORT)
            else:
                ser = serial.Serial(dev, BAUD, timeout=0.1, write_timeout=0.5)
        except (serial.SerialException, OSError, ValueError) as e:
            self.set_status(f"Connect failed: {e}", RED)
            return
        self.reset_state()
        self.wifi = wifi
        if wifi:
            self.proto = "json"            # Wi-Fi firmware only speaks JSON
        self.last_rx = time.monotonic()
        self.last_ping = 0.0
        self.q = queue.Queue()
        self.ser = ser
        self.reader = Reader(ser, self.q)
        self.reader.start()
        where = f"{dev}:{NET_PORT}" if wifi else f"{dev} @ {BAUD}"
        self.set_status(f"Connected to {where}. Waiting for ESP32 data…")

    def disconnect(self, reason=None, send_disarm=True):
        if self.ser is None:
            return
        ser, reader = self.ser, self.reader
        if send_disarm and self.armed:                 # leave the system disarmed
            try:
                ser.write(COMMANDS[self.proto]["disarm"].encode())
                ser.flush()
            except (serial.SerialException, OSError):
                pass
        self.ser = None
        self.reader = None
        if reader is not None:
            reader.halt.set()
            reader.join(0.5)
        try:
            ser.close()
        except (serial.SerialException, OSError):
            pass
        self.q = queue.Queue()
        self.reset_state()
        self.set_status(reason or "Disconnected.", RED if reason else "black")

    # --------------------------------------------------------- commands
    def send(self, key):
        if self.ser is None:
            return False
        try:
            self.ser.write(COMMANDS[self.proto][key].encode())
            return True
        except (serial.SerialException, OSError) as e:
            self.disconnect(f"Write failed: {e}", send_disarm=False)
            return False

    def on_zero(self):
        if self.armed or self.ser is None:
            return
        if self.send("zero"):
            if self.proto == "json":
                self.cal_detail = ""
            self.set_status("ZERO sent. Keep the IMU stationary, Z-axis up.")

    def on_arm(self):
        if self.ser is None or self.armed or not self.calibrated or self.fault:
            return
        if self.send("arm"):
            self.set_status("ARM sent. Waiting for ESP32 to confirm…")

    def on_disarm(self):
        if self.send("disarm"):
            self.set_status("DISARM sent.")

    # ---------------------------------------------------------- parsing
    def handle_line(self, line):
        if line.startswith("{"):
            try:
                obj = json.loads(line)
            except ValueError:
                self.bad += 1
                return
            if isinstance(obj, dict):
                self.proto = "json"
                self.handle_json(obj)
            else:
                self.bad += 1
        elif line[0].isdigit() and "," in line:
            self.handle_csv(line)
        else:
            self.handle_message(line)

    def handle_csv(self, line):
        # <ms>,<armed 0/1>,pitch=..,roll=..,tauP=..,tauR=..,dP=..,dR=..,P=..,I=..,D=..
        try:
            parts = [p.strip() for p in line.split(",")]
            int(parts[0])
            armed = int(parts[1])
            if armed not in (0, 1):
                raise ValueError
            kv = {}
            for p in parts[2:]:
                k, v = p.split("=", 1)
                kv[k.strip()] = float(v)
            if "pitch" not in kv or "roll" not in kv:
                raise ValueError
        except (ValueError, IndexError):
            self.bad += 1
            return
        self.proto = "legacy"
        # Telemetry only starts after successful init + gyro calibration.
        self.calibrated = True
        self.calibrating = False
        self.cal_failed = False
        self.armed = bool(armed)
        self.tel = {
            "pitch": kv["pitch"], "roll": kv["roll"],
            "pitch_rate": kv.get("pitch_rate"), "roll_rate": kv.get("roll_rate"),
            "defl_p": kv.get("dP"), "defl_r": kv.get("dR"),
            "tau_p": kv.get("tauP"), "tau_r": kv.get("tauR"),
        }
        self.last_tel = time.monotonic()

    def handle_message(self, line):
        low = line.lower()
        color = "black"
        if "calibrating gyro" in low:
            self.calibrated, self.calibrating = False, True
            self.cal_failed, self.armed = False, False
            self.cal_detail = ""
        elif "init failed" in low or "calibration failed" in low:
            self.calibrated, self.calibrating = False, False
            self.cal_failed = True
            self.cal_detail = line
            color = RED
        elif low.startswith("bias dps"):
            self.calibrated, self.calibrating = True, False
            self.cal_failed = False
            self.cal_detail = "Gyro calibrated. " + line
        elif "ready, disarmed" in low:
            self.calibrated, self.calibrating = True, False
            self.cal_failed = False
            self.armed = False
        self.set_status(line, color)

    def handle_json(self, o):
        t = o.get("type")
        if t == "telemetry":
            st = o.get("state") if isinstance(o.get("state"), str) else ""
            self.calibrated = o.get("calibrated") is True
            self.armed = o.get("armed") is True
            self.fault = o.get("fault") is True
            self.calibrating = st == "CALIBRATING"
            if self.calibrated or self.calibrating:
                self.cal_failed = False
            self.tel = {
                "pitch": num(o.get("pitch")), "roll": num(o.get("roll")),
                "pitch_rate": num(o.get("pitch_rate")),
                "roll_rate": num(o.get("roll_rate")),
                "defl_p": num(o.get("servo_pitch")), "defl_r": num(o.get("servo_roll")),
                "tau_p": num(o.get("tau_p")), "tau_r": num(o.get("tau_r")),
            }
            self.last_tel = time.monotonic()
        elif t == "ack":
            cmd = str(o.get("command", "?"))
            ok = o.get("ok") is True
            err = str(o.get("error", "failed"))
            if cmd == "CALIBRATE":
                self.calibrated = o.get("calibrated") is True
                self.calibrating = False
                self.cal_failed = not ok
                self.cal_detail = "Calibration OK." if ok else err
            if "armed" in o:
                self.armed = o.get("armed") is True
            self.set_status(f"{cmd}: {'OK' if ok else err}", "black" if ok else RED)
        elif t in ("event", "error"):
            msg = str(o.get("message") or o.get("error") or o.get("event") or "")
            ev = o.get("event")
            if ev == "FAULT":
                self.fault, self.armed, self.calibrated = True, False, False
            elif ev == "BOOT":
                self.fault, self.armed, self.calibrated = False, False, False
                self.cal_failed = False
            self.set_status(f"{ev or 'error'}: {msg}",
                            RED if (ev == "FAULT" or t == "error") else "black")
        else:
            self.bad += 1

    # ------------------------------------------------------------- loop
    def poll(self):
        try:
            for _ in range(300):
                kind, data = self.q.get_nowait()
                if self.ser is None:
                    continue
                if kind == "line":
                    self.last_rx = time.monotonic()
                    self.handle_line(data)
                elif kind == "disconnect":
                    self.disconnect(f"Connection lost: {data}", send_disarm=False)
                    break
        except queue.Empty:
            pass
        self.keep_alive()
        self.refresh()
        self.root.after(POLL_MS, self.poll)

    def keep_alive(self):
        if self.ser is None or not self.wifi:
            return
        now = time.monotonic()
        if now - self.last_rx > NET_LOST_S:
            self.disconnect(f"Connection lost: no data for {NET_LOST_S:.0f} s")
            return
        if now - self.last_ping >= PING_S:
            self.last_ping = now
            try:
                self.ser.write(b"PING\n")
            except OSError as e:
                self.disconnect(f"Connection lost: {e}", send_disarm=False)

    def refresh(self):
        conn = self.ser is not None
        fresh = conn and (time.monotonic() - self.last_tel) < STALE_S

        # badges
        self.set_badge(self.b_conn, "CONNECTED" if conn else "DISCONNECTED",
                       GREEN if conn else GREY)
        if not conn:
            cal = ("CAL UNKNOWN", GREY)
        elif self.fault:
            cal = ("FAULT", RED)
        elif self.cal_failed:
            cal = ("CAL FAILED", RED)
        elif self.calibrating:
            cal = ("CALIBRATING", BLUE)
        elif self.calibrated:
            cal = ("CALIBRATED", GREEN) if fresh else ("NO DATA", AMBER)
        else:
            cal = ("NOT CALIBRATED", AMBER)
        self.set_badge(self.b_cal, *cal)
        if not conn or (self.armed and not fresh):
            arm = ("ARM UNKNOWN", GREY)
        elif self.armed:
            arm = ("ARMED", RED)
        else:
            arm = ("DISARMED", SLATE)
        self.set_badge(self.b_arm, *arm)

        # calibration text
        if not conn:
            txt = "Not connected."
        elif self.fault or self.cal_failed:
            txt = self.cal_detail or "Fault. Zero/recalibrate to recover."
        elif self.calibrating:
            txt = "Calibrating… keep the IMU still."
        elif self.calibrated:
            txt = self.cal_detail or "Gyro calibrated."
        elif self.proto == "json":
            txt = "Not calibrated. Press ZERO to calibrate."
        else:
            txt = "Waiting for ESP32 startup / gyro calibration…"
        if self.lbl_cal.cget("text") != txt:
            self.lbl_cal.configure(text=txt)

        # buttons
        usb = self.mode_var.get() == "usb"
        self.enable(self.rb_wifi, not conn)
        self.enable(self.rb_usb, not conn)
        self.enable(self.host_entry, not conn and not usb)
        self.enable(self.btn_refresh, not conn and usb)
        self.enable(self.btn_connect, not conn)
        self.enable(self.btn_disconnect, conn)
        self.port_cb.configure(state="readonly" if usb and not conn else "disabled")
        self.enable(self.btn_arm, fresh and self.calibrated and not self.armed
                    and not self.fault and not self.calibrating)
        self.enable(self.btn_disarm, conn)
        self.enable(self.btn_zero, fresh and not self.armed and not self.calibrating
                    and (self.proto == "json" or self.calibrated))

        # telemetry
        defl = "Servo (°)" if self.proto == "json" else "Gimbal Δ (°)"
        if self.row_lbl["defl"].cget("text") != defl:
            self.row_lbl["defl"].configure(text=defl)
        hint = ""
        if fresh and self.proto == "json" and not self.armed:
            if self.calibrated:
                hint = "DISARMED: PID is off and servo commands are frozen. Press ARM."
            else:
                hint = "PID is off. Press ZERO to calibrate, then ARM."
        if self.lbl_hint.cget("text") != hint:
            self.lbl_hint.configure(text=hint)
        t = self.tel if fresh else {}
        cells = {
            ("angle", "p"): fmt(t.get("pitch"), 2), ("angle", "r"): fmt(t.get("roll"), 2),
            ("rate", "p"): fmt(t.get("pitch_rate"), 2), ("rate", "r"): fmt(t.get("roll_rate"), 2),
            ("defl", "p"): fmt(t.get("defl_p"), 2), ("defl", "r"): fmt(t.get("defl_r"), 2),
            ("tau", "p"): fmt(t.get("tau_p"), 4), ("tau", "r"): fmt(t.get("tau_r"), 4),
        }
        for k, s in cells.items():
            if self.val[k].cget("text") != s:
                self.val[k].configure(text=s)
        bad = f"malformed: {self.bad}" if self.bad else ""
        if self.lbl_bad.cget("text") != bad:
            self.lbl_bad.configure(text=bad)

    def on_close(self):
        self.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
