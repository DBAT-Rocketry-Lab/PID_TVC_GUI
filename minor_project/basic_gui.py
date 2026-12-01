#!/usr/bin/env python3
"""TVC bench monitor: shows ESP32 telemetry over Wi-Fi or USB serial."""
import json
import queue
import socket
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
from serial.tools import list_ports

BAUD = 115200
NET_HOST = "tvc-esp32.local"   # or the ESP32's IP address
NET_PORT = 3333

ROWS = [  # label, pitch key, roll key, decimals
    ("Angle (°)", "pitch", "roll", 2),
    ("Rate (°/s)", "pitch_rate", "roll_rate", 2),
    ("Servo (°)", "servo_pitch", "servo_roll", 2),
    ("Torque (N·m)", "tau_p", "tau_r", 4),
]


class App:
    def __init__(self, root):
        self.root = root
        self.link = None              # open serial port or socket
        self.stop = None              # tells the reader thread to quit
        self.q = queue.Queue()
        self.last_rx = 0.0
        root.title("TVC Bench Monitor")
        root.resizable(False, False)
        self.build_ui()
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.poll()

    # --------------------------------------------------------------- UI
    def build_ui(self):
        cf = ttk.LabelFrame(self.root, text="Connection", padding=8)
        cf.grid(row=0, column=0, sticky="ew", padx=8, pady=8)

        self.mode = tk.StringVar(value="wifi")
        ttk.Radiobutton(cf, text="Wi-Fi", value="wifi",
                        variable=self.mode).grid(row=0, column=0, sticky="w")
        self.host = tk.StringVar(value=NET_HOST)
        ttk.Entry(cf, textvariable=self.host, width=34).grid(row=0, column=1)

        ttk.Radiobutton(cf, text="USB", value="usb",
                        variable=self.mode).grid(row=1, column=0, sticky="w")
        self.port = tk.StringVar()
        self.port_box = ttk.Combobox(cf, textvariable=self.port, width=32,
                                     state="readonly",
                                     postcommand=self.refresh_ports)
        self.port_box.grid(row=1, column=1, pady=4)

        self.button = ttk.Button(cf, text="Connect", command=self.toggle)
        self.button.grid(row=2, column=0, columnspan=2, sticky="ew")

        tf = ttk.LabelFrame(self.root, text="Telemetry", padding=8)
        tf.grid(row=1, column=0, sticky="ew", padx=8)
        ttk.Label(tf, text="PITCH").grid(row=0, column=1, sticky="e")
        ttk.Label(tf, text="ROLL").grid(row=0, column=2, sticky="e")
        self.cells = {}
        for r, (label, pkey, rkey, _) in enumerate(ROWS, start=1):
            ttk.Label(tf, text=label).grid(row=r, column=0, sticky="w")
            for c, key in enumerate((pkey, rkey), start=1):
                cell = ttk.Label(tf, text="—", width=10, anchor="e",
                                 font=("TkFixedFont", 14, "bold"))
                cell.grid(row=r, column=c, padx=(12, 0))
                self.cells[key] = cell
        tf.columnconfigure(0, weight=1)

        self.status = ttk.Label(self.root, text="Not connected.", padding=8,
                                wraplength=380)
        self.status.grid(row=2, column=0, sticky="w")

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_box["values"] = ports
        if ports and self.port.get() not in ports:
            self.port.set(ports[0])

    # ------------------------------------------------------- connection
    def toggle(self):
        if self.link is None:
            self.connect()
        else:
            self.disconnect("Disconnected.")

    def connect(self):
        self.status.configure(text="Connecting…")
        self.root.update_idletasks()
        try:
            if self.mode.get() == "wifi":
                link = socket.create_connection((self.host.get().strip(), NET_PORT),
                                                timeout=4.0)
                link.settimeout(0.5)
                read = lambda: link.recv(1024)
            else:
                link = serial.Serial(self.port.get(), BAUD, timeout=0.5)
                read = lambda: link.read(link.in_waiting or 1)
        except (OSError, ValueError, serial.SerialException) as e:
            self.status.configure(text=f"Connect failed: {e}")
            return
        self.link = link
        self.q = queue.Queue()
        self.stop = threading.Event()
        self.last_rx = time.monotonic()
        threading.Thread(target=self.reader, daemon=True,
                         args=(read, self.q, self.stop,
                               self.mode.get() == "wifi")).start()
        self.button.configure(text="Disconnect")
        self.status.configure(text="Connected. Waiting for data…")

    @staticmethod
    def reader(read, q, stop, is_socket):
        """Background thread: turns incoming bytes into complete lines."""
        buf = b""
        while not stop.is_set():
            try:
                chunk = read()
                if is_socket and not chunk:
                    raise OSError("connection closed by ESP32")
            except socket.timeout:
                continue
            except Exception as e:       # port unplugged, socket reset, etc.
                if not stop.is_set():
                    q.put(("error", str(e)))
                return
            *lines, buf = (buf + chunk).split(b"\n")
            for line in lines:
                q.put(("line", line))
            buf = buf[-1000:]            # guard against endless junk

    def disconnect(self, reason):
        if self.link is not None:
            self.stop.set()
            self.link.close()
            self.link = None
        self.button.configure(text="Connect")
        self.status.configure(text=reason)
        for cell in self.cells.values():
            cell.configure(text="—")

    # ------------------------------------------------------------- data
    def show(self, data):
        for _, pkey, rkey, decimals in ROWS:
            for key in (pkey, rkey):
                value = data.get(key)
                if isinstance(value, (int, float)):
                    self.cells[key].configure(text=f"{value:+.{decimals}f}")
        state = data.get("state", "?")
        hint = "  (hold the sensor still)" if state == "ZEROING" else ""
        self.status.configure(text=f"{state}{hint}   IP: {data.get('ip', '?')}")

    def poll(self):
        latest = None
        while self.link is not None and not self.q.empty():
            kind, item = self.q.get()
            if kind == "error":
                self.disconnect(f"Connection lost: {item}")
                break
            try:
                data = json.loads(item)
            except ValueError:
                continue                 # boot messages, partial lines
            if isinstance(data, dict) and "pitch" in data:
                latest = data
        if self.link is not None:
            if latest is not None:
                self.last_rx = time.monotonic()
                self.show(latest)
            elif time.monotonic() - self.last_rx > 5.0:
                self.disconnect("Connection lost: no data for 5 s.")
        self.root.after(50, self.poll)

    def on_close(self):
        self.disconnect("Closing.")
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
