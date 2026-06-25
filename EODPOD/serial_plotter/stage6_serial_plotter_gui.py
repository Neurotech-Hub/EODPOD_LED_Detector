#!/usr/bin/env python3
"""Tkinter GUI serial plotter for stage6_mcp33151_comparator.ino."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Deque
import tkinter as tk
from tkinter import messagebox, ttk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
import serial
from serial.tools import list_ports


COLUMNS = (
    "time_ms",
    "adc_mV",
    "baseline_mV",
    "threshold_mV",
    "signal_mV",
    "comp_out",
    "sample_us",
)

DEFAULT_SERIES = ("adc_mV", "baseline_mV", "signal_mV", "threshold_mV", "comp_out")


@dataclass
class RollingData:
    values: dict[str, Deque[float]]

    @classmethod
    def create(cls, size: int) -> "RollingData":
        return cls({name: deque(maxlen=size) for name in COLUMNS})

    def append(self, row: list[float]) -> None:
        for name, value in zip(COLUMNS, row):
            self.values[name].append(value)


def parse_csv_line(line: str) -> list[float] | None:
    line = line.strip()
    if not line or line.startswith("#") or line.startswith("time_ms"):
        return None

    parts = line.split(",")
    if len(parts) != len(COLUMNS):
        return None

    try:
        return [float(part) for part in parts]
    except ValueError:
        return None


class SerialPlotterApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Stage 6 MCP33151 Serial Plotter")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.serial_port: serial.Serial | None = None
        self.serial_buffer = ""
        self.data = RollingData.create(500)
        self.lines = {}
        self.last_status_line = tk.StringVar(value="Disconnected")

        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")
        self.points_var = tk.StringVar(value="500")
        self.interval_var = tk.StringVar(value="20")
        self.command_var = tk.StringVar(value="rate 5")
        self.series_vars = {
            name: tk.BooleanVar(value=name in DEFAULT_SERIES)
            for name in COLUMNS
            if name != "time_ms"
        }

        self._build_controls()
        self._build_plot()
        self.refresh_ports()
        self.root.after(self.refresh_interval_ms, self.poll_serial)

    @property
    def refresh_interval_ms(self) -> int:
        try:
            return max(5, int(self.interval_var.get()))
        except ValueError:
            return 20

    def _build_controls(self) -> None:
        frame = ttk.LabelFrame(self.root, text="Serial")
        frame.pack(fill=tk.X, padx=8, pady=(8, 4))

        ttk.Label(frame, text="Port").grid(row=0, column=0, padx=4, pady=4, sticky=tk.W)
        self.port_combo = ttk.Combobox(frame, textvariable=self.port_var, width=12)
        self.port_combo.grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(frame, text="Refresh", command=self.refresh_ports).grid(
            row=0, column=2, padx=4, pady=4
        )

        ttk.Label(frame, text="Baud").grid(row=0, column=3, padx=4, pady=4, sticky=tk.W)
        ttk.Entry(frame, textvariable=self.baud_var, width=9).grid(
            row=0, column=4, padx=4, pady=4
        )

        ttk.Label(frame, text="Points").grid(row=0, column=5, padx=4, pady=4, sticky=tk.W)
        ttk.Entry(frame, textvariable=self.points_var, width=7).grid(
            row=0, column=6, padx=4, pady=4
        )

        ttk.Label(frame, text="Refresh ms").grid(
            row=0, column=7, padx=4, pady=4, sticky=tk.W
        )
        ttk.Entry(frame, textvariable=self.interval_var, width=7).grid(
            row=0, column=8, padx=4, pady=4
        )

        ttk.Label(frame, text="Command").grid(row=1, column=0, padx=4, pady=4, sticky=tk.W)
        self.command_entry = ttk.Entry(frame, textvariable=self.command_var, width=24)
        self.command_entry.grid(row=1, column=1, columnspan=2, padx=4, pady=4, sticky=tk.W)
        self.command_entry.bind("<Return>", lambda _event: self.send_command())
        ttk.Button(frame, text="Send", command=self.send_command).grid(
            row=1, column=3, padx=4, pady=4
        )

        self.connect_button = ttk.Button(frame, text="Connect", command=self.toggle_serial)
        self.connect_button.grid(row=1, column=4, padx=4, pady=4)

        ttk.Button(frame, text="Clear Plot", command=self.reset_data).grid(
            row=1, column=5, padx=4, pady=4
        )

        status = ttk.Label(frame, textvariable=self.last_status_line)
        status.grid(row=1, column=6, columnspan=3, padx=4, pady=4, sticky=tk.W)

        series_frame = ttk.LabelFrame(self.root, text="Series")
        series_frame.pack(fill=tk.X, padx=8, pady=4)
        for index, (name, var) in enumerate(self.series_vars.items()):
            ttk.Checkbutton(
                series_frame,
                text=name,
                variable=var,
                command=self.rebuild_lines,
            ).grid(row=0, column=index, padx=4, pady=4, sticky=tk.W)

    def _build_plot(self) -> None:
        self.figure = Figure(figsize=(9, 5), dpi=100)
        self.ax = self.figure.add_subplot(111)
        self.ax.set_title("Rolling serial data")
        self.ax.set_xlabel("time (s)")
        self.ax.set_ylabel("mV / comparator")
        self.ax.grid(True, alpha=0.25)

        self.canvas = FigureCanvasTkAgg(self.figure, master=self.root)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=8, pady=4)

        toolbar = NavigationToolbar2Tk(self.canvas, self.root)
        toolbar.update()
        self.rebuild_lines()

    def refresh_ports(self) -> None:
        ports = [port.device for port in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def selected_series(self) -> list[str]:
        return [name for name, var in self.series_vars.items() if var.get()]

    def rebuild_lines(self) -> None:
        self.ax.clear()
        self.ax.set_title("Rolling serial data")
        self.ax.set_xlabel("time (s)")
        self.ax.set_ylabel("mV / comparator")
        self.ax.grid(True, alpha=0.25)

        self.lines = {
            name: self.ax.plot([], [], label=name, linewidth=1.2)[0]
            for name in self.selected_series()
        }
        if self.lines:
            self.ax.legend(loc="upper right")
        self.canvas.draw_idle()

    def reset_data(self) -> bool:
        try:
            points = max(2, int(self.points_var.get()))
        except ValueError:
            messagebox.showerror("Invalid points", "Points must be a whole number.")
            return False
        self.data = RollingData.create(points)
        self.redraw_plot()
        return True

    def toggle_serial(self) -> None:
        if self.serial_port and self.serial_port.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Missing port", "Select a serial port first.")
            return

        try:
            baud = int(self.baud_var.get())
        except ValueError:
            messagebox.showerror("Invalid baud", "Baud must be a whole number.")
            return

        if not self.reset_data():
            return
        self.serial_buffer = ""
        try:
            self.serial_port = serial.Serial(port, baud, timeout=0)
        except serial.SerialException as exc:
            messagebox.showerror("Serial error", f"Could not open {port}:\n{exc}")
            self.serial_port = None
            return

        self.connect_button.configure(text="Disconnect")
        self.last_status_line.set(f"Connected to {port} at {baud} baud")
        self.send_command(require_non_empty=False)

    def send_command(self, require_non_empty: bool = True) -> bool:
        command = self.command_var.get().strip()
        if not command:
            if require_non_empty:
                messagebox.showerror("Empty command", "Type a command first, for example factor 3.")
            return False

        if not self.serial_port or not self.serial_port.is_open:
            messagebox.showerror(
                "Not connected",
                "Connect to the Arduino before sending commands.",
            )
            return False

        try:
            self.serial_port.write((command + "\n").encode("ascii"))
        except serial.SerialException as exc:
            self.disconnect()
            messagebox.showerror("Serial error", str(exc))
            return False

        port = self.port_var.get().strip()
        self.last_status_line.set(f"Connected to {port} — sent: {command}")
        return True

    def disconnect(self) -> None:
        if self.serial_port:
            self.serial_port.close()
            self.serial_port = None
        self.connect_button.configure(text="Connect")
        self.last_status_line.set("Disconnected")

    def poll_serial(self) -> None:
        if self.serial_port and self.serial_port.is_open:
            try:
                waiting = self.serial_port.in_waiting
                if waiting:
                    chunk = self.serial_port.read(waiting).decode("utf-8", errors="ignore")
                    self.serial_buffer += chunk
                    while "\n" in self.serial_buffer:
                        raw_line, self.serial_buffer = self.serial_buffer.split("\n", 1)
                        row = parse_csv_line(raw_line)
                        if row is not None:
                            self.data.append(row)
                self.redraw_plot()
            except serial.SerialException as exc:
                self.disconnect()
                messagebox.showerror("Serial error", str(exc))

        self.root.after(self.refresh_interval_ms, self.poll_serial)

    def redraw_plot(self) -> None:
        time_ms = self.data.values["time_ms"]
        if len(time_ms) < 2:
            for line in self.lines.values():
                line.set_data([], [])
            self.canvas.draw_idle()
            return

        t0 = time_ms[0]
        x = [(value - t0) / 1000.0 for value in time_ms]
        for name, line in self.lines.items():
            line.set_data(x, self.data.values[name])

        self.ax.set_xlim(x[0], x[-1])
        self.ax.relim()
        self.ax.autoscale_view(scalex=False, scaley=True)
        self.canvas.draw_idle()

    def on_close(self) -> None:
        self.disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    root.geometry("1100x700")
    app = SerialPlotterApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
