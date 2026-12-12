"""MAX32690 three-axis jog GUI. Requires: pip install pyserial"""
import queue
import threading
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("Install pyserial first: py -m pip install pyserial")


class MotorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("MAX32690 — X/Y/Z Stepper Control")
        self.ser = None
        self.alive = False
        self.busy = False
        self.events = queue.Queue()
        self.port = tk.StringVar(value="COM8")
        self.status = tk.StringVar(value="Disconnected")
        self.values = {}
        self.move_buttons = []

        bar = ttk.Frame(root, padding=12)
        bar.pack(fill="x")
        ttk.Label(bar, text="Serial port:").pack(side="left")
        ttk.Entry(bar, textvariable=self.port, width=11).pack(side="left", padx=5)
        ttk.Button(bar, text="Ports", command=self.list_ports).pack(side="left")
        self.connect_button = ttk.Button(bar, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=8)
        ttk.Label(bar, textvariable=self.status).pack(side="left", padx=8)

        info = ttk.Label(root, padding=(12, 0),
                         text="Pulse count: 1–100000   |   STEP LOW delay: 100–10000 µs (smaller = faster)")
        info.pack(anchor="w")

        for axis in ("X", "Y", "Z", "ALL"):
            box = ttk.LabelFrame(root, text=f"{axis} axis" if axis != "ALL" else "All three axes", padding=10)
            box.pack(fill="x", padx=12, pady=5)
            pulses = tk.StringVar(value="1600")
            low_us = tk.StringVar(value="1000")
            self.values[axis] = (pulses, low_us)
            ttk.Label(box, text="Pulses").grid(row=0, column=0, padx=4)
            tk.Spinbox(box, textvariable=pulses, from_=1, to=100000,
                       width=9).grid(row=0, column=1, padx=4)
            ttk.Label(box, text="LOW µs").grid(row=0, column=2, padx=4)
            tk.Spinbox(box, textvariable=low_us, from_=100, to=10000,
                       increment=100, width=8).grid(row=0, column=3, padx=4)
            for col, direction in ((4, "CW"), (5, "CCW")):
                b = ttk.Button(box, text=direction,
                               command=lambda a=axis, d=direction: self.move(a, d))
                b.grid(row=0, column=col, padx=5)
                self.move_buttons.append(b)

        row = ttk.Frame(root, padding=(12, 6))
        row.pack(fill="x")
        self.stop_button = ttk.Button(row, text="STOP MOVEMENT", command=self.stop)
        self.stop_button.pack(side="left")
        ttk.Label(row, text="Software stop; not an emergency stop.").pack(side="left", padx=12)

        self.log = tk.Text(root, height=9, width=75, state="disabled")
        self.log.pack(fill="both", expand=True, padx=12, pady=(4, 12))
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh_buttons()
        self.root.after(50, self.drain_events)

    def list_ports(self):
        found = [p.device for p in list_ports.comports()]
        messagebox.showinfo("Available ports", ", ".join(found) if found else "No serial ports found")

    def log_line(self, line):
        self.log.configure(state="normal")
        self.log.insert("end", line + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def toggle_connection(self):
        if self.ser:
            self.disconnect()
            return
        try:
            self.ser = serial.Serial(self.port.get().strip(), 115200,
                                     timeout=0.1, write_timeout=1)
        except (ValueError, serial.SerialException) as exc:
            messagebox.showerror("Connection failed", str(exc))
            return
        self.alive = True
        self.status.set(f"Connected: {self.ser.port}")
        self.connect_button.configure(text="Disconnect")
        self.log_line("Connected at 115200. Make sure the board firmware is flashed.")
        threading.Thread(target=self.reader, daemon=True).start()
        self.refresh_buttons()
        self.send("PING")

    def disconnect(self):
        self.alive = False
        self.busy = False
        ser, self.ser = self.ser, None
        if ser:
            try:
                ser.close()
            except serial.SerialException:
                pass
        self.status.set("Disconnected")
        self.connect_button.configure(text="Connect")
        self.refresh_buttons()

    def reader(self):
        ser = self.ser
        while self.alive and ser is self.ser:
            try:
                line = ser.readline().decode("ascii", errors="replace").strip()
                if line:
                    self.events.put(("line", line))
            except (serial.SerialException, OSError) as exc:
                if self.alive:
                    self.events.put(("error", str(exc)))
                break

    def drain_events(self):
        while True:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "error":
                self.log_line("Serial error: " + value)
                self.disconnect()
            else:
                self.log_line("Board: " + value)
                if value in ("DONE", "STOPPED") or value.startswith("ERR "):
                    self.busy = False
                    self.status.set("Ready" if self.ser else "Disconnected")
                    self.refresh_buttons()
        self.root.after(50, self.drain_events)

    def send(self, command):
        if not self.ser:
            messagebox.showerror("Not connected", "Connect to the MAX32690 serial port first.")
            return False
        try:
            self.ser.write((command + "\n").encode("ascii"))
        except (serial.SerialException, OSError) as exc:
            self.log_line("Send failed: " + str(exc))
            self.disconnect()
            return False
        self.log_line("PC: " + command)
        return True

    def refresh_buttons(self):
        for button in self.move_buttons:
            button.configure(state="normal" if self.ser and not self.busy else "disabled")
        self.stop_button.configure(state="normal" if self.ser and self.busy else "disabled")

    def move(self, axis, direction):
        if self.busy or not self.ser:
            return
        pulses_text, low_text = self.values[axis]
        try:
            pulses, low_us = int(pulses_text.get()), int(low_text.get())
        except ValueError:
            messagebox.showerror("Invalid value", "Enter whole numbers for pulses and LOW µs.")
            return
        if not (1 <= pulses <= 100000 and 100 <= low_us <= 10000):
            messagebox.showerror("Out of range", "Pulses: 1–100000; LOW delay: 100–10000 µs.")
            return
        self.busy = True
        self.status.set(f"Moving {axis} {direction}")
        self.refresh_buttons()
        if not self.send(f"MOVE {axis} {direction} {pulses} {low_us}"):
            self.busy = False
            self.refresh_buttons()

    def stop(self):
        if self.busy:
            self.send("STOP")

    def close(self):
        # Disconnecting does NOT stop a move already running on the board.
        if self.busy and self.ser:
            self.send("STOP")
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    MotorApp(root)
    root.mainloop()
