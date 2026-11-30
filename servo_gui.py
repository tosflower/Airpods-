"""Desktop USB controller for the ESP32-C3 servo."""

import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from tkinter import ttk

from serial.tools import list_ports

from servo_serial import ServoError, ServoSerial, USB_ID


class ServoApp(ttk.Frame):
    def __init__(self, root):
        super().__init__(root, padding=24)
        self.root = root
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.servo = None
        self.busy = False
        self.closing = False

        self.port = tk.StringVar()
        self.angle = tk.StringVar(value="90")
        self.slider = tk.IntVar(value=90)
        self.status = tk.StringVar(value="选择 ESP32-C3 的 USB 串口。")
        self.confirmed = tk.StringVar(value="最近确认角度  —")

        self.columnconfigure(0, weight=1)
        self.pack(fill="both", expand=True)
        ttk.Label(self, text="ESP32 舵机控制", style="Title.TLabel").grid(sticky="w")
        ttk.Label(self, text="USB 串口").grid(sticky="w", pady=(20, 6))
        connection = ttk.Frame(self)
        connection.grid(sticky="ew")
        connection.columnconfigure(0, weight=1)
        self.port_picker = ttk.Combobox(connection, textvariable=self.port, width=24)
        self.port_picker.grid(row=0, column=0, sticky="ew")
        self.refresh_button = ttk.Button(connection, text="刷新", command=self.refresh_ports)
        self.refresh_button.grid(row=0, column=1, padx=6)
        self.connect_button = ttk.Button(connection, text="连接", command=self.toggle_connection)
        self.connect_button.grid(row=0, column=2)

        ttk.Separator(self).grid(sticky="ew", pady=20)
        target = ttk.Frame(self)
        target.grid(sticky="ew")
        target.columnconfigure(0, weight=1)
        ttk.Label(target, text="目标角度").grid(row=0, column=0, sticky="w")
        entry = ttk.Entry(target, width=5, justify="right", textvariable=self.angle,
                          validate="key", validatecommand=(self.register(self.valid_input), "%P"))
        entry.grid(row=0, column=1, padx=(0, 4))
        entry.bind("<Return>", self.send_angle)
        ttk.Label(target, text="°").grid(row=0, column=2)
        tk.Scale(self, from_=0, to=180, resolution=1, orient="horizontal", showvalue=False,
                 variable=self.slider, command=self.slider_changed, highlightthickness=0,
                 background=root.cget("background")).grid(sticky="ew", pady=(7, 2))
        bounds = ttk.Frame(self)
        bounds.grid(sticky="ew")
        ttk.Label(bounds, text="0°").pack(side="left")
        ttk.Label(bounds, text="180°").pack(side="right")
        self.send_button = ttk.Button(self, text="发送角度", command=self.send_angle)
        self.send_button.grid(sticky="ew", pady=(14, 0))
        ttk.Label(self, textvariable=self.confirmed).grid(sticky="w", pady=(15, 4))
        ttk.Label(self, textvariable=self.status, wraplength=400).grid(sticky="w")

        root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh_ports()
        self.update_controls()

    @staticmethod
    def valid_input(value):
        return len(value) <= 3 and all(char in "0123456789" for char in value)

    def slider_changed(self, value):
        self.angle.set(str(round(float(value))))

    def refresh_ports(self):
        ports = sorted(list_ports.comports())
        self.port_picker.configure(values=[port.device for port in ports])
        if not self.port.get():
            esp_ports = [port.device for port in ports if (port.vid, port.pid) == USB_ID]
            if len(esp_ports) == 1:
                self.port.set(esp_ports[0])
        if not ports:
            self.status.set("未发现串口。接入开发板后点击刷新，或手动输入端口。")

    def update_controls(self):
        connected = self.servo is not None
        port_state = "disabled" if self.busy or connected else "normal"
        self.port_picker.configure(state=port_state)
        self.refresh_button.configure(state=port_state)
        self.connect_button.configure(text="断开" if connected else "连接",
                                      state="disabled" if self.busy else "normal")
        self.send_button.configure(state="normal" if connected and not self.busy else "disabled")

    def run_serial(self, work, on_success):
        self.busy = True
        self.update_controls()
        future = self.worker.submit(work)

        def poll():
            if not future.done():
                self.after(25, poll)
                return
            self.busy = False
            try:
                result = future.result()
            except (ServoError, OSError) as error:
                self.status.set(str(error))
                if self.servo is not None and not self.servo.is_open:
                    self.servo = None
                    self.confirmed.set("最近确认角度  —")
            else:
                on_success(result)
            finally:
                self.update_controls()
                if self.closing:
                    self.close()

        self.after(25, poll)

    def toggle_connection(self):
        if self.servo is not None:
            def disconnected(_):
                self.servo = None
                self.status.set("串口已断开。")
                self.confirmed.set("最近确认角度  —")

            self.run_serial(self.servo.close, disconnected)
            return

        port = self.port.get().strip()
        if not port:
            self.status.set("请选择或输入 USB 串口。")
            return

        def connect():
            servo = ServoSerial(port)
            servo.open()
            return servo

        def connected(servo):
            self.servo = servo
            self.status.set(f"{port} 已打开。发送角度后可查看固件回执。")

        self.status.set(f"正在打开 {port}…")
        self.run_serial(connect, connected)

    def send_angle(self, _event=None):
        if self.busy or self.servo is None:
            return
        value = self.angle.get()
        if not value or int(value) > 180:
            self.status.set("请输入 0–180 的整数角度。")
            return
        angle = int(value)
        self.slider.set(angle)
        self.status.set("正在等待固件回执…")

        def accepted(_):
            self.confirmed.set(f"最近确认角度  {angle}°")
            self.status.set("ESP32 已更新 PWM 设置。")

        self.run_serial(lambda: self.servo.set_angle(angle), accepted)

    def close(self):
        self.closing = True
        if self.busy:
            return
        try:
            if self.servo is not None:
                self.servo.close()
        finally:
            self.worker.shutdown()
            self.root.destroy()


def main():
    root = tk.Tk()
    root.title("星途 GNSS · 舵机控制")
    root.minsize(448, 390)
    ttk.Style(root).configure("Title.TLabel", font=("TkDefaultFont", 18, "bold"))
    ServoApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
