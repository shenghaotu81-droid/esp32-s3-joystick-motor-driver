#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""小车 WiFi UDP 上位机。支持 WASD 控制与 A/B 中值微调。"""

from __future__ import annotations

import json
import re
import socket
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

PORT = 3333
SEND_HZ = 20
DEFAULT_IDLE_A = 1480
DEFAULT_IDLE_B = 1488
PULSE_MIN = 900
PULSE_MAX = 2000
CONFIG_PATH = Path(__file__).with_name("idle_config.json")

PULSE_MOVE = {
    "fwd": 1950,
    "back": 950,
    "left": 950,
    "right": 1950,
}


def clamp_pulse(v: int) -> int:
    return max(PULSE_MIN, min(PULSE_MAX, int(v)))


def load_idle_config() -> tuple[int, int]:
    if CONFIG_PATH.exists():
        try:
            data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            return clamp_pulse(data.get("idle_a", DEFAULT_IDLE_A)), clamp_pulse(
                data.get("idle_b", DEFAULT_IDLE_B)
            )
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            pass
    return DEFAULT_IDLE_A, DEFAULT_IDLE_B


def save_idle_config(idle_a: int, idle_b: int) -> None:
    CONFIG_PATH.write_text(
        json.dumps({"idle_a": idle_a, "idle_b": idle_b}, indent=2),
        encoding="utf-8",
    )


class CarClient:
    def __init__(self, idle_a: int, idle_b: int) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.3)
        self.addr: tuple[str, int] | None = None
        self.lock = threading.Lock()
        self.keys = {"w": False, "s": False, "a": False, "d": False}
        self.idle_a = idle_a
        self.idle_b = idle_b
        self.running = True
        self.last_reply = ""
        self.connected = False

    def set_host(self, host: str, port: int = PORT) -> None:
        host = host.strip()
        if not host:
            self.addr = None
            self.connected = False
            return
        self.addr = (host, port)

    def set_idle(self, idle_a: int | None = None, idle_b: int | None = None) -> None:
        with self.lock:
            if idle_a is not None:
                self.idle_a = clamp_pulse(idle_a)
            if idle_b is not None:
                self.idle_b = clamp_pulse(idle_b)

    def get_idle(self) -> tuple[int, int]:
        with self.lock:
            return self.idle_a, self.idle_b

    def idle_cmd(self) -> str:
        a, b = self.get_idle()
        return f"A{a}B{b}"

    def build_cmd(self) -> str:
        with self.lock:
            a = self.idle_a
            b = self.idle_b
            if self.keys["w"] and not self.keys["s"]:
                a = PULSE_MOVE["fwd"]
            elif self.keys["s"] and not self.keys["w"]:
                a = PULSE_MOVE["back"]
            if self.keys["a"] and not self.keys["d"]:
                b = PULSE_MOVE["left"]
            elif self.keys["d"] and not self.keys["a"]:
                b = PULSE_MOVE["right"]
            return f"A{a}B{b}"

    def send(self, payload: str) -> str:
        if not self.addr:
            return "未设置 IP"
        try:
            self.sock.sendto(payload.encode("ascii"), self.addr)
            data, _ = self.sock.recvfrom(128)
            self.last_reply = data.decode("ascii", errors="replace")
            self.connected = True
            return self.last_reply
        except socket.timeout:
            self.connected = False
            return "超时无应答"
        except OSError as exc:
            self.connected = False
            return f"发送失败: {exc}"

    def ping(self) -> str:
        return self.send("PING")

    def stop(self) -> str:
        with self.lock:
            for k in self.keys:
                self.keys[k] = False
        return self.send(self.idle_cmd())

    def get_board_idle(self) -> str:
        return self.send("GETIDLE")

    def apply_idle_to_board(self) -> str:
        a, b = self.get_idle()
        return self.send(f"SETIDLEA{a}B{b}")

    def set_key(self, key: str, pressed: bool) -> None:
        key = key.lower()
        if key in self.keys:
            with self.lock:
                self.keys[key] = pressed

    def loop(self) -> None:
        period = 1.0 / SEND_HZ
        while self.running:
            if self.addr:
                self.send(self.build_cmd())
            time.sleep(period)

    def close(self) -> None:
        self.running = False
        try:
            if self.addr:
                self.sock.sendto(self.idle_cmd().encode("ascii"), self.addr)
        except OSError:
            pass
        self.sock.close()


class App(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("MotorStation 小车控制")
        self.geometry("460x520")
        self.resizable(False, False)

        idle_a, idle_b = load_idle_config()
        self.client = CarClient(idle_a, idle_b)
        self.idle_a_var = tk.IntVar(value=idle_a)
        self.idle_b_var = tk.IntVar(value=idle_b)
        self.live_idle_var = tk.BooleanVar(value=True)
        self._idle_apply_job: str | None = None

        self._build_ui()
        self.bind_all("<KeyPress>", self.on_key_press)
        self.bind_all("<KeyRelease>", self.on_key_release)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        self.worker = threading.Thread(target=self.client.loop, daemon=True)
        self.worker.start()
        self.after(100, self.refresh_status)

    def _build_ui(self) -> None:
        pad = {"padx": 10, "pady": 6}
        frm = ttk.Frame(self)
        frm.pack(fill=tk.BOTH, expand=True, **pad)

        row = ttk.Frame(frm)
        row.pack(fill=tk.X, pady=4)
        ttk.Label(row, text="板端 IP").pack(side=tk.LEFT)
        self.ip_var = tk.StringVar(value="192.168.31.247")
        self.ip_entry = ttk.Entry(row, textvariable=self.ip_var, width=18)
        self.ip_entry.pack(side=tk.LEFT, padx=8)
        ttk.Button(row, text="连接测试", command=self.on_connect).pack(side=tk.LEFT)
        ttk.Button(row, text="急停", command=self.on_stop).pack(side=tk.LEFT, padx=6)

        self.status_var = tk.StringVar(value="未连接")
        ttk.Label(frm, textvariable=self.status_var).pack(anchor=tk.W, pady=4)

        tip = (
            "按键：W 前进  S 后退  A 左转  D 右转；空格急停。\n"
            "下方可微调中值，观察 IDLE 抖动，找到最稳数值后点保存。"
        )
        ttk.Label(frm, text=tip, justify=tk.LEFT).pack(anchor=tk.W, pady=4)

        grid = ttk.Frame(frm)
        grid.pack(pady=4)
        ttk.Button(grid, text="前进 W", width=10,
                   command=lambda: self.pulse_btn("w")).grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(grid, text="左转 A", width=10,
                   command=lambda: self.pulse_btn("a")).grid(row=1, column=0, padx=4, pady=4)
        ttk.Button(grid, text="停止", width=10,
                   command=self.on_stop).grid(row=1, column=1, padx=4, pady=4)
        ttk.Button(grid, text="右转 D", width=10,
                   command=lambda: self.pulse_btn("d")).grid(row=1, column=2, padx=4, pady=4)
        ttk.Button(grid, text="后退 S", width=10,
                   command=lambda: self.pulse_btn("s")).grid(row=2, column=1, padx=4, pady=4)

        idle_box = ttk.LabelFrame(frm, text="中值微调（μs）")
        idle_box.pack(fill=tk.X, pady=10)

        self._add_idle_row(idle_box, "A 前后中值", self.idle_a_var, "a")
        self._add_idle_row(idle_box, "B 左右中值", self.idle_b_var, "b")

        btns = ttk.Frame(idle_box)
        btns.pack(fill=tk.X, padx=8, pady=6)
        ttk.Checkbutton(
            btns, text="拖动时实时下发", variable=self.live_idle_var
        ).pack(side=tk.LEFT)
        ttk.Button(btns, text="读取板端", command=self.on_read_idle).pack(side=tk.RIGHT, padx=4)
        ttk.Button(btns, text="应用到板端", command=self.on_apply_idle).pack(side=tk.RIGHT, padx=4)
        ttk.Button(btns, text="保存本地", command=self.on_save_idle).pack(side=tk.RIGHT, padx=4)

        ttk.Label(
            idle_box,
            text="中值只用于把 A/B 脉宽换算成 UART 指令，保存在板子内存里，重启后恢复默认。点保存本地写入 idle_config.json。",
            wraplength=420,
        ).pack(anchor=tk.W, padx=8, pady=(0, 6))

        self.cmd_var = tk.StringVar(value=f"当前指令: {self.client.idle_cmd()}")
        ttk.Label(frm, textvariable=self.cmd_var).pack(anchor=tk.W, pady=4)

    def _add_idle_row(self, parent: ttk.LabelFrame, title: str, var: tk.IntVar, which: str) -> None:
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, padx=8, pady=4)
        ttk.Label(row, text=title, width=12).pack(side=tk.LEFT)
        ttk.Button(row, text="-5", width=3, command=lambda: self.nudge_idle(which, -5)).pack(side=tk.LEFT)
        ttk.Button(row, text="-1", width=3, command=lambda: self.nudge_idle(which, -1)).pack(side=tk.LEFT, padx=2)
        spin = ttk.Spinbox(
            row,
            from_=PULSE_MIN,
            to=PULSE_MAX,
            textvariable=var,
            width=7,
            command=self.on_idle_var_changed,
        )
        spin.pack(side=tk.LEFT, padx=4)
        spin.bind("<Return>", lambda _e: self.on_idle_var_changed())
        spin.bind("<FocusOut>", lambda _e: self.on_idle_var_changed())
        ttk.Button(row, text="+1", width=3, command=lambda: self.nudge_idle(which, 1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="+5", width=3, command=lambda: self.nudge_idle(which, 5)).pack(side=tk.LEFT)

    def _sync_idle_from_ui(self) -> tuple[int, int]:
        a = clamp_pulse(self.idle_a_var.get())
        b = clamp_pulse(self.idle_b_var.get())
        self.idle_a_var.set(a)
        self.idle_b_var.set(b)
        self.client.set_idle(a, b)
        return a, b

    def nudge_idle(self, which: str, delta: int) -> None:
        if which == "a":
            self.idle_a_var.set(clamp_pulse(self.idle_a_var.get() + delta))
        else:
            self.idle_b_var.set(clamp_pulse(self.idle_b_var.get() + delta))
        self.on_idle_var_changed()

    def on_idle_var_changed(self) -> None:
        self._sync_idle_from_ui()
        if not self.live_idle_var.get():
            return
        if self._idle_apply_job is not None:
            self.after_cancel(self._idle_apply_job)
        self._idle_apply_job = self.after(120, self._debounced_apply_idle)

    def _debounced_apply_idle(self) -> None:
        self._idle_apply_job = None
        self.client.set_host(self.ip_var.get(), PORT)
        reply = self.client.apply_idle_to_board()
        self.status_var.set(f"中值 -> {reply}")

    def on_apply_idle(self) -> None:
        self._sync_idle_from_ui()
        self.client.set_host(self.ip_var.get(), PORT)
        reply = self.client.apply_idle_to_board()
        self.status_var.set(f"应用中值 -> {reply}")

    def on_read_idle(self) -> None:
        self.client.set_host(self.ip_var.get(), PORT)
        reply = self.client.get_board_idle()
        match = re.search(r"A(\d+)B(\d+)", reply)
        if match:
            a = clamp_pulse(int(match.group(1)))
            b = clamp_pulse(int(match.group(2)))
            self.idle_a_var.set(a)
            self.idle_b_var.set(b)
            self.client.set_idle(a, b)
        self.status_var.set(f"读取中值 -> {reply}")

    def on_save_idle(self) -> None:
        a, b = self._sync_idle_from_ui()
        save_idle_config(a, b)
        self.status_var.set(f"已保存本地 {CONFIG_PATH.name}: A={a} B={b}")

    def on_connect(self) -> None:
        self.client.set_host(self.ip_var.get(), PORT)
        reply = self.client.ping()
        self.status_var.set(f"PING -> {reply}")
        if self.client.connected:
            self.on_read_idle()
            self.on_apply_idle()

    def on_stop(self) -> None:
        self.client.set_host(self.ip_var.get(), PORT)
        self._sync_idle_from_ui()
        reply = self.client.stop()
        self.status_var.set(f"STOP -> {reply}")

    def pulse_btn(self, key: str) -> None:
        self.client.set_host(self.ip_var.get(), PORT)
        self.client.set_key(key, True)
        self.after(350, lambda: self.client.set_key(key, False))

    def _is_typing_widget(self, widget: object) -> bool:
        return isinstance(widget, (ttk.Entry, ttk.Spinbox, tk.Entry, tk.Spinbox))

    def on_key_press(self, event: tk.Event) -> None:
        if self._is_typing_widget(event.widget):
            return
        key = event.keysym.lower()
        mapping = {"w": "w", "s": "s", "a": "a", "d": "d",
                   "up": "w", "down": "s", "left": "a", "right": "d"}
        if key in mapping:
            self.client.set_host(self.ip_var.get(), PORT)
            self.client.set_key(mapping[key], True)
        elif key in ("space", "escape"):
            self.on_stop()

    def on_key_release(self, event: tk.Event) -> None:
        if self._is_typing_widget(event.widget):
            return
        key = event.keysym.lower()
        mapping = {"w": "w", "s": "s", "a": "a", "d": "d",
                   "up": "w", "down": "s", "left": "a", "right": "d"}
        if key in mapping:
            self.client.set_key(mapping[key], False)

    def refresh_status(self) -> None:
        cmd = self.client.build_cmd()
        link = "在线" if self.client.connected else "离线"
        reply = self.client.last_reply or "-"
        a, b = self.client.get_idle()
        self.cmd_var.set(f"当前指令: {cmd}   中值 A={a} B={b}")
        if self.client.addr:
            self.status_var.set(f"{link}  {self.client.addr[0]}:{PORT}  应答: {reply}")
        self.after(100, self.refresh_status)

    def on_close(self) -> None:
        a, b = self._sync_idle_from_ui()
        try:
            save_idle_config(a, b)
        except OSError:
            pass
        self.client.close()
        self.destroy()


def main() -> None:
    App().mainloop()


if __name__ == "__main__":
    main()
