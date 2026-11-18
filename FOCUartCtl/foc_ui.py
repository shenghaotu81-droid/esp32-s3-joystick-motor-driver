"""FOC 控制板图形界面。

选择串口并连接后，按设定频率重复发送当前转向、速度。
左侧指令垫按摇杆工作：按住跟随鼠标，松开回到中心。滑条和方向键会保持当前值。空格和「停车」立即发零速帧。
关闭窗口时也会先发一帧停车再关串口。
"""

from __future__ import annotations

import ctypes
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from foc_uart import (
    DEFAULT_BAUD,
    VALUE_LIMIT,
    FocUart,
    clamp_i16,
    decode_frame,
    encode_frame,
    format_frame,
    run_self_test,
)

BAUD_CHOICES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
EDITABLE = {"TEntry", "TCombobox", "TSpinbox", "Spinbox", "Entry", "Text"}

BG = "#f3f5f8"
CARD = "#ffffff"
LINE = "#d8dee6"
MUTED = "#5c6773"
ACCENT = "#1f6feb"
OK = "#1a7f37"
DANGER = "#d1242f"
FORWARD = "#1f6feb"
REVERSE = "#d97706"


def _enable_dpi() -> None:
    if sys.platform != "win32":
        return
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def _port_labels() -> list[str]:
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise SystemExit("缺少 pyserial，请先执行: pip install -r requirements.txt") from exc
    labels = []
    for port in list_ports.comports():
        desc = port.description or ""
        if desc and desc.upper() not in port.device.upper():
            labels.append(f"{port.device}  {desc}")
        else:
            labels.append(port.device)
    return labels


class FocApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("FOC 控制板")
        self.root.configure(bg=BG)
        self.root.minsize(820, 680)

        self.font = ("Microsoft YaHei UI", 10)
        self.font_bold = ("Microsoft YaHei UI", 10, "bold")
        self.title_font = ("Microsoft YaHei UI", 18, "bold")
        self.mono = ("Consolas", 16)
        self.big = ("Consolas", 20, "bold")
        self.small = ("Microsoft YaHei UI", 9)
        self.root.option_add("*Font", self.font)

        self.link: FocUart | None = None
        self._steer = 0
        self._speed = 0
        self._count = 0
        self._connected = False
        self._auto = True
        self._rate_hz = 20.0
        self._step = 50
        self._updating = False
        self._ignore_lost = False
        self._handling_fault = False
        self._pad_held = False
        self._alive = True
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._uiq: queue.Queue = queue.Queue()
        self._last_push = 0.0

        self._build()
        self._bind_keys()
        self._refresh_ports()
        self._apply(0, 0, send=False)
        self._log("选择串口后点「连接」。方向键调节，空格停车。关闭窗口时会发送零速帧。")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(50, self._poll)
        self._fit_window()
        self.root.focus_set()

    def _fit_window(self) -> None:
        self.root.update_idletasks()
        width = max(880, self.root.winfo_reqwidth())
        height = max(680, self.root.winfo_reqheight())
        screen_w = self.root.winfo_screenwidth()
        screen_h = self.root.winfo_screenheight()
        width = min(width, max(820, screen_w - 40))
        height = min(height, max(680, screen_h - 80))
        self.root.geometry(f"{width}x{height}")

    def _build(self) -> None:
        style = ttk.Style()
        if "vista" in style.theme_names():
            style.theme_use("vista")
        style.configure("TFrame", background=BG)
        style.configure("Card.TFrame", background=CARD)
        style.configure("TLabel", background=BG, foreground="#1f2328")
        style.configure("Card.TLabel", background=CARD, foreground="#1f2328")
        style.configure("Muted.TLabel", background=BG, foreground=MUTED)
        style.configure("CardMuted.TLabel", background=CARD, foreground=MUTED)
        style.configure("TCheckbutton", background=BG)
        style.configure("Card.TCheckbutton", background=CARD)
        style.configure("TButton", padding=(10, 6))

        outer = ttk.Frame(self.root, padding=(18, 16, 18, 14))
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(3, weight=1)

        header = ttk.Frame(outer)
        header.grid(row=0, column=0, sticky="ew")
        ttk.Label(header, text="FOC 控制板", font=self.title_font).pack(side="left")
        self.status_var = tk.StringVar(value="●  未连接")
        self.status_label = tk.Label(
            header,
            textvariable=self.status_var,
            bg=BG,
            fg=MUTED,
            font=self.font_bold,
        )
        self.status_label.pack(side="right")
        ttk.Label(
            outer,
            text="8 字节小端帧  ·  帧头 0xABCD  ·  转向左负右正  ·  速度后负前正  ·  范围 ±1000",
            style="Muted.TLabel",
        ).grid(row=1, column=0, sticky="w", pady=(2, 12))

        conn = ttk.Frame(outer)
        conn.grid(row=2, column=0, sticky="ew", pady=(0, 12))
        self._build_connection(conn)

        body = ttk.Frame(outer)
        body.grid(row=3, column=0, sticky="nsew")
        body.columnconfigure(0, weight=1)
        body.rowconfigure(2, weight=1)
        self._build_control(body)
        self._build_log(body)

    def _build_connection(self, parent: ttk.Frame) -> None:
        parent.columnconfigure(1, weight=1)
        ttk.Label(parent, text="串口").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(parent, textvariable=self.port_var, width=18)
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=(6, 8))

        self.refresh_btn = ttk.Button(parent, text="刷新", command=self._refresh_ports)
        self.refresh_btn.grid(row=0, column=2)

        ttk.Label(parent, text="波特率").grid(row=0, column=3, padx=(14, 0))
        self.baud_var = tk.StringVar(value=str(DEFAULT_BAUD))
        self.baud_combo = ttk.Combobox(
            parent,
            textvariable=self.baud_var,
            width=10,
            values=[str(item) for item in BAUD_CHOICES],
        )
        self.baud_combo.grid(row=0, column=4, padx=(6, 8))

        self.link_btn = ttk.Button(parent, text="连接", command=self._toggle_link)
        self.link_btn.grid(row=0, column=5)

    def _build_control(self, parent: ttk.Frame) -> None:
        card = tk.Frame(parent, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        card.grid(row=0, column=0, sticky="ew", pady=(0, 12))

        inner = tk.Frame(card, bg=CARD)
        inner.pack(fill="both", expand=True, padx=16, pady=14)

        left = tk.Frame(inner, bg=CARD)
        left.pack(side="left", anchor="n")

        tk.Label(left, text="指令垫", bg=CARD, fg="#1f2328", font=self.font_bold).pack(anchor="w")
        tk.Label(
            left,
            text="按住拖动，松开回中。横轴转向，纵轴速度。",
            bg=CARD,
            fg=MUTED,
            font=self.small,
        ).pack(anchor="w", pady=(0, 8))

        self.canvas = tk.Canvas(
            left,
            width=280,
            height=280,
            bg=CARD,
            highlightthickness=0,
            cursor="crosshair",
        )
        self.canvas.pack()
        self.canvas.bind("<ButtonPress-1>", self._on_pad_press)
        self.canvas.bind("<B1-Motion>", self._on_pad)
        self.canvas.bind("<ButtonRelease-1>", self._on_pad_release)

        tk.Label(
            left,
            text="方向键调节   ·   空格停车",
            bg=CARD,
            fg=MUTED,
            font=self.small,
        ).pack(anchor="w", pady=(8, 0))

        right = tk.Frame(inner, bg=CARD)
        right.pack(side="left", fill="both", expand=True, padx=(22, 0))

        self.steer_var = tk.StringVar(value="0")
        self.speed_var = tk.StringVar(value="0")
        self.steer_var.trace_add("write", self._on_steer_var)
        self.speed_var.trace_add("write", self._on_speed_var)

        self._build_axis(
            right,
            title="转向",
            hint="左转为负，右转为正",
            variable=self.steer_var,
            command=self._on_steer_scale,
            attr="steer_scale",
        )
        self._build_axis(
            right,
            title="速度",
            hint="后退为负，前进为正",
            variable=self.speed_var,
            command=self._on_speed_scale,
            attr="speed_scale",
        )

        actions = tk.Frame(right, bg=CARD)
        actions.pack(fill="x", pady=(16, 0))

        self.auto_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            actions,
            text="周期发送",
            variable=self.auto_var,
            command=self._on_auto,
            style="Card.TCheckbutton",
        ).pack(side="left")

        tk.Label(actions, text="频率", bg=CARD).pack(side="left", padx=(12, 4))
        self.rate_var = tk.StringVar(value="20")
        self.rate_var.trace_add("write", self._on_rate)
        ttk.Spinbox(
            actions,
            from_=1,
            to=200,
            width=5,
            textvariable=self.rate_var,
            command=self._on_rate,
        ).pack(side="left")
        tk.Label(actions, text="Hz", bg=CARD, fg=MUTED).pack(side="left", padx=(4, 12))

        tk.Label(actions, text="步进", bg=CARD).pack(side="left", padx=(0, 4))
        self.step_var = tk.StringVar(value="50")
        self.step_var.trace_add("write", self._on_step)
        ttk.Spinbox(
            actions,
            from_=1,
            to=VALUE_LIMIT,
            width=5,
            textvariable=self.step_var,
            command=self._on_step,
        ).pack(side="left")

        self.send_btn = ttk.Button(actions, text="发送当前帧", command=self._send_clicked, state="disabled")
        self.send_btn.pack(side="right")

        self.stop_btn = tk.Button(
            right,
            text="停车",
            command=self.stop,
            bg=DANGER,
            fg="white",
            activebackground="#a40e1c",
            activeforeground="white",
            relief="flat",
            font=("Microsoft YaHei UI", 12, "bold"),
            padx=8,
            pady=8,
            cursor="hand2",
        )
        self.stop_btn.pack(fill="x", pady=(14, 0))

        preview = tk.Frame(right, bg=CARD)
        preview.pack(fill="x", pady=(14, 0))
        tk.Label(preview, text="当前帧", bg=CARD, fg=MUTED, font=self.small).pack(anchor="w")
        self.frame_var = tk.StringVar()
        frame_entry = ttk.Entry(preview, textvariable=self.frame_var, state="readonly", font=self.mono)
        frame_entry.pack(fill="x", pady=(4, 0))
        self.detail_var = tk.StringVar()
        tk.Label(
            preview,
            textvariable=self.detail_var,
            bg=CARD,
            fg=MUTED,
            font=self.small,
            anchor="w",
        ).pack(fill="x", pady=(6, 0))
        self.count_var = tk.StringVar(value="尚未发送")
        tk.Label(preview, textvariable=self.count_var, bg=CARD, fg="#1f2328", font=self.font).pack(anchor="w", pady=(4, 0))

    def _build_axis(
        self,
        parent: tk.Frame,
        title: str,
        hint: str,
        variable: tk.StringVar,
        command,
        attr: str,
    ) -> None:
        block = tk.Frame(parent, bg=CARD)
        block.pack(fill="x", pady=(0, 10))

        head = tk.Frame(block, bg=CARD)
        head.pack(fill="x")
        tk.Label(head, text=title, bg=CARD, font=self.font_bold).pack(side="left")
        tk.Label(head, text=hint, bg=CARD, fg=MUTED, font=self.small).pack(side="left", padx=(8, 0))
        value = tk.Label(head, textvariable=variable, bg=CARD, fg=ACCENT, font=self.big)
        value.pack(side="right")

        scale = ttk.Scale(
            block,
            from_=-VALUE_LIMIT,
            to=VALUE_LIMIT,
            orient="horizontal",
            command=command,
        )
        scale.pack(fill="x", pady=(6, 2))
        setattr(self, attr, scale)

        steps = tk.Frame(block, bg=CARD)
        steps.pack(fill="x", pady=(2, 0))
        axis = "steer" if attr == "steer_scale" else "speed"
        for text, delta in (("-100", -100), ("-10", -10), ("归零", None), ("+10", 10), ("+100", 100)):
            ttk.Button(
                steps,
                text=text,
                width=6,
                command=lambda d=delta, name=axis: self._bump(name, d),
            ).pack(side="left", padx=(0, 6))

    def _build_log(self, parent: ttk.Frame) -> None:
        head = ttk.Frame(parent)
        head.grid(row=1, column=0, sticky="ew")
        ttk.Label(head, text="日志", font=self.font_bold).pack(side="left", pady=(0, 6))
        ttk.Button(head, text="清空", command=self._clear_log).pack(side="right")
        ttk.Button(head, text="帧格式自检", command=self._self_test).pack(side="right", padx=(0, 8))

        wrap = tk.Frame(parent, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        wrap.grid(row=2, column=0, sticky="nsew")
        parent.rowconfigure(2, weight=1, minsize=140)

        self.log = tk.Text(
            wrap,
            height=6,
            bg=CARD,
            fg="#1f2328",
            relief="flat",
            font=("Microsoft YaHei UI", 9),
            padx=10,
            pady=8,
            wrap="word",
            state="disabled",
        )
        scroll = ttk.Scrollbar(wrap, command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.log.pack(side="left", fill="both", expand=True)

    def _bind_keys(self) -> None:
        sequences = ("<Up>", "<Down>", "<Left>", "<Right>", "<space>")
        for seq in sequences:
            self.root.bind_all(seq, self._on_key)
            self.steer_scale.bind(seq, self._on_key)
            self.speed_scale.bind(seq, self._on_key)

    def _on_key(self, event: tk.Event) -> str | None:
        if event.widget.winfo_class() in EDITABLE:
            return None
        if event.keysym == "space" and event.widget.winfo_class() in {"TButton", "Button"}:
            return None
        step = self._step
        if event.keysym == "Up":
            self._apply(self._steer, self._speed + step, send=True)
        elif event.keysym == "Down":
            self._apply(self._steer, self._speed - step, send=True)
        elif event.keysym == "Left":
            self._apply(self._steer - step, self._speed, send=True)
        elif event.keysym == "Right":
            self._apply(self._steer + step, self._speed, send=True)
        elif event.keysym == "space":
            self.stop()
        else:
            return None
        return "break"

    def _refresh_ports(self) -> None:
        try:
            labels = _port_labels()
        except SystemExit as exc:
            messagebox.showerror("缺少依赖", str(exc))
            return
        self.port_combo.configure(values=labels)
        current = self.port_var.get().strip()
        if not current and labels:
            self.port_var.set(labels[0])
        if not self._connected:
            if labels:
                self.status_var.set("●  未连接")
            else:
                self.status_var.set("●  未连接  ·  未发现串口")
            self.status_label.configure(fg=MUTED)
        self._log("未发现串口" if not labels else "串口：" + "，".join(labels))

    def _selected_port(self) -> str:
        text = self.port_var.get().strip()
        return text.split()[0] if text else ""

    def _selected_baud(self) -> int:
        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            baud = 0
        if baud <= 0:
            raise ValueError("波特率必须是正整数")
        return baud

    def _toggle_link(self) -> None:
        if self._connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self) -> None:
        if self._connected:
            return
        port = self._selected_port()
        if not port:
            messagebox.showwarning("未选择串口", "请选择或填写串口号，例如 COM3。")
            return
        try:
            baud = self._selected_baud()
        except ValueError as exc:
            messagebox.showwarning("波特率无效", str(exc))
            return
        link = FocUart(port, baud, write_timeout=1.0)
        try:
            link.open()
        except SystemExit as exc:
            messagebox.showerror("缺少依赖", str(exc))
            return
        except Exception as exc:
            messagebox.showerror("无法打开串口", str(exc))
            return

        self._stop_event.clear()
        self._ignore_lost = False
        self._count = 0
        self._last_push = 0.0
        with self._lock:
            self.link = link
        self._connected = True
        self._thread = threading.Thread(target=self._send_loop, name="foc-uart", daemon=True)
        self._thread.start()
        self._set_link_ui(True)
        self._log(f"已打开 {port}  {baud} 8N1")
        self._send_now()

    def disconnect(self, send_stop: bool = True) -> None:
        if not self._connected and self.link is None:
            return
        self._ignore_lost = True
        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        with self._lock:
            link = self.link
            self.link = None
            if link is not None and link.is_open:
                if send_stop:
                    try:
                        frame = link.send(0, 0)
                        self._steer = 0
                        self._speed = 0
                        self._log(f"已发送停车帧  {format_frame(frame)}")
                    except Exception as exc:
                        self._log(f"停车帧发送失败：{exc}")
                try:
                    link.close()
                except Exception as exc:
                    self._log(f"关闭串口失败：{exc}")
        self._connected = False
        self._thread = None
        if send_stop:
            self._sync_widgets()
            self._refresh_preview()
        self._set_link_ui(False)
        self._log("串口已关闭")

    def _set_link_ui(self, connected: bool) -> None:
        self.link_btn.configure(text="断开" if connected else "连接")
        self.send_btn.configure(state="normal" if connected else "disabled")
        combo_state = "disabled" if connected else "normal"
        self.port_combo.configure(state=combo_state)
        self.baud_combo.configure(state=combo_state)
        self.refresh_btn.configure(state="disabled" if connected else "normal")
        if connected:
            port = self._selected_port()
            self.status_var.set(f"●  已连接  {port}")
            self.status_label.configure(fg=OK)
        else:
            self.status_var.set("●  未连接")
            self.status_label.configure(fg=MUTED)

    def _send_loop(self) -> None:
        while not self._stop_event.is_set():
            if not self._auto:
                self._stop_event.wait(0.05)
                continue
            try:
                with self._lock:
                    if self._stop_event.is_set() or self.link is None or not self.link.is_open:
                        break
                    frame = self.link.send(self._steer, self._speed)
                    self._count += 1
                    count = self._count
            except Exception as exc:
                self._uiq.put(("lost", str(exc)))
                break
            now = time.monotonic()
            if now - self._last_push >= 0.1:
                self._last_push = now
                self._uiq.put(("live", frame, count))
            period = 1.0 / self._rate_hz if self._rate_hz > 0 else 0.05
            self._stop_event.wait(period)

    def _poll(self) -> None:
        try:
            while True:
                item = self._uiq.get_nowait()
                if item[0] == "live":
                    self._show_live(item[1], item[2])
                elif item[0] == "lost" and not self._ignore_lost and self._connected:
                    self._on_link_lost(item[1])
        except queue.Empty:
            pass
        if self._alive:
            self.root.after(50, self._poll)

    def _on_link_lost(self, message: str) -> None:
        if self._handling_fault or self._ignore_lost or not self._connected:
            return
        self._handling_fault = True
        try:
            self._log(f"串口异常：{message}")
            self.disconnect(send_stop=False)
            messagebox.showerror("串口异常", message)
        finally:
            self._handling_fault = False

    def _send_now(self) -> bytes | None:
        try:
            with self._lock:
                if self.link is None or not self.link.is_open:
                    return None
                frame = self.link.send(self._steer, self._speed)
                self._count += 1
                count = self._count
        except Exception as exc:
            self._on_link_lost(str(exc))
            return None
        self._show_live(frame, count)
        return frame

    def _send_clicked(self) -> None:
        frame = self._send_now()
        if frame is not None:
            self._log(f"发送  转向={self._steer}  速度={self._speed}  {format_frame(frame)}")

    def _show_live(self, frame: bytes, count: int) -> None:
        self.frame_var.set(format_frame(frame))
        self._set_detail(frame)
        self.count_var.set(f"已发送 {count} 帧")

    def _apply(self, steer: int, speed: int, send: bool | None = None) -> None:
        if self._updating:
            return
        steer = clamp_i16(int(round(steer)))
        speed = clamp_i16(int(round(speed)))
        changed = steer != self._steer or speed != self._speed
        self._steer = steer
        self._speed = speed
        self._sync_widgets()
        self._refresh_preview()
        if send is None:
            send = changed and self._connected and not self._auto
        if send and self._connected:
            self._send_now()

    def _sync_widgets(self) -> None:
        self._updating = True
        try:
            self.steer_scale.set(self._steer)
            self.speed_scale.set(self._speed)
            self.steer_var.set(str(self._steer))
            self.speed_var.set(str(self._speed))
        finally:
            self._updating = False
        self._draw_pad()

    def _refresh_preview(self) -> None:
        frame = encode_frame(self._steer, self._speed)
        self.frame_var.set(format_frame(frame))
        self._set_detail(frame)

    def _set_detail(self, frame: bytes) -> None:
        try:
            decoded = decode_frame(frame)
        except ValueError:
            self.detail_var.set("")
            return
        self.detail_var.set(
            f"帧头 0x{decoded['head']:04X}    转向 {decoded['steer']}    "
            f"速度 {decoded['speed']}    校验 0x{decoded['checksum']:04X}"
        )

    def _draw_pad(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        width = int(canvas["width"])
        height = int(canvas["height"])
        margin = 26
        x0, y0, x1, y1 = margin, margin, width - margin, height - margin
        cx = width / 2
        cy = height / 2
        canvas.create_rectangle(x0, y0, x1, y1, outline=LINE, width=2, fill="#fbfcfd")
        canvas.create_line(cx, y0, cx, y1, fill="#e6ebf0")
        canvas.create_line(x0, cy, x1, cy, fill="#e6ebf0")
        canvas.create_text(cx, y0 + 14, text="前进", fill=MUTED, font=self.small)
        canvas.create_text(cx, y1 - 14, text="后退", fill=MUTED, font=self.small)
        canvas.create_text(x0 + 12, cy, text="左转", fill=MUTED, font=self.small, anchor="w")
        canvas.create_text(x1 - 12, cy, text="右转", fill=MUTED, font=self.small, anchor="e")

        rx = (x1 - x0) / 2
        ry = (y1 - y0) / 2
        px = cx + (self._steer / VALUE_LIMIT) * rx
        py = cy - (self._speed / VALUE_LIMIT) * ry
        canvas.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, fill="#d0d7de", outline="")
        if self._steer == 0 and self._speed == 0:
            color = "#8b949e"
        elif self._speed >= 0:
            color = FORWARD
        else:
            color = REVERSE
        if self._steer != 0 or self._speed != 0:
            canvas.create_line(cx, cy, px, py, fill=color, width=3)
        radius = 9
        canvas.create_oval(
            px - radius,
            py - radius,
            px + radius,
            py + radius,
            fill=color,
            outline="white",
            width=2,
        )

    def _pad_box(self) -> tuple[float, float, float, float]:
        width = int(self.canvas["width"])
        height = int(self.canvas["height"])
        margin = 26
        return width / 2, height / 2, (width / 2 - margin), (height / 2 - margin)

    def _on_pad_press(self, event: tk.Event) -> None:
        self._pad_held = True
        self.canvas.grab_set()
        self._on_pad(event)

    def _on_pad_release(self, _event: tk.Event) -> None:
        if not self._pad_held:
            return
        self._pad_held = False
        try:
            self.canvas.grab_release()
        except tk.TclError:
            pass
        self._apply(0, 0, send=True)

    def _on_pad(self, event: tk.Event) -> None:
        if not self._pad_held:
            return
        cx, cy, rx, ry = self._pad_box()
        if rx <= 0 or ry <= 0:
            return
        steer = round((event.x - cx) / rx * VALUE_LIMIT)
        speed = round((cy - event.y) / ry * VALUE_LIMIT)
        self._apply(steer, speed)

    def _on_steer_scale(self, value: str) -> None:
        if self._updating:
            return
        self._apply(float(value), self._speed)

    def _on_speed_scale(self, value: str) -> None:
        if self._updating:
            return
        self._apply(self._steer, float(value))

    def _on_steer_var(self, *_args) -> None:
        self._on_typed(self.steer_var, "steer")

    def _on_speed_var(self, *_args) -> None:
        self._on_typed(self.speed_var, "speed")

    def _on_typed(self, variable: tk.StringVar, axis: str) -> None:
        if self._updating:
            return
        text = variable.get().strip()
        if text in ("", "-", "+"):
            return
        try:
            value = int(text)
        except ValueError:
            return
        if axis == "steer":
            self._apply(value, self._speed)
        else:
            self._apply(self._steer, value)

    def _bump(self, axis: str, delta: int | None) -> None:
        if axis == "steer":
            steer = 0 if delta is None else self._steer + delta
            self._apply(steer, self._speed, send=True)
        else:
            speed = 0 if delta is None else self._speed + delta
            self._apply(self._steer, speed, send=True)

    def _on_auto(self) -> None:
        self._auto = bool(self.auto_var.get())
        self._log("周期发送已打开" if self._auto else "周期发送已关闭，改变指令或点「发送当前帧」时才发送")

    def _on_rate(self, *_args) -> None:
        try:
            value = float(self.rate_var.get().strip())
        except ValueError:
            return
        if value <= 0:
            return
        self._rate_hz = min(200.0, max(1.0, value))

    def _on_step(self, *_args) -> None:
        try:
            value = int(float(self.step_var.get().strip()))
        except ValueError:
            return
        if value <= 0:
            return
        self._step = min(VALUE_LIMIT, value)

    def stop(self) -> None:
        self._apply(0, 0, send=True)
        self._log("已停车")

    def _self_test(self) -> None:
        import contextlib
        import io

        buffer = io.StringIO()
        try:
            with contextlib.redirect_stdout(buffer):
                run_self_test()
        except Exception as exc:
            messagebox.showerror("自检失败", str(exc))
            self._log(f"自检失败：{exc}")
            return
        self._log(buffer.getvalue().strip())

    def _log(self, text: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.log.configure(state="normal")
        self.log.insert("end", f"{stamp}  {text}\n")
        line_count = int(self.log.index("end-1c").split(".")[0])
        if line_count > 200:
            self.log.delete("1.0", f"{line_count - 200}.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _clear_log(self) -> None:
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def _on_close(self) -> None:
        self._alive = False
        if self._pad_held:
            self._pad_held = False
            try:
                self.canvas.grab_release()
            except tk.TclError:
                pass
        if self._connected:
            self.disconnect()
        self.root.destroy()


def main() -> None:
    _enable_dpi()
    root = tk.Tk()
    FocApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
