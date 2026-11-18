"""FOC 控制板串口通信。

帧格式：4 组 uint16，小端（低字节在前），共 8 字节。

    偏移  字段    说明
    0     帧头    固定 0xABCD
    2     转向    int16，左转为负、右转为正，范围 -0x3E8 ~ 0x3E8
    4     速度    int16，后退为负、前进为正，范围 -0x3E8 ~ 0x3E8
    6     校验    前三组按位异或：帧头 ^ 转向 ^ 速度

有符号值按 int16 补码写入对应 uint16。默认串口参数：115200 8N1。

不带参数运行本文件时打开图形界面；带参数时仍走原来的命令行。
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from typing import Iterable

FRAME_HEAD = 0xABCD
VALUE_LIMIT = 0x3E8  # 1000
FRAME_SIZE = 8
DEFAULT_BAUD = 115200


def clamp_i16(value: int, limit: int = VALUE_LIMIT) -> int:
    """把整数限制在 [-limit, limit]，且必须能放进 int16。"""
    if value < -limit:
        return -limit
    if value > limit:
        return limit
    return value


def to_u16(value: int) -> int:
    """int16 补码转为 uint16 位型。"""
    if value < -0x8000 or value > 0x7FFF:
        raise ValueError(f"超出 int16 范围: {value}")
    return value & 0xFFFF


def from_u16(value: int) -> int:
    """uint16 位型还原为 int16。"""
    value &= 0xFFFF
    if value >= 0x8000:
        return value - 0x10000
    return value


def checksum(head: int, steer_u16: int, speed_u16: int) -> int:
    """前三组 uint16 的异或校验。"""
    return (head ^ steer_u16 ^ speed_u16) & 0xFFFF


def encode_frame(steer: int, speed: int) -> bytes:
    """编码一帧。转向、速度会被限制在 ±0x3E8。"""
    steer = clamp_i16(int(steer))
    speed = clamp_i16(int(speed))
    steer_u16 = to_u16(steer)
    speed_u16 = to_u16(speed)
    chk = checksum(FRAME_HEAD, steer_u16, speed_u16)
    return struct.pack("<HHHH", FRAME_HEAD, steer_u16, speed_u16, chk)


def decode_frame(data: bytes) -> dict:
    """解码一帧。长度不足或校验失败时抛出 ValueError。"""
    if len(data) < FRAME_SIZE:
        raise ValueError(f"帧长度不足: {len(data)} < {FRAME_SIZE}")
    head, steer_u16, speed_u16, chk = struct.unpack("<HHHH", data[:FRAME_SIZE])
    expect = checksum(head, steer_u16, speed_u16)
    if head != FRAME_HEAD:
        raise ValueError(f"帧头错误: 0x{head:04X}")
    if chk != expect:
        raise ValueError(f"校验失败: 收到 0x{chk:04X}，期望 0x{expect:04X}")
    return {
        "head": head,
        "steer": from_u16(steer_u16),
        "speed": from_u16(speed_u16),
        "checksum": chk,
        "raw": data[:FRAME_SIZE],
    }


def format_frame(frame: bytes) -> str:
    """把 8 字节帧格式化成十六进制，便于对照串口助手。"""
    return " ".join(f"{byte:02X}" for byte in frame)


class FocUart:
    """FOC 控制板串口。参数固定为 8 数据位、无校验、1 停止位。"""

    def __init__(
        self,
        port: str,
        baudrate: int = DEFAULT_BAUD,
        timeout: float = 0.2,
        write_timeout: float | None = None,
    ):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.write_timeout = write_timeout
        self._ser = None

    def open(self) -> None:
        try:
            import serial
        except ImportError as exc:
            raise SystemExit("缺少 pyserial，请先执行: pip install -r requirements.txt") from exc
        self._ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout,
            write_timeout=self.write_timeout,
        )

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def __enter__(self) -> "FocUart":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def send(self, steer: int, speed: int) -> bytes:
        """发送一帧并返回实际写出的字节。"""
        if not self.is_open:
            raise RuntimeError("串口未打开")
        frame = encode_frame(steer, speed)
        self._ser.write(frame)
        self._ser.flush()
        return frame

    def read_available(self) -> bytes:
        """读出当前缓冲区里的回包（控制板无应答时返回空）。"""
        if not self.is_open:
            raise RuntimeError("串口未打开")
        waiting = self._ser.in_waiting
        if waiting <= 0:
            return b""
        return self._ser.read(waiting)


def list_ports() -> list[str]:
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise SystemExit("缺少 pyserial，请先执行: pip install -r requirements.txt") from exc
    return [port.device for port in list_ports.comports()]


def run_self_test() -> None:
    """不打开串口，核对编码、小端和校验。"""
    cases = [
        (0, 0, bytes.fromhex("CD AB 00 00 00 00 CD AB")),
        (0x3E8, 0, bytes.fromhex("CD AB E8 03 00 00 25 A8")),
        (-0x3E8, 0, bytes.fromhex("CD AB 18 FC 00 00 D5 57")),
        (0, 0x3E8, bytes.fromhex("CD AB 00 00 E8 03 25 A8")),
        (0, -0x3E8, bytes.fromhex("CD AB 00 00 18 FC D5 57")),
        (0x1F4, 0x3E8, bytes.fromhex("CD AB F4 01 E8 03 D1 A9")),
        (-500, -1000, bytes.fromhex("CD AB 0C FE 18 FC D9 A9")),
    ]
    for steer, speed, expect in cases:
        frame = encode_frame(steer, speed)
        decoded = decode_frame(frame)
        if frame != expect:
            raise AssertionError(
                f"编码不符 steer={steer} speed={speed}: {format_frame(frame)} != {format_frame(expect)}"
            )
        if decoded["steer"] != clamp_i16(steer) or decoded["speed"] != clamp_i16(speed):
            raise AssertionError(f"解码不符: {decoded}")
        # 低字节必须在前
        if frame[0] != 0xCD or frame[1] != 0xAB:
            raise AssertionError("帧头不是小端")
    overflow = encode_frame(5000, -5000)
    decoded = decode_frame(overflow)
    if decoded["steer"] != VALUE_LIMIT or decoded["speed"] != -VALUE_LIMIT:
        raise AssertionError(f"限幅失败: {decoded}")
    try:
        decode_frame(bytes.fromhex("CD AB 00 00 00 00 00 00"))
    except ValueError:
        pass
    else:
        raise AssertionError("错误校验未被拒绝")
    print("自检通过")
    for steer, speed, expect in cases:
        print(f"  转向={steer:6d}  速度={speed:6d}  {format_frame(expect)}")


def send_loop(link: FocUart, steer: int, speed: int, rate_hz: float, duration: float | None) -> None:
    """按固定频率重复发送同一帧。duration 为 None 时一直发送，Ctrl+C 结束。"""
    period = 1.0 / rate_hz
    start = time.monotonic()
    count = 0
    try:
        while True:
            frame = link.send(steer, speed)
            count += 1
            reply = link.read_available()
            extra = f"  回包 {format_frame(reply)}" if reply else ""
            print(f"\r已发送 {count:6d} 帧  {format_frame(frame)}{extra}", end="", flush=True)
            if duration is not None and (time.monotonic() - start) >= duration:
                break
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        # 退出前发一帧零速，避免电机保持最后指令
        stop = link.send(0, 0)
        print(f"已发送停车帧  {format_frame(stop)}")


def _read_key() -> str | None:
    """Windows 下读一个按键。方向键返回 up/down/left/right。"""
    import msvcrt

    if not msvcrt.kbhit():
        return None
    ch = msvcrt.getwch()
    if ch in ("\x00", "\xe0"):
        code = msvcrt.getwch()
        return {"H": "up", "P": "down", "K": "left", "M": "right"}.get(code)
    return ch


def run_interactive(link: FocUart, rate_hz: float, step: int) -> None:
    """方向键调速调向，空格停车，q 退出。按 rate_hz 周期重发当前指令。"""
    if sys.platform != "win32":
        raise SystemExit("交互模式目前只支持 Windows 控制台")

    steer = 0
    speed = 0
    period = 1.0 / rate_hz
    next_send = 0.0
    print("交互控制：↑前进  ↓后退  ←左转  →右转  空格停车  q 退出")
    print(f"步进 {step}，发送频率 {rate_hz:g} Hz，范围 ±{VALUE_LIMIT}")
    try:
        while True:
            key = _read_key()
            changed = False
            if key == "q" or key == "Q" or key == "\x03":
                break
            if key == " ":
                steer, speed, changed = 0, 0, True
            elif key == "up":
                speed = clamp_i16(speed + step)
                changed = True
            elif key == "down":
                speed = clamp_i16(speed - step)
                changed = True
            elif key == "left":
                steer = clamp_i16(steer - step)
                changed = True
            elif key == "right":
                steer = clamp_i16(steer + step)
                changed = True
            now = time.monotonic()
            if changed or now >= next_send:
                frame = link.send(steer, speed)
                next_send = now + period
                print(
                    f"\r转向={steer:5d}  速度={speed:5d}  {format_frame(frame)}",
                    end="",
                    flush=True,
                )
            else:
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        stop = link.send(0, 0)
        print(f"已发送停车帧  {format_frame(stop)}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="FOC 控制板串口通信。帧为 4 个小端 uint16：0xABCD、转向、速度、异或校验。"
    )
    parser.add_argument("--port", help="串口号，例如 COM3")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="波特率，默认 115200")
    parser.add_argument("--steer", type=int, default=0, help="转向，左负右正，范围 -1000~1000")
    parser.add_argument("--speed", type=int, default=0, help="速度，后负前正，范围 -1000~1000")
    parser.add_argument("--rate", type=float, default=0, help="重复发送频率 Hz，0 表示只发一帧")
    parser.add_argument("--duration", type=float, default=None, help="重复发送的秒数，省略则直到 Ctrl+C")
    parser.add_argument("--interactive", action="store_true", help="方向键交互控制")
    parser.add_argument("--step", type=int, default=50, help="交互模式每次按键的步进")
    parser.add_argument("--list", action="store_true", help="列出本机串口")
    parser.add_argument("--self-test", action="store_true", help="校验帧编码，不打开串口")
    return parser


def main(argv: Iterable[str] | None = None) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else None)
    if args.self_test:
        run_self_test()
        return 0
    if args.list:
        ports = list_ports()
        if not ports:
            print("未发现串口")
        else:
            for name in ports:
                print(name)
        return 0
    if not args.port:
        build_parser().error("请用 --port 指定串口，或使用 --list / --self-test")

    with FocUart(args.port, args.baud) as link:
        print(f"已打开 {args.port}  {args.baud} 8N1")
        if args.interactive:
            run_interactive(link, rate_hz=args.rate or 20.0, step=args.step)
            return 0
        if args.rate > 0:
            send_loop(link, args.steer, args.speed, args.rate, args.duration)
            return 0
        frame = link.send(args.steer, args.speed)
        print(f"已发送  转向={clamp_i16(args.steer)}  速度={clamp_i16(args.speed)}")
        print(format_frame(frame))
        time.sleep(link.timeout)
        reply = link.read_available()
        if reply:
            print(f"回包  {format_frame(reply)}")
    return 0


def _launch_ui() -> int:
    try:
        from foc_ui import main as ui_main
    except Exception as exc:
        print(f"无法启动界面: {exc}")
        return 1
    ui_main()
    return 0


if __name__ == "__main__":
    if len(sys.argv) == 1:
        sys.exit(_launch_ui())
    sys.exit(main())
