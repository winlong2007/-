"""Interactive PC controller for the trans 3508 pixel-error test."""

import argparse
import math
import struct
import sys


SOF = 0x5A
DATA_LENGTH = 9
PACKET_ID = 0x04
BAUDRATE = 460800
FOCAL_LENGTH_PX = 1706.0
MIN_YAW_ERROR_PX = -640.0
MAX_YAW_ERROR_PX = 640.0

CMD_STOP = 0
CMD_CORRECT = 2


def crc8(data: bytes) -> int:
    value = 0xFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ 0x8C if value & 1 else value >> 1
    return value


def crc16(data: bytes) -> int:
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ 0x8408 if value & 1 else value >> 1
    return value


def build_frame(sequence: int, command: int, yaw_error_px: float) -> bytes:
    frame = bytearray(
        struct.pack(
            "<BBBBIBfH",
            SOF,
            DATA_LENGTH,
            PACKET_ID,
            0,
            sequence,
            command,
            yaw_error_px,
            0,
        )
    )
    frame[3] = crc8(frame[:3])
    struct.pack_into("<H", frame, 13, crc16(frame[:13]))
    return bytes(frame)


class Controller:
    def __init__(self, serial_port):
        self.serial_port = serial_port
        self.sequence = 0

    def send(self, command: int, yaw_error_px: float = 0.0) -> int:
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        frame = build_frame(self.sequence, command, yaw_error_px)
        written = self.serial_port.write(frame)
        if written != len(frame):
            raise OSError(f"short serial write: {written}/{len(frame)} bytes")
        return self.sequence


def main() -> int:
    parser = argparse.ArgumentParser(description="trans 3508 pixel-error correction test")
    parser.add_argument("--port", required=True, help="COM port or /dev/ttyACM device")
    args = parser.parse_args()

    try:
        import serial
    except ImportError:
        print("缺少 pyserial，请先安装: python -m pip install pyserial", file=sys.stderr)
        return 1

    try:
        serial_port = serial.Serial(args.port, BAUDRATE, timeout=0, write_timeout=0.2)
    except Exception as error:
        print(f"无法打开串口 {args.port}: {error}", file=sys.stderr)
        return 1

    controller = Controller(serial_port)
    print("输入 yaw_error 像素差(-640~640)，s停止，q退出。每次输入只发送一帧。")
    stop_sent = False

    try:
        while True:
            command = input("> ").strip().lower()
            if command == "s":
                sequence = controller.send(CMD_STOP)
                stop_sent = True
                print(f"已发送停止命令，序号 {sequence}")
            elif command == "q":
                sequence = controller.send(CMD_STOP)
                stop_sent = True
                print(f"已发送停止命令，序号 {sequence}")
                break
            else:
                try:
                    yaw_error_px = float(command)
                except ValueError:
                    print("请输入像素差、s 或 q。")
                    continue
                if not math.isfinite(yaw_error_px) or not MIN_YAW_ERROR_PX <= yaw_error_px <= MAX_YAW_ERROR_PX:
                    print("像素差必须在 -640 到 640 之间。")
                    continue
                delta_angle_deg = math.degrees(math.atan(yaw_error_px / FOCAL_LENGTH_PX))
                sequence = controller.send(CMD_CORRECT, yaw_error_px)
                stop_sent = False
                print(
                    f"已发送 yaw_error={yaw_error_px:.2f} px，"
                    f"估算校准 {delta_angle_deg:+.2f}°，序号 {sequence}"
                )
    except (EOFError, KeyboardInterrupt):
        print()
    finally:
        if not stop_sent:
            try:
                controller.send(CMD_STOP)
            except Exception as error:
                print(f"发送停止命令失败: {error}", file=sys.stderr)
        serial_port.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
