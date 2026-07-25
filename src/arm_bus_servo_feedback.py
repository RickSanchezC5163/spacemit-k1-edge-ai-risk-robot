"""Read-only feedback protocol for the xArm-style bus-servo controller.

The controller protocol is documented by Hiwonder as 9600-8-N-1 frames with
two 0x55 header bytes. Position reads use command 0x15. This module does not
contain or emit the servo-move command.
"""

from __future__ import annotations

import time
import errno
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Protocol


FRAME_HEADER = b"\x55\x55"
CMD_MULT_SERVO_UNLOAD = 0x14
CMD_MULT_SERVO_POS_READ = 0x15
MAX_FRAME_LENGTH = 128
HIWONDER_HID_VENDOR_ID = "00000483"
HIWONDER_HID_PRODUCT_ID = "00005750"


class SerialPort(Protocol):
    def write(self, data: bytes) -> int: ...

    def read(self, size: int = 1) -> bytes: ...

    def reset_input_buffer(self) -> None: ...


def build_hid_output_report(controller_frame: bytes) -> bytes:
    """Prefix the controller frame with HID report ID zero."""
    if not controller_frame.startswith(FRAME_HEADER):
        raise ValueError("HID payload must be a controller frame")
    return b"\x00" + controller_frame


def find_hiwonder_hidraw(sys_class: Path | str = "/sys/class/hidraw") -> Path:
    """Find the 0483:5750 Hiwonder controller without assuming hidraw index."""
    root = Path(sys_class)
    for entry in sorted(root.glob("hidraw*")):
        uevent = entry / "device" / "uevent"
        try:
            properties = uevent.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        expected_id = f"HID_ID=0003:{HIWONDER_HID_VENDOR_ID}:{HIWONDER_HID_PRODUCT_ID}"
        if expected_id in properties:
            return Path("/dev") / entry.name
    raise FileNotFoundError("Hiwonder USB-HID controller 0483:5750 was not found")


class HidRawPort:
    """Small hidraw adapter exposing the subset used by read_positions()."""

    def __init__(self, path: Path | str) -> None:
        self.path = Path(path)
        self.fd = os.open(self.path, os.O_RDWR | os.O_NONBLOCK)

    def write(self, data: bytes) -> int:
        report = build_hid_output_report(data)
        written = os.write(self.fd, report)
        return len(data) if written == len(report) else max(0, written - 1)

    def read(self, size: int = 64) -> bytes:
        try:
            data = os.read(self.fd, max(size, 64))
        except BlockingIOError:
            time.sleep(0.001)
            return b""
        if data.startswith(b"\x00" + FRAME_HEADER):
            return data[1:]
        return data

    def reset_input_buffer(self) -> None:
        while True:
            try:
                if not os.read(self.fd, 64):
                    break
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise

    def flush(self) -> None:
        return None

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def __enter__(self) -> "HidRawPort":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


def _validated_ids(servo_ids: Iterable[int]) -> tuple[int, ...]:
    ids = tuple(int(value) for value in servo_ids)
    if not ids:
        raise ValueError("at least one servo ID is required")
    if len(ids) > 32:
        raise ValueError("at most 32 servo IDs can be queried in one frame")
    if len(set(ids)) != len(ids):
        raise ValueError("servo IDs must be unique")
    if any(not 1 <= servo_id <= 254 for servo_id in ids):
        raise ValueError("servo IDs must be in [1, 254]")
    return ids


def build_position_read_packet(servo_ids: Iterable[int]) -> bytes:
    """Build CMD_MULT_SERVO_POS_READ without any motion command."""
    ids = _validated_ids(servo_ids)
    params = bytes((len(ids), *ids))
    return FRAME_HEADER + bytes((len(params) + 2, CMD_MULT_SERVO_POS_READ)) + params


def build_unload_packet(servo_ids: Iterable[int]) -> bytes:
    """Build the torque-unload frame; callers must apply their own safety gate."""
    ids = _validated_ids(servo_ids)
    params = bytes((len(ids), *ids))
    return FRAME_HEADER + bytes((len(params) + 2, CMD_MULT_SERVO_UNLOAD)) + params


class FrameDecoder:
    """Incrementally recover 0x55 0x55 controller frames from serial bytes."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        self._buffer.extend(data)
        frames: list[bytes] = []
        while True:
            header_index = self._buffer.find(FRAME_HEADER)
            if header_index < 0:
                self._buffer[:] = self._buffer[-1:] if self._buffer[-1:] == b"\x55" else b""
                break
            if header_index:
                del self._buffer[:header_index]
            if len(self._buffer) < 3:
                break
            length = self._buffer[2]
            if length < 2 or length > MAX_FRAME_LENGTH:
                del self._buffer[0]
                continue
            frame_size = length + 2
            if len(self._buffer) < frame_size:
                break
            frames.append(bytes(self._buffer[:frame_size]))
            del self._buffer[:frame_size]
        return frames


def parse_position_response(frame: bytes, expected_ids: Iterable[int] | None = None) -> dict[int, int]:
    if len(frame) < 5 or frame[:2] != FRAME_HEADER:
        raise ValueError("invalid controller frame header")
    if frame[2] + 2 != len(frame):
        raise ValueError("controller frame length mismatch")
    if frame[3] != CMD_MULT_SERVO_POS_READ:
        raise ValueError(f"unexpected command 0x{frame[3]:02x}")

    count = frame[4]
    expected_size = 5 + count * 3
    if len(frame) != expected_size:
        raise ValueError("position response payload length mismatch")

    positions: dict[int, int] = {}
    offset = 5
    for _ in range(count):
        servo_id = frame[offset]
        pulse = frame[offset + 1] | (frame[offset + 2] << 8)
        if servo_id in positions:
            raise ValueError(f"duplicate servo ID {servo_id} in response")
        if not 0 <= pulse <= 1000:
            raise ValueError(f"servo {servo_id} pulse {pulse} outside [0, 1000]")
        positions[servo_id] = pulse
        offset += 3

    if expected_ids is not None:
        requested = set(_validated_ids(expected_ids))
        if set(positions) != requested:
            missing = sorted(requested - set(positions))
            extra = sorted(set(positions) - requested)
            raise ValueError(f"position response ID mismatch: missing={missing}, extra={extra}")
    return positions


@dataclass(frozen=True)
class PositionReadResult:
    positions: dict[int, int]
    request: bytes
    response: bytes
    elapsed_s: float


def read_positions(
    port: SerialPort,
    servo_ids: Iterable[int],
    *,
    timeout_s: float = 0.25,
) -> PositionReadResult:
    """Send one non-motion query and wait for its complete 0x15 response."""
    ids = _validated_ids(servo_ids)
    if timeout_s <= 0.0:
        raise ValueError("timeout_s must be positive")

    request = build_position_read_packet(ids)
    port.reset_input_buffer()
    started = time.monotonic()
    written = port.write(request)
    if written != len(request):
        raise IOError(f"short serial write: {written}/{len(request)} bytes")

    decoder = FrameDecoder()
    deadline = started + timeout_s
    while time.monotonic() < deadline:
        chunk = port.read(64)
        if not chunk:
            continue
        for frame in decoder.feed(chunk):
            if len(frame) >= 4 and frame[3] == CMD_MULT_SERVO_POS_READ:
                positions = parse_position_response(frame, ids)
                return PositionReadResult(
                    positions=positions,
                    request=request,
                    response=frame,
                    elapsed_s=time.monotonic() - started,
                )
    raise TimeoutError(f"no 0x15 position response within {timeout_s:.3f}s")
