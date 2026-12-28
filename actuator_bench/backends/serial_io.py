"""Bounded line reads for both USB serial protocols."""

from __future__ import annotations

import time

from .base import BackendError, ConnectionLost

# Even the extended bench identification message fits in a few hundred bytes.
MAX_LINE_BYTES = 4096


def read_line(port, buffer: bytearray, deadline: float) -> str | None:
    """Read available bytes in chunks, retaining partial lines and later replies.

    Pyserial's readline() can stay inside a single call indefinitely when the port
    keeps receiving bytes without a newline. Check the deadline between reads.
    """
    if port is None:
        raise ConnectionLost("serial port is not open")
    while True:
        end = buffer.find(b"\n")
        if 0 <= end < MAX_LINE_BYTES:
            line = bytes(buffer[:end])
            del buffer[:end + 1]
            return line.decode("ascii", errors="replace").strip()
        if len(buffer) >= MAX_LINE_BYTES:
            buffer.clear()
            try:
                port.reset_input_buffer()
            except (OSError, ValueError) as exc:
                raise ConnectionLost(f"serial reset failed ({exc})") from exc
            raise BackendError("serial reply too long")
        if time.monotonic() >= deadline:
            return None
        try:
            if hasattr(port, "read"):
                # If the receive queue is empty, wait for one byte with the port's short timeout.
                size = min(port.in_waiting or 1, MAX_LINE_BYTES - len(buffer))
                raw = port.read(size)
            else:
                raw = port.readline()  # injected line-oriented test adapters
        except (OSError, ValueError) as exc:
            raise ConnectionLost(f"serial read failed ({exc})") from exc
        buffer.extend(raw)
