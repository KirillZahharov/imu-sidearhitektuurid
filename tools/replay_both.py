#!/usr/bin/env python3
"""Saadab sama käsu mõlemale andurile järjest (nt "replay on", "replay off", "ch 2").

DTR/RTS seatakse madalaks enne pordi avamist, et plaat ei taaskäivituks.

Kasutamine:
    python tools/replay_both.py COM3 COM7 "replay on"
"""
import sys
import time

import serial


def send_no_reset(port_name: str, cmd: str) -> None:
    ser = serial.Serial()
    ser.port = port_name
    ser.baudrate = 921600
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.write((cmd + "\n").encode("ascii"))
    ser.close()


def main() -> int:
    if len(sys.argv) != 4:
        print(f'Kasutamine: {sys.argv[0]} COM<andur1> COM<andur2> "käsk"', file=sys.stderr)
        return 1
    port1, port2, cmd = sys.argv[1:4]
    t0 = time.perf_counter()
    send_no_reset(port1, cmd)
    send_no_reset(port2, cmd)
    print(f"'{cmd}' saadetud: {port1}, {port2} ({(time.perf_counter() - t0) * 1000:.1f} ms)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
