#!/usr/bin/env python3
"""
Send commands to the lab's serial console (UART port) and print the replies.

    pip install pyserial
    python host/lab_console.py --port COM12 "preset passthru" status
    python host/lab_console.py --port COM12 --listen 5        # just print output for 5 s

The port is opened with DTR/RTS released so the DevKit's auto-reset circuit
does not reboot the board. Each command waits until the console goes quiet.
"""
import argparse
import sys
import time

import serial


def open_port(port, baud=115200):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, baud, 0.05
    s.dtr = False          # set before open() -> no reset pulse
    s.rts = False
    s.open()
    return s


def read_until_quiet(s, quiet_s=0.3, max_s=5.0):
    buf, t0, last = bytearray(), time.time(), time.time()
    while time.time() - t0 < max_s:
        chunk = s.read(4096)
        if chunk:
            buf += chunk
            last = time.time()
        elif time.time() - last > quiet_s and buf:
            break
    return buf.decode("utf-8", "replace")


def run(s, cmd, quiet_s=0.3, max_s=5.0):
    s.reset_input_buffer()
    s.write((cmd + "\r\n").encode())
    return read_until_quiet(s, quiet_s, max_s)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("commands", nargs="*")
    p.add_argument("--port", required=True)
    p.add_argument("--listen", type=float, default=0, help="only print console output for N seconds")
    p.add_argument("--max", type=float, default=5.0, help="max seconds to wait per command")
    args = p.parse_args()

    s = open_port(args.port)
    try:
        if args.listen:
            t0 = time.time()
            while time.time() - t0 < args.listen:
                chunk = s.read(4096)
                if chunk:
                    sys.stdout.write(chunk.decode("utf-8", "replace"))
                    sys.stdout.flush()
        read_until_quiet(s, 0.1, 0.3)          # drop anything stale
        for cmd in args.commands:
            print(f">>> {cmd}")
            print(run(s, cmd, max_s=args.max).strip())
    finally:
        s.close()


if __name__ == "__main__":
    main()
