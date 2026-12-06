#!/usr/bin/env python3
"""Zero-dependency USB serial terminal monitor for Pico W LoRa testing."""

import glob
import os
import select
import sys
import termios
import time
import tty


def find_serial_port(explicit_port):
    if explicit_port:
        return explicit_port if os.path.exists(explicit_port) else None
    candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    return candidates[0] if candidates else None


def configure_serial(fd):
    attrs = termios.tcgetattr(fd)
    # Raw 8N1, no echo, no flow control, 115200 baud.
    attrs[0] &= ~(
        termios.IGNBRK
        | termios.BRKINT
        | termios.PARMRK
        | termios.ISTRIP
        | termios.INLCR
        | termios.IGNCR
        | termios.ICRNL
        | termios.IXON
    )
    attrs[1] &= ~termios.OPOST
    attrs[2] &= ~(termios.CSIZE | termios.PARENB)
    attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] &= ~(
        termios.ECHO
        | termios.ECHONL
        | termios.ICANON
        | termios.ISIG
        | termios.IEXTEN
    )
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def main():
    explicit_port = sys.argv[1] if len(sys.argv) > 1 else None
    stdin_fd = sys.stdin.fileno()
    stdin_is_tty = os.isatty(stdin_fd)
    old_stdin_attrs = termios.tcgetattr(stdin_fd) if stdin_is_tty else None

    print("Waiting for Pico USB serial (/dev/ttyACM*)... Press Ctrl+C or 'q' to exit.")
    try:
        if stdin_is_tty:
            tty.setcbreak(stdin_fd)

        while True:
            port = find_serial_port(explicit_port)
            if port is None:
                if stdin_is_tty and select.select([stdin_fd], [], [], 0.25)[0]:
                    ch = os.read(stdin_fd, 1)
                    if ch in (b"q", b"Q", b"\x03"):
                        return 0
                else:
                    time.sleep(0.25)
                continue

            try:
                ser_fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            except OSError:
                time.sleep(0.25)
                continue

            print(f"\r\n[MONITOR] Connected to {port} (115200 8N1). Press 'h' for help, 'q' to quit.\r\n")
            try:
                configure_serial(ser_fd)
                # Enter clean LoRa RX mode on attach (USB connect auto-prints banner).
                os.write(ser_fd, b"r")

                while True:
                    watch_fds = [ser_fd] + ([stdin_fd] if stdin_is_tty else [])
                    readable, _, _ = select.select(watch_fds, [], [], 0.2)

                    if ser_fd in readable:
                        try:
                            data = os.read(ser_fd, 4096)
                        except OSError:
                            data = b""
                        if not data:
                            print("\r\n[MONITOR] Device disconnected, waiting...\r\n")
                            break
                        text = data.decode("utf-8", errors="replace").replace("\n", "\r\n")
                        sys.stdout.write(text)
                        sys.stdout.flush()

                    if stdin_is_tty and stdin_fd in readable:
                        ch = os.read(stdin_fd, 1)
                        if not ch or ch in (b"q", b"Q", b"\x03"):
                            return 0
                        os.write(ser_fd, ch)
            finally:
                os.close(ser_fd)
    except KeyboardInterrupt:
        return 0
    finally:
        if stdin_is_tty and old_stdin_attrs is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_stdin_attrs)
        print()


if __name__ == "__main__":
    sys.exit(main())
