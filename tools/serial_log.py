#!/usr/bin/env python3
"""Append the ESP32 serial console to a file without resetting the board.

`make monitor` (idf.py monitor) is interactive and may toggle DTR/RTS, which
resets the ESP32. This only listens: DTR and RTS stay released, so a running
board keeps running and a test in progress is not disturbed.

    tools/serial_log.py /dev/ttyUSB0 esp.log            # listen only
    tools/serial_log.py /dev/ttyUSB0 esp.log --reset    # pulse EN once (reboot), then listen
    tools/serial_log.py /dev/ttyUSB0 --identify         # 5 s sample: ESP32 log, NMEA or noise?

Needs pyserial; ESP-IDF's Python has it:
    ~/.espressif/tools/python/v6.0.1/venv/bin/python tools/serial_log.py ...

Stop it before `make flash`: two programs on one port fail with
"device reports readiness to read but returned no data (multiple access on port?)".
"""
import argparse
import re
import sys
import time

import serial


def open_port(path: str, baud: int) -> serial.Serial:
    port = serial.Serial()
    port.port = path
    port.baudrate = baud
    port.timeout = 0.5
    port.dtr = False  # set before open() so opening does not pulse EN
    port.rts = False
    port.open()
    return port


def identify(port: serial.Serial, seconds: float) -> None:
    port.reset_input_buffer()
    data = b""
    end = time.time() + seconds
    while time.time() < end:
        data += port.read(4096)
    text = data.decode("ascii", "replace")
    nmea = len(re.findall(r"\$G[A-Z]{4},", text))
    esp = len(re.findall(r"^[IWE] \(\d+\)", text, re.M))
    rate = len(data) / seconds
    print(f"{len(data)} bytes in {seconds:.0f} s ({rate:.0f} B/s): {esp} ESP-IDF log lines, {nmea} NMEA sentences")
    if esp:
        print("-> ESP32 console (115200 baud)")
    elif nmea:
        print("-> NMEA: a USB-UART adapter listening to the GNSS module")
    elif data:
        print("-> unreadable at this baud rate: wrong speed, or a floating/noisy RX line")
    else:
        print("-> silent: an idle ESP32 logs nothing; try --reset to see a boot log")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port")
    parser.add_argument("logfile", nargs="?")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--reset", action="store_true", help="pulse EN once (reboots the ESP32) before logging")
    parser.add_argument("--identify", action="store_true", help="sample 5 s and say what is on the port")
    args = parser.parse_args()

    port = open_port(args.port, args.baud)
    if args.identify:
        identify(port, 5.0)
        return 0
    if not args.logfile:
        parser.error("logfile is required unless --identify is given")
    if args.reset:
        port.rts = True  # EN low; IO0 untouched, so it boots the app, not the ROM loader
        time.sleep(0.15)
        port.rts = False
    with open(args.logfile, "ab", buffering=0) as log:
        log.write(b"\n===== LOG START %s =====\n" % time.strftime("%Y-%m-%d %H:%M:%S").encode())
        while True:
            chunk = port.read(4096)
            if chunk:
                log.write(chunk)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
