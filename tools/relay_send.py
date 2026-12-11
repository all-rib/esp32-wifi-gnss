#!/usr/bin/env python3
"""Bench sender for the section relay link (main/relay_proto.h), standing in for the tablet.

Sends the sections to switch on as UDP datagrams to the antenna, every 200 ms like the app, and
prints each status the antenna answers: the byte it sends the board, the board's reply and flags.
Ctrl+C stops sending; the antenna's watchdog then drops the relays to 0x00 within a second.

usage:
  tools/relay_send.py 1 2          # sections 1 and 2 (byte 0x03)
  tools/relay_send.py 0x05         # a raw mask: sections 1 and 3
  tools/relay_send.py              # nothing on (0x00), just watch the board's replies
  tools/relay_send.py --host 192.168.4.1 --port 5005 --once 3
"""
import argparse
import socket
import sys
import time

COMMAND_MAGIC = 0x53
STATUS_MAGIC = 0x52
VERSION = 1
FLAGS = ((0x01, "board"), (0x02, "ota-hold"), (0x04, "watchdog"))


def xor(data):
    check = 0
    for byte in data:
        check ^= byte
    return check


def mask_of(args):
    mask = 0
    for arg in args:
        if arg.lower().startswith("0x"):
            mask |= int(arg, 16)
            continue
        section = int(arg)
        if not 1 <= section <= 7:
            raise SystemExit("sections are 1-7, got %d" % section)
        mask |= 1 << (section - 1)
    if mask & 0x80:
        raise SystemExit("bit 7 is not a section (0x%02x)" % mask)
    return mask


def command(seq, mask):
    body = bytes((COMMAND_MAGIC, VERSION, seq & 0xFF, mask & 0x7F))
    return body + bytes((xor(body),))


def describe(status):
    if len(status) != 8 or status[0] != STATUS_MAGIC or status[1] != VERSION or xor(status[:7]) != status[7]:
        return "malformed status: %s" % status.hex()
    flags = ",".join(name for bit, name in FLAGS if status[5] & bit) or "-"
    age = "never" if status[6] == 255 else "%d ms" % (status[6] * 10)
    return "seq %3d  board <- 0x%02x  board says 0x%02x (%s ago)  flags %s" % (
        status[2], status[3], status[4], age, flags)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sections", nargs="*", help="section numbers 1-7, or a 0x mask")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=5005)
    parser.add_argument("--period", type=float, default=0.2, help="seconds between datagrams")
    parser.add_argument("--once", action="store_true", help="send one datagram, print the answer, exit")
    args = parser.parse_args()

    mask = mask_of(args.sections)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(args.period)
    print("sending 0x%02x to %s:%d every %.0f ms (Ctrl+C stops)" % (mask, args.host, args.port, args.period * 1000))
    seq = 0
    last = None
    try:
        while True:
            seq = (seq + 1) & 0xFF
            sent_at = time.monotonic()
            sock.sendto(command(seq, mask), (args.host, args.port))
            try:
                status, _ = sock.recvfrom(64)
                line = describe(status)
                rtt = (time.monotonic() - sent_at) * 1000
                if args.once or line[8:] != (last or "")[8:]:
                    print("%s  rtt %.0f ms" % (line, rtt))
                last = line
            except socket.timeout:
                print("seq %3d  no answer" % seq)
            if args.once:
                return 0
            time.sleep(max(0.0, args.period - (time.monotonic() - sent_at)))
    except KeyboardInterrupt:
        print("\nstopped; the antenna sends 0x00 within a second")
    return 0


if __name__ == "__main__":
    sys.exit(main())
