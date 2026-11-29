"""Bring-up check for the design-study firmware (FinalProject/) over the ST-Link virtual COM port.

Sends the basic commands (help, set, alloff, reset), checks each reply, then records telemetry for a few
seconds (press B1 during that time to see the ESTOP event). Everything received is saved to
logs/bringup_<time>.txt next to this script, so the exact board output is kept.

  python tools\\bringup.py              # auto-detects the ST-Link COM port
  python tools\\bringup.py --port COM3 --seconds 10

Needs pyserial. Ends with ALLOFF so every channel is left off.
"""
import argparse
import os
import sys
import time
from datetime import datetime

import serial
import serial.tools.list_ports

# (command, text that must appear in the reply line). Replies look like $ACK,...,PING*CS
CHECKS = [
    ("PING", "ACK"),
    ("STATUS", "ACK"),
    ("HELP", "ACK"),
    ("ALLOFF", "ACK"),
    ("SET DC1 ON", "ACK"),
    ("SET DC1 OFF", "ACK"),
    ("RESET DC1", "NOT_FAULTED"),   # nothing is latched, so the board must refuse
    ("BOGUS", "NAK"),               # unknown command must be rejected
]


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x0483 or "STLink" in (p.description or "") or "STMicro" in (p.manufacturer or ""):
            return p.device
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=6.0, help="telemetry capture time")
    args = ap.parse_args()

    port = args.port or find_port()
    if not port:
        print("No ST-Link COM port found. Ports:", [p.device for p in serial.tools.list_ports.comports()])
        return 2

    here = os.path.dirname(os.path.abspath(__file__))
    os.makedirs(os.path.join(here, "logs"), exist_ok=True)
    log_path = os.path.join(here, "logs", "bringup_%s.txt" % datetime.now().strftime("%Y%m%d_%H%M%S"))
    log = open(log_path, "w", encoding="utf-8", newline="")
    t0 = time.time()

    def rec(direction, line):
        s = "%8.3f %s %s" % (time.time() - t0, direction, line)
        print(s)
        log.write(s + "\n")

    results = []
    with serial.Serial(port, args.baud, bytesize=8, parity="N", stopbits=1, timeout=0.1) as ser:
        rec("--", "opened %s at %d 8N1" % (port, args.baud))
        time.sleep(0.3)
        ser.reset_input_buffer()

        def read_for(sec):
            lines, end, buf = [], time.time() + sec, b""
            while time.time() < end:
                buf += ser.read(512)
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", "replace").rstrip("\r")
                    if line:
                        rec("<<", line)
                        lines.append(line)
            return lines

        for cmd, expect in CHECKS:
            rec(">>", cmd)
            ser.write((cmd + "\r\n").encode("ascii"))
            lines = read_for(0.8)
            # the reply is the first non-telemetry line ($CH lines stream continuously)
            replies = [l for l in lines if not l.startswith("$CH")]
            ok = any(expect in l for l in replies)
            results.append((cmd, expect, ok, replies[:1]))

        rec("--", "telemetry capture for %.1f s (press B1 now to test ESTOP)" % args.seconds)
        tel = read_for(args.seconds)

        rec(">>", "ALLOFF")
        ser.write(b"ALLOFF\r\n")
        read_for(0.5)

    ch = [l for l in tel if l.startswith("$CH")]
    evt = [l for l in tel if l.startswith("$EVT")]
    print("\n==== summary ====")
    for cmd, expect, ok, first in results:
        print("%-4s %-12s expects %-12s got %s" % ("PASS" if ok else "FAIL", cmd, expect, first[0] if first else "(no reply)"))
    names = sorted({l.split(",")[3] for l in ch if len(l.split(",")) > 3})
    print("telemetry: %d $CH lines in %.1f s, channels %s" % (len(ch), args.seconds, names))
    print("events:", evt if evt else "none")
    print("log:", log_path)
    log.write("\nsummary: %d/%d checks passed, %d $CH lines, events %s\n"
              % (sum(r[2] for r in results), len(results), len(ch), evt))
    log.close()
    return 0 if all(r[2] for r in results) and ch else 1


if __name__ == "__main__":
    sys.exit(main())
