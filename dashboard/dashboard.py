#!/usr/bin/env python3
"""
EENG 3910 Final Project - PC dashboard for the multi-channel AC/DC monitor.

Replaces the ESP32 Wi-Fi bridge of the original proposal: this program talks to the
NUCLEO-L476RG over the ST-LINK virtual COM port and serves a password-protected web
dashboard. Open it on the same PC (http://127.0.0.1:8080) or, with --host 0.0.0.0, from
a phone on the same Wi-Fi network.

The STM32 enforces all switching rules and protection. This program only sends
commands and shows the state the STM32 confirms.

Usage
  pip install pyserial
  python dashboard.py                             # real board, ST-Link COM port found automatically
  python dashboard.py --port COM3                 # real board on a given port
  python dashboard.py --sim                       # no board: built-in simulator
  python dashboard.py --port COM3 --host 0.0.0.0  # allow phones on the same Wi-Fi

Standard library only, plus pyserial for a real board.
"""

import argparse
import base64
import csv
import json
import math
import os
import queue
import random
import sys
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CHANNELS = ["DC1", "DC2", "AC1", "AC2"]
HISTORY = 240  # points per channel kept for the plots (2 min at 0.5 s)


# --------------------------------------------------------------------------- protocol

def checksum(body: str) -> int:
    c = 0
    for ch in body.encode("ascii", "replace"):
        c ^= ch
    return c


def frame(body: str) -> str:
    return "$%s*%02X\r\n" % (body, checksum(body))


def unframe(line: str):
    """Return the body of a valid '$BODY*HH' line, or None."""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, hh = line[1:].rpartition("*")
    try:
        if int(hh, 16) != checksum(body):
            return None
    except ValueError:
        return None
    return body


# --------------------------------------------------------------------------- simulator

class SimBoard:
    """Python stand-in for the STM32 firmware (same protocol), for testing and rehearsal."""

    def __init__(self):
        self.rx = queue.Queue()
        self.lock = threading.Lock()
        self.seq = 0
        self.t0 = time.time()
        self.state = {c: "OFF" for c in CHANNELS}
        self.limit = {"DC1": 5.0, "DC2": 5.0, "AC1": 1200.0, "AC2": 1200.0}  # mA
        self.energy = {c: 0.0 for c in CHANNELS}
        self.over = {c: 0 for c in CHANNELS}
        self.short = {"DC1": False, "DC2": False}
        self.sim_ma = 600.0
        self.ac1_amp = 1.0  # ADC volts peak (myDAQ amplitude)
        self.last_rx = 0.0
        self.link = False
        self.vals = {c: (0, 0, 0, 0, 1) for c in CHANNELS}
        threading.Thread(target=self._run, daemon=True).start()
        self._emit_raw("# SIMULATOR: EENG3910 Final Project firmware model\r\n")

    def ms(self):
        return int((time.time() - self.t0) * 1000)

    def _emit_raw(self, s):
        self.rx.put(s)

    def _emit(self, kind, tail):
        body = "%s,%d,%s" % (kind, self.seq, tail)
        self.seq = (self.seq + 1) & 0xFFFF
        self.rx.put(frame(body))

    # serial-like API
    def write(self, data: bytes):
        for line in data.decode().splitlines():
            if line.strip():
                self._command(line.strip())

    def readline(self):
        try:
            return self.rx.get(timeout=0.2).encode()
        except queue.Empty:
            return b""

    def _trip(self, c, ma, kind="OVER"):
        self.state[c] = "FAULT"
        self.over[c] = 0
        self._emit("EVT", "%d,TRIP,%s,%s,%.3f,%.3f" % (self.ms(), c, kind, ma, self.limit[c]))

    def _command(self, line):
        with self.lock:
            body = unframe(line) if line.startswith("$") else line.upper().replace(" ", ",")
            if body is None:
                self._emit("NAK", "CHECKSUM")
                return
            self.last_rx = time.time()
            t = body.split(",")
            cmd = t[0]
            if cmd == "PING":
                return self._emit("ACK", "PING")
            if cmd == "ALLOFF":
                for c in CHANNELS:
                    if self.state[c] == "ON":
                        self.state[c] = "OFF"
                return self._emit("ACK", "ALLOFF," + ",".join(self.state[c] for c in CHANNELS))
            if cmd == "EZERO":
                for c in CHANNELS:
                    self.energy[c] = 0.0
                return self._emit("ACK", "EZERO")
            if cmd in ("STATUS", "STREAM", "HELP"):
                return self._emit("ACK", cmd)
            # simulator-only helpers (not in firmware): SHORT,DC1,ON|OFF and AMP,AC1,<Vpk>
            if cmd == "SHORT" and len(t) >= 3 and t[1] in self.short:
                self.short[t[1]] = t[2] == "ON"
                return self._emit("ACK", "SHORT,%s,%s" % (t[1], t[2]))
            if cmd == "AMP" and len(t) >= 3:
                self.ac1_amp = float(t[2])
                return self._emit("ACK", "AMP,AC1,%s" % t[2])
            c = t[1] if len(t) > 1 else ""
            if c not in CHANNELS:
                return self._emit("NAK", "%s,CHANNEL" % cmd)
            if cmd == "SET" and len(t) >= 3:
                if t[2] == "ON":
                    if self.state[c] == "FAULT":
                        return self._emit("NAK", "SET,%s,ON,FAULT_LATCHED" % c)
                    self.state[c] = "ON"
                    self.over[c] = 0
                elif t[2] == "OFF":
                    if self.state[c] == "ON":
                        self.state[c] = "OFF"
                on = self.state[c] == "ON"
                return self._emit("ACK", "SET,%s,%s,%s" % (c, self.state[c], "OUT_ON" if on else "OUT_OFF"))
            if cmd == "RESET":
                if self.state[c] != "FAULT":
                    return self._emit("NAK", "RESET,%s,NOT_FAULTED" % c)
                self.state[c] = "OFF"
                return self._emit("ACK", "RESET,%s,OFF" % c)
            if cmd in ("LIMIT", "SIM", "RS") and len(t) >= 3:
                try:
                    v = float(t[2])
                except ValueError:
                    return self._emit("NAK", "%s,%s,VALUE" % (cmd, c))
                if v <= 0:
                    return self._emit("NAK", "%s,%s,VALUE" % (cmd, c))
                if cmd == "LIMIT":
                    self.limit[c] = v
                elif cmd == "SIM":
                    self.sim_ma = v
                return self._emit("ACK", "%s,%s,%.3f" % (cmd, c, v))
            return self._emit("NAK", "%s,UNKNOWN" % cmd)

    def _run(self):
        n = 0
        while True:
            time.sleep(0.1)
            n += 1
            with self.lock:
                link = self.last_rx and (time.time() - self.last_rx) < 3.0
                if bool(link) != self.link:
                    self.link = bool(link)
                    self._emit("EVT", "%d,LINK,%s" % (self.ms(), "OK" if link else "LOST"))
                # DC: 3.3 V GPIO, LED or 1 k load, 470 ohm shunt
                for c, vf in (("DC1", 1.85), ("DC2", None)):
                    if self.state[c] == "ON":
                        if self.short[c]:
                            i = 3.25 / 470.0
                            vload = 0.0
                        elif vf is not None:
                            i = (3.25 - vf) / 470.0
                            vload = vf
                        else:
                            i = 3.25 / 1470.0
                            vload = i * 1000.0
                        i *= 1 + random.uniform(-0.004, 0.004)
                    else:
                        i, vload = 0.0, 0.0
                    p = vload * i
                    self.energy[c] += p * 0.1 / 3600.0
                    self.vals[c] = (vload, i * 1000, p, p, 1.0)
                    if self.state[c] == "ON":
                        if i * 1000 > 2 * self.limit[c]:
                            self._trip(c, i * 1000, "FAST")
                        elif i * 1000 > self.limit[c]:
                            self.over[c] += 1
                            if self.over[c] >= 3:
                                self._trip(c, i * 1000)
                        else:
                            self.over[c] = 0
                # AC every 0.5 s
                if n % 5 == 0:
                    for c in ("AC1", "AC2"):
                        vrms = 120.0 * (1 + random.uniform(-0.002, 0.002))
                        if c == "AC1":
                            irms = 0.936 * self.ac1_amp
                            pf = math.cos(math.radians(20.6))
                        else:
                            irms = self.sim_ma / 1000.0
                            pf = math.cos(math.radians(30))
                        if self.state[c] != "ON":
                            irms = 0.0
                        s = vrms * irms
                        p = s * pf
                        self.energy[c] += p * 0.5 / 3600.0
                        self.vals[c] = (vrms, irms * 1000, p, s, pf if irms else 0.0)
                        if self.state[c] == "ON":
                            if irms * 1000 > self.limit[c]:
                                self.over[c] += 1
                                if self.over[c] >= 2:
                                    self._trip(c, irms * 1000)
                            else:
                                self.over[c] = 0
                if n % 5 == 0:
                    for c in CHANNELS:
                        v, ma, p, s, pf = self.vals[c]
                        src = "DC" if c.startswith("DC") else ("REAL" if c == "AC1" else "SIM")
                        dec = 2 if c.startswith("AC") else 4
                        self._emit(
                            "CH",
                            "%d,%s,%s,%.*f,%.3f,%.6f,%.6f,%.3f,%.6f,%.3f,%s,%s"
                            % (self.ms(), c, self.state[c], dec, v, ma, p, self.energy[c], self.limit[c], s, pf, src,
                               "LINK" if self.link else "NOLINK"),
                        )


# --------------------------------------------------------------------------- model

class Model:
    def __init__(self, log_path):
        self.lock = threading.Lock()
        self.ch = {c: {"name": c, "state": "?", "v": None, "ma": None, "w": None, "wh": None, "limit_ma": None,
                       "va": None, "pf": None, "src": "", "t": 0.0} for c in CHANNELS}
        self.hist = {c: deque(maxlen=HISTORY) for c in CHANNELS}
        self.events = deque(maxlen=60)
        self.board_link = "?"
        self.serial_ok = False
        self.last_rx = 0.0
        self.bad_frames = 0
        self.sim = False
        self.log_path = log_path
        self._log_fh = open(log_path, "a", newline="")
        self._log = csv.writer(self._log_fh)
        if self._log_fh.tell() == 0:
            self._log.writerow(["pc_time", "board_ms", "seq", "channel", "state", "V_or_Vrms", "mA", "W", "Wh",
                                "limit_mA", "VA", "PF", "source", "link"])

    def event(self, text, kind="info"):
        with self.lock:
            self.events.appendleft({"t": datetime.now().strftime("%H:%M:%S"), "text": text, "kind": kind})

    def handle(self, line):
        line = line.strip()
        if not line:
            return
        if not line.startswith("$"):
            if line.startswith("#"):
                self.event(line[1:].strip(), "info")
            return
        body = unframe(line)
        if body is None:
            with self.lock:
                self.bad_frames += 1
            return
        self.last_rx = time.time()
        f = body.split(",")
        kind = f[0]
        if kind == "CH" and len(f) >= 14:
            _, seq, ms, name, state, v, ma, w, wh, lim, va, pf, src, link = f[:14]
            with self.lock:
                d = self.ch.get(name)
                if d is None:
                    return
                d.update(state=state, v=float(v), ma=float(ma), w=float(w), wh=float(wh), limit_ma=float(lim),
                         va=float(va), pf=float(pf), src=src, t=time.time())
                self.board_link = link
                self.hist[name].append((time.time(), float(ma), float(w)))
            self._log.writerow([datetime.now().isoformat(timespec="milliseconds"), ms, seq, name, state, v, ma, w,
                                wh, lim, va, pf, src, link])
            self._log_fh.flush()
        elif kind == "EVT":
            tail = ",".join(f[3:])
            self.event("Board event: " + tail, "alarm" if "TRIP" in tail or "ESTOP" in tail else "info")
        elif kind in ("ACK", "NAK"):
            tail = ",".join(f[2:])
            if tail != "PING":
                self.event("%s %s" % (kind, tail), "ok" if kind == "ACK" else "warn")

    def snapshot(self):
        with self.lock:
            now = time.time()
            return {
                "channels": [dict(self.ch[c], age=(now - self.ch[c]["t"]) if self.ch[c]["t"] else None) for c in CHANNELS],
                "hist": {c: [(round(t - now, 1), ma, w) for (t, ma, w) in self.hist[c]] for c in CHANNELS},
                "events": list(self.events),
                "board_link": self.board_link,
                "serial_ok": self.serial_ok,
                "rx_age": (now - self.last_rx) if self.last_rx else None,
                "bad_frames": self.bad_frames,
                "sim": self.sim,
                "log": os.path.abspath(self.log_path),
            }


# --------------------------------------------------------------------------- serial link

class Link:
    def __init__(self, args, model):
        self.args = args
        self.model = model
        self.port = None
        self.wlock = threading.Lock()
        self.raw = None  # every line sent/received, for the report (EVT/ACK lines)
        if not (args.sim or args.sil):
            os.makedirs("logs", exist_ok=True)
            self.raw = open(os.path.join("logs", "raw_%s.txt" % datetime.now().strftime("%Y%m%d_%H%M%S")),
                            "a", encoding="utf-8", buffering=1)

    def rawlog(self, direction, text):
        if self.raw:
            self.raw.write("%s %s %s\n" % (datetime.now().strftime("%H:%M:%S.%f")[:-3], direction, text.rstrip("\r\n")))

    def resolve_port(self):
        if self.args.port.lower() != "auto":
            return self.args.port
        import serial.tools.list_ports
        for p in serial.tools.list_ports.comports():
            if p.vid == 0x0483 or "STLink" in (p.description or ""):
                return p.device
        return None

    def open(self):
        if self.args.sim:
            self.port = SimBoard()
            self.model.sim = True
            self.model.serial_ok = True
            self.model.event("Simulator running (no board connected)", "info")
            return
        if self.args.sil:
            sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim", "sil"))
            from silboard import SilBoard  # real fp_core.c + circuit/ADC models
            self.port = SilBoard()
            self.model.sim = True
            self.model.serial_ok = True
            self.model.event("SIL virtual board running (real fp_core.c, modelled circuits)", "info")
            return
        import serial  # pyserial

        # A handle left over from an unplugged board must be closed, or Windows refuses the reopen.
        old, self.port = self.port, None
        if old is not None:
            try:
                old.close()
            except Exception:
                pass
        warned = False
        while True:
            name = self.resolve_port()
            try:
                if name is None:
                    raise IOError("no ST-Link COM port found (board unplugged?)")
                port = serial.Serial(name, self.args.baud, timeout=0.2)
                self.port = port
                self.model.serial_ok = True
                self.model.event("Opened %s at %d baud" % (name, self.args.baud), "ok")
                self.rawlog("--", "opened %s" % name)
                print("Serial: opened", name)
                return
            except Exception as e:  # port busy (PuTTY open?) or unplugged
                self.model.serial_ok = False
                if not warned:  # say it once, not every 2 s
                    self.model.event("Cannot open %s: %s. Retrying..." % (name, e), "warn")
                    print("Serial: cannot open %s: %s (retrying every 2 s)" % (name, e))
                    warned = True
                time.sleep(2)

    def send(self, body):
        data = frame(body).encode()
        with self.wlock:
            if self.port is None:
                return False
            try:
                self.port.write(data)
                if not body.startswith("PING"):  # heartbeat every 1 s would bury the log
                    self.rawlog(">>", data.decode())
                return True
            except Exception as e:
                self.model.serial_ok = False
                self.model.event("Serial write failed: %s" % e, "warn")
                return False

    def reader(self):
        if self.port is None:
            self.open()  # opened here so the web server is already up while we wait for the board
        buf = b""
        while True:
            try:
                chunk = self.port.readline()
            except Exception as e:
                self.model.serial_ok = False
                self.model.event("Serial read failed: %s" % e, "warn")
                time.sleep(1)
                self.open()
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", "replace")
                if not (text.startswith("$ACK") and ",PING" in text):
                    self.rawlog("<<", text)
                self.model.handle(text)

    def heartbeat(self):
        while True:
            time.sleep(1.0)
            if self.port is not None:
                self.send("PING")


# --------------------------------------------------------------------------- web

ALLOWED = {"SET", "ALLOFF", "RESET", "LIMIT", "EZERO", "STATUS", "SIM", "SHORT", "AMP"}


def make_handler(model, link, password):
    token = base64.b64encode(("user:" + password).encode()).decode()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _auth(self):
            hdr = self.headers.get("Authorization", "")
            if hdr.startswith("Basic "):
                try:
                    pw = base64.b64decode(hdr[6:]).decode().split(":", 1)[1]
                except Exception:
                    pw = None
                if pw == password:
                    return True
            self.send_response(401)
            self.send_header("WWW-Authenticate", 'Basic realm="EENG3910 dashboard"')
            self.end_headers()
            return False

        def _send(self, code, body, ctype):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if not self._auth():
                return
            if self.path == "/" or self.path.startswith("/index"):
                self._send(200, PAGE, "text/html; charset=utf-8")
            elif self.path.startswith("/api/state"):
                self._send(200, json.dumps(model.snapshot()), "application/json")
            else:
                self._send(404, "not found", "text/plain")

        def do_POST(self):
            if not self._auth():
                return
            if not self.path.startswith("/api/cmd"):
                return self._send(404, "not found", "text/plain")
            n = int(self.headers.get("Content-Length", "0") or 0)
            try:
                cmd = json.loads(self.rfile.read(n) or b"{}").get("cmd", "")
            except ValueError:
                cmd = ""
            cmd = cmd.strip().upper()
            if not cmd or cmd.split(",")[0] not in ALLOWED or len(cmd) > 60:
                return self._send(400, json.dumps({"ok": False, "error": "bad command"}), "application/json")
            if cmd.split(",")[0] in ("SHORT", "AMP") and not (link.args.sim or link.args.sil):
                return self._send(400, json.dumps({"ok": False, "error": "simulator only"}), "application/json")
            model.event("Sent " + cmd, "sent")
            ok = link.send(cmd)
            self._send(200, json.dumps({"ok": ok}), "application/json")

    return H


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AC/DC Load Monitor</title>
<style>
:root{--bg:#f6f7f9;--card:#fff;--ink:#1d2330;--mute:#677086;--line:#dfe3ea;--on:#178a4c;--off:#6b7280;--fault:#c62828;--accent:#1f5fbf;--warn:#b26a00}
@media (prefers-color-scheme:dark){:root{--bg:#121417;--card:#1b1f24;--ink:#e8ebf0;--mute:#9aa3b2;--line:#2c323a;--on:#3ccf7d;--off:#8b93a1;--fault:#ff5f5f;--accent:#6ea2ff;--warn:#f0a63c}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{display:flex;flex-wrap:wrap;gap:12px;align-items:center;justify-content:space-between;padding:14px 16px;border-bottom:1px solid var(--line);background:var(--card)}
h1{font-size:18px;margin:0}.sub{color:var(--mute);font-size:13px}
.pill{display:inline-block;padding:2px 10px;border-radius:999px;font-size:12px;font-weight:600;border:1px solid var(--line)}
.ok{color:var(--on)}.bad{color:var(--fault)}.mute{color:var(--mute)}
#alloff{background:var(--fault);color:#fff;border:0;border-radius:8px;padding:12px 22px;font-size:16px;font-weight:700;cursor:pointer}
main{padding:16px;display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(260px,1fr))}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}
.name{font-size:18px;font-weight:700}.src{font-size:11px;color:var(--mute);margin-left:6px}
.state{font-weight:700;padding:3px 10px;border-radius:6px;color:#fff;font-size:13px}
.s-ON{background:var(--on)}.s-OFF{background:var(--off)}.s-FAULT{background:var(--fault)}.s-\?{background:var(--mute)}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}td{padding:3px 0}td:last-child{text-align:right;font-weight:600}
.btns{display:flex;gap:6px;margin-top:10px;flex-wrap:wrap}
button.b{flex:1;padding:8px;border-radius:6px;border:1px solid var(--line);background:var(--bg);color:var(--ink);cursor:pointer;font-weight:600}
button.b:hover{border-color:var(--accent)}button.b:disabled{opacity:.4;cursor:not-allowed}
.lim{display:flex;gap:6px;margin-top:8px;align-items:center}.lim input{width:90px;padding:6px;border:1px solid var(--line);border-radius:6px;background:var(--bg);color:var(--ink)}
canvas{width:100%;height:60px;display:block;margin-top:8px}
#log{grid-column:1/-1}#events{max-height:220px;overflow:auto;font:13px/1.5 ui-monospace,Consolas,monospace}
.e-alarm{color:var(--fault);font-weight:700}.e-warn{color:var(--warn)}.e-ok{color:var(--on)}.e-sent{color:var(--accent)}
.sim{display:none;gap:6px;flex-wrap:wrap;margin-top:8px}.sim button{font-size:12px}
footer{padding:0 16px 16px;color:var(--mute);font-size:12px}
</style></head><body>
<header>
 <div><h1>Multi-Channel AC/DC Load Monitor</h1>
 <div class="sub">EENG 3910 final project. The STM32 enforces every limit; this page shows the state it confirms.</div></div>
 <div style="display:flex;gap:10px;align-items:center;flex-wrap:wrap">
  <span id="serial" class="pill">serial ?</span><span id="link" class="pill">board link ?</span>
  <button id="alloff" onclick="send('ALLOFF')">ALL OFF</button>
 </div>
</header>
<main id="cards"></main>
<main><div class="card" id="log"><div class="top"><div class="name" style="font-size:15px">Events</div>
<button class="b" style="flex:0 0 auto" onclick="send('EZERO')">Reset energy</button></div><div id="events"></div></div></main>
<footer id="foot"></footer>
<script>
const CH=["DC1","DC2","AC1","AC2"];
const cards=document.getElementById("cards");
for(const c of CH){const ac=c.startsWith("AC");cards.insertAdjacentHTML("beforeend",`
<div class="card" id="c-${c}"><div class="top"><div><span class="name">${c}</span><span class="src" id="src-${c}"></span></div><span class="state s-?" id="st-${c}">?</span></div>
<table>
<tr><td>${ac?"Voltage (rms)":"Load voltage"}</td><td id="v-${c}">-</td></tr>
<tr><td>${ac?"Current (rms)":"Current"}</td><td id="i-${c}">-</td></tr>
<tr><td>${ac?"Real power":"Power"}</td><td id="p-${c}">-</td></tr>
${ac?`<tr><td>Apparent power</td><td id="s-${c}">-</td></tr><tr><td>Power factor</td><td id="pf-${c}">-</td></tr>`:""}
<tr><td>Energy</td><td id="e-${c}">-</td></tr>
<tr><td>Trip limit</td><td id="l-${c}">-</td></tr>
<tr><td>Last update</td><td id="a-${c}">-</td></tr>
</table>
<canvas id="cv-${c}" width="520" height="120"></canvas>
<div class="btns"><button class="b" id="on-${c}" onclick="send('SET,${c},ON')">ON</button>
<button class="b" onclick="send('SET,${c},OFF')">OFF</button>
<button class="b" id="rs-${c}" onclick="send('RESET,${c}')">RESET</button></div>
<div class="lim"><span class="mute">Limit</span><input id="li-${c}" type="number" step="0.1" min="0.1" placeholder="mA"><span class="mute">mA</span>
<button class="b" style="flex:0 0 auto" onclick="setLim('${c}')">Set</button></div>
<div class="sim" id="sim-${c}"></div></div>`);}
function fmt(x,d,u){return x==null?"-":Number(x).toFixed(d)+" "+u}
function fmtE(wh){if(wh==null)return"-";return wh<1?(wh*1000).toFixed(4)+" mWh":wh.toFixed(4)+" Wh"}
function fmtP(w,ac){if(w==null)return"-";return(!ac&&w<1)?(w*1000).toFixed(3)+" mW":w.toFixed(2)+" W"}
async function send(cmd){try{const r=await fetch("/api/cmd",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({cmd})});const j=await r.json();if(!j.ok)alert(j.error||"send failed")}catch(e){alert(e)}setTimeout(poll,150)}
function setLim(c){const v=document.getElementById("li-"+c).value;if(v>0)send(`LIMIT,${c},${v}`)}
function plot(c,h,lim){const cv=document.getElementById("cv-"+c),g=cv.getContext("2d"),W=cv.width,H=cv.height;g.clearRect(0,0,W,H);
 const css=getComputedStyle(document.documentElement);const line=css.getPropertyValue("--line"),acc=css.getPropertyValue("--accent"),bad=css.getPropertyValue("--fault");
 let ymax=Math.max(lim||0,...h.map(p=>p[1]),0.001)*1.15;g.strokeStyle=line;g.lineWidth=1;g.strokeRect(0.5,0.5,W-1,H-1);
 if(lim){const y=H-lim/ymax*H;g.setLineDash([6,4]);g.strokeStyle=bad;g.beginPath();g.moveTo(0,y);g.lineTo(W,y);g.stroke();g.setLineDash([])}
 if(h.length>1){g.strokeStyle=acc;g.lineWidth=2.5;g.beginPath();h.forEach((p,k)=>{const x=W+p[0]/120*W,y=H-p[1]/ymax*H;k?g.lineTo(x,y):g.moveTo(x,y)});g.stroke()}
 g.fillStyle=css.getPropertyValue("--mute");g.font="20px system-ui";g.fillText("current, last 2 min (red dashed = limit)",8,H-10)}
let simShown=false;
async function poll(){let s;try{s=await (await fetch("/api/state")).json()}catch(e){document.getElementById("serial").textContent="dashboard offline";return}
 const se=document.getElementById("serial");se.textContent=s.serial_ok?"serial OK":"serial down";se.className="pill "+(s.serial_ok?"ok":"bad");
 const fresh=s.rx_age!=null&&s.rx_age<2.5;const lk=document.getElementById("link");
 lk.textContent=!fresh?"no data from board":(s.board_link==="LINK"?"board link OK":"board reports link lost");lk.className="pill "+(fresh&&s.board_link==="LINK"?"ok":"bad");
 for(const d of s.channels){const c=d.name,ac=c.startsWith("AC");const st=document.getElementById("st-"+c);
  const stale=d.age==null||d.age>2.5;st.textContent=stale?"NO DATA":d.state;st.className="state s-"+(stale?"?":d.state);
  document.getElementById("src-"+c).textContent=d.src==="SIM"?"software model":d.src==="REAL"?"myDAQ waveform":d.src==="DC"?"physical":"";
  document.getElementById("v-"+c).textContent=fmt(d.v,ac?1:3,"V");
  document.getElementById("i-"+c).textContent=d.ma==null?"-":(ac?(d.ma/1000).toFixed(3)+" A":d.ma.toFixed(3)+" mA");
  document.getElementById("p-"+c).textContent=fmtP(d.w,ac);
  if(ac){document.getElementById("s-"+c).textContent=d.va==null?"-":d.va.toFixed(2)+" VA";document.getElementById("pf-"+c).textContent=d.pf==null?"-":d.pf.toFixed(3)}
  document.getElementById("e-"+c).textContent=fmtE(d.wh);
  document.getElementById("l-"+c).textContent=d.limit_ma==null?"-":(ac?(d.limit_ma/1000).toFixed(3)+" A":d.limit_ma.toFixed(2)+" mA");
  document.getElementById("a-"+c).textContent=d.age==null?"-":d.age.toFixed(1)+" s ago";
  document.getElementById("on-"+c).disabled=d.state==="FAULT";document.getElementById("rs-"+c).disabled=d.state!=="FAULT";
  document.getElementById("c-"+c).style.borderColor=d.state==="FAULT"?"var(--fault)":"var(--line)";
  plot(c,s.hist[c],d.limit_ma)}
 document.getElementById("events").innerHTML=s.events.map(e=>`<div class="e-${e.kind}">${e.t}  ${e.text.replace(/</g,"&lt;")}</div>`).join("");
 document.getElementById("foot").textContent="CSV log: "+s.log+(s.bad_frames?`  |  rejected frames (bad checksum): ${s.bad_frames}`:"");
 if(!simShown){simShown=true;
  const ac2=document.getElementById("sim-AC2");ac2.style.display="flex";
  ac2.innerHTML=`<span class="mute" style="width:100%">Model load:</span><button class="b" onclick="send('SIM,AC2,600')">0.6 A</button><button class="b" onclick="send('SIM,AC2,1500')">1.5 A (overload)</button>`;
  if(s.sim){for(const c of ["DC1","DC2"]){const e=document.getElementById("sim-"+c);e.style.display="flex";
    e.innerHTML=`<span class="mute" style="width:100%">Simulated hardware:</span><button class="b" onclick="send('SHORT,${c},ON')">Short load</button><button class="b" onclick="send('SHORT,${c},OFF')">Remove short</button>`}
   const e=document.getElementById("sim-AC1");e.style.display="flex";
   e.innerHTML=`<span class="mute" style="width:100%">Simulated hardware (myDAQ amplitude):</span><button class="b" onclick="send('AMP,AC1,1.0')">1.0 Vpk</button><button class="b" onclick="send('AMP,AC1,1.4')">1.4 Vpk</button>`}}}
setInterval(poll,500);poll();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description="EENG3910 final project dashboard")
    ap.add_argument("--port", default="auto", help="serial port of the Nucleo (default: find the ST-Link port)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sil", action="store_true", help="run against the SIL virtual board (real fp_core.c), no board needed")
    ap.add_argument("--sim", action="store_true", help="run against the built-in simulator, no board needed")
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 lets phones on the same Wi-Fi connect")
    ap.add_argument("--http-port", type=int, default=8080)  # 8000 is in a Windows reserved port range on this PC
    ap.add_argument("--password", default="eeng3910", help="dashboard password (any user name)")
    ap.add_argument("--log", default=None, help="CSV log file (default logs/run_<time>.csv)")
    args = ap.parse_args()

    log = args.log
    if not log:
        os.makedirs("logs", exist_ok=True)
        log = os.path.join("logs", "run_%s%s.csv" % (datetime.now().strftime("%Y%m%d_%H%M%S"), "_sil" if args.sil else ("_sim" if args.sim else "")))
    model = Model(log)
    link = Link(args, model)
    if args.sim or args.sil:
        link.open()
    threading.Thread(target=link.reader, daemon=True).start()
    threading.Thread(target=link.heartbeat, daemon=True).start()

    srv = ThreadingHTTPServer((args.host, args.http_port), make_handler(model, link, args.password))
    shown = "127.0.0.1" if args.host in ("0.0.0.0", "") else args.host
    print("Dashboard: http://%s:%d   (password: %s, any user name)" % (shown, args.http_port, args.password))
    print("Logging to", os.path.abspath(log))
    if args.sim:
        print("Simulator mode: no board. Extra commands for rehearsal: SHORT,DC1,ON / AMP,AC1,1.4")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
