"""
silboard.py - Python wrapper around the SIL virtual Nucleo (libsil.so / sil.dll).

Two uses:
  * SilBoard: a serial-port stand-in for dashboard.py (write()/readline()),
    stepping the virtual board in real time (2000 samples per second).
  * Sil: direct, faster-than-real-time control for scripted test scenarios.
"""
import ctypes
import os
import queue
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CH = {"DC1": 0, "DC2": 1, "AC1": 2, "AC2": 3}
STATE = {0: "OFF", 1: "ON", 2: "FAULT"}


def _load():
    names = ["sil.dll"] if sys.platform == "win32" else ["libsil.so", "libsil.dylib"]
    for n in names:
        p = os.path.join(HERE, n)
        if os.path.exists(p):
            lib = ctypes.CDLL(p)
            break
    else:
        raise FileNotFoundError("build the SIL library first (see sim/README.md)")
    lib.sil_init.argtypes = [ctypes.c_uint]
    lib.sil_step.argtypes = [ctypes.c_uint]
    lib.sil_command.argtypes = [ctypes.c_char_p]
    lib.sil_read.argtypes = [ctypes.c_char_p, ctypes.c_int]
    lib.sil_read.restype = ctypes.c_int
    lib.sil_set_short.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.sil_set_ac_amp.argtypes = [ctypes.c_double]
    lib.sil_set_button.argtypes = [ctypes.c_int]
    lib.sil_set_noise.argtypes = [ctypes.c_double, ctypes.c_double]
    lib.sil_set_param.argtypes = [ctypes.c_char_p, ctypes.c_double]
    for f in ("sil_time_s",):
        getattr(lib, f).restype = ctypes.c_double
    lib.sil_meas.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.sil_meas.restype = ctypes.c_double
    lib.sil_true.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.sil_true.restype = ctypes.c_double
    lib.sil_state.argtypes = [ctypes.c_int]
    lib.sil_gpio.argtypes = [ctypes.c_int]
    return lib


class Sil:
    """Direct control. One instance per process (the C side is a single board)."""

    def __init__(self, seed=1):
        self.lib = _load()
        self.lib.sil_init(seed)
        self._buf = ctypes.create_string_buffer(65536)

    def step_s(self, seconds):
        self.lib.sil_step(int(round(seconds * 2000)))

    def cmd(self, line):
        self.lib.sil_command(line.encode())

    def read(self):
        n = self.lib.sil_read(self._buf, len(self._buf))
        return self._buf.raw[:n].decode("ascii", "replace")

    def t(self):
        return self.lib.sil_time_s()

    def state(self, ch):
        return STATE[self.lib.sil_state(CH[ch])]

    def meas(self, ch, what):
        return self.lib.sil_meas(CH[ch], {"v": 0, "i": 1, "p": 2, "s": 3, "pf": 4, "e": 5}[what])

    def true(self, ch, what):
        return self.lib.sil_true(CH[ch], {"v": 0, "i": 1}[what])

    def gpio(self, ch):
        return self.lib.sil_gpio(CH[ch])

    def short(self, ch, on):
        self.lib.sil_set_short(CH[ch], 1 if on else 0)

    def ac_amp(self, vpk):
        self.lib.sil_set_ac_amp(vpk)

    def button(self, down):
        self.lib.sil_set_button(1 if down else 0)

    def noise(self, lsb, offset_lsb=0.0):
        self.lib.sil_set_noise(lsb, offset_lsb)

    def param(self, name, value):
        self.lib.sil_set_param(name.encode(), value)


class SilBoard:
    """Serial-port stand-in for dashboard.py. Real-time, thread-safe."""

    def __init__(self, seed=1):
        self.sil = Sil(seed)
        self.lock = threading.Lock()
        self.rx = queue.Queue()
        self._pending = ""
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        t_next = time.perf_counter()
        while True:
            t_next += 0.01
            with self.lock:
                self.sil.lib.sil_step(20)  # 10 ms of samples
                self._drain()
            d = t_next - time.perf_counter()
            if d > 0:
                time.sleep(d)
            else:
                t_next = time.perf_counter()

    def _drain(self):
        self._pending += self.sil.read()
        while "\n" in self._pending:
            line, self._pending = self._pending.split("\n", 1)
            self.rx.put(line + "\n")

    # plant commands are handled here; everything else goes to the firmware core
    def _plant(self, body):
        t = body.upper().replace(" ", ",").split(",")
        if t[0] == "SHORT" and len(t) >= 3 and t[1] in ("DC1", "DC2"):
            self.sil.short(t[1], t[2] == "ON")
            return "# PLANT: %s load %s" % (t[1], "shorted" if t[2] == "ON" else "restored")
        if t[0] == "AMP" and len(t) >= 3:
            self.sil.ac_amp(float(t[2]))
            return "# PLANT: myDAQ AO0 amplitude %s Vpk" % t[2]
        if t[0] == "BUTTON":
            self.sil.button(1)
            threading.Timer(0.2, lambda: self.sil.button(0)).start()
            return "# PLANT: B1 pressed"
        return None

    def write(self, data: bytes):
        for line in data.decode().splitlines():
            line = line.strip()
            if not line:
                continue
            body = line
            if line.startswith("$") and "*" in line:
                body = line[1:line.rfind("*")]
            with self.lock:
                note = self._plant(body)
                if note is not None:
                    self.rx.put(note + "\r\n")
                else:
                    self.sil.cmd(line)
                    self._drain()

    def readline(self):
        try:
            return self.rx.get(timeout=0.2).encode()
        except queue.Empty:
            return b""
