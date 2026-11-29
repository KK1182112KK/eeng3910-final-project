"""
run_all.py - runs every simulation for the EENG 3910 final project and writes
results/ (PNG figures for the slides, CSV tables, and a PASS/FAIL scenario log).

  1. Circuit level   : ngspice transient / AC analysis of the real netlists (spice/)
  2. Firmware level  : SIL virtual Nucleo = the real fp_core.c + mirrored 2 kHz ISR
                       + circuit and 12-bit ADC models (sil/)
  3. Cross-check     : hand calculation vs SPICE vs firmware result, one table

Usage:  python run_all.py            (needs numpy, matplotlib; ngspice optional:
                                      if missing, the saved spice/*.dat files are used)
"""
import csv
import math
import os
import random
import shutil
import subprocess
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "sil"))
from silboard import Sil  # noqa: E402

OUT = os.path.join(HERE, "results")
SP = os.path.join(HERE, "spice")
os.makedirs(OUT, exist_ok=True)

NAVY, ORANGE, BLUE, RED, GREEN, MUTE, LINE = "#14213D", "#D9681A", "#2B63C4", "#B3261E", "#1E7A46", "#677086", "#D9DDE4"
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 12, "axes.edgecolor": MUTE, "axes.labelcolor": NAVY,
    "xtick.color": MUTE, "ytick.color": MUTE, "axes.grid": True, "grid.color": LINE, "grid.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False, "axes.titleweight": "bold", "axes.titlesize": 14,
    "axes.titlecolor": NAVY, "figure.facecolor": "white", "savefig.facecolor": "white", "legend.frameon": False,
})
LOG = []


def check(name, ok, detail):
    LOG.append(("PASS" if ok else "FAIL", name, detail))
    print("%s  %-46s %s" % ("PASS" if ok else "FAIL", name, detail))


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name), dpi=200)
    plt.close(fig)


# ============================================================ 1. SPICE
def run_spice():
    if shutil.which("ngspice"):
        for f in ("dc1_short", "dc2_short", "ac1_front", "ac1_bode"):
            subprocess.run(["ngspice", "-b", f + ".cir"], cwd=SP, stdout=open(os.path.join(SP, f + ".log"), "w"),
                           stderr=subprocess.STDOUT, check=True)
    else:
        print("ngspice not found: using saved spice/*.dat results")


def meas(logname, key):
    for line in open(os.path.join(SP, logname)):
        if line.strip().startswith(key) and "=" in line:
            return float(line.split("=")[1].split()[0])
    raise KeyError(key)


def load_dat(name, ncols):
    d = np.loadtxt(os.path.join(SP, name))
    t = d[:, 0]
    return t, [d[:, 2 * k + 1] for k in range(ncols)]


def spice_figures():
    # DC1 short transient
    t, (va, vb) = load_dat("dc1_short.dat", 2)
    t2, (va2, vb2) = load_dat("dc2_short.dat", 2)
    fig, ax = plt.subplots(figsize=(8.8, 4.6))
    ax.plot(t * 1e3, vb / 470 * 1e3, color=BLUE, lw=2.2, label="DC1 (red LED load)")
    ax.plot(t2 * 1e3, vb2 / 470 * 1e3, color=MUTE, lw=1.8, ls="--", label="DC2 (1 kΩ load)")
    ax.axhline(5.0, color=RED, lw=1.5, ls=":")
    ax.text(1, 5.15, "trip limit 5 mA", color=RED, fontsize=11)
    ax.axvline(10, color=LINE, lw=1)
    ax.axvline(60, color=LINE, lw=1)
    ax.annotate("GPIO ON", (10, 0.3), xytext=(13, 0.3), color=NAVY, fontsize=11)
    ax.annotate("load shorted\n(jumper)", (60, 0.3), xytext=(63, 0.3), color=NAVY, fontsize=11)
    ax.set_xlabel("time (ms)")
    ax.set_ylabel("load current (mA)")
    ax.set_title("SPICE: load current before and after shorting the load")
    ax.set_ylim(0, 7.5)
    ax.legend(loc="center right")
    save(fig, "spice_dc_short.png")

    # AC1 front end
    t, (ao, pa4, pb0) = load_dat("ac1_front.dat", 3)
    m = t >= 0.150
    tt = (t[m] - 0.150) * 1e3
    fig, ax = plt.subplots(figsize=(8.8, 4.6))
    ax.plot(tt, pa4[m], color=NAVY, lw=2.2, label="PA4: voltage channel (ADC)")
    ax.plot(tt, pb0[m], color=ORANGE, lw=2.2, label="PB0: current channel after 10 kΩ / 100 nF")
    ax.axhline(1.65, color=MUTE, lw=1, ls=":")
    ax.axhspan(0, 3.3, color="#EEF2F8", zorder=-5)
    ax.set_ylim(0, 3.3)
    ax.set_xlabel("time (ms)")
    ax.set_ylabel("ADC input (V)")
    ax.set_title("SPICE: AC1 inputs stay inside the 0 to 3.3 V ADC range")
    ax.legend(loc="lower right")
    save(fig, "spice_ac1_waveforms.png")

    # Bode
    d = np.loadtxt(os.path.join(SP, "ac1_bode.dat"))
    f, db, ph = d[:, 0], d[:, 1], d[:, 3]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.8, 5.2), sharex=True)
    a1.semilogx(f, db, color=ORANGE, lw=2.2)
    a1.set_ylabel("gain (dB)")
    a1.set_title("SPICE: current-path RC network, 60 Hz marked")
    a2.semilogx(f, np.degrees(ph), color=ORANGE, lw=2.2)
    a2.set_ylabel("phase (°)")
    a2.set_xlabel("frequency (Hz)")
    for a in (a1, a2):
        a.axvline(60, color=NAVY, lw=1.2, ls="--")
    g60, p60 = meas("ac1_bode.log", "g60"), math.degrees(meas("ac1_bode.log", "p60"))
    a2.annotate("60 Hz: gain %.3f, phase %.1f°" % (g60, p60), (60, p60), xytext=(150, -30), color=NAVY,
                arrowprops=dict(arrowstyle="->", color=NAVY))
    save(fig, "spice_ac1_bode.png")
    return g60, p60


# ============================================================ 2. SIL scenarios
def new(seed=1):
    s = Sil(seed)
    s.cmd("PING")
    return s


def keepalive(s, seconds, dt=0.5):
    """advance time while the dashboard keeps pinging once per dt"""
    n = int(round(seconds / dt))
    for _ in range(n):
        s.step_s(dt)
        s.cmd("PING")


def steady_state():
    s = new()
    s.cmd("SET,DC1,ON")
    s.cmd("SET,DC2,ON")
    s.cmd("SET,AC1,ON")
    s.cmd("SET,AC2,ON")
    keepalive(s, 3.0)
    r = {}
    for c in ("DC1", "DC2", "AC1", "AC2"):
        r[c] = {k: s.meas(c, k) for k in ("v", "i", "p", "s", "pf")}
        r[c]["true_i"] = s.true(c, "i") if c in ("DC1", "DC2") else None
        r[c]["true_v"] = s.true(c, "v") if c in ("DC1", "DC2") else None
    s.read()
    return r


def trip_timeline():
    """DC1 short: firmware-measured current per 100 ms window, state, GPIO"""
    s = new()
    s.cmd("SET,DC1,ON")
    s.cmd("SET,DC2,ON")
    rows = []
    t_short = 1.03
    t_end = 2.2
    shorted = False
    trip_t = None
    while s.t() < t_end:
        if not shorted and s.t() >= t_short:
            s.short("DC1", 1)
            shorted = True
        s.step_s(0.0005)
        if int(round(s.t() * 2000)) % 1000 == 0:
            s.cmd("PING")
        rows.append((s.t(), s.true("DC1", "i") * 1e3, s.meas("DC1", "i") * 1e3, s.lib.sil_state(0), s.gpio("DC1"),
                     s.meas("DC2", "i") * 1e3, s.lib.sil_state(1)))
        if trip_t is None and s.state("DC1") == "FAULT":
            trip_t = s.t()
    out = s.read()
    a = np.array(rows)
    fig, (ax, bx) = plt.subplots(2, 1, figsize=(8.8, 5.4), sharex=True, gridspec_kw={"height_ratios": [3, 1.2]})
    ax.plot(a[:, 0], a[:, 1], color=MUTE, lw=1.5, label="actual circuit current (model)")
    ax.step(a[:, 0], a[:, 2], where="post", color=BLUE, lw=2.4, label="firmware reading (100 ms windows)")
    ax.plot(a[:, 0], a[:, 5], color=GREEN, lw=1.8, ls="--", label="DC2 firmware reading (unaffected)")
    ax.axhline(5, color=RED, ls=":", lw=1.5)
    ax.text(0.02, 5.15, "limit 5 mA", color=RED, fontsize=11)
    ax.axvline(t_short, color=NAVY, lw=1)
    ax.text(t_short + 0.01, 0.4, "short", color=NAVY, fontsize=11)
    ax.axvline(trip_t, color=RED, lw=1)
    ax.text(trip_t + 0.01, 0.4, "trip +%.0f ms" % ((trip_t - t_short) * 1e3), color=RED, fontsize=11)
    ax.set_ylabel("DC1 current (mA)")
    ax.set_ylim(0, 7.8)
    ax.set_title("SIL: firmware detects the short and opens DC1")
    ax.legend(loc="upper left", fontsize=10)
    bx.step(a[:, 0], a[:, 3], where="post", color=NAVY, lw=2.2)
    bx.set_yticks([0, 1, 2])
    bx.set_yticklabels(["OFF", "ON", "FAULT"])
    bx.set_ylim(-0.3, 2.4)
    bx.set_xlabel("time (s)")
    bx.set_ylabel("DC1 state")
    save(fig, "sil_dc1_trip.png")
    ev = [l for l in out.splitlines() if "TRIP" in l]
    return trip_t - t_short, ev, a


def trip_latency_mc(n=300):
    """random short instants: distribution of detection time"""
    rnd = random.Random(7)
    lat = []
    for k in range(n):
        s = new(seed=100 + k)
        s.cmd("SET,DC1,ON")
        t_short = 0.5 + rnd.random() * 0.5
        s.step_s(t_short)
        s.cmd("PING")
        s.short("DC1", 1)
        t0 = s.t()
        while s.state("DC1") != "FAULT" and s.t() - t0 < 2:
            s.step_s(0.0005)
        lat.append((s.t() - t0) * 1e3)
    lat = np.array(lat)
    fig, ax = plt.subplots(figsize=(8.8, 4.2))
    ax.hist(lat, bins=np.arange(240, 410, 5), color=BLUE, edgecolor="white")
    ax.set_xlabel("time from short to trip (ms)")
    ax.set_ylabel("runs")
    ax.set_title("SIL: trip delay over %d random short instants" % n)
    ax.axvline(lat.max(), color=RED, ls="--", lw=1.2)
    ax.text(lat.max() - 2, ax.get_ylim()[1] * 0.9, "max %.0f ms" % lat.max(), color=RED, ha="right")
    save(fig, "sil_trip_latency.png")
    return lat


def ac_threshold():
    """sweep myDAQ amplitude: does AC1 trip? compare with theory"""
    amps = np.round(np.arange(1.0, 1.61, 0.02), 3)
    res = []
    for a in amps:
        s = new()
        s.ac_amp(float(a))
        s.cmd("SET,AC1,ON")
        keepalive(s, 3.0)
        res.append((a, s.meas("AC1", "i") if s.state("AC1") != "FAULT" else float("nan"), s.state("AC1") == "FAULT"))
    return res


def noise_robustness():
    """near-limit load + heavy ADC noise: confirm windows must stop nuisance trips"""
    out = []
    for lsb in (0, 2, 5, 10, 20):
        s = new(seed=3)
        s.noise(lsb, 0)
        s.cmd("SET,DC1,ON")
        s.cmd("LIMIT,DC1,3.0")  # 2.89 mA load, only 4 % below the limit
        keepalive(s, 20.0)
        out.append((lsb, s.state("DC1"), s.meas("DC1", "i") * 1e3))
    return out


def sequences():
    # ON refused while latched, RESET goes to OFF
    s = new()
    s.cmd("SET,DC1,ON")
    keepalive(s, 1)
    s.short("DC1", 1)
    keepalive(s, 1)
    s.read()
    s.cmd("SET,DC1,ON")
    r = s.read()
    check("ON is refused while DC1 is latched", "NAK" in r and s.state("DC1") == "FAULT", r.strip())
    check("GPIO stays low while latched", s.gpio("DC1") == 0, "gpio=%d" % s.gpio("DC1"))
    s.short("DC1", 0)
    s.cmd("RESET,DC1")
    check("RESET clears the latch to OFF (not ON)", s.state("DC1") == "OFF", s.state("DC1"))
    s.cmd("SET,DC1,ON")
    keepalive(s, 1)
    check("DC1 returns to normal after RESET", s.state("DC1") == "ON" and abs(s.meas("DC1", "i") * 1e3 - 2.89) < 0.05,
          "%.3f mA" % (s.meas("DC1", "i") * 1e3))
    # B1 local stop
    s.cmd("SET,DC2,ON")
    keepalive(s, 0.5)
    s.button(1)
    s.step_s(0.05)
    s.button(0)
    s.step_s(0.05)
    r = s.read()
    check("B1 press switches every channel OFF", s.state("DC1") == "OFF" and s.state("DC2") == "OFF" and "ESTOP" in r,
          "DC1=%s DC2=%s" % (s.state("DC1"), s.state("DC2")))
    # B1 bounce shorter than the debounce time is ignored
    s.cmd("SET,DC1,ON")
    s.button(1)
    s.step_s(0.005)
    s.button(0)
    s.step_s(0.05)
    check("a 5 ms contact bounce is ignored", s.state("DC1") == "ON", s.state("DC1"))
    # link lost: protection still works
    s = new()
    s.cmd("SET,DC1,ON")
    keepalive(s, 1)
    s.step_s(3.5)  # dashboard silent
    r = s.read()
    check("no PING for 3 s raises LINK,LOST", "LINK,LOST" in r, "")
    s.short("DC1", 1)
    s.step_s(1.0)
    r = s.read()
    check("trip still happens with the link down", s.state("DC1") == "FAULT" and "TRIP,DC1" in r, s.state("DC1"))
    # bad checksum rejected
    s.cmd("$SET,DC2,ON*00")
    r = s.read()
    check("frame with a wrong checksum is rejected", "NAK" in r and s.state("DC2") == "OFF", r.strip())
    # AC2 overload model
    s = new()
    s.cmd("SET,AC2,ON")
    keepalive(s, 1.5)
    s.cmd("SIM,AC2,1500")
    keepalive(s, 2.0)
    check("AC2 model overload (1.5 A > 1.2 A) trips", s.state("AC2") == "FAULT", s.state("AC2"))
    # DC2 fast trip with a low limit (2x limit for 4 samples = 2 ms)
    s = new()
    s.cmd("SET,DC2,ON")
    s.cmd("LIMIT,DC2,0.8")
    t0 = s.t()
    while s.state("DC2") != "FAULT" and s.t() - t0 < 1:
        s.step_s(0.0005)
    r = s.read()
    check("fast trip at > 2x limit within a few ms", "FAST" in r and (s.t() - t0) < 0.01,
          "%.1f ms" % ((s.t() - t0) * 1e3))


# ============================================================ main
def main():
    run_spice()
    g60, p60 = spice_figures()
    hand = {
        "dc1_i": (3.3 - 1.856) / (470 + 30), "dc2_i": 3.3 / 1500, "dc_short_i": 3.3 / 500.05,
        "ac_gain": 1 / math.sqrt(1 + (2 * math.pi * 60 * 1e4 * 1e-7) ** 2),
        "ac_phase": -math.degrees(math.atan(2 * math.pi * 60 * 1e4 * 1e-7)),
    }
    sp = {
        "dc1_i": meas("dc1_short.log", "vb_on") / 470, "dc1_v": meas("dc1_short.log", "va_on") - meas("dc1_short.log", "vb_on"),
        "dc2_i": meas("dc2_short.log", "vb_on") / 470, "dc2_v": meas("dc2_short.log", "va_on") - meas("dc2_short.log", "vb_on"),
        "dc1_sh": meas("dc1_short.log", "vb_sh") / 470, "dc2_sh": meas("dc2_short.log", "vb_sh") / 470,
    }
    ss = steady_state()
    ac_irms = 1.0 * hand["ac_gain"] * 1.41421 / math.sqrt(2)
    ac_p = 120.0 * ac_irms * math.cos(math.radians(hand["ac_phase"]))
    rows = [
        ("DC1 current (mA)", hand["dc1_i"] * 1e3, sp["dc1_i"] * 1e3, ss["DC1"]["i"] * 1e3),
        ("DC1 LED voltage (V)", 1.856, sp["dc1_v"], ss["DC1"]["v"]),
        ("DC2 current (mA)", hand["dc2_i"] * 1e3, sp["dc2_i"] * 1e3, ss["DC2"]["i"] * 1e3),
        ("DC2 load voltage (V)", hand["dc2_i"] * 1000, sp["dc2_v"], ss["DC2"]["v"]),
        ("Shorted load current (mA)", hand["dc_short_i"] * 1e3, sp["dc1_sh"] * 1e3, None),
        ("AC1 Vrms (V, scaled)", 120.0, None, ss["AC1"]["v"]),
        ("AC1 Irms (A, scaled)", ac_irms, None, ss["AC1"]["i"]),
        ("AC1 real power (W)", ac_p, None, ss["AC1"]["p"]),
        ("AC1 power factor", math.cos(math.radians(hand["ac_phase"])), math.cos(math.radians(p60)), ss["AC1"]["pf"]),
        ("AC1 current lag (deg)", -hand["ac_phase"], -p60, None),
    ]
    with open(os.path.join(OUT, "crosscheck.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["quantity", "hand calculation", "SPICE", "firmware (SIL)", "hardware (fill in)"])
        for r in rows:
            w.writerow([r[0]] + ["" if v is None else "%.4g" % v for v in r[1:]] + [""])
    print("\nCross-check")
    for r in rows:
        print("  %-28s " % r[0] + "  ".join("%10s" % ("-" if v is None else "%.4g" % v) for v in r[1:]))
    for name, h, s_, f in rows:
        ref = s_ if s_ is not None else h
        if f is not None:
            err = abs(f - ref) / abs(ref) * 100
            check("firmware vs model: " + name, err < 1.0, "%.3f %% error" % err)

    dt, ev, _ = trip_timeline()
    check("DC1 short trips DC1 only", len(ev) == 1 and "DC1" in ev[0], ev[0] if ev else "no event")
    lat = trip_latency_mc()
    check("trip delay <= 3 full windows + the partial one (400 ms)", lat.max() <= 400.5,
          "min %.0f / mean %.0f / max %.0f ms" % (lat.min(), lat.mean(), lat.max()))
    np.savetxt(os.path.join(OUT, "trip_latency_ms.csv"), lat, fmt="%.1f", header="trip delay ms", comments="")

    thr = ac_threshold()
    first_trip = next((a for a, _, tr in thr if tr), None)
    theory = 1.2 / (hand["ac_gain"] * 1.41421 / math.sqrt(2))
    check("AC1 trip amplitude matches theory", first_trip is not None and abs(first_trip - theory) <= 0.03,
          "trips from %.2f Vpk, theory %.3f Vpk" % (first_trip, theory))
    fig, ax = plt.subplots(figsize=(8.8, 4.2))
    a = np.array([r[0] for r in thr])
    i_th = a * hand["ac_gain"] * 1.41421 / math.sqrt(2)
    ax.plot(a, i_th, color=MUTE, lw=1.5, ls="--", label="theory")
    ok = [(x, y) for x, y, tr in thr if not tr]
    ax.plot([x for x, _ in ok], [y for _, y in ok], "o", color=BLUE, label="firmware reading, channel ON")
    tr = [x for x, _, t in thr if t]
    ax.plot(tr, [x * hand["ac_gain"] for x in tr], "x", color=RED, ms=9, mew=2, label="channel tripped")
    ax.axhline(1.2, color=RED, ls=":", lw=1.5)
    ax.text(1.0, 1.215, "limit 1.2 A", color=RED, fontsize=11)
    ax.set_xlabel("myDAQ AO0 amplitude (V peak)")
    ax.set_ylabel("AC1 current (A rms, scaled)")
    ax.set_title("SIL: AC1 trips exactly where the limit is crossed")
    ax.legend(loc="upper left", fontsize=10)
    save(fig, "sil_ac1_threshold.png")

    nz = noise_robustness()
    for lsb, st, ma in nz:
        check("no nuisance trip at 2.89 mA / 3.0 mA limit, noise %d LSB" % lsb, st == "ON", "%s, %.3f mA" % (st, ma))

    sequences()

    with open(os.path.join(OUT, "scenario_log.txt"), "w") as f:
        for r in LOG:
            f.write("%s  %-60s %s\n" % r)
        f.write("\n%d of %d checks passed\n" % (sum(r[0] == "PASS" for r in LOG), len(LOG)))
    print("\n%d of %d checks passed" % (sum(r[0] == "PASS" for r in LOG), len(LOG)))


if __name__ == "__main__":
    main()
