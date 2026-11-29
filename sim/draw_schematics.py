"""Draws the simulated circuits (same values as spice/*.cir) to results/schematics.png"""
import os
import matplotlib
matplotlib.use("Agg")
import schemdraw
import schemdraw.elements as elm

NAVY, ORANGE, BLUE = "#14213D", "#D9681A", "#2B63C4"
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
schemdraw.config(fontsize=13, color=NAVY, lw=1.6)


def dc(name, pin, load, adc_a, adc_b, rs="Rs 470 Ω", fname=None):
    with schemdraw.Drawing(show=False) as d:
        src = d.add(elm.Dot(open=True).label(pin + "\n(GPIO, 3.3 V)", loc="left"))
        d += elm.Resistor().down().label("Ron ≈ 30 Ω\n(pin)", loc="bottom", fontsize=11).color("#677086")
        va = d.add(elm.Dot())
        d += elm.Line().right(1.6).at(va.center).color(BLUE)
        d += elm.Dot(open=True).color(BLUE).label("VA → " + adc_a, loc="right", color=BLUE)
        if load == "LED":
            l = d.add(elm.LED().down().at(va.center).label("red LED", loc="bottom"))
        else:
            l = d.add(elm.Resistor().down().at(va.center).label("1 kΩ load", loc="bottom"))
        sw = d.add(elm.Line().left(1.4).at(va.center).color(ORANGE))
        d += elm.Switch().down().color(ORANGE).label("jumper\n(short test)", loc="top", color=ORANGE)
        d += elm.Line().right(1.4).color(ORANGE)
        vb = d.add(elm.Dot().at(l.end))
        d += elm.Line().right(1.6).at(vb.center).color(BLUE)
        d += elm.Dot(open=True).color(BLUE).label("VB → " + adc_b, loc="right", color=BLUE)
        d += elm.Resistor().down().at(vb.center).label(rs, loc="bottom")
        d += elm.Ground()
        d.save(os.path.join(OUT, fname), dpi=200, transparent=False)


def ac(fname):
    with schemdraw.Drawing(show=False) as d:
        d += elm.Ground()
        src = d.add(elm.SourceSin().up().length(3).label("myDAQ AO0\n1.65 V + 1.0 Vpk\n60 Hz", loc="top", ofst=0.3))
        n1 = d.add(elm.Dot())
        d += elm.Resistor().right().at(n1.center).label("10 kΩ", loc="top")
        c = d.add(elm.Dot())
        d += elm.Line().right(1.5).color(BLUE)
        d += elm.Dot(open=True).color(BLUE).label("PB0 (i)", loc="right", color=BLUE)
        d += elm.Capacitor().down().at(c.center).length(3).label("100 nF", loc="bottom")
        d += elm.Ground()
        d += elm.Line().up(1.8).at(n1.center)
        d += elm.Resistor().right().label("2.2 kΩ", loc="top")
        d += elm.Line().right(1.5).color(BLUE)
        d += elm.Dot(open=True).color(BLUE).label("PA4 (v)", loc="right", color=BLUE)
        d.save(os.path.join(OUT, fname), dpi=200, transparent=False)


dc("DC1", "PA6 / D12", "LED", "PC0", "PA0", "Rs1 470 Ω", "sch_dc1.png")
dc("DC2", "PA7 / D11", "R", "PC1", "PA1", "Rs2 470 Ω", "sch_dc2.png")
ac("sch_ac1.png")
print("ok")
