"""Write bom.csv. Motors, metal parts, bearings and screws are counted from params.py; every row says whether its price was seen or is a guess."""
import csv, pathlib
from collections import Counter
from params import Params, piece_of, total_mass
from screws import motor_screws, parts_of, plate_screws

p = Params(); rows, use = [], {}
twice = lambda body, name: 1 if body == "trunk" else 2                # limb parts are listed once and needed twice
metal, screws, nuts = Counter(), Counter(), 0
for body, parts in parts_of(p)[0].items():
    for n in {piece_of(q.name) for q in parts if q.kind == "structure" and "bearing" not in piece_of(q.name).removeprefix("bearing_block")}:
        if not n.startswith("shell") and n != "cable_cap":                 # those are printed
            metal["electronics_tray" if n == "electronics" else n.removesuffix("_L").removesuffix("_R")] += twice(body, n)
for s in motor_screws(p) + plate_screws(p):
    screws[f"M{s.thread * 1000:.0f}x{s.length * 1000:.0f}"] += twice(s.body, "")
    nuts += s.nut * twice(s.body, "")
for j, a in p.act.items():
    use.setdefault(a.name, [a, []])[1].append(j)
for n, (a, js) in sorted(use.items(), key=lambda kv: -kv[1][0].peak):
    q = 2 * len(js)
    rows.append((f"RobStride {n} actuator (driver + 2 encoders inside)", q, a.price_usd, "listed: Seeed Studio, 2026-12-26",
                 f"{', '.join(js)}; {a.cont_stall:g} N.m holding / {a.peak:g} N.m peak; {a.mass:g} kg"))
E, L = "ESTIMATE, not quoted", "listed"
rows += [
    ("Robot hand, Aero Hand Open kit, <0.4 kg, with its 7 finger motors (Feetech HLS3606M) and its board in the palm", 2, 314, f"{L}: third-party pages; confirm with TetherIA", "a spare finger motor is about $30; bought units may go in a product; making them from the design files is non-commercial only"),
    ("Hand power: 48 V to 6 V, 11 A converter, Pololu D42V110F6", 2, 40, E, "in the hand power box on each forearm; the hand needs 6 V and up to 10 A"),
    ("Hand controller: XIAO ESP32-S3, servo bus adapter, CAN chip, small 5 V regulator, printed box", 2, 40, E, "in the same box; turns CAN messages into commands for the 7 finger motors"),
    ("Jetson Orin Nano Super dev kit", 1, 249, f"{L}: NVIDIA list price; stock reported tight", "runs the policy and balance loop"),
    ("Depth camera (RealSense D435i class)", 1, 450, E, "faces forward when standing"),
    ("Wide RGB camera", 1, 40, E, "faces forward when driving"),
    ("Dual-channel USB-CAN FD adapter, Linux version", 2, 80, E, "one bus per limb: 4 or 6 motors each"),
    ("Motion sensor (IMU), 500 Hz or faster over SPI", 1, 40, E, "bolted under the back plate, wired to the 40-pin header of the computer"),
    ("Battery 48 V 13S2P 21700, 10 Ah, 40 A+ BMS", 1, 250, E, "generic packs are listed at $100-160, usually 30 A or less"),
    ("Contactor, Albright SW60B, 48 V coil", 1, 90, E, "the switch that the stop button opens; 80 A"),
    ("Power board: soft start, one fuse per limb, brake switch at 57 V", 1, 120, E, "has to be made; motors push energy back when the robot lowers itself"),
    ("Brake resistor 10 ohm 50 W, stop button with a wireless twin, 48 V to 12 V converter (Pololu D42V55F12)", 1, 110, E, "the converter feeds the computer and the cameras"),
    ("Wheels, 180 x 45 mm, rubber tyre", 4, 30, E, "hub fits the RS06"),
    ("Metal parts, aluminium 6061, cut, bent, turned or welded", sum(metal.values()), 60, E, "needs quotes; " + ", ".join(f"{k} {v}" for k, v in sorted(metal.items()))),
    ("Printed body shell and covers, PA-CF", 1, 150, E, "about 1.5 kg of covers; not in the robot's weight"),
    ("Ball bearing 6202-2RS, 15 x 35 x 11 mm", 2, 4, E, "front hip bearings"),
    ("Ball bearing 6701-2RS, 12 x 18 x 4 mm", 2, 6, E, "far end of the hand hinge"),
    ("Screws, class 8.8 or better, with thread lock", sum(screws.values()), 0.2, E, ", ".join(f"{v} {k}" for k, v in sorted(screws.items(), key=lambda x: (x[0][:2], int(x[0][3:]))))),
    ("Rivet nuts M3", nuts, 0.3, E, "for threads in the thin sheet parts"),
    ("Cable, plugs (XT30 2+2 and others), straps, foam", 1, 200, E, "routes and lengths are worked out, exact clips are not"),
]
tot = sum(q * c for _, q, c, *_ in rows); tot = round(tot); mot = sum(q * c for n, q, c, *_ in rows if "RobStride" in n)
listed = sum(q * c for _, q, c, s, _ in rows if s.startswith("listed"))
out = pathlib.Path(__file__).parent.parent / "bom.csv"
with out.open("w", newline="", encoding="utf8") as f:
    w = csv.writer(f); w.writerow(["item", "qty", "unit_usd", "total_usd", "price_basis", "notes"])
    for n, q, c, s, note in rows:
        w.writerow([n, q, c, round(q * c), s, note])
    w.writerow(["TOTAL before tax, shipping, spares", "", "", tot, f"${listed} listed, ${tot - listed} estimated", f"robot mass {total_mass(p):.1f} kg"])
print(f"motors ${mot}, total ${tot} (listed ${listed}, estimated ${tot - listed}), motor mass {sum(2 * a.mass for a in p.act.values()):.1f} kg of {total_mass(p):.1f}")
