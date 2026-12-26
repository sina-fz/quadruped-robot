"""Write bom.csv. Motor rows come from params.py; other rows state whether the price was seen on a listing or is an estimate."""
import csv, pathlib
from params import Params, total_mass

p = Params(); rows, use = [], {}
for j, a in p.act.items():
    use.setdefault(a.name, [a, []])[1].append(j)
for n, (a, js) in sorted(use.items(), key=lambda kv: -kv[1][0].peak):
    q = 2 * len(js)
    rows.append((f"RobStride {n} actuator (driver + 2 encoders inside)", q, a.price_usd, "listed: Seeed Studio, 2026-12-26",
                 f"{', '.join(js)}; {a.cont_stall:g} N.m holding / {a.peak:g} N.m peak; {a.mass:g} kg"))
E, L = "ESTIMATE, not quoted", "listed"
rows += [
    ("Robot hand, Aero Hand Open kit (7 motors, <0.4 kg)", 2, 314, f"{L}: third-party pages; confirm with TetherIA", "bought units may go in a product; making them from the design files is non-commercial only"),
    ("Jetson Orin Nano Super dev kit", 1, 249, f"{L}: NVIDIA list price; stock reported tight", "runs the policy and balance loop"),
    ("Depth camera (RealSense D435i class)", 1, 450, E, "faces forward when standing"),
    ("Wide RGB camera", 1, 40, E, "faces forward when driving"),
    ("Dual-channel USB-CAN FD adapter, Linux version", 2, 80, E, "one bus per limb: 4 or 6 motors each"),
    ("IMU, 200 Hz or faster", 1, 40, E, "bolted to the spine frame"),
    ("Battery 48 V 13S2P 21700, 10 Ah, 40 A+ BMS", 1, 250, E, "generic packs are listed at $100-160, usually 30 A or less"),
    ("Power: e-stop, contactor, precharge, fuses, 48 V converters, brake resistor", 1, 220, E, "motors push energy back when the robot lowers itself"),
    ("Wheels, 180 x 45 mm, rubber tyre", 4, 30, E, "hub fits the RS06"),
    ("Frame and links, aluminium CNC + PA-CF prints", 1, 900, E, "needs quotes once the links are detailed"),
    ("Bearings, fasteners, cable, connectors", 1, 250, E, ""),
]
tot = sum(q * c for _, q, c, *_ in rows); mot = sum(q * c for n, q, c, *_ in rows if "RobStride" in n)
listed = sum(q * c for _, q, c, s, _ in rows if s.startswith("listed"))
out = pathlib.Path(__file__).parent.parent / "bom.csv"
with out.open("w", newline="", encoding="utf8") as f:
    w = csv.writer(f); w.writerow(["item", "qty", "unit_usd", "total_usd", "price_basis", "notes"])
    for n, q, c, s, note in rows:
        w.writerow([n, q, c, q * c, s, note])
    w.writerow(["TOTAL before tax, shipping, spares", "", "", tot, f"${listed} listed, ${tot - listed} estimated", f"robot mass {total_mass(p):.1f} kg"])
print(f"motors ${mot}, total ${tot} (listed ${listed}, estimated ${tot - listed}), motor mass {sum(2 * a.mass for a in p.act.values()):.1f} kg of {total_mass(p):.1f}")
