"""STEP envelopes for every part, generated from results/poses.json (which comes from robot/params.py).

Motors are true outside dimensions. Links are design envelopes: they fix where material may go, not how to machine it.
Usage: python cad/build_cad.py drive|crouch|stand|parts
Each assembly is also checked for solids that cut into each other.
"""
import json, math, pathlib, sys
from build123d import Box, Color, Compound, Cylinder, Location, Pos, Rot, chamfer, export_step, fillet

ROOT = pathlib.Path(__file__).parent.parent
OUT = ROOT / "cad" / "step"; OUT.mkdir(parents=True, exist_ok=True)
MM = 1000.0
MOTOR_L = 50.5   # RS06 length, mm


def color(n):
    if "wheel:" in n or n.endswith("_wheel"): return Color(0.08, 0.08, 0.09)
    if "motor" in n: return Color(0.15, 0.17, 0.21)
    if "hand" in n: return Color(0.95, 0.55, 0.15)
    if any(k in n for k in ("battery", "compute", "wiring", "sensor")): return Color(0.2, 0.45, 0.75)
    return Color(0.80, 0.82, 0.86)


def hand(w, t, l, side):
    """Palm, four fingers and a thumb inside the Aero Hand Open envelope. Fingers point to -z, palms face each other."""
    palm_l, f_l, f_w = l * 0.50, l * 0.50, w * 0.19
    s = Pos(0, 0, l / 2 - palm_l / 2) * Box(w * 0.88, t * 0.55, palm_l)
    for i in range(4):
        k = (1.0, 0.94, 0.88, 0.76)[i]
        s += Pos(-w * 0.44 + f_w / 2 + i * (w * 0.88 - f_w) / 3, 0, l / 2 - palm_l - f_l * k / 2) * Box(f_w, t * 0.34, f_l * k)
    return s + Pos(w * 0.36, -side * t * 0.33, l * 0.08) * Box(f_w * 1.2, t * 0.34, l * 0.34)


def hollow(sz, wall):
    """Tube open at both ends along x."""
    return Box(*sz) - Box(sz[0], sz[1] - 2 * wall, sz[2] - 2 * wall)


def solid(g):
    n, sz = g["name"], [v * MM for v in g["size"]]
    side = -1 if "_R:" in n else 1
    if g["shape"] == "cyl":
        s = Cylinder(sz[0] / 2, sz[1])
        if n.endswith("_wheel"):
            s = fillet(s.edges(), 9)
            s -= Cylinder(sz[0] / 2 - 26, sz[1])          # open hub: the motor sits inside
            # Web on the motor's outboard output face (local -z on the left side, +z on the right).
            z0, th = MOTOR_L / 2 + 0.2, 5
            s += Pos(0, 0, -side * (z0 + th / 2)) * Cylinder(sz[0] / 2 - 14, th)
            lip = z0 - sz[1] / 2 + 1
            s += Pos(0, 0, -side * (z0 - lip / 2)) * (Cylinder(sz[0] / 2 - 14, lip) - Cylinder(sz[0] / 2 - 26, lip))
        else:
            s = chamfer(s.edges(), 1.5)
        return s
    if n.endswith(":hand"):
        return hand(sz[0], sz[1], sz[2], side)
    if n.endswith(":spine_frame"):
        return hollow(sz, 4)
    if n.endswith(":shell"):
        return hollow(sz, 1.5)
    if n.endswith(":wrist_housing"):
        return Box(*sz) - Rot(90, 0, 0) * Cylinder(28.7, sz[1])
    s = Box(*sz)
    r = min(sz) * 0.2
    try:
        return fillet(s.edges(), r)
    except Exception:
        return s


def place(g):
    s = solid(g)
    s = Location(tuple(v * MM for v in g["pos"]), _euler(*g["quat"])) * s
    s.label = g["name"].replace(":", "__"); s.color = color(g["name"])
    return s


def _euler(w, x, y, z):
    """Intrinsic XYZ Euler angles in degrees, the convention build123d Location uses."""
    r00, r01, r02 = 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)
    r12, r22 = 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)
    r10, r11 = 2 * (x * y + w * z), 1 - 2 * (x * x + z * z)
    b = math.asin(max(-1, min(1, r02)))
    if abs(r02) < 0.999999:
        a, c = math.atan2(-r12, r22), math.atan2(-r01, r00)
    else:
        a, c = math.atan2(r10, r11), 0.0
    return tuple(math.degrees(v) for v in (a, b, c))


if __name__ == "__main__":
    P = json.loads((ROOT / "results" / "poses.json").read_text())
    what = sys.argv[1]
    if what == "parts":
        seen, d = [], OUT / "parts"; d.mkdir(exist_ok=True)
        for g in P["drive"]:
            body, part = g["name"].split(":")
            if body.endswith("_R") or part.endswith("_R") or part in seen:
                continue
            seen.append(part); s = solid(g); s.label = part; s.color = color(g["name"])
            export_step(s, str(d / f"{part}.step"))
        print("parts:", len(seen))
    else:
        parts = [place(g) for g in P[what]]
        asm = Compound(label=f"robot_{what}", children=parts)
        export_step(asm, str(OUT / f"robot_{what}.step"))
        b = asm.bounding_box()
        clash, n = [], 0
        boxes = [p.bounding_box() for p in parts]
        for i in range(len(parts)):
            for j in range(i + 1, len(parts)):
                a_, b_ = boxes[i], boxes[j]
                if any(tuple(a_.max)[k] <= tuple(b_.min)[k] + 0.05 or tuple(b_.max)[k] <= tuple(a_.min)[k] + 0.05 for k in range(3)):
                    continue
                n += 1
                both = parts[i] & parts[j]
                vol = 0 if both is None else (sum(x.volume for x in both) if isinstance(both, (list, tuple)) else both.volume)
                if vol > 20:
                    clash.append((round(vol), parts[i].label, parts[j].label))
        print(f"{what}: {n} touching or nearby pairs intersected as solids, {len(clash)} overlap by more than 20 mm3")
        for c in sorted(clash, reverse=True):
            print("   ", *c)
        # Placement check against the simulator's own positions.
        err = max((abs(p.bounding_box().center().X / MM - g["pos"][0]) + abs(p.bounding_box().center().Z / MM - g["pos"][2]))
                  for p, g in zip(parts, P[what]) if not g["name"].endswith(":hand"))
        print(f"{what}: {len(parts)} parts, L {b.size.X:.0f} x W {b.size.Y:.0f} x H {b.size.Z:.0f} mm, max placement error {err * 1000:.2f} mm")
