"""Would the electrical and the embedded engineer sign this? Every number they ask for, next to its limit.

python robot/electronics.py measure    currents in every limb over several hard runs  -> results/currents.json
python robot/electronics.py            use them                                       -> results/electronics.json

Limits marked "assumed" are ours: no maker gives them. The rest comes from data sheets and manuals (docs/review.md has the sources).
"""
import json, math, pathlib, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from params import BOARDS, HAND_SERVOS, MOUNTS, SERVO, TRAY, Params, bodies

OUT = pathlib.Path(__file__).parent.parent / "results"
CASES = {"nominal": {}, "6.5 kg extra": dict(extra_mass=6.5), "1 kg per hand": dict(payload=1.0), "shove 30": dict(push=30), "shove -20": dict(push=-20),
         "noise, 12 ms": dict(noise=True, delay_ms=12), "empty battery": dict(volts=36.0)}
LEG = ("hip_roll", "hip_pitch", "knee", "rear_wheel")                                  # in the order the cable passes them
ARM = ("sh_pitch", "sh_roll", "arm_yaw", "elbow", "wrist", "front_wheel")

# ---- battery and power
CELLS, AH, V_MIN, V_NOM, V_FULL = 13, 10.0, 42.0, 46.8, 54.6      # empty: 3.2 V per cell, without load
R_PACK = 0.13                   # ohm, 13 x (20 milliohm / 2 in parallel). Assumed
BMS = 40.0                      # A, what the battery's own protection lets through
P_CAP = 1900.0                  # W, the software never asks for more than this: supply.py shows that the robot still passes
COMPUTER = 25.0 + 8.0           # W, computer at its 25 W setting, cameras and adapters
IDLE = 20 * 1.0                 # W, twenty motor drivers doing nothing. Assumed
V_MOTOR = (24.0, 60.0)          # RobStride manuals: working range. Above 60 V the driver reports a fault
V_BRAKE, R_BRAKE, P_BRAKE = 57.0, 10.0, 50.0       # the brake switch turns the resistor on at this voltage
XT30, XT30_PEAK = 15.0, 30.0    # A, continuous and short, from sellers of the plug. RobStride's sockets are XT30 (2+2)
FUSE = 20.0                     # A, one per limb
OHM_PER_M = {16: .0132, 18: .0210, 10: .0033}      # copper wire by gauge
CONTACTOR = 80.0                # A, Albright SW60B
# ---- the hand
V_HAND, A_HAND, A_CONVERTER = 6.0, 10.0, 11.0      # maker's supply; Pololu D42V110F6
A_STALL = 1.3                   # A, one finger motor blocked, from the listing of the near-identical HL-3606
# ---- messages
BIT = 1e-6                      # s, CAN at 1 Mbit/s, the most the motors can do
FRAME = 160 * BIT               # one message with 8 data bytes and a long address, with the most stuffing bits
LEG_HZ, ARM_HZ, HAND_HZ = 500, 250, 50
USB_PORTS = 4                   # on the Jetson Orin Nano developer kit


def measure(name):
    """Current drawn by each limb, A, every millisecond, at the battery voltage of that case."""
    from mission import Mission, Case
    c = Case(name, **CASES[name]); M = Mission(c).run()
    P = M.TAU * M.W + 1.5 * (M.TAU / M.kt) ** 2 * M.rl                                 # W per motor: mechanical + heat in the windings. Negative: it gives power back
    V = min(c.volts, V_NOM)
    limb = {f"{n}_{s}": P[:, [M.names.index(f"{j}_{s}") for j in js]].sum(1) for n, js in (("leg", LEG), ("arm", ARM)) for s in "LR"}
    tot = P.sum(1); dt = M.m.opt.timestep
    slow = lambda x, w: float(np.convolve(x, np.ones(w) / w, "valid").max())
    one = lambda x: [float(np.sqrt((x ** 2).mean())), slow(x, 10), float(x.min())]
    ph = lambda a, b: slice(int(M.T[a] / dt), int(M.T[b] / dt))
    pv = lambda s: float(tot[ph(*s)].mean())
    motor = {j: one(np.maximum(P[:, M.names.index(j + "_L")], P[:, M.names.index(j + "_R")]) / V) for j in MOUNTS}
    return name, dict(fell=M.fell, volts=V, limbs={k: one(v / V) for k, v in limb.items()}, total=one(tot / V), mean_w=float(tot.mean()), peak_w=slow(tot, 10),
                      over_cap_ms=float((tot > P_CAP).sum()), back_w=float(-min(0, np.convolve(tot, np.ones(10) / 10, "valid").min())), back_j=float(-np.minimum(tot, 0).sum() * dt),
                      watts=dict(driving=pv((1, 2)), standing=pv((5, 6))), motor=motor)


def cables(p):
    """Straight distance from plug to plug along each limb, m, in the shape of params.py. The cable gets a third more, plus a loop at every joint it crosses."""
    trunk, rear, front = bodies(p)
    at, parts = {"trunk": np.zeros(3)}, {q.name: ("trunk", q) for q in trunk}
    for tree in (rear, front):
        for b, v in tree.items():
            at[b] = at[v[0]] + np.array(v[3]); parts.update({q.name: (b, q) for q in v[4]})
    here = lambda n: at[parts[n][0]] + np.array(parts[n][1].pos)
    start = here("power_board"); res = {}
    for n, js in (("leg", LEG), ("arm", ARM)):
        X = [start] + [here(MOUNTS[j].motor.replace("_motor", "_plug")) for j in js]
        res[n] = [1.33 * float(np.linalg.norm(b - a)) + (.06 if i else 0) for i, (a, b) in enumerate(zip(X, X[1:]))]
    res["hand"] = [sum(max(q.size) for n, (b, q) in parts.items() if n.startswith("hand_cable")) + .16]       # + through the pin and into the hand
    return res


def check(verbose=True):
    p = Params(); C = json.loads((OUT / "currents.json").read_text()); rows = []
    worst = lambda f: max(f(c) for c in C.values())

    def row(who, what, value, limit, unit, ok, note=""):
        rows.append(dict(who=who, what=what, value=float(value), limit=float(limit), unit=unit, ok=bool(ok), note=note))
    most = lambda who, what, v, lim, unit, note="": row(who, what, v, lim, unit, v <= lim, note)
    E, B = "electrical", "embedded"
    cab = cables(p)

    # ---- electrical
    for n in ("leg", "arm"):
        rms, top = (worst(lambda c: max(c["limbs"][f"{n}_{s}"][i] for s in "LR")) for i in (0, 1))
        hand = V_HAND * A_HAND / .9 / V_MIN if n == "arm" else 0.0                          # the hand's power comes down the same cable
        most(E, f"current into one {n}, average (RMS)", rms + hand, XT30, "A", "limit: the plug on the first motor, which carries the whole limb" + (". With the hand squeezing as hard as it can" if hand else ""))
        most(E, f"current into one {n}, highest 10 ms", top + hand, XT30_PEAK, "A", "same plug, for a moment")
        drop = 2 * sum(cab[n]) * OHM_PER_M[16] * (top + hand)
        most(E, f"voltage lost in the {n} cable at that moment", drop, 0.05 * V_MIN, "V", f"{sum(cab[n]):.2f} m of 16 gauge wire. Limit: 5 %")
    i_cap = (P_CAP + COMPUTER + IDLE) / V_MIN
    most(E, "battery current at the software's power limit, almost empty", i_cap, 1.25 * BMS, "A", f"the battery may give {BMS:.0f} A all day; short peaks a quarter higher are assumed to be fine")
    most(E, "same, through the main switch", i_cap, CONTACTOR, "A", "Albright SW60B")
    sag = V_MIN - i_cap * R_PACK
    row(E, "voltage left then", sag, V_MOTOR[0], "V", sag > V_MOTOR[0], "it sags under load. The motors stop working below 24 V; robustness.py runs the whole mission at 36 V")
    most(E, "voltage when full and the motors give back the most power", V_FULL + worst(lambda c: c["back_w"]) / V_FULL * R_PACK, V_BRAKE, "V", "into the battery; the brake resistor has nothing to do yet")
    most(E, "power given back, if the battery refuses it", worst(lambda c: c["back_w"]), V_BRAKE ** 2 / R_BRAKE, "W", "the brake resistor takes this much at 57 V. Motor drivers fault at 60 V")
    most(E, "energy the resistor then takes in one full run", worst(lambda c: c["back_j"]), 10 * P_BRAKE, "J", "assumed: a 50 W resistor on an aluminium plate takes ten times its rating for a second")
    base = COMPUTER + IDLE
    use = {k: max(c["watts"][k] for c in C.values()) + base for k in ("driving", "standing")}
    for k, w in use.items():
        h = CELLS * 3.6 * AH * .85 / w
        row(E, f"running time, {k}", h * 60, 60, "min", h > 1, f"{w:.0f} W with computer and idle drivers; 85 % of the battery used")
    most(E, "finger motors, all seven blocked", 7 * A_STALL, A_CONVERTER, "A", "the 6 V converter in the forearm gives 11 A, measured at 42 V in open air. With a full battery and in a closed box it is less, so this is for moments only")
    most(E, "voltage lost on the way to the hand", 2 * cab["hand"][0] * OHM_PER_M[18] * A_HAND, .05 * V_HAND, "V", f"{cab['hand'][0]:.2f} m of 18 gauge wire at 10 A")

    # ---- embedded
    load = {}
    for n, js, hz in (("leg", LEG, LEG_HZ), ("arm", ARM, ARM_HZ)):
        frames = 2 * len(js) * hz + (4 * HAND_HZ if n == "arm" else 0)                       # a command and an answer per motor
        load[n] = frames * FRAME
        most(B, f"how full the {n}'s message line is", 100 * load[n], 75, "%", f"{len(js)} motors, {hz} times a second" + (", and the hand 50 times" if n == "arm" else "") + ". Limit assumed: leave a quarter free")
    parts = {"motion sensor and its filter": 1.0, "reading it": .1, "thinking (goal for the real code)": 1.0, "USB to the adapter": .5}
    for n, js in (("leg", LEG), ("arm", ARM)):
        d = sum(parts.values()) + 2 * len(js) * FRAME * 1000 + .1
        most(B, f"from sensor to the {n}'s last motor", d, 4 if n == "leg" else 6, "ms", "the simulation waits 4 ms, and passes with 12 ms and sensor noise (rates of 2 and 4 ms come on top)" if n == "leg" else "arms do not balance the robot, so this is less strict")
    most(B, "USB devices", 4, USB_PORTS, "", "2 CAN adapters and 2 cameras. The motion sensor goes on the pin header")
    most(B, "servos on the hand's own bus", len(HAND_SERVOS), 253, "", "1 Mbit/s bus, read 50 times a second")
    # ---- does it all fit
    slab = lambda side: sum(s[0] * s[1] for s, _, sd, _ in BOARDS.values() if sd == side) / (TRAY[0] * TRAY[1] * 1e6)
    for side in ("top", "below"):
        most(E, f"electronics tray, {side}", 100 * slab(side), 100, "% of its area", "real board sizes; the lines below and the CAD check that none overlap")
    for a, (sa, ca, da, _) in BOARDS.items():
        for b, (sb, cb, db, _) in BOARDS.items():
            if a < b and da == db and all(min(ca[i] + sa[i], cb[i] + sb[i]) - max(ca[i], cb[i]) > 0 for i in (0, 1)):
                row(E, f"{a} and {b} overlap", 1, 0, "", False)
        if ca[0] < 0 or ca[1] < 0 or ca[0] + sa[0] > TRAY[0] * 1000 + .1 or ca[1] + sa[1] > TRAY[1] * 1000 + .1:
            row(E, f"{a} hangs over the tray", 1, 0, "", False)
    bad = [r for r in rows if not r["ok"]]
    if verbose:
        for r in rows:
            print(f"  {'ok ' if r['ok'] else 'BAD'} {r['who']:10s} {r['what']:62s} {r['value']:8.4g} {r['unit']:4s} (limit {r['limit']:.4g})  {r['note']}")
        for n, v in cab.items():
            print(f"  cable, {n}: " + " + ".join(f"{x:.2f}" for x in v) + f" = {sum(v):.2f} m")
        print("  worst case ran above the software's power limit for", int(worst(lambda c: c["over_cap_ms"])), "ms; supply.py tests what happens when it is cut off there")
    print(f"electronics: {len(rows)} checks, {len(bad)} fail" + "".join(f"\n    {r['who']}: {r['what']} = {r['value']:.3g} {r['unit']}, limit {r['limit']:.3g}" for r in bad))
    (OUT / "electronics.json").write_text(json.dumps(dict(rows=rows, cables_m=cab, watts=use), indent=1))
    return bad


if __name__ == "__main__":
    if "measure" in sys.argv:
        with ProcessPoolExecutor(7) as ex:
            R = dict(ex.map(measure, CASES))
        (OUT / "currents.json").write_text(json.dumps(R, indent=1))
        print("fell:", [n for n, c in R.items() if c["fell"]] or "none")
    sys.exit(1 if check() else 0)
