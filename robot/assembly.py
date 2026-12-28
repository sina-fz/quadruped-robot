"""Can it be put together? Builds the robot step by step, in the order of STEPS, and checks at every step that

- the new part can slide into place without passing through anything that is already there, and
- every screw can go in: there is an open path for the screw, its head and a key.

python robot/assembly.py          check the order
python robot/assembly.py steps    print the building instructions
The left limbs are checked; the right ones are their mirror image. Every motor gets its plug as soon as it is bolted in, so the plugs
are in the way of later steps too. The cables between them are not part of this.
"""
import sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from params import Params, Part, MOUNTS, PRESSED, SECOND_BEARING, STRAPPED, piece_of
from screws import HEAD, around, motor_screws, parts_of, plate_screws, right
from shapes import inside, reach, shift

KEY = 0.015             # m, room for the short arm of a hex key behind the screw
X, Y, Z = np.eye(3)
FAR = 0.16
# (what to do, the part that moves, the way it comes OUT again, what gets fastened)
STEPS = [
    ("Press the front hip bearing into its block", "trunk:hip_bearing_L", [-X], ["press hip_boss_L"]),
    ("Press the hand hinge bearing into the hand slot", "fore:hinge_bearing", [-Y], ["press cheek_boss"]),
    # back leg
    ("Put the wheel motor on the shin", "shank:rear_hub_motor", [Y], ["rear_wheel back"]),
    ("Screw the hub into the back wheel", "rwheel:rear_hub", [Y], ["rear_web_rim + rear_wheel"]),
    ("Slide the wheel over its motor", "rwheel:rear_wheel", [Y], ["rear_wheel out"]),
    ("Put the knee motor in the thigh", "thigh:knee_motor", [-Y], ["knee back"]),
    ("Put the knee arm on the knee motor", "shank:knee_arm", [-Y], ["knee out"]),
    ("Screw the shin to the knee arm", "shank:shank_tube", [Y], ["knee_spacer + shank_link"]),
    # hip
    ("Put the hip motor in the hip bracket", "hip:hip_pitch_motor", [Y], ["hip_pitch back"]),
    ("Slide the bearing block onto the pin of the hip bracket", "trunk:bearing_block_L", [X], ["press hip_journal"]),
    ("Put the sideways hip motor in the frame: in from the side, then back into its hole", "trunk:hip_roll_motor_L", [X * .016, Y * .25], ["hip_roll back"]),
    ("Slide the whole hip in from the side, between that motor and the front plate", "hip:hip_bracket", [Y * .25], ["hip_roll out", "hip_block_L + hip_front_plate"]),
    ("Hang the leg on the hip motor", "thigh:thigh_tube", [Y], ["hip_pitch out"]),
    # shoulder
    ("Screw the shoulder block to the front of the frame, from inside the body", "trunk:yoke", [X], ["front_plate + yoke_back"]),
    ("Put the shoulder motor on its mounting plate", "trunk:sh_pitch_motor_L", [Y], ["sh_pitch back"]),
    ("Screw that plate to the shoulder block", "trunk:shoulder_mount_L", [Y], ["shoulder_plate_L + shoulder_yoke"]),
    ("Put the shoulder bracket on the shoulder motor", "shoulder:shoulder_bracket", [Y], ["sh_pitch out"]),
    ("Put the sideways shoulder motor in the bracket", "shoulder:sh_roll_motor", [X], ["sh_roll back"]),
    # arm, on the table
    ("Put the arm-twist motor in its bracket", "shroll:arm_yaw_motor", [-Z], ["arm_yaw back"]),
    ("Screw the upper arm on, with a long key through the tube", "upper:upper_arm", [-Z], ["arm_yaw out"]),
    ("Put the elbow motor in the upper arm", "upper:elbow_motor", [Y], ["elbow back"]),
    ("Put the elbow arm on the elbow motor", "fore:elbow_arm", [Y], ["elbow out"]),
    ("Put the hinge motor in the wrist; its screws come from the wheel side", "fore:wrist_motor", [-Y], ["wrist back"]),
    ("Put the front wheel motor over them", "fore:front_hub_motor", [Y], ["front_wheel back"]),
    ("Screw the hub into the front wheel", "fwheel:front_hub", [Y], ["front_web_rim + front_wheel"]),
    ("Slide the wheel over its motor", "fwheel:front_wheel", [Y], ["front_wheel out"]),
    ("Screw the hinge onto the hinge motor", "hand:hand_hinge", [-Y], ["wrist out"]),
    ("Slide the hand slot over the free end of the hinge and screw it to the forearm", "fore:hand_slot", [-Y], ["tray_side + fore_link", "press hinge_pin"]),
    ("Screw the hand's power box to the outside of the forearm", "fore:hand_box", [Y], ["hand_box + fore_link"]),
    ("Lay the hand's three wires down the forearm and round the back of the slot, and clip them down", "fore:hand_cable", [-X], [f"strap hand_cable_{i}" for i in (1, 8, 2, 3, 4, 5, 6)]),
    ("Pull the three wires for the hand through the hinge pin and close the cable cap", "fore:cable_cap", [-Y], ["cable_cap + cheek_boss"]),
    ("Screw the adapter plate to the hand", "hand:hand_plate", [Z], ["hand_plate + hand"]),
    ("Screw the hand to the hinge", "hand:hand", [-Z], ["hand_shelf + hand_plate"]),
    ("Screw the forearm to the elbow arm", "fore:forearm", [-Y], ["elbow_spacer + fore_link"]),
    ("Hang the arm on the shoulder", "shroll:arm_bracket", [X], ["sh_roll out"]),
    # body
    ("Screw the motion sensor under the back plate", "trunk:imu", [-Z], ["imu + spine_top"]),
    ("Strap in the battery", "trunk:battery_13s", [-Z], ["strap battery_13s"]),
    ("Strap in the tray with the computer and the power boards", "trunk:electronics", [-Z], ["strap electronics_tray"]),
    ("Close the hatch", "trunk:hatch", [-Z], ["hatch_lip_L + spine_side_L"]),
    ("Lay the wiring along the back", "trunk:wiring", [Z], ["strap wiring"]),
    ("Put the stop button through the back half of the shell and tighten its nut", "trunk:stop_button", [Z], ["strap stop_head"]),
    ("Screw on the back half of the shell", "trunk:shell_back", [Z], ["shell_back_L + spine_side_L"]),
    ("Screw on the front half of the shell", "trunk:shell_front", [-Z], ["shell_front_L + hatch_lip_L"]),
    ("Screw on the head, through its open front", "trunk:head", [X], ["neck + yoke_front"]),
]


def points(q, step=.004):
    """A cloud of points through the metal of a part, at least three layers in thin plates."""
    R = reach(q)
    ax = [q.pos[i] + np.linspace(-R[i] * .98, R[i] * .98, max(3, int(2 * R[i] / step) + 1)) for i in range(3)]
    P = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
    return P[inside(q, P)]


class Shop:
    def __init__(self, p=None):
        p = p or Params()
        B, _ = parts_of(p)
        from params import bodies
        _, rear, front = bodies(p)
        at = {"trunk": np.zeros(3)}
        for tree in (rear, front):
            for b, v in tree.items():
                at[b] = at[v[0]] + np.array(v[3])
        self.at = at
        self.parts = {}
        for b, v in B.items():
            for q in v:
                self.parts.setdefault(f"{b}:{piece_of(q.name)}", []).append(shift(q, at[b]))
        self.group = {k: {k} for k in self.parts}
        node = lambda b, n: f"{b}:{piece_of(n)}"
        self.screws, self.ends = {}, {}
        for s in motor_screws(p) + plate_screws(p):
            if s.into.endswith("_R") or s.through.endswith("_R"):
                continue
            k = f"{s.joint} {s.end}".strip()
            self.screws.setdefault(k, []).append(s)
            self.ends[k] = (node(s.body, s.through), node(MOUNTS[s.joint].body if s.end == "out" else s.body, s.into))
        home = {q.name: b for b, v in B.items() for q in v}
        for a, b in (*PRESSED, *SECOND_BEARING.values()):
            if not a.endswith("_R"):
                self.ends[f"press {a}"] = (node(home[a], a), node(home[b], b))
        for j, mt in MOUNTS.items():                                                       # a motor gets its plug as soon as it is bolted in
            self.ends[f"plug {j}"] = (node(mt.body, mt.motor), node(mt.body, mt.motor.replace("_motor", "_plug")))
        for a, b in STRAPPED:
            self.ends[f"strap {b}"] = (node(home[a], a), node(home[b], b))

    def fasten(self, k):
        self.join(*self.ends[k])
        for s in self.screws.get(k, []):                      # from now on the head is in the way of others
            if not s.cone:
                at = s.at + self.at[s.body] + s.head * (s.seat + .5 * s.thread)
                self.parts[self.ends[k][0]].append(Part(f"screw of {k}", "cyl", (1.7 * s.thread, s.thread), tuple(at), 0, "xyz"[int(np.abs(s.head).argmax())], "screw"))
        if k.endswith(" back"):
            self.join(*self.ends["plug " + k.split()[0]])

    def join(self, a, b):
        g = self.group[a] | self.group[b]
        for k in [k for k in g if k.startswith("trunk:") and k.endswith("_L")]:         # the right twin goes in at the same time
            r = right(k)
            if r in self.group and ("trunk:frame" in g or "trunk:yoke" in g):
                g |= self.group[r]
        for k in g:
            self.group[k] = g

    def slide(self, A, B, path):
        """Move the parts A out along the path. Returns what they run into."""
        hit, start, cloud = {}, np.zeros(3), {}
        for leg in path:
            L = np.linalg.norm(leg); L = FAR if abs(L - 1) < 1e-9 else L
            u = leg / np.linalg.norm(leg)
            D = [start + u * s for s in np.r_[np.arange(0, min(L, .03), .0015), np.arange(.03, L, .004), L] if s <= L]
            start = D[-1]
            for a in A:
                Pa, Ra = points(a), reach(a)
                for b in B:
                    Rb = reach(b)
                    for d in D:
                        gap = np.abs(np.array(a.pos) + d - np.array(b.pos)) - Ra - Rb
                        if gap.max() > -.0004:
                            continue
                        if id(b) not in cloud:
                            cloud[id(b)] = points(b)
                        n = 0
                        for q, X, R in ((b, Pa + d, Rb), (a, cloud[id(b)] - d, Ra)):            # only the points near the other part can hit it
                            X = X[(np.abs(X - q.pos) <= R).all(1)]
                            n += inside(q, X, -.0004).sum() if len(X) else 0
                        if n:
                            hit[a.name, b.name] = max(hit.get((a.name, b.name), 0), int(n))
        return hit

    def open_path(self, s, present):
        """What stands in the way of one screw: (parts of others, mm of access hole through its own part, does a straight long key reach it).
        Negative mm: the hole for the key does not come out anywhere."""
        base = s.at + self.at[s.body] + s.head * (s.seat + .0003)
        r, L = HEAD / 2 * s.thread + .00025, s.length + KEY
        rings = lambda rad, t: np.concatenate([base + np.outer(t, s.head)] + [around(base + np.outer(t, s.head), s.head, rad * f, 10) for f in (.5, 1)])
        P = rings(r, np.arange(0, L, .001)); long = rings(.5 * s.thread + .0005, np.arange(0, .12, .002))
        end = around(base[None] + s.head * (L - .0005), s.head, .5 * s.thread, 10)
        own = f"{s.body}:{piece_of(s.through)}"
        other, drill, straight, blind = set(), 0.0, True, False
        for k in present:
            for q in self.parts[k]:
                h = inside(q, P, -.0001)
                if h.any() and (k != own or q.kind == "screw"):
                    other.add(q.name)
                elif h.any():
                    drill = max(drill, 1000 * float(np.ptp((P[h] - base) @ s.head)) + 1)
                straight &= not inside(q, long, -.0001).any()
                blind |= k == own and q.kind != "screw" and bool(inside(q, end, -.0001).any())          # still metal where the key should come out
        return other, -1 if blind else drill, straight


def check_step(n):
    """Everything before step n is done without checking, then step n is checked."""
    S = Shop()
    for *_, fasten in STEPS[:n]:
        for k in fasten:
            S.fasten(k)
    text, part, path, fasten = STEPS[n]
    out, bad = [], []
    A = S.group[part]
    B = set().union(*(S.group[e] for k in fasten for e in S.ends[k])) - A
    if not B:
        return n, [], [f"{part} is already joined to the other side"]
    hit = S.slide([q for k in A for q in S.parts[k]], [q for k in B for q in S.parts[k]], path)
    bad += [f"on its way in, {a} runs into {b}" for a, b in hit]
    for k in fasten:
        for s in S.screws.get(k, []):
            other, drill, straight = S.open_path(s, A | B)
            if other:
                bad.append(f"{k}: a screw at {(s.at * 1000).round(0)} is covered by {', '.join(sorted(other))}")
            if drill < 0:
                bad.append(f"{k}: a screw at {(s.at * 1000).round(0)} is buried inside its own part")
            out.append((k, round(drill), straight))
    return n, out, bad


def run(verbose=True):
    S = Shop()
    done = {k for *_, f in STEPS for k in f}
    bad = [f"never fastened: {k}" for k in S.ends if k not in done and not k.startswith("plug")]
    for *_, f in STEPS:
        for k in f:
            S.fasten(k)
    whole = S.group["trunk:frame"]
    bad += [f"left over at the end: {k}" for k in S.parts if k not in whole]
    with ProcessPoolExecutor(6) as ex:
        res = list(ex.map(check_step, range(len(STEPS))))
    for n, out, b in res:
        bad += [f"step {n + 1} ({STEPS[n][0]}): {x}" for x in b]
        if verbose:
            keys = {}
            for k, d, st in out:
                keys.setdefault(k, []).append((d, st))
            note = "; ".join(f"{k}: {len(v)} screws" + (f", {sum(d > 0 for d, _ in v)} through access holes up to {max(d for d, _ in v)} mm" if any(d for d, _ in v) else "")
                             + (f", {sum(not st for _, st in v)} need a short key" if not all(st for _, st in v) else "") for k, v in keys.items())
            print(f"  {n + 1:2d}. {'ok ' if not b else 'BAD'} {STEPS[n][0]}" + (f"  [{note}]" if note else ""))
    print("assembly:", f"all {len(STEPS)} steps work: every part goes in and every screw can be reached" if not bad else f"{len(bad)} problems")
    for b in bad:
        print("   ", b)
    return bad


if __name__ == "__main__":
    if "steps" in sys.argv:
        S = Shop()
        for n, (text, _, _, fasten) in enumerate(STEPS, 1):
            sc = [f"{len(S.screws[k])} x M{S.screws[k][0].thread * 1000:.0f}x{S.screws[k][0].length * 1000:.0f}" for k in fasten if k in S.screws]
            print(f"{n}. {text}." + (f" ({', '.join(sc)})" if sc else ""))
    else:
        sys.exit(1 if run() else 0)
