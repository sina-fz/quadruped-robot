"""Repeat the hardest passing cases with a battery limit, and time how long torques stay above the stall rating. Writes results/supply.json."""
import json, pathlib
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from mission import Mission, Case
from robustness import one

BASE = {"nominal": {}, "shove 20": dict(push=20), "shove 30": dict(push=30), "shove -30": dict(push=-30), "shove 35": dict(push=35), "shove 40": dict(push=40), "shove -40": dict(push=-40),
        "noise + 15 ms": dict(noise=True, delay_ms=15)}
CASES = [Case(f"{n} @ {w} W", supply_w=w, **k) for w in (1900, 1400) for n, k in BASE.items()]


def dwell():
    M = Mission(Case()).run(); dt = M.m.opt.timestep; print("nominal mission: time above the stall-continuous rating")
    for k, ix in M.iw.items():
        best = tot = 0
        for i in ix:
            over = np.abs(M.TAU[:, i]) > M.stall[i]; tot = max(tot, over.sum() * dt); run = 0
            for o in over:
                run = run + 1 if o else 0; best = max(best, run * dt)
        if tot:
            print(f"  {k:10s} total {tot:.2f} s, longest {best:.2f} s")


if __name__ == "__main__":
    with ProcessPoolExecutor(7) as ex:
        f = ex.submit(dwell); res = list(ex.map(one, CASES)); f.result()
    (pathlib.Path(__file__).parent.parent / "results" / "supply.json").write_text(json.dumps(res, indent=1))
    for r in res:
        bad = [f"{k}={v[0]:.2f}" for k, v in r["score"].items() if not v[3]]
        print("FAIL" if bad else "PASS", r["case"], bad)
