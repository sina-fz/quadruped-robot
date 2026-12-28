"""Where does it break? The word shoves repeats the shoves with noise, three times each. Pushes each condition until the mission fails."""
import sys
from concurrent.futures import ProcessPoolExecutor
from robustness import one
from mission import Case
CASES = [Case(f"shove {p} N.s", push=p) for p in (35, 40, 50)] + [Case(f"shove -{p} N.s", push=-p) for p in (40, 50)] + \
        [Case(f"side shove {p} N.s", push=0, push_side=p) for p in (5, 6, 7, 8, -5, -8)] + \
        [Case(f"mass +{k} kg", extra_mass=k) for k in (10, 14)] + [Case(f"{k} kg per hand", payload=k) for k in (1.5, 3)] + \
        [Case(f"delay {k} ms + noise", noise=True, delay_ms=k) for k in (12, 13, 14, 20)]
# The numbers we quote for shoves: with sensor noise, three times each with different noise. Without noise the robot never starts to turn by itself, which flatters it.
SHOVES = [Case(f"{n} {v} N.s, noise", noise=True, seed=s, **k) for n, v, k in [("from behind", p, dict(push=p)) for p in (30, 35, 40)] + [("from the front", p, dict(push=-p)) for p in (35, 40)] +
          [("from the left", p, dict(push=0, push_side=-p)) for p in (4, 5)] + [("from the right", p, dict(push=0, push_side=p)) for p in (4, 5)] for s in (1, 2, 3)]
if __name__ == "__main__":
    if "shoves" in sys.argv:
        ok = {}
        with ProcessPoolExecutor(7) as ex:
            for r in ex.map(one, SHOVES):
                ok.setdefault(r["case"], []).append(all(v[3] for v in r["score"].values()))
        for n, v in ok.items():
            print(f"{'PASS' if all(v) else 'FAIL'}  {n:32} {sum(v)} of {len(v)}")
        sys.exit()
    with ProcessPoolExecutor(7) as ex:
        for r in ex.map(one, CASES):
            bad = [f"{k}={v[0]:.2f}" for k, v in r["score"].items() if not v[3]]
            print(f"{'PASS' if not bad else 'FAIL'}  {r['case']:22} {', '.join(bad)} {r['bad'][:2]}")
