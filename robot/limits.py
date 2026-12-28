"""Where does it break? Pushes each condition until the mission fails."""
from concurrent.futures import ProcessPoolExecutor
from robustness import one
from mission import Case
CASES = [Case(f"shove {p} N.s", push=p) for p in (35, 40, 50)] + [Case(f"shove -{p} N.s", push=-p) for p in (40, 50)] + \
        [Case(f"side shove {p} N.s", push=0, push_side=p) for p in (5, 6, 7, 8, -5, -8)] + \
        [Case(f"mass +{k} kg", extra_mass=k) for k in (10, 14)] + [Case(f"{k} kg per hand", payload=k) for k in (1.5, 3)] + \
        [Case(f"delay {k} ms + noise", noise=True, delay_ms=k) for k in (12, 13, 14, 20)]
if __name__ == "__main__":
    with ProcessPoolExecutor(7) as ex:
        for r in ex.map(one, CASES):
            bad = [f"{k}={v[0]:.2f}" for k, v in r["score"].items() if not v[3]]
            print(f"{'PASS' if not bad else 'FAIL'}  {r['case']:22} {', '.join(bad)} {r['bad'][:2]}")
