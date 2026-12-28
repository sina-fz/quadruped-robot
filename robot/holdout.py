"""20 random conditions the controller was never tuned on, with different noise seeds. Writes results/holdout.json."""
import json, pathlib
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from mission import Case
from robustness import one

R = np.random.default_rng(2026)
CASES = []
for i in range(20):
    c = dict(extra_mass=R.uniform(0, 6.5), payload=R.uniform(0, 1), friction=R.uniform(0.4, 0.9), push=R.uniform(10, 30) * R.choice([-1, 1]),
             imu_bias_deg=R.uniform(-1, 1), delay_ms=int(R.integers(2, 13)), noise=True, seed=100 + i)
    CASES.append(Case(" ".join(f"{k}={v:.2f}" if isinstance(v, float) else f"{k}={v}" for k, v in c.items()), **c))

if __name__ == "__main__":
    with ProcessPoolExecutor(7) as ex:
        res = list(ex.map(one, CASES))
    (pathlib.Path(__file__).parent.parent / "results" / "holdout.json").write_text(json.dumps(res, indent=1))
    n = 0
    for r in res:
        bad = [f"{k}={v[0]:.2f}" for k, v in r["score"].items() if not v[3]]
        n += not bad
        if bad:
            print("FAIL", r["case"], bad, r["bad"][:2])
    print(f"{n}/{len(res)} unseen cases pass; fell in {sum(r['fell'] is not None or r['score'].get('back_on_4_pitch', (0,))[0] > 45 for r in res)}")
