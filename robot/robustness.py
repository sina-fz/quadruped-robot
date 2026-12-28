"""Run the mission under conditions the controller is not told about. Writes results/robustness.json."""
import json, pathlib, sys
from concurrent.futures import ProcessPoolExecutor
from mission import Mission, Case

CASES = [
    Case("nominal"),
    Case("mass +6.5 kg (18 %)", extra_mass=6.5),
    Case("1 kg in each hand", payload=1.0),
    Case("2 kg in each hand", payload=2.0),
    Case("slippery floor, mu 0.5", friction=0.5),
    Case("wet floor, mu 0.35", friction=0.35),
    Case("shove 20 N.s", push=20),
    Case("shove 30 N.s", push=30),
    Case("shove -20 N.s (from front)", push=-20),
    Case("IMU off by +1 deg", imu_bias_deg=1.0),
    Case("IMU off by -1 deg", imu_bias_deg=-1.0),
    Case("noise + 8 ms delay", noise=True, delay_ms=8),
    Case("noise + 15 ms delay", noise=True, delay_ms=15),
    Case("battery almost empty, sagging to 36 V", volts=36.0),
    Case("combined: +6.5 kg, mu 0.5, noise, 8 ms, 1 deg", extra_mass=6.5, friction=0.5, noise=True, delay_ms=8, imu_bias_deg=1.0),
]


def one(c):
    M = Mission(c).run()
    return dict(case=c.name, fell=M.fell, score=M.score(), rms=M.rms(), peak=M.peaks(),
                bad=[f"{a}/{b}@{t}" for (a, b), t in M.bad.items()],
                mean_power=float(M.log["power"].mean()), peak_power=float(M.log["power"].max()))


if __name__ == "__main__":
    with ProcessPoolExecutor(7) as ex:
        res = list(ex.map(one, CASES))
    out = pathlib.Path(__file__).parent.parent / "results"; out.mkdir(exist_ok=True)
    (out / "robustness.json").write_text(json.dumps(res, indent=1))
    n = 0
    for r in res:
        bad = [f"{k}={v[0]:.2f}" for k, v in r["score"].items() if not v[3]]
        n += not bad
        top = max(r["rms"], key=r["rms"].get)
        print(f"{'PASS' if not bad else 'FAIL'}  {r['case']:50} push drift {r['score'].get('push_drift', (float('nan'),))[0]:.2f} m | "
              f"hottest {top} {r['rms'][top]:.2f} | {r['mean_power']:.0f} W avg {r['peak_power']:.0f} W pk | {', '.join(bad)} {r['bad'][:3]}")
    print(f"{n}/{len(res)} cases pass every criterion")
