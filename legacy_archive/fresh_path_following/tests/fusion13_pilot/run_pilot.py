"""Proceed to allocation comparisons once baseline runs and both endpoint checks complete."""
import time

import numpy as np

from experiment import OLD, OUT, dispatch, fleet, hashfile, read, register, write
from score_final import series


def endpoints():
    rows = []
    for case in read(OUT / "protocol.json")["probes"]:
        for mode, baseline in (("zero", "mhe"), ("one", "rl")):
            key = case["id"]
            a = OLD / "runs" / key / baseline
            b = OUT / "parity" / key / mode
            s, ref = read(b / "result.json"), read(a / "result.json")
            assert s["complete"] and ref["complete"] and s["termination"] == ref["termination"]
            x, y = series(a), series(b)
            assert len(x) == len(y) and np.array_equal(x["t_s"], y["t_s"])
            columns = ("ey_truth_m", "epsi_truth_rad", "s_truth_m", "delta_cmd_rad")
            diffs = {k: float(np.max(np.abs(x[k]-y[k]))) for k in columns}
            # Fixed integration and identical controls should recover the reference well below 0.01 mm.
            assert all(diffs[k] < (1e-5 if k.endswith("_m") else 1e-6) for k in columns), (key, mode, diffs)
            authority = np.genfromtxt(b / "authority.csv", delimiter=",", names=True)
            assert np.all(authority["alpha"] == (1 if mode == "one" else 0))
            rows.append(dict(id=key, mode=mode, baseline=baseline, samples=len(x), differences=diffs,
                             source_sha256=hashfile(a/"run.mat"), rerun_sha256=hashfile(b/"run.mat")))
    write(OUT / "parity.json", dict(passed=True, rows=rows))
    print("Both endpoints reproduced on a low-speed 90-degree bend and a 2 m/s double Omega.", flush=True)


def main():
    plan = register()
    expected = [OUT/"runs"/s["id"]/a/"result.json" for s in plan["scenes"] for a in ("fixed","mhe","rl")]
    workers = fleet.workers(OUT)
    while not all(f.exists() for f in expected) or any((w/"next.json").exists() for w in workers):
        if any((w.parent/"end.json").exists() for w in workers):
            raise RuntimeError("The native pool exited before baseline collection completed.")
        time.sleep(1)
    # Baseline dispatcher and this stage never share a worker queue simultaneously.
    dispatch("parity")
    endpoints()
    dispatch("matrix")
    fleet.halt(study=OUT)
    print("All six arms dispatched and returned.", flush=True)


if __name__ == "__main__":
    main()
