"""Verify published V2 files and cross-study references, without MATLAB or runs/."""
import csv
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
V2 = HERE / "counterfactual_v2"
NORMAL = HERE / "normal_measurement_v2"
FOUR = HERE / "fourway"
DIAG = HERE / "withdrawal_diagnosis" / "数据"


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def verify(root, entries, **aliases):
    for name, digest in entries.items():
        prefix, _, rest = name.partition("/")
        path = aliases[prefix] / rest if prefix in aliases else root / name
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"SHA-256 mismatch: {path}")


def rows(path, expected):
    with path.open(encoding="utf-8-sig", newline="") as f:
        data = list(csv.DictReader(f))
    if len(data) != expected:
        raise ValueError(f"Expected {expected} rows in {path}, got {len(data)}")
    return data


def main():
    verify(V2, read_json(V2 / "registered_sha256.json"), v1=HERE.parent)
    verify(V2 / "summary", read_json(DIAG / "audit.json")["summary_sha256"])
    verify(NORMAL, read_json(NORMAL / "registered_sha256.json"), project=HERE.parent)
    verify(NORMAL, read_json(NORMAL / "result_sha256.json"))
    verify(FOUR, read_json(FOUR / "locked.json"), N=NORMAL)
    verify(FOUR, read_json(FOUR / "results_sha256.json"))

    rows(DIAG / "events.csv", 195)
    original = rows(V2 / "summary/evidence_index.csv", 74)
    normal = rows(NORMAL / "summary/evidence_index.csv", 192)
    comparison = rows(FOUR / "summary/evidence.csv", 192)
    reference = {r["trace"]: (r["sha256"], r["outcome_sha256"]) for r in normal}
    reused = {r["trajectory"]: (r["mat_sha256"], r["json_sha256"])
              for r in comparison if r["from_study"] == NORMAL.name}
    plan = read_json(FOUR / "schedule.json")
    new = {r["trajectory"] for r in comparison if r["from_study"] == FOUR.name}
    expected = {f"runs/{r['cohort']}/{r['scene']}/{r['seed']}/{r['mode']}/trajectory.mat"
                for r in plan}
    if len(new) != 120 or new != expected or len(reused) != 72:
        raise ValueError("Unexpected comparison schedule or overlap")
    if not reused.items() <= reference.items():
        raise ValueError("Reused trace or outcome hashes differ from the normal study")
    if len({r["trace"] for r in original}) != 74 or len(reference) != 192:
        raise ValueError("Duplicate trajectory in evidence index")
    print("PASS: V2 manifests and indexes (74 + 192 + 120 runs, 72 reused).")
    print("Raw trajectory files are local only and were not checked.")


if __name__ == "__main__":
    main()
