"""Audit the deterministic plant records and score paired, fully observed phase windows."""
import argparse
from collections import Counter, defaultdict
import hashlib
from pathlib import Path
import sys

import numpy as np

from design import OUT, PREVIOUS, ROOT, SOURCE, digest, read, save
from learn import KEYS, unpack

sys.path.insert(0, str(ROOT / "tests/rl13_mismatch_90"))
from mismatch_score import PHASES, actor_check, numeric_log, phase_windows, rms, series, summarize, tables, verify_actuator, write_table

LIMIT_KEYS = ("uMax", "rateMax", "deltaPhysicalMax", "physicalRateMax")
ARCHIVE_LIMITS = ("command_angle_violations", "command_rate_violations", "physical_angle_violations", "physical_rate_violations")
STATE_INDEX = [0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14, 15, 6, 7, 33, 34]


def network(path):
    return {k: np.asarray(v, dtype=np.float32) for k, v in read(path).items()}


def audit(folder, c, arm, net):
    s, job = (read(folder/name) for name in ("result.json", "request.json"))
    assert s["sigma"] == 0 and s["noise_seed"] == 0 and c == job["scene"] and job["native"]
    assert s["network_sha256"] == job["network_sha256"] == digest(Path(job["network"]))
    assert job["protocol_sha256"] == digest(OUT/"protocol.json")
    assert s["case_id"] == c["case_id"] and s["side"] == c["side"] and s["level"] == c["level"]
    tr = series(folder)
    t, station, k, cmd = (tr[h] for h in ("t_s", "s_truth_m", "kappa_per_m", "delta_cmd_rad"))
    keys = ["/r/logs/"+n+"/"+leaf for n in ("truth", "controller", "environment", "sensor", "policy_trace")
            for leaf in ("t", "values")]
    keys += ["/r/analysis_meta/"+n for n in LIMIT_KEYS]
    keys += ["/r/meta/truth_isolation_wiring_verified", "/r/meta/plant_summary/calpha0_n_per_rad"]
    log = numeric_log(folder/"run.mat", keys)
    truth = log["/r/logs/truth/values"]
    tt = log["/r/logs/truth/t"].ravel()
    diag = log["/r/logs/controller/values"][:, :len(t)]
    assert log["/r/meta/truth_isolation_wiring_verified"].item() == 1
    assert np.allclose(t, np.arange(len(t))*.2, atol=1e-8, rtol=0) and len(t) == s["ticks"]
    assert np.allclose(t, log["/r/logs/controller/t"].ravel()[:len(t)], atol=1e-8, rtol=0)
    assert np.max(abs(diag[12]-cmd)) < 1e-8 and np.max(np.diff(tt)) < .01000001
    assert np.all(truth[37] == 7800+c["payload"]) and np.all(truth[42] == c["payload"])
    environment = np.array([c["speed_mps"], 0, 0, 0, 0, 1, .64, .64])
    assert np.max(abs(log["/r/logs/environment/values"]-environment[:, None])) < 1e-9
    sign = 1 if c["side"] == "L" else -1
    radius, lead = c["R_m"], c["lead_in_m"]
    end = lead+radius*np.pi/2
    def curvature(st):
        return np.where((st >= lead) & (st < end), sign/radius, 0.)
    angle = np.clip((station-lead)/radius, 0, np.pi/2)
    yaw = sign*angle
    rx = np.minimum(station, lead)+radius*np.sin(angle)
    ry = sign*(radius*(1-np.cos(angle))+np.maximum(station-end, 0))
    assert max(np.max(abs(a-tr[h])) for a, h in ((rx, "ref_x_m"), (ry, "ref_y_m"), (yaw, "ref_psi_rad"),
                                                  (curvature(station), "kappa_per_m"))) < 1e-8
    psi = np.interp(t, tt, np.unwrap(truth[2]))
    arm_m = 4.-np.interp(t, tt, truth[39])
    x = np.interp(t, tt, truth[0])+arm_m*np.cos(psi)
    y = np.interp(t, tt, truth[1])+arm_m*np.sin(psi)
    err = -(x-rx)*np.sin(yaw)+(y-ry)*np.cos(yaw)
    max_err = float(np.max(abs(err-tr["ey_truth_m"])))
    assert max_err < 1e-8 and abs(err[0]-c["ey_m"]) < 1e-8
    assert abs(np.rad2deg(tr["epsi_truth_rad"][0])-c["heading_deg"]) < 1e-8
    completed = s["termination"] == "PATH_END_REACHED"
    assert completed == s["complete"]
    masks, full = phase_windows(c, t, station, k, completed)
    row = dict(sample=s["phase"], case_id=c["case_id"], level=c["level"], arm=arm, side=c["side"],
               R_m=radius, speed_mps=c["speed_mps"], completed=completed, safe=s["safe"], termination=s["termination"],
               source=str(folder), source_kind="new_native", stop_s=float(t[-1]), peak_to_stop_cm=100*float(np.max(abs(err))))
    for phase in PHASES:
        m = masks[phase]
        row[phase+"_cm"] = rms(100*err[m]) if full[phase] and np.any(m) else None
        row[phase+"_ticks"] = int(m.sum())
    early=masks["initial"]
    if full["initial"]:
        wheel=np.interp(t[early],tt,truth[6])
        row["initial_cmd_wheel_gap_rms_deg"]=rms(np.rad2deg(cmd[early]-wheel))
        row["initial_mean_abs_cmd_rate_deg_s"]=float(np.mean(np.abs(np.rad2deg(np.diff(cmd,prepend=0.)[early])/.2)))
    v = diag[4] > .5
    assert np.array_equal(v, np.arange(len(t)) < v.sum()) and np.all(diag[10] > .5)
    n = int(v.sum())
    m = tt <= t[-1]+1e-8
    signals = (cmd, np.diff(cmd, prepend=0.)/.2, truth[6,m], truth[7,m])
    limits = [log["/r/analysis_meta/"+z].item() for z in LIMIT_KEYS]
    assert np.allclose(np.rad2deg(limits), [32,16,33,16], rtol=0, atol=1e-8)
    counts = [int((abs(z) > maximum+1e-9).sum()) for z, maximum in zip(signals, limits)]
    assert counts == s["violations"]
    for field, index in (("fault_count",9), ("fallback_count",29)):
        row[field] = int((diag[index] > .5).sum())
        assert row[field] == s[field]
    assert row["safe"] == (completed and v.all() and not any(counts) and not row["fault_count"] and not row["fallback_count"])
    row.update(zip(ARCHIVE_LIMITS, counts))
    _, preview_error, replay_error = actor_check({"arm":"dense13"}, log, t[:n], cmd[:n], diag[:,:n], curvature,
                                                end+c["lead_out_m"], net)
    wn, zeta = verify_actuator(tt, truth, t[-1])
    assert wn is not None and abs(wn-c["wn"]) < .02 and abs(zeta-c["zeta"]) < .01, (folder,wn,zeta)
    stiffness = log["/r/meta/plant_summary/calpha0_n_per_rad"].ravel()
    assert len(stiffness) == 4 and np.isclose(stiffness[0],stiffness[1]) and np.isclose(stiffness[2],stiffness[3])
    input_hash = hashlib.sha256(truth[STATE_INDEX,0].astype("<f8").tobytes()).hexdigest()
    row.update(rebuild_m=max_err, actuator_wn=wn, actuator_zeta=zeta, commanded_replay_deg=replay_error,
               preview_error=preview_error, valid_actions=n, initial_state_sha256=input_hash,
               front_stiffness_per_scale=float(stiffness[0]/c["tire"]), mass_kg=float(truth[37,0]))
    return row


def archive_rows():
    rows = []
    for raw in tables(PREVIOUS/"phase_scores.csv"):
        row = {k:raw[k] for k in ("case_id","side","level","arm","termination","source","initial_state_sha256")}
        row.update(sample="regression", source_kind="archived_native", completed=raw["completed"]=="True",
                   safe=raw["operational_pass"]=="True")
        for h in ("R_m","speed_mps","peak_to_stop_cm","initial_cmd_wheel_gap_rms_deg",*(p+"_cm" for p in PHASES)):
            row[h] = float(raw[h]) if raw[h] else None
        for h in ("fault_count","fallback_count",*ARCHIVE_LIMITS):
            row[h] = int(raw[h]) if raw[h] else None
        rows.append(row)
    assert len(rows) == 600
    return rows


def compare(rows):
    by = {(r["sample"],r["level"],r["case_id"],r["arm"]):r for r in rows}
    assert len(by) == len(rows)
    groups = defaultdict(list)
    for r in rows:
        groups[r["sample"], r["level"], r["arm"]].append(r)
    totals, paired, own = [], [], []
    for (sample,level,arm), group in groups.items():
        totals.append(dict(sample=sample, level=level, arm=arm, total=len(group), completed=sum(r["completed"] for r in group),
                           safe=sum(r["safe"] for r in group), missing_window_arc=sum(r["arc_cm"] is None for r in group),
                           **{h:sum(r[h] or 0 for r in group) for h in ("fault_count","fallback_count",*ARCHIVE_LIMITS)}))
        for phase in PHASES:
            vals=[r[phase+"_cm"] for r in group if r[phase+"_cm"] is not None]
            own.append(dict(sample=sample,level=level,arm=arm,phase=phase,n=len(vals),total=len(group),
                            mean_cm=float(np.mean(vals)) if vals else None,
                            median_cm=float(np.median(vals)) if vals else None,max_cm=max(vals) if vals else None))
        if arm=="trained":continue
        for side in ("both","L","R"):
            pairs=[(r,by[sample,level,r["case_id"],"trained"]) for r in group if side=="both" or r["side"]==side]
            outcomes=Counter((a["completed"],b["completed"]) for a,b in pairs)
            for phase in PHASES:
                h=phase+"_cm"
                valid=[(a[h],b[h]) for a,b in pairs if a[h] is not None and b[h] is not None]
                stats=summarize(valid)
                paired.append(dict(sample=sample,level=level,reference=arm,side=side,phase=phase,total=len(pairs),
                                   both_completed=outcomes[True,True],recovered=outcomes[False,True],
                                   newly_failed=outcomes[True,False],neither_completed=outcomes[False,False],**stats))
            for a,b in pairs:
                if a["initial_state_sha256"]:
                    assert a["initial_state_sha256"]==b["initial_state_sha256"], (sample,level,a["case_id"])
    write_table(OUT/"completion.csv", totals)
    write_table(OUT/"paired_phases.csv", paired)
    write_table(OUT/"own_phases.csv", own)
    return totals


def main(pilot=False):
    plan=read(OUT/"protocol.json")
    if pilot:
        folder=OUT/"pilot/frozen"
        row=audit(folder,read(folder/"request.json")["scene"],"r06",network(SOURCE))
        print("Pilot",row["valid_actions"], row["initial_cm"],row["commanded_replay_deg"])
        return
    lock=read(OUT/"lock.json")
    done=read(OUT/"evaluation_done.json")
    assert done["lock_sha256"]==digest(OUT/"lock.json") and done["candidate_mat_sha256"]==digest(OUT/"candidate.mat")
    candidate=Path(lock["challenger"]["network"])
    nets={"trained":network(candidate),"r06":network(SOURCE)}
    native=[]
    for sample in ("fresh","regression"):
        for c in plan[sample]:
            arms=("r06","trained") if sample=="fresh" else ("trained",)
            for arm in arms:
                folder=OUT/sample/c["level"]/(c["case_id"]+("_"+arm if sample=="fresh" else ""))
                row=audit(folder,c,arm,nets[arm]);native.append(row)
    assert len(native)==done["rollouts"]==192
    assert np.ptp([r["front_stiffness_per_scale"] for r in native])<1e-6
    rows=native+archive_rows()
    totals=compare(rows)
    write_table(OUT/"phase_scores.csv", rows)
    updates=[read(path) for path in sorted((OUT/"updates").glob("*.json"))]
    assert sum(u["episodes"] for u in updates)==lock["training_rollouts"]
    origins=unpack(read(SOURCE));trained=unpack(read(candidate))
    changed={k:int(np.count_nonzero(np.asarray(a,np.float32)!=np.asarray(b,np.float32)))
             for k,a,b in zip(KEYS,origins,trained)}
    assert all(changed.values())
    explore=[]
    for j in range(1,9):
        starts=[np.loadtxt(f,delimiter=",",max_rows=1) for f in sorted((OUT/"train/u01").glob(f"s*/T01_{j}/trace.csv"))]
        assert len(starts)==3 and all(np.array_equal(v[1:23],starts[0][1:23]) for v in starts)
        explore.append([float(v[23]) for v in starts])
    assert any(len(set(actions))==3 for actions in explore)
    audit_stats=dict(training_rollouts=lock["training_rollouts"], training_steps=sum(u["ticks"] for u in updates),
              active_updates=sum(u["objective_gain"]>0 for u in updates), updates=len(updates),
              native_tests=len(native), archive_rows=len(rows)-len(native), valid_actions=sum(r["valid_actions"] for r in native),
              max_header_rebuild_m=max(r["rebuild_m"] for r in native), max_actor_replay_deg=max(r["commanded_replay_deg"] for r in native),
              trainable_parameters=sum(p.size for p in origins),changes_from_r06=changed,starting_actions_by_seed=explore,
              archive_sha256=digest(PREVIOUS/"phase_scores.csv"), completions=totals)
    save(OUT/"assessment.json",audit_stats)
    print("Audited",len(native),"new, plus",len(rows)-len(native),"archived.")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--pilot",action="store_true")
    main(parser.parse_args().pilot)
