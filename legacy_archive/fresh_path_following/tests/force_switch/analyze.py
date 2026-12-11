"""Audit logged force switches and compare controller-tick lateral errors against each same-arm zero run."""
import argparse
import csv
import json
import math
import runpy
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results/force_switch_20261127"
PHASES = ("initial", "straight", "bend")
ARMS = ("RL", "FG", "MHE")
COUNTS = ("fault_count", "fallback_count", "command_angle_violations", "command_rate_violations",
          "physical_angle_violations", "physical_rate_violations")
TS = .2
PRETOL = 1.e-4
BASE = {"FG": "fg", "MHE": "mpg", "RL": "RL"}
STATE = {"ey_m": "ey_truth_m", "s_m": "s_truth_m", "epsi_rad": "epsi_truth_rad", "cmd_rad": "delta_cmd_rad"}


def read_json(file):
    return json.loads(file.read_bytes())


def table(file):
    with file.open() as stream:
        return [{key: float(v) for key, v in r.items()} for r in csv.DictReader(stream)]


def require(test, context):
    if not test:
        raise ValueError(str(context))


def write(file, rows):
    if not rows:
        return
    tmp = file.with_suffix(".tmp")
    with tmp.open("w", newline="", encoding="utf-8") as stream:
        wr = csv.DictWriter(stream, list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    tmp.replace(file)


def reference_windows():
    args = sys.argv
    try:
        sys.argv = [args[0], str(ROOT)]
        return runpy.run_path(str(ROOT / "tests/mpc_confirm_c1/c1_metrics.py"))["windows"]
    finally:
        sys.argv = args


def trace(file, reference):
    rows = table(file)
    require(bool(rows), file)
    byphase = {p: [] for p in PHASES}
    labels = []
    last_curved = -math.inf
    for i, row in enumerate(rows):
        t = row["time_from_score_start_s"]
        require(abs(row["t_s"] - i * TS) < 1.e-6 and abs(t - row["t_s"]) < 1.e-6, (file, i, t))
        require(all(math.isfinite(row[k]) for k in (*STATE.values(), "kappa_per_m")), file)
        if abs(row["kappa_per_m"]) > 1.e-9:
            last_curved = t
        phase = "bend" if t <= last_curved + 6 else "initial" if t < 6 and last_curved == -math.inf else "straight"
        labels.append(phase)
        byphase[phase].append(row["ey_truth_m"] * 100)
    ref = reference(file)
    rms = {}
    for p, values in byphase.items():
        require(bool(values), (file, p))
        value = math.sqrt(statistics.mean(v * v for v in values))
        require(abs(value / 100 - ref[p + "_rms_m"]) < 1.e-9, (file, p))
        rms[p] = (len(values), value)
    return rows, labels, rms


def recovery(values, removal_i):
    # Six consecutive samples span one full second, with both endpoints included.
    following = values[removal_i:]
    hold = round(1 / TS)
    inside = [abs(v) <= 5 for v in following]
    for i in range(len(inside) - hold):
        if all(inside[i:i + hold + 1]):
            return round(i * TS, 6), "in_band_at_removal" if i == 0 else "reentered_and_held"
    return None, "not_confirmed_by_8s"


def later_settling(follow, first_recovery):
    # Restricted to the protocol follow-up window. The final suffix must span one second.
    last_outside = max((i for i, x in enumerate(follow) if abs(x) > 5), default=-1)
    first = last_outside + 1
    hold = round(1 / TS)
    settled = round(first * TS, 6) if len(follow) - 1 - first >= hold else None
    if first_recovery is None:
        return None, settled
    after_confirmation = round(first_recovery / TS) + hold + 1
    return any(abs(x) > 5 for x in follow[after_confirmation:]), settled


def event(a, b, case, protocol):
    onset = case["onset_s"]
    dur, window = protocol["duration_s"], protocol["recovery_window_s"]
    start, removal, end = (round(x / TS) for x in (onset, onset + dur, onset + dur + window))
    require(end < min(len(a), len(b)), (case["id"], "insufficient follow-up"))
    pre = {f"pre_max_abs_{key}": max(abs(x[fld] - y[fld]) for x, y in zip(a[:start], b[:start]))
           for key, fld in STATE.items()}
    ca, cb = ([100 * tick["ey_truth_m"] for tick in tr[start:end+1]] for tr in (a, b))
    delta = [v - w for v, w in zip(ca, cb)]
    i = max(range(len(ca)), key=lambda j: abs(ca[j]))
    j = max(range(len(delta)), key=lambda j: abs(delta[j]))
    peak, basepeak = abs(ca[i]), max(map(abs, cb))
    m = removal - start
    rec, status = recovery(ca, m)
    brec, bstatus = recovery(cb, m)
    second_exit, settled = later_settling(ca[m:], rec)
    baseline_second_exit, baseline_settled = later_settling(cb[m:], brec)
    return dict(onset_s=onset, removal_s=onset + dur, followup_end_s=onset + dur + window,
                absolute_peak_cm=peak, absolute_peak_time_s=onset + i*TS, absolute_peak_signed_cm=ca[i],
                baseline_peak_cm=basepeak, difference_of_peaks_cm=peak-basepeak,
                incremental_peak_cm=abs(delta[j]), incremental_peak_signed_cm=delta[j],
                incremental_peak_time_s=onset + j*TS,
                recovery_s=rec, baseline_recovery_s=brec, recovery_status=status, baseline_recovery_status=bstatus,
                reexited_after_first_confirmed_1s=second_exit, recovery_held_to_window_end_s=settled,
                baseline_reexited_after_first_confirmed_1s=baseline_second_exit,
                baseline_recovery_held_to_window_end_s=baseline_settled,
                recovery_minus_baseline_s=rec-brec if rec is not None and brec is not None else None,
                ever_outside_band=any(abs(x) > 5 for x in ca), baseline_ever_outside_band=any(abs(x) > 5 for x in cb),
                ever_outside_during_pulse=any(abs(x) > 5 for x in ca[:m+1]),
                post_removal_ever_outside_band=any(abs(x) > 5 for x in ca[m:]),
                at_removal_in_band_held_1s=rec == 0, at_removal_ey_cm=ca[m], baseline_at_removal_ey_cm=cb[m],
                removal_to_window_end_always_in_band=all(abs(x) <= 5 for x in ca[m:]),
                pre_match=all(v <= PRETOL for v in pre.values()), **pre)


def plant_check(folder, case, summary, decl, p):
    inp = table(folder / "plant_input.csv")
    f, t0, duration, ramp = case["force_n"], case["onset_s"], p["duration_s"], p["ramp_s"]
    forcing = decl["forcing"]
    require(forcing["lateral_force_n"] == [0, 0, f, f, 0, 0], folder)
    times = forcing["time_s"]
    require(all(abs(a - b) < 1.e-8 for a, b in zip(times[:5], [0, t0, t0+ramp, t0+duration-ramp, t0+duration])), folder)
    require(len(times) == 6 and times[-1] > t0 + duration and forcing["application_height_m"] == p["height_m"], folder)
    require(len(inp) == summary["verified_force_samples"] and inp[0]["t_s"] == 0 and
            inp[-1]["t_s"] >= t0+duration+p["recovery_window_s"], (folder, "plant coverage"))
    peak_err = 0
    impulse = 0
    previous = None
    for row in inp:
        t = row["t_s"]
        expected = f * max(0, min(1, (t-t0)/ramp, (t0+duration-t)/ramp))
        measured = row["lateral_force_n"]
        require(math.isfinite(measured) and math.isfinite(t) and row["height_m"] == p["height_m"], folder)
        peak_err = max(peak_err, abs(measured-expected))
        if previous:
            dt = t - previous["t_s"]
            require(dt >= 0, folder)
            impulse += .5 * (previous["lateral_force_n"]+measured) * dt
        previous = row
    peak = max(abs(r["lateral_force_n"]) for r in inp)
    require(peak_err < 1.e-5 and abs(peak - abs(f)) < 1.e-5 and abs(peak-summary["verified_force_peak_n"]) < 1.e-5, folder)
    require(abs(impulse - f*(duration-ramp)) < 1.e-4, (folder, "impulse", impulse))
    require(summary["payload_kg"] == decl["payload_kg"] == p["payload_kg"] and
            abs(summary["mass_kg"]-p["nominal_mass_kg"]) < 1.e-6, (folder, "mass"))
    return dict(plant_samples=len(inp), verified_abs_peak_N=peak, measured_impulse_Ns=impulse,
                plant_max_force_residual_N=peak_err, height_m=p["height_m"], mass_kg=summary["mass_kg"],
                payload_kg=summary["payload_kg"])



def read_mat_matrices(path, keys):
    """Read MATLAB v7.3 numerical datasets; the HDF5 dimensions are channels x samples."""
    try:
        import h5py
    except ImportError:
        h5py = None
    if h5py is not None:
        with h5py.File(path) as f:
            return {k: f[k][...].tolist() for k in keys}

    # The local MATLAB installation ships a standalone HDF5 reader. Loading its
    # libraries reads the file from Python and never starts a MATLAB process.
    import ctypes as c
    library_root = Path("/Applications/MATLAB_R2026b.app/bin/maca64")
    libs = [c.CDLL(str(library_root / n), c.RTLD_GLOBAL) for n in
            ("libaec.0.dylib", "libsz.2.dylib", "libhdf5.310.dylib", "libhdf5_hl.310.dylib")]
    hdf, high = libs[-2:]
    hid = c.c_longlong
    hdf.H5Fopen.argtypes = [c.c_char_p, c.c_uint, hid]
    hdf.H5Fopen.restype = hid
    hdf.H5Fclose.argtypes = [hid]
    high.H5LTget_dataset_ndims.argtypes = [hid, c.c_char_p, c.POINTER(c.c_int)]
    high.H5LTget_dataset_info.argtypes = [hid, c.c_char_p, c.POINTER(c.c_ulonglong),
                                         c.POINTER(c.c_int), c.POINTER(c.c_size_t)]
    high.H5LTread_dataset_double.argtypes = [hid, c.c_char_p, c.POINTER(c.c_double)]
    handle = hdf.H5Fopen(bytes(path), 0, 0)
    require(handle >= 0, path)
    mats = {}
    try:
        for k in keys:
            key = k.encode()
            rank, dims, kind, size = c.c_int(), (c.c_ulonglong * 2)(), c.c_int(), c.c_size_t()
            require(high.H5LTget_dataset_ndims(handle, key, c.byref(rank)) == 0 and rank.value == 2, (path,k))
            require(high.H5LTget_dataset_info(handle, key, dims, c.byref(kind), c.byref(size)) == 0, (path,k))
            data = (c.c_double * (dims[0] * dims[1]))()
            require(high.H5LTread_dataset_double(handle, key, data) == 0, (path,k))
            mats[k] = [data[j*dims[1]:(j+1)*dims[1]] for j in range(dims[0])]
    finally:
        hdf.H5Fclose(handle)
    return mats


def raw_check(folder, case, p):
    keys = ["/r/logs/truth/values", "/r/logs/environment/values", "/r/logs/environment/t"]
    mats = read_mat_matrices(folder / "run.mat", keys)
    truth, env, timestamps = (mats[k] for k in keys)
    require(len(truth) >= 43 and len(env) == 8 and len(timestamps) == 1, folder)
    # Plant input bus: speed, Fdx, Fdy, Md, hDx, hDy, muX, muY.
    for col, expected in [(0,p["speed_mps"]), (1,0), (3,0), (4,0), (5,p["height_m"]), (6,.64), (7,.64)]:
        require(all(abs(x-expected) < 1.e-10 for x in env[col]), (folder,col,"plant input"))
    require(all(abs(x-p["nominal_mass_kg"]) < 1.e-8 for x in truth[37]) and
            all(abs(x-p["payload_kg"]) < 1.e-8 for x in truth[42]), (folder,"mass/load"))
    inp = table(folder / "plant_input.csv")
    require(len(inp) == len(env[2]) == len(timestamps[0]), folder)
    require(all(abs(r["lateral_force_n"]-f) < 1.e-8 and abs(r["t_s"]-t) < 1.e-8
                for r,f,t in zip(inp,env[2],timestamps[0])), (folder,"raw vs exported force"))
    return dict(id=case["id"], scene=case["scene"], arm=case["arm"], force_n=case["force_n"],
                samples_truth=len(truth[37]), samples_environment=len(inp), minimum_force_N=min(env[2]),
                maximum_force_N=max(env[2]), mass_min_kg=min(truth[37]), mass_max_kg=max(truth[37]),
                payload_min_kg=min(truth[42]), payload_max_kg=max(truth[42]), speed_mps=env[0][0],
                force_height_m=env[5][0], mu_x=env[6][0], mu_y=env[7][0], plant_other_inputs_match=True)


def audit_run(case, p, ref):
    folder = OUT / "runs" / case["id"]
    d, s = (read_json(folder / name) for name in ("declaration.json", "summary.json"))
    for key in ("id", "arm", "scene", "phase", "force_n", "onset_s"):
        require(case[key] == d[key] == s[key], (folder, key))
    expected = {"ey": p["initial_ey_m"], "s": p["initial_s_m"], "ePsi": math.radians(p["initial_heading_deg"])}
    require(d["initial_errors"] == s["initial_errors"] and all(abs(expected[k]-d["initial_errors"][k]) < 1.e-12 for k in expected), folder)
    require(d["rhoCalpha"] == p["rhoCalpha"] and d["condition"] == "K0" and d["load_id"] == "empty" and
            d["sensor_profile_id"] == "SENS-IDEAL-SYNC" and d["random_seed"] == 2026082501 and
            d["speed_mps"] == p["speed_mps"] and d["baseline_arm"] == BASE[case["arm"]], folder)
    require((folder / "run.mat").is_file() and (folder / "started.json").is_file(), folder)
    require(s["execution_status"] == "COMPLETED" and s["analysis_status"] == "COMPLETED", (folder, s.get("runner_error_message")))
    plant = plant_check(folder, case, s, d, p)
    rows, labels, rms = trace(folder/"series.csv", ref)
    first = rows[0]
    require(all(abs(first[k] - expected[e]) < 1.e-6 for k,e in (("ey_truth_m","ey"),("s_truth_m","s"),("epsi_truth_rad","ePsi"))), folder)
    require(abs(s["full_rmse_m"]-math.sqrt(statistics.mean(x["ey_truth_m"]**2 for x in rows))) < 1.e-8, folder)
    require(bool(s["mhe"]["enabled"]) == (case["arm"] == "MHE"), folder)
    safe = (s["path_completed"] and s["termination"] == "PATH_END_REACHED" and s["operational_pass"]
            and s["truth_isolation_verified"] and all(s[k] == 0 for k in COUNTS))
    audit = dict(path_id=d["path_id"], speed_mps=d["speed_mps"], seed=d["random_seed"], sensor=d["sensor_profile_id"],
                 first_ey_m=first["ey_truth_m"], first_epsi_rad=first["epsi_truth_rad"], first_s_m=first["s_truth_m"],
                 safe_completed=bool(safe), outcome=s["outcome"], termination=s["termination"], completed=s["path_completed"],
                 operational_pass=s["operational_pass"], truth_isolation=s["truth_isolation_verified"], mhe_enabled=s["mhe"]["enabled"],
                 command_peak_deg=s["command_peak_deg"], actual_peak_deg=s["actual_angle_peak_deg"],
                 actual_rate_peak_deg_s=s["actual_rate_peak_deg_s"], **{k:s[k] for k in COUNTS},
                 **{"mhe_"+k:s["mhe"].get(k) for k in ("attempt_count","usable_count","nonpositive_exit_count",
                         "optimality_above_tolerance_count","deadline_exceeded_count","bound_hit_tick_count",
                         "solve_time_p95_ms","solve_time_max_ms")}, **plant)
    return dict(rows=rows, labels=labels, rms=rms, decl=d, audit=audit)


def phase_groups(rows):
    groups=[]
    for force in (0,1000,-1000):
        for pulse in (PHASES if force else ("off",)):
            for ph in PHASES:
                for arm in ARMS:
                    g=[r for r in rows if (r["force_n"],r["pulse_phase"],r["phase"],r["arm"]) == (force,pulse,ph,arm)
                       and r["valid_pair"]]
                    if g:
                        groups.append(dict(force_n=force,pulse_phase=pulse,phase=ph,arm=arm,n=len(g),
                                           mean_rms_cm=statistics.mean(r["rms_cm"] for r in g),
                                           mean_baseline_rms_cm=statistics.mean(r["baseline_rms_cm"] for r in g),
                                           mean_delta_rms_cm=statistics.mean(r["delta_rms_cm"] for r in g)))
    return groups


def pulse_groups(rows):
    groups=[]
    for phase in PHASES:
        for arm in ARMS:
            g=[r for r in rows if r["pulse_phase"] == phase and r["arm"] == arm and r["valid_pair"]]
            if not g:
                continue
            rec=[r["recovery_s"] for r in g if r["recovery_s"] is not None]
            baseline_rec=[r["baseline_recovery_s"] for r in g if r["baseline_recovery_s"] is not None]
            groups.append(dict(pulse_phase=phase,arm=arm,n=len(g),recovered=len(rec),not_confirmed_by_8s=len(g)-len(rec),
                               held_at_removal=sum(r["at_removal_in_band_held_1s"] for r in g),
                               ever_outside_band=sum(r["ever_outside_band"] for r in g),
                               mean_same_phase_rms_cm=statistics.mean(r["same_phase_rms_cm"] for r in g),
                               mean_baseline_same_phase_rms_cm=statistics.mean(r["baseline_same_phase_rms_cm"] for r in g),
                               mean_absolute_peak_cm=statistics.mean(r["absolute_peak_cm"] for r in g),
                               mean_baseline_absolute_peak_cm=statistics.mean(r["baseline_peak_cm"] for r in g),
                               worst_absolute_peak_cm=max(r["absolute_peak_cm"] for r in g),
                               mean_incremental_peak_cm=statistics.mean(r["incremental_peak_cm"] for r in g),
                               worst_incremental_peak_cm=max(r["incremental_peak_cm"] for r in g),
                               reexited_after_first_confirmed_1s=sum(r["reexited_after_first_confirmed_1s"] is True for r in g),
                               held_to_end_confirmed=sum(r["recovery_held_to_window_end_s"] is not None for r in g),
                               baseline_held_at_removal=sum(r["baseline_recovery_s"] == 0 for r in g),
                               baseline_confirmed=len(baseline_rec),
                               median_baseline_recovery_among_confirmed_s=statistics.median(baseline_rec) if baseline_rec else None,
                               median_recovery_among_confirmed_s=statistics.median(rec) if rec else None,
                               max_recovery_among_confirmed_s=max(rec) if rec else None))
    return groups


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check",action="store_true",help="Audit available records without producing output.")
    ap.add_argument("--partial",action="store_true",help="Analyze available completed pairs when a run stops early.")
    ap.add_argument("--raw",action="store_true",help="Audit every numerical mass, load, and Plant input sample in raw v7.3 MAT logs.")
    opt=ap.parse_args()
    p=read_json(OUT/"protocol.json")
    ref=reference_windows()
    cases=p["cases"]
    require(len({c["id"] for c in cases}) == len(cases) == 42,"case count")
    expected={(s,arm,ph,f) for s in (2,6) for arm in ARMS for ph in PHASES for f in (-1000,1000)}
    expected.update((s,arm,"off",0) for s in (2,6) for arm in ARMS)
    require({(c["scene"],c["arm"],c["phase"],c["force_n"]) for c in cases} == expected, "design")
    anchors={}
    phases, pulses, audits, raw=[], [], [], []
    for c in sorted(cases,key=lambda case: bool(case["force_n"])):
        folder=OUT/"runs"/c["id"]
        if (opt.check or opt.partial) and not (folder/"summary.json").exists():
            continue
        if (opt.check or opt.partial) and read_json(folder/"summary.json")["analysis_status"] != "COMPLETED":
            continue
        data=audit_run(c,p,ref)
        if opt.raw:
            raw.append(raw_check(folder,c,p))
        key=(c["scene"],c["arm"])
        head=dict(id=c["id"],scene=c["scene"],arm=c["arm"],force_n=c["force_n"],pulse_phase=c["phase"])
        audits.append(dict(**head,**data["audit"]))
        if not c["force_n"]:
            anchors[key]=data
        if (opt.check or opt.partial) and key not in anchors:
            continue
        anchor=anchors[key]
        for k in ("scene","arm","initial_errors","speed_mps","path_id","condition","sensor_profile_id",
                  "random_seed","baseline_arm","baseline_dir","policy_file","run_context","shadow","rhoCalpha","load_id","payload_kg"):
            require(data["decl"][k] == anchor["decl"][k], (c["id"], k))
        valid=data["audit"]["safe_completed"] and anchor["audit"]["safe_completed"]
        if c["force_n"]:
            pulse=event(data["rows"],anchor["rows"],c,p)
            ii=round(c["onset_s"]/TS)
            n=round(p["duration_s"]/TS)
            phase_ok=(all(x == c["phase"] for x in data["labels"][ii:ii+n+1]) and
                      all(x == c["phase"] for x in anchor["labels"][ii:ii+n+1]))
            valid=valid and pulse["pre_match"] and phase_ok
            pulses.append(dict(**head,baseline_id=f's{c["scene"]:02}_off_0_{c["arm"]}',valid_pair=valid,
                               forcing_in_declared_phase=phase_ok,same_phase_rms_cm=data["rms"][c["phase"]][1],
                               baseline_same_phase_rms_cm=anchor["rms"][c["phase"]][1],**pulse))
        for ph in PHASES:
            n,r=data["rms"][ph]
            bn,br=anchor["rms"][ph]
            phases.append(dict(**head,phase=ph,ticks=n,rms_cm=r,baseline_ticks=bn,baseline_rms_cm=br,
                               delta_rms_cm=r-br,valid_pair=valid))
    print(f"{len(audits)}/42 audited; {len(pulses)}/36 paired pulses; {sum(r['valid_pair'] for r in pulses)} valid.")
    if opt.check:
        return
    for name,rows in [("raw_input_audit",raw),("run_audit",audits),("phase_metrics",phases),("pulse_metrics",pulses),
                      ("phase_groups",phase_groups(phases)),("pulse_groups",pulse_groups(pulses))]:
        write(OUT/(name+".csv"),rows)


if __name__ == "__main__":
    main()
