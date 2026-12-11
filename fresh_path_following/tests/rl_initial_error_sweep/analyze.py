"""Recompute the frozen C1 phase metrics for the initial-error comparison."""

import argparse
import csv
import io
import json
import math
import runpy
import statistics
import sys
from collections import Counter
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results" / "rl_initial_error_sweep_20261125"
ARMS = ("RL", "FG", "MHE")
SCENES = {2: ("turn_left_R58_A120", 1), 6: ("turn_right_R58_A60", 1),
          16: ("compound_omega_L60_S3_R58", 2)}
LEVELS = {"E0": (-.30, 5), "E1": (-.60, 5), "E2": (-.30, 10),
          "E3": (-.60, 10), "E4": (-.30, -5), "E5": (-.60, -10)}
PHASES = ("initial", "straight", "bend")
COUNTS = ("fault_count", "fallback_count", "command_angle_violations",
          "command_rate_violations", "physical_angle_violations", "physical_rate_violations")
POLICY = ROOT / "results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat"


def load(path):
    return json.loads(path.read_bytes())


def c1_windows():
    # Import only the C1 window function. Its module-level ROOT reads argv[1].
    prior = sys.argv
    try:
        sys.argv = [prior[0], str(ROOT)]
        return runpy.run_path(str(ROOT / "tests/mpc_confirm_c1/c1_metrics.py"))["windows"]
    finally:
        sys.argv = prior


def compare(x, y, context, tol=1.e-8):
    if not math.isclose(x, y, rel_tol=tol, abs_tol=tol):
        raise ValueError(f"{context}: {x} differs from {y}")


def trace_metrics(path, case, c1):
    with path.open() as stream:
        trace = list(csv.DictReader(stream))
    assert trace, path
    first = trace[0]
    for field, value in (("s_truth_m", 2), ("ey_truth_m", case["ey_m"]),
                         ("epsi_truth_rad", math.radians(case["psi_deg"])),
                         ("time_from_score_start_s", 0)):
        compare(float(first[field]), value, f"{path} initial {field}", 1.e-6)
    bins = {key: [] for key in PHASES}
    first_bend_seen = False
    last_curved_time = -math.inf
    last_time = -math.inf
    for tick in trace:
        t = float(tick["time_from_score_start_s"])
        error_cm = 100 * float(tick["ey_truth_m"])
        assert t > last_time and math.isfinite(error_cm), path
        last_time = t
        if abs(float(tick["kappa_per_m"])) > 1.e-9:
            first_bend_seen = True
            last_curved_time = t
        if t <= last_curved_time + 6:
            phase = "bend"
        elif t < 6 and not first_bend_seen:
            phase = "initial"
        else:
            phase = "straight"
        bins[phase].append(error_cm)
    reference = c1(path)
    output = {}
    for phase, values in bins.items():
        rms = math.sqrt(statistics.mean(e*e for e in values)) if values else None
        expected = 100 * reference[f"{phase}_rms_m"]
        if rms is None:
            assert math.isnan(expected), (path, phase)
        else:
            compare(rms, expected, f"{path} {phase}")
        output[phase] = (len(values), rms)
    return output, reference["full_rms_series_m"]


def case_rows(case, level, baseline, c1, reference):
    arm, scene = case["arm"], case["scene"]
    path_id, speed = SCENES[scene]
    identifier = f"{level}_s{scene:02d}_{arm}"
    if level == "E0":
        dest = baseline
    else:
        assert case["id"] == identifier
        dest = OUT / "runs" / identifier
        decl = load(dest / "declaration.json")
        assert (dest / "started.json").is_file() and (dest / "run.mat").is_file()
        for key in ("id", "arm", "scene", "psi_deg", "ey_m"):
            assert decl[key] == case[key], (identifier, key)
        assert Path(decl["baseline_dir"]) == baseline and Path(decl["policy_file"]) == POLICY
        assert decl["condition"] == "K0" and decl["rhoCalpha"] == 1.1 and decl["load_id"] == "empty"
        assert decl["random_seed"] == 2026082501 and decl["sensor_profile_id"] == "SENS-IDEAL-SYNC"
        assert decl["path_id"] == path_id and decl["speed_mps"] == speed
        assert decl["initial_errors"]["s"] == 2 and decl["initial_errors"]["ey"] == case["ey_m"]
        compare(decl["initial_errors"]["ePsi"], math.radians(case["psi_deg"]), identifier)
    summary = load(dest / "summary.json")
    assert summary["scene"] == scene and summary["speed_mps"] == speed and summary["path_id"] == path_id
    if level != "E0":
        assert summary["arm"] == arm and summary["id"] == identifier
        assert summary["initial_errors"] == decl["initial_errors"]
    if summary.get("analysis_status") == "COMPLETED":
        assert summary.get("scenario_order") == 100+scene
    safe = (summary["execution_status"] == "COMPLETED" and summary["analysis_status"] == "COMPLETED"
            and summary["path_completed"] and summary["termination"] == "PATH_END_REACHED"
            and summary.get("operational_pass") and summary["truth_isolation_verified"]
            and all(summary[k] == 0 for k in COUNTS))
    values = {phase: (0, None) for phase in PHASES}
    if summary["analysis_status"] == "COMPLETED":
        values, full = trace_metrics(dest / "series.csv", case, c1)
        compare(summary["full_rmse_m"], full, identifier)
    if level == "E0":
        assert safe and dest == ROOT / reference["record"]
        for phase, (_, rms) in values.items():
            compare(rms, float(reference[f"{phase}_cm"]), f"{identifier} published baseline {phase}")
    problem = summary.get("exception") or summary.get("analysis_exception") or {}
    common = dict(id=identifier, level=level, scene=scene, path_id=path_id, speed_mps=speed, arm=arm,
                  ey_m=case["ey_m"], psi_deg=case["psi_deg"], safe_completed=bool(safe),
                  execution_status=summary["execution_status"], analysis_status=summary["analysis_status"],
                  termination=summary["termination"], outcome=summary["outcome"],
                  path_completed=summary["path_completed"], wall_seconds=summary.get("wall_seconds"),
                  error_identifier=problem.get("identifier"),
                  message=problem.get("message") or summary.get("runner_error_message") or summary.get("runner_skip_reason"),
                  **{k: summary.get(k) for k in COUNTS}, source=str(dest.relative_to(ROOT)))
    return [dict(**common, phase=ph, ticks=n, rms_cm=rms) for ph, (n, rms) in values.items()]


def summarize(rows):
    idx = {(r["level"], r["scene"], r["phase"], r["arm"]): r for r in rows}
    result = []
    for level in LEVELS:
        for phase in PHASES:
            good = [s for s in SCENES if all(idx[level, s, phase, a]["safe_completed"] and
                    idx[level, s, phase, a]["ticks"] > 0 for a in ARMS)]
            for arm in ARMS:
                own = [idx[level, s, phase, arm] for s in good]
                base = [idx["E0", s, phase, arm]["rms_cm"] for s in good]
                vals = [r["rms_cm"] for r in own]
                mean = statistics.mean(vals) if vals else None
                dif = statistics.mean(x-y for x,y in zip(vals,base)) if vals else None
                row = dict(level=level, ey_m=LEVELS[level][0], psi_deg=LEVELS[level][1], phase=phase, arm=arm,
                           safe_completed=sum(idx[level,s,phase,arm]["safe_completed"] for s in SCENES),
                           paired_scenes=len(good), paired_scene_ids=" ".join(map(str,good)), expected_scenes=3,
                           mean_rms_cm=mean, same_scenes_delta_vs_baseline_cm=dif)
                for other in ARMS:
                    row[f"wins_vs_{other}"] = (sum(idx[level,s,phase,arm]["rms_cm"] <
                                                    idx[level,s,phase,other]["rms_cm"] for s in good)
                                              if arm != other and good else None)
                result.append(row)
    for r in rows:
        if r["safe_completed"] and r["rms_cm"] is not None:
            r["delta_vs_baseline_cm"] = r["rms_cm"] - idx["E0",r["scene"],r["phase"],r["arm"]]["rms_cm"]
        else:
            r["delta_vs_baseline_cm"] = None
    return result


def phase_plot(groups):
    from PIL import Image, ImageDraw, ImageFont

    img = Image.new("RGB", (2240,1280), "white")
    draw = ImageDraw.Draw(img)
    font_file = Path("/System/Library/Fonts/STHeiti Medium.ttc")
    fonts = {n: ImageFont.truetype(str(font_file), n) for n in (23,26,30,34,40,54)}
    ink, muted = "#172b3a", "#495966"
    colors = {"RL": "#00745f", "FG": "#215fa0", "MHE": "#ac4922"}
    labels = {"RL": "M-s04", "FG": "Fixed-MPC", "MHE": "MHE-MPC"}
    def label(pt, msg, sz, anchor="lt", fill=ink):
        draw.text(pt, msg, anchor=anchor, font=fonts[sz], fill=fill)
    def point(x,y,arm):
        r=8; color=colors[arm]
        if arm=="RL":
            draw.ellipse((x-r,y-r,x+r,y+r), fill=color)
        elif arm=="FG":
            draw.rectangle((x-r,y-r,x+r,y+r), fill=color)
        else:
            draw.polygon([(x,y-r-2),(x+r+2,y+r),(x-r-2,y+r)], fill=color)
    label((110,72), "初始横向与航向偏差对路径跟踪的影响",54)
    label((112,163), "名义空载仿真  ·  按阶段计算横向误差 RMS（cm），数值越低越好",30,fill=muted)
    for i,arm in enumerate(ARMS):
        x=125+i*240
        point(x,258,arm); label((x+21,258),labels[arm],30,"lm")
    rows={(r["phase"],r["level"],r["arm"]):r for r in groups}
    names=("上线","稳定直线","转弯及出弯恢复")
    for panel,(phase,name) in enumerate(zip(PHASES,names)):
        x0=125+panel*725; x1=x0+625; y0=898; top=400
        label((x0,329),name,40)
        high=max((r["mean_rms_cm"] for r in groups if r["phase"]==phase and r["mean_rms_cm"] is not None), default=1)
        target=max(high/4,1.e-7); unit=10**math.floor(math.log10(target))
        step=next(q*unit for q in (1,2,2.5,5,10) if q*unit>=target)
        height=step*math.ceil(high/step)
        if height==0: height=step
        scale=(y0-top)/height
        for mark in range(round(height/step)+1):
            y=y0-mark*step*scale; draw.line((x0,y,x1,y), fill="#d4dee2",width=2)
            label((x0-14,y),f"{mark*step:g}",26,"rm",muted)
        draw.line((x0,top,x0,y0),fill=muted,width=2)
        for i,(level,(ey,psi)) in enumerate(LEVELS.items()):
            x=x0+48+i*(x1-x0-96)/5
            for j,arm in enumerate(ARMS):
                row=rows[phase,level,arm]; val=row["mean_rms_cm"]
                if val is not None:
                    point(x+(j-1)*16,y0-val*scale,arm)
            n=rows[phase,level,"RL"]["paired_scenes"]
            label((x,y0+20),f"{ey:.2f}".replace("-","−"),23,"mt")
            label((x,y0+55),f"{psi:+d}°".replace("-","−"),23,"mt")
            if n!=3: label((x,y0+90),f"n={n}",23,"mt",colors["MHE"])
    label((112,1057),"每列两行刻度依次为初始横向误差（m）和航向误差（°）。三面板分别标度。",30)
    label((112,1118),"每点为同组有效配对场景的 RMS 等权平均。场景包括 1.0 m/s 左弯、1.0 m/s 右弯、2.0 m/s 双 Ω。",26,fill=muted)
    label((112,1172),"上线取首弯前的前 6 s；转弯含出弯后 6 s；其余为稳定直线。",26,fill=muted)
    buffer=io.BytesIO(); img.save(buffer,format="PNG",dpi=(300,300))
    return buffer.getvalue()


def csv_bytes(rows):
    buf = io.StringIO(newline="")
    writer = csv.DictWriter(buf, fieldnames=list(rows[0]))
    writer.writeheader(); writer.writerows(rows)
    return buf.getvalue().encode("utf-8")


def save(file, content):
    if file.exists():
        assert file.read_bytes() == content, f"Different existing deliverable: {file}"
        return
    temp=file.with_suffix(file.suffix+".partial")
    temp.write_bytes(content)
    temp.replace(file)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true",help="Verify available baselines and completed cases in memory")
    args=parser.parse_args()
    p=load(OUT/"protocol.json"); c1=c1_windows()
    assert p["scenes"]==list(SCENES) and not p["conclusion_allowed"] and not p["holdout_opened"]
    table=ROOT/"results/rl_plant_mismatch_p1b_20261118/comparison.csv"
    with table.open() as stream:
        referenced={(int(r["scene"]),r["arm"]):r for r in csv.DictReader(stream) if r["condition"]=="K0"}
    baselines={(r["scene"],r["arm"]):ROOT/r["record"] for r in p["baselines"]}
    rows=[]; expected={(lv,s,a) for lv in LEVELS for s in SCENES for a in ARMS}; seen=set()
    for case in p["baselines"]+p["cases"]:
        level=case["id"].split("_")[0] if "id" in case else "E0"
        arm=case["arm"]; scene=case["scene"]; key=level,scene,arm
        assert key in expected and key not in seen and (case["ey_m"],case["psi_deg"])==LEVELS[level]
        seen.add(key)
        if args.check and level!="E0" and not (OUT/"runs"/case["id"]/"summary.json").exists():
            continue
        rows.extend(case_rows(case,level,baselines[scene,arm],c1,referenced[scene,arm]))
    assert seen==expected, "Incomplete case declaration"
    if args.check:
        print(f"Validated {len(rows)//3} available three-phase records without writing.")
        return
    groups=summarize(rows)
    counts=Counter(r["level"] for r in rows if r["phase"]=="initial" and r["safe_completed"])
    report=dict(cases=54, new_simulations=45, reference_runs=9,
                safe_by_level={lv:counts[lv] for lv in LEVELS},
                failed_cases=[r["id"] for r in rows if r["phase"]=="initial" and not r["safe_completed"]],
                phases=groups, conclusion_allowed=False)
    png=phase_plot(groups)
    save(OUT/"phases_by_case.csv",csv_bytes(rows))
    save(OUT/"phases_by_group.csv",csv_bytes(groups))
    save(OUT/"phases_summary.json",(json.dumps(report,indent=2,allow_nan=False)+"\n").encode())
    save(OUT/"phase_rmse.png",png)
    print("New simulations 45; original baselines 9; safe by level:", dict(counts))


if __name__ == "__main__":
    main()
