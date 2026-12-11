"""Predeclare a matched-vehicle double-Omega experiment and its untouched test paths."""
from pathlib import Path
import sys

import numpy as np

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
LEGACY_CODE = ROOT / "tests/rl13_omega_focus"
sys.path.insert(0, str(LEGACY_CODE))
from omega_plan import available_spacing, case, digest, read, save

PREVIOUS = ROOT / "results/rl13_omega_focus_20261128"
OUT = ROOT / "results/rl13_omega_reversals_20261129"
START = Path(read(PREVIOUS / "lock.json")["challenger"]["network"])
SPEEDS = (.8, 1., 1.25, 2.)
SEARCH_ROUNDS = 18
PPO_ROUNDS = 24
SEARCH_DIRECTIONS = 3
SEEDS = dict(paths=291127, search=291128, exploration=291129, ppo=291130)
INITIAL = ((-.30, 5.), (.30, -5.), (-.60, -10.), (.60, 10.), (-.60, 10.), (.60, -10.))
GEOM_KEYS = ("R_m", "row_m", "spacing_m", "transition_m")


def geometry(c):
    return tuple(c[k] for k in GEOM_KEYS)


def make_plan():
    previous_lock = read(PREVIOUS / "done.json")
    assert digest(START) == previous_lock["selected_sha256"]
    assert digest(PREVIOUS / "candidate.mat") == previous_lock["mat_sha256"]
    old = read(PREVIOUS / "effective_protocol.json")
    old_scenes = (old["development"] + old["test"] + old["canonical"] +
                  [c for stage in ("search","ppo") for batch in old[stage] for c in batch])
    dev_shapes = [(5.3367,34.,2.90,2.85),(5.5673,42.,3.11,2.87),(5.8041,48.,3.28,3.08)]
    test_shapes = [(5.2821,38.,2.88,2.79),(5.3843,49.,3.14,2.83),(5.4907,54.,2.96,2.93),
                   (5.6089,43.,3.29,2.89),(5.7331,58.,3.41,3.11),(5.8619,51.,3.18,3.24)]
    all_new = dev_shapes + test_shapes
    assert {geometry(c) for c in old_scenes}.isdisjoint(all_new)
    assert all(available_spacing(r,t)-sp >= .09 for r,_,sp,t in all_new)
    avoid_r = {c["R_m"] for c in old_scenes} | {g[0] for g in all_new}
    rng = np.random.default_rng(SEEDS["paths"])

    def draw(name, v, serial):
        while True:
            r = round(rng.uniform(5.24,5.89),4)
            row = round(rng.uniform(23,54),2)
            spacing = round(rng.uniform(2.76,3.49),3)
            transition = round(rng.uniform(2.63,3.28),3)
            if r not in avoid_r and available_spacing(r,transition)-spacing >= .09:
                break
        avoid_r.add(r)
        return case(name,r,row,spacing,transition,v,*INITIAL[serial%6],
                    "aligned",29110000+serial,"train")

    search,ppo = [],[]
    for r in range(1,SEARCH_ROUNDS+1):
        speeds = [2.,2.]
        if r%2 == 0:
            speeds.append(SPEEDS[(r//2-1)%3])
        search.append([draw(f"S{r:02d}p{k+1}",v,r*11+k) for k,v in enumerate(speeds)])
    low_slot = 0
    for r in range(1,PPO_ROUNDS+1):
        nlow = 1 if r%2 else 2
        speeds = [2.]*(8-nlow) + [SPEEDS[(low_slot+k)%3] for k in range(nlow)]
        low_slot += nlow
        ppo.append([draw(f"P{r:02d}p{k+1}",v,1000+r*11+k) for k,v in enumerate(speeds)])

    def matrix(shapes, kind, seed, poses):
        prefix = "V" if kind=="development" else "G"
        return [case(f"{prefix}{i+1:02d}v{j+1}",*shape,v,*poses[i],
                     "aligned",seed+i*4+j,kind)
                for i,shape in enumerate(shapes) for j,v in enumerate(SPEEDS)]

    development = matrix(dev_shapes,"development",29134000,[INITIAL[2],INITIAL[1],INITIAL[5]])
    test = matrix(test_shapes,"blind",29145000,INITIAL)
    train = [c for group in (search,ppo) for b in group for c in b]
    # Keep the original seeds, lengths, transitions, starts and valid radii.
    # Only above-ceiling draws from the initial manifest need a replacement.
    used={c["R_m"] for c in train+development+test+old_scenes if c["R_m"]<=5.8}
    replacements={}
    for r in sorted({c["R_m"] for c in train+development+test if c["R_m"]>5.8}):
        value={5.8041:5.7763,5.8619:5.7917}.get(r,round(5.8-.75*(r-5.8),4))
        while value in used:
            value=round(value-.0001,4)
        replacements[r]=value;used.add(value)
    for c in train+development+test:
        c["R_m"]=replacements.get(c["R_m"],c["R_m"])
        assert 5.2<=c["R_m"]<=5.8 and available_spacing(c["R_m"],c["transition_m"])-c["spacing_m"]>=.09
    all_new={geometry(c) for c in development+test}
    assert len({geometry(c) for c in train})==len(train)
    assert {geometry(c) for c in train}.isdisjoint(all_new)
    assert {geometry(c) for c in old_scenes}.isdisjoint(all_new)
    assert len({c["seed"] for c in train+development+test})==len(train+development+test)
    assert {c["seed"] for c in train+development+test}.isdisjoint(c["seed"] for c in old_scenes)
    return dict(source=str(START),source_sha256=digest(START),
                source_mat_sha256=previous_lock["mat_sha256"],seeds=SEEDS,
                radius_revision=[dict(original_radius_m=a,registered_radius_m=b) for a,b in replacements.items()],
                search=search,ppo=ppo,development=development,test=test,
                comparison=dict(arms=["before","trained","fixed","mhe"],example_high="G04v4",
                    geometry="Native 17-segment compound_omega; three straight rows and two 180-degree headland turns.",
                    starting_point="2 m along the first row; same initial state at every speed for a given test geometry.",
                    physical="All arms: unloaded 7800 kg; calibrated tires; steering wn 2.217 rad/s and zeta 0.565 as in both MPC priors. Ideal synchronous sensors, zero external force."),
                schedule=dict(search_directions=SEARCH_DIRECTIONS,search_checks=[3,6,9,12,15,18],
                    ppo_checks=[4,8,12,16,20,24],sigma=[.18,.12,.075],
                    search="Center plus three antithetic directions, scored on the same two fast routes and an additional low-speed route every even round. The old RL provides low-speed performance numbers only."),
                policy="One reflection-symmetric 22-64-64-1 actor for every speed. Thirteen preview points at 0.2 s, 0.2 s control, existing command and wheel angle/rate limits. No teacher actions, labels, demonstrations or MPC rollouts enter learning.",
                objective=dict(fast="0.65 mean of four individual measured lateral RMS + 0.15 maximum of four + 0.20 original native episode cost. Values in centimetres. Forward differences of the prefixes redistribute the same terminal objective for PPO.",
                    low="Original episode cost at 0.8, 1.0, 1.25 m/s.",failure_cost=1000,
                    masks="Reference station in native segments 4, 6, 12, 14, left closed/right open. Never select the window using the controller's chosen steering direction. Full rollouts include the approach and exit."),
                selection=dict(safety="Maximize clean full development paths (3 geometries x 4 speeds).",
                    guard="On development prefer candidates whose two-turn RMS and four-reversal RMS means at each low/mid speed, and high-speed two-turn RMS mean, are all no greater than source plus 0.000001 cm.",
                    priority="Among eligible policies minimize 0.75 mean high four-window union RMS plus 0.25 worst of four high individual-window mean RMS. For ineligible policies minimize maximum fractional guard regression first.",
                    fallback="If the source wins, test the best actually trained policy and label it separately. Check the unweighted source-to-best-high linear weight fractions 0.25, 0.50, 0.75 on development before final freeze."),
                test_scoring="Primary high-speed union RMS per path and each of the four windows, true header projection. Pair all four arms when each completes that phase. Equal path weight. Low/mid retention requires no worse mean at EACH speed on both full turns and reversal RMS, with no lost completion. Also report exact per-path differences, worst deviations, acquisition, straight, turn 1/2 and both 6 s exits. No inference to other vehicles or real hardware.",
                failures="Keep original numeric solver failures and reference loss. Score failed training cases 1000, never fabricate missing trajectories. Skip a PPO batch if a native trajectory is missing. Keep each failure in test denominators.")


def register():
    plan=make_plan()
    path=OUT/"protocol.json"
    if path.exists():
        assert read(path)==plan
    else:
        save(path,plan)
    unique={}
    for c in plan["development"]+plan["test"]+[c for group in ("search","ppo") for b in plan[group] for c in b]:
        unique[geometry(c)]=dict(case_id=c["case_id"],**{k:c[k] for k in GEOM_KEYS})
    cases_file=OUT/"geometry_cases.json"
    if cases_file.exists():
        assert read(cases_file)==list(unique.values())
    else:
        save(cases_file,list(unique.values()))
    return plan
