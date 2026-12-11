"""Explain the E1_O fusion score using saved policy heads and actual test trajectories."""
import sys

import h5py
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

from cumulative import ROOT, OUT, SEEDS, read, write
from score_final import table
sys.path.insert(0,str(ROOT/"tests/joint_mismatch_online"))
from learning_plots import setup

PHASES = {"whole_cm":"全程", "straight_cm":"稳定直线", "middle_cm":"中间长圆弧",
          "switch_cm":"四次换向", "exit1_cm":"第一次出弯后 6 秒", "exit2_cm":"第二次出弯后 6 秒"}
COLORS = ["#276a98", "#c57837", "#519679", "#795a89", "#717b65"]
STUDY = OUT/"scores"

def native_table(folder, name):
    return np.genfromtxt(folder/(name+".csv"), delimiter=",", names=True, ndmin=1)

def steering_changes(folder, heads, weights, initial, bounds):
    ticks = native_table(folder,"learning")
    authority = native_table(folder,"authority")
    assert np.allclose(ticks["time_s"],authority["time_s"],rtol=0,atol=1e-9)
    active = ticks["alpha"] > 0
    assert np.all(ticks["valid"][active]>.5) and np.all(ticks["exploration"]==0)
    obs = np.column_stack([authority[f"obs{i:02d}"][active] for i in range(1,23)])
    def features(x):
        h = np.maximum(0, x@weights["w1"].T+weights["b1"])
        return np.column_stack((np.maximum(0,h@weights["w2"].T+weights["b2"]),np.ones(len(h))))
    signs = -np.ones(22)
    signs[2] = 1
    pos, neg = features(obs), features(obs*signs)
    def means(th):
        return .5*(np.tanh(pos@th.T)-np.tanh(neg@th.T))
    base = means(initial[None,:])
    native = ticks["released_mu"][active,None]
    assert np.max(abs(base-native)) < 2e-6
    previous = ticks["previous_rad"][active,None]
    low, high, step = bounds
    def wheel_candidate(mu):
        return np.clip(previous+step*np.clip(mu,-1.,1.),low,high)
    initial_candidate = wheel_candidate(native)
    new_candidate = wheel_candidate(native+(means(heads)-base))
    alpha = ticks["alpha"][active,None]
    # The last head in this call may be evaluated on the rollout it actually drove.
    issued = (1-alpha)*authority["mpc_feasible_rad"][active,None]+alpha*new_candidate
    return np.degrees(alpha*(new_candidate-initial_candidate)), issued, ticks["issued_rad"][active]

def cost_terms(folder, scale):
    ticks = native_table(folder,"learning")
    sg = np.loadtxt(folder/"segments.csv",delimiter=",")
    assert len(sg)==17
    t,s = ticks["time_s"],ticks["measured_station_m"]
    valid = ticks["valid"]>.5
    def rms(mask):
        return np.sqrt(np.mean((100*ticks["measured_error_m"][valid&mask])**2))
    turn,ex = np.zeros(len(t),bool),np.zeros(len(t),bool)
    for a,b in ((1,8),(9,16)):
        turn |= (s>=sg[a,0]) & (s<sg[b,0])
        exit_t = t[valid & (s>=sg[b,0])][0]
        ex |= (t>=exit_t) & (t<exit_t+6-1e-9)
    ex &= ~turn
    switches = [rms((s>=sg[k,0]) & (s<sg[k,0]+sg[k,1])) for k in (3,5,11,13)]
    cost = np.array([.48*np.mean(switches)+.17*max(switches), .24*rms(ex), .08*rms(turn),
                     .02*rms((t>=6-1e-9)&~turn&~ex), .01*rms(t<6-1e-9)])*scale
    assert np.isclose(cost.sum(),ticks["prefix_cost"][-1],atol=1e-9,rtol=0)
    return cost

def draw(chains, phases):
    setup()
    fig,(left,right) = plt.subplots(1,2,figsize=(12.3,4.95),gridspec_kw={"width_ratios":[1.05,1]})
    fig.subplots_adjust(left=.09,right=.974,top=.758,bottom=.23,wspace=.49)
    fig.text(.09,.94,"融合 RL 学了四趟，转向和割台误差变了多少？",size=18,weight="bold")
    fig.text(.09,.852,"2.0 m/s 留出双 Ω  ·  五个探索种子  ·  相同的起点、外力和测量条件",size=10.8,color="#52676c")
    left.set_title("每次更新对同一组车况的转向影响",loc="left",weight="bold",size=12,pad=10)
    right.set_title("完整闭环驾驶中，各路段的精度变化",loc="left",weight="bold",size=12,pad=10)
    for number,(seed,color) in enumerate(zip(SEEDS,COLORS,strict=True)):
        path = chains[seed]
        left.step([x["training_steps"] for x in path],[x["command_rms_deg"] for x in path],where="post",
                  color=color,alpha=.94,lw=1.4)
        right.scatter([phase["changes_cm"][number] for phase in phases],
                      np.arange(len(phases))+(number-2)*.065,s=27,color=color,alpha=.82,zorder=3)
    left.set_xlabel("累计训练交互步数"); left.set_ylabel("与初始策略的命令差 RMS（°）")
    left.set_xlim(left=0); left.set_ylim(bottom=0);left.yaxis.set_major_locator(MaxNLocator(5))
    left.grid(axis="y",lw=.6,color="#d7dfdf")
    right.axvline(0,ls="--",lw=1,color="#687779")
    right.scatter([p["mean_change_cm"] for p in phases],np.arange(len(phases)),
                  marker="D",s=44,color="#172c32",edgecolor="white",linewidth=.6,zorder=4)
    right.set_yticks(np.arange(len(phases)),[PHASES[p["phase"]] for p in phases])
    right.invert_yaxis();right.grid(axis="y",lw=.6,color="#e6ebeb")
    right.set_xlabel("学习后减去学习前的横向 RMS（cm）")
    fig.text(.09,.078,"每条线是一份策略。每次更新后，在学习前实测的 360 个 RL 参与转向的控制拍上重算命令。",size=9.3,color="#455e63")
    fig.text(.09,.027,"右图彩色点是五次实际闭环评估，黑色菱形是均值。零线左侧表示误差下降。",size=9.3,color="#455e63")
    fig.savefig(OUT/"figures/融合学了四趟有什么变化.png",dpi=185,facecolor="white")
    plt.close(fig)

def main():
    p = read(OUT/"protocol.json")
    runs = read(STUDY/"summary.json")["runs"]
    weights = {k:np.asarray(v) for k,v in read(ROOT/p["actor"]["file"]).items()}
    initial = np.r_[weights["w3"],weights["b3"]]
    with h5py.File(ROOT/p["starting_policy"]["file"]) as f:
        cfg = f["policy/cfg"]
        limits = [cfg[name][()].item() for name in ("action_lower_rad","action_upper_rad","action_step_rad")]
        ts = cfg["Ts"][()].item()
    base = next(q for q in runs if (q["family"],q["id"],q["checkpoint"])==("fusion","E1_O",0))
    base_path = OUT/base["run"]
    final = {q["seed"]:q for q in runs if (q["family"],q["id"],q["checkpoint"])==("fusion","E1_O",4)}
    assert all(q["complete"] for q in [base,*final.values()]) and set(final)==set(SEEDS)
    ref = native_table(base_path,"tracking")
    tracks = [native_table(OUT/final[seed]["run"],"tracking") for seed in SEEDS]
    assert all(np.all(np.diff(a["truth_station_m"])>0) for a in [ref,*tracks])
    lo = max(a["truth_station_m"][0] for a in [ref,*tracks])
    hi = min(a["truth_station_m"][-1] for a in [ref,*tracks])
    grid = np.arange(lo,hi,.2)
    baseline_wheel = np.interp(grid,ref["truth_station_m"],ref["actual_rear_rad"])
    chains,observed,wheel_changes = {},[],[]
    scale = p["scales"]["2.0"]
    baseline_terms = cost_terms(base_path,scale)
    end_terms = []
    for seed,track in zip(SEEDS,tracks,strict=True):
        training = sorted((q for q in runs if (q["family"],q["seed"],q["role"])==("fusion",seed,"train")),
                          key=lambda q:q["checkpoint"])
        heads,steps = [initial],[0]
        for q in training:
            folder = OUT/q["run"]
            logs = native_table(folder,"updates")
            with h5py.File(folder/"run.mat") as f:
                saved = np.asarray(f["learned/heads"])
            assert len(logs)==q["carried_updates"] and np.allclose(saved[0],heads[-1],atol=2e-15,rtol=0)
            heads.extend(saved[1:1+len(logs)])
            steps.extend(q["steps_before"]+np.rint(logs["time_s"]/ts).astype(int))
        assert np.all(np.diff(steps)>0) and steps[-1]<=training[-1]["steps_after"]
        replay,issued,baseline_commands = steering_changes(base_path,np.asarray(heads),weights,initial,limits)
        assert replay.shape[0]==base["active_ticks"] and np.max(abs(issued[:,0]-baseline_commands))<1e-9
        np.testing.assert_allclose(heads[-1],read(OUT/final[seed]["run"]/"request.json")["head"],rtol=0,atol=2e-15)
        end_folder = OUT/final[seed]["run"]
        actual,issued,commands = steering_changes(end_folder,np.array([heads[-1]]),weights,initial,limits)
        assert np.max(abs(commands-issued[:,0]))<1e-9
        assert np.isclose(np.max(abs(actual)),final[seed]["max_change_same_state_deg"],atol=1e-8)
        observed.extend(np.abs(actual[:,0]))
        chains[seed] = [dict(seed=seed,update=i,training_steps=int(step),command_rms_deg=float(rms))
                        for i,(step,rms) in enumerate(zip(steps,np.sqrt(np.mean(replay**2,axis=0)),strict=True))]
        aligned = np.interp(grid,track["truth_station_m"],track["actual_rear_rad"])
        wheel_changes.append(float(np.sqrt(np.mean(np.degrees(aligned-baseline_wheel)**2))))
        end_terms.append(cost_terms(end_folder,scale))
    phases=[]
    for key in PHASES:
        changes = [final[seed][key]-base[key] for seed in SEEDS]
        phases.append(dict(phase=key,baseline_cm=base[key],changes_cm=changes,mean_change_cm=float(np.mean(changes))))
    term_delta = np.mean(end_terms,axis=0)-baseline_terms
    assert np.isclose(-term_delta.sum(),np.mean([q["episode_score"] for q in final.values()])-base["episode_score"])
    table(STUDY/"fusion_update_response.csv", [row for chain in chains.values() for row in chain])
    write(STUDY/"fusion_response.json", dict(scene="E1_O",seeds=SEEDS,fixed_active_ticks=base["active_ticks"],
          updates=sum(len(c)-1 for c in chains.values()),evaluation_active_ticks=len(observed),
          same_state_command_abs_deg=dict(zip(("median","p95","max"),np.quantile(observed,[.5,.95,1]).tolist())),
          wheel_station_interval_m=[float(grid[0]),float(grid[-1])],wheel_station_step_m=.2,
          actual_wheel_difference_rms_deg_by_seed=wheel_changes,phases=phases,
          change_in_score_points=dict(zip(("four_switches","exits","turns","straight","initial"),-term_delta))))
    draw(chains,phases)

if __name__=="__main__":main()
