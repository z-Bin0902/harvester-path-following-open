"""Cross-check the published tracks, paired intervention prefixes and recovery windows."""
import re
from xml.etree import ElementTree

import h5py
import numpy as np
from PIL import Image

from score import ARMS, IDS, OUT, channel, magnitude, read, rows, series, table, write


def prefix_check(base, case, left, right, until):
    record=dict(id=case,arm=left,versus=right,trigger_s=until,available=False)
    if until in ("",None):
        return record
    paths=[base/a/"run.mat" for a in (left,right)]
    with h5py.File(paths[0]) as a,h5py.File(paths[1]) as b:
        t=float(until)
        grid=.2*np.arange(round(t/.2)+1)
        if any(f["r/logs/applied/t"][()].max()<t-1e-8 for f in (a,b)):
            return record
        # States and the two candidates at the switching tick precede its command.
        columns={"truth":list(IDS),"sensor":None,"mhe/estimate":None,"mhe/actuator":None,
                 "mhe/diagnostic":list(range(22,150)),"authority":[0,1,2,3,*range(18,40)]}
        names=("vehicle","sensor","mhe_estimate","actuator_estimate","mhe_covariance_and_window","candidates_and_observations")
        for (source,cols),name in zip(columns.items(),names):
            x,y=(channel(f,source,grid) for f in (a,b))
            if cols is not None:
                x,y=x[:,cols],y[:,cols]
            record[name+"_same_finite_mask"]=bool(np.array_equal(np.isfinite(x),np.isfinite(y)))
            finite=np.isfinite(x)&np.isfinite(y)
            record[name+"_max_diff"]=magnitude(x[finite]-y[finite])
        u,v=(channel(f,"applied",grid[:-1]) for f in (a,b))
        record.update(available=True,state_ticks=len(grid),command_ticks=len(grid)-1,prior_command_max_diff=magnitude(u-v))
        record["same_prefix"]=all(record[k] for k in record if k.endswith("_same_finite_mask")) and all(
            record[k]<1e-8 for k in record if k.endswith("_max_diff"))
    return record


def recovery_forward(t, ey, start):
    # Follow band entries and exits in time order on the interpolated, exactly 6-second window.
    end=start+6.
    grid=np.r_[start,t[(t>start+1e-9)&(t<end-1e-9)],end]
    values=np.interp(grid,t,ey)
    entry=start if abs(values[0])<=5+1e-9 else None
    for lo,hi,before,after in zip(grid[:-1],grid[1:],values[:-1],values[1:]):
        if abs(after)>5+1e-9:
            entry=None
        elif entry is None:
            entry=lo+(hi-lo)*(np.copysign(5.,before)-before)/(after-before)
    return entry-start if entry is not None and end-entry>=1.-1e-9 else None


def verify_scores(folder, record, turn_rows):
    plotted=np.genfromtxt(folder/"trajectory.csv",delimiter=",",names=True)
    raw=series(folder)
    t=raw["t_s"];s=raw["s_truth_m"]
    sg=np.loadtxt(folder/"segments.csv",delimiter=",")
    with h5py.File(folder/"run.mat") as f:
        truth=channel(f,"truth",t)
        lever=f["r/refCfg/controlPointX"][()].item()-truth[:,39]
        x=truth[:,0]+lever*np.cos(truth[:,2]);y=truth[:,1]+lever*np.sin(truth[:,2])
        np.testing.assert_allclose(x,plotted["header_x_m"],rtol=0,atol=1e-10)
        np.testing.assert_allclose(y,plotted["header_y_m"],rtol=0,atol=1e-10)
    psi=raw["ref_psi_rad"]
    ey=100*((y-raw["ref_y_m"])*np.cos(psi)-(x-raw["ref_x_m"])*np.sin(psi))
    np.testing.assert_allclose(ey,plotted["ey_cm"],rtol=0,atol=1e-9)
    segment=np.searchsorted(sg[:,0],s,side="right")-1
    bins={"initial":t<6-1e-9,"whole":np.ones(len(t),dtype=bool),"middle":np.isin(segment,(4,12))}
    for j,part in enumerate((3,5,11,13),1):
        bins[f"switch{j}"]=segment==part
    bins["switch"]=np.isin(segment,(3,5,11,13))
    recovery_diffs=[]
    differences=[]
    def compare(ph,mask,target):
        if target.get(ph+"_observed")!="True": return
        assert mask.sum()==int(target[ph+"_n"]),(folder,ph)
        values=ey[mask]
        differences.extend([abs(np.linalg.norm(values)/np.sqrt(len(values))-float(target[ph+"_rms_cm"])),
                            abs(magnitude(values)-float(target[ph+"_peak_cm"]))])
    for j,turn in enumerate(turn_rows,1):
        offset=(j-1)*8
        bins[f"turn{j}"]=(segment>=1+offset)&(segment<8+offset)
        for field,idx in (("switch_in",3),("arc",4),("switch_out",5)):
            compare(field,segment==offset+idx,turn)
        indices=np.flatnonzero(segment>=8+offset)
        mask=np.zeros(len(t),bool)
        if len(indices):
            idx=indices[0]
            crossing=t[idx-1]+(sg[8+offset,0]-s[idx-1])*(t[idx]-t[idx-1])/(s[idx]-s[idx-1])
            assert abs(crossing-float(turn["turn_out_time_s"]))<1e-8
            mask=(t>=crossing-1e-9)&(t<crossing+6.-1e-9)
            if j==1: mask &= segment<9
            if turn["exit_observed"]=="True":
                found=recovery_forward(t,ey,crossing)
                saved=float(turn["retained_s"]) if turn["retained_s"] else None
                assert (found is None)==(saved is None),(folder,j,found,saved)
                recovery_diffs.append(abs(found-saved) if found is not None else 0.)
        bins[f"exit{j}"]=mask
        compare("turn",bins[f"turn{j}"],turn)
        compare("exit",mask,turn)
    bins["turn"]=bins["turn1"]|bins["turn2"]
    bins["exit"]=bins["exit1"]|bins["exit2"]
    bins["straight"]=~(bins["initial"]|bins["turn"]|bins["exit"])
    for ph,mask in bins.items():
        compare(ph,mask,record)
    return differences,recovery_diffs


def main():
    plan=read(OUT/"protocol.json")
    cases={(r["id"],r["arm"]):r for r in rows(OUT/"case_scores.csv")}
    turns={(r["id"],r["arm"],int(r["turn"])):r for r in rows(OUT/"turn_scores.csv")}
    discrepancies=[];recoveries=[];prefix=[];paths=[]
    for c in plan["scenes"]:
        key=c["id"];base=OUT/"runs"/key
        for a in ARMS:
            folder=base/a;record=cases[key,a]
            assert any(read(ack)["ok"] for ack in folder.glob("ack*.json")),folder
            if record["known"]=="True":
                diff,ret=verify_scores(folder,record,[turns[key,a,j] for j in (1,2)])
                discrepancies.extend(diff);recoveries.extend(ret)
        for left,right,event in (("entry","early","rl_handoff_tick_s"),("early","exit_mhe","turn_exit_tick_s")):
            known=all(cases[key,a]["known"]=="True" for a in (left,right))
            stop=turns[key,right,1].get(event) if known else None
            prefix.append(prefix_check(base,key,left,right,stop))
        for suffix in ("01_全程","02_交接"):
            path=OUT/"figures"/f"{key}_{suffix}.png"
            with Image.open(path) as img:
                assert min(img.size)>900
                img.verify()
            ElementTree.parse(path.with_suffix(".svg"));paths.append(path)
    table(OUT/"prefix_checks.csv",prefix)
    assert magnitude(discrepancies)<1e-7 and magnitude(recoveries)<1e-7
    links=[]
    for name in ("结果报告.md","逐场成绩.md","运行记录.md"):
        for ref in re.findall(r'\]\(([^)]+)\)',(OUT/name).read_text()):
            if ref.startswith("http"): continue
            links.append(ref)
    rolling=[r for r in cases.values() if r.get("between_turns_samples")]
    numerical=[r for r in cases.values() if r["known"]=="True"]
    discrepancy_keys=["cmd_angle","cmd_rate","wheel_angle","wheel_rate"]
    audit=dict(registered_runs=len(cases),distinct_native_files=len({r["sha256"] for r in cases.values()}),
               common_prefix_pairs=sum(p["available"] for p in prefix),
               indistinguishable_prefixes=sum(bool(p.get("same_prefix")) for p in prefix),
               fusion_runs_with_interturn_history=len(rolling),
               between_turns_ticks=sum(int(r["between_turns_samples"]) for r in rolling),
               full_mhe_history_ticks_between_turns=sum(int(r["between_turns_full_history_samples"]) for r in rolling),
               independently_compared_rms_and_peak_scores=len(discrepancies),worst_score_difference_cm=magnitude(discrepancies),
               independently_checked_exit_windows=len(recoveries),worst_recovery_difference_s=magnitude(recoveries),
               native_and_full_run_limit_count_differences=sum(int(r[k+"_violations"])!=int(r["native_"+k+"_violations"])
                                                                 for k in discrepancy_keys for r in numerical),
               valid_png=len(paths),valid_svg=len(paths),report_links_checked=len(links))
    for ref in links:
        if ref.split("#")[0]!="release_check.json":
            assert (OUT/ref.split("#")[0]).exists(),ref
    write(OUT/"release_check.json",audit)
    assert (OUT/"release_check.json").is_file()
    print(audit,flush=True)


if __name__=="__main__":
    main()
