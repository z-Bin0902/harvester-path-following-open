"""Cross-check published scores using segment indices and close the artifact inventory."""
import csv
import re
from pathlib import Path
from xml.etree import ElementTree

import h5py
import numpy as np
from PIL import Image

from handoff_study import OUT,read,write
from score_handoff import ARMS,EXPERTS,LEADS,channel,series

def records(file):
    with (OUT/file).open(encoding="utf-8-sig") as stream:return list(csv.DictReader(stream))

def verify():
    plan=read(OUT/"protocol.json");reported={(r["id"],r["arm"]):r for r in records("case_scores.csv")}
    discrepancy=0.;compared=0
    command_ticks=0
    mixed_ticks=0
    max_command_error=0.
    for c in plan["scenes"]:
        key=c["id"];base=OUT/"runs"/key;sg=np.loadtxt(base/"mhe/segments.csv",delimiter=",")
        authority=series(base/"error","authority")
        with h5py.File(base/"error/run.mat") as model:
            applied=channel(model,"applied",authority["time_s"])[:,0]
        alpha=authority["alpha"]
        assert np.all((alpha>=0)&(alpha<=.8)) and np.all(authority["reference_valid"]>.5)
        expected=(1-alpha)*authority["mpc_feasible_rad"]+alpha*authority["rl_rad"]
        np.testing.assert_allclose(applied,expected,atol=1e-12,rtol=0)
        np.testing.assert_allclose(authority["previous_rad"],np.r_[0.,applied[:-1]],atol=1e-12,rtol=0)
        max_command_error=max(max_command_error,float(np.max(abs(applied-expected))))
        command_ticks+=len(applied)
        mixed_ticks+=int(np.count_nonzero((alpha>0)&(alpha<1)))
        for a in (*ARMS,"replay"):
            bins={p:[] for p in ("switch","arc","turn","exit")}
            for n in (1,2):
                folder=(base/a) if a in EXPERTS else OUT/"continuous"/key/f"turn{n}"/a
                tr=series(folder);s=tr["s_truth_m"];ey=100*tr["ey_truth_m"]
                segment=np.searchsorted(sg[:,0],s,side="right")-1
                offset=8*(n-1)
                for name,parts,last in (("switch",[3,5],6),("arc",[4],5),("turn",range(1,8),8)):
                    mask=np.isin(segment,[offset+i for i in parts])
                    if np.any(segment>=offset+last) and np.any(mask):bins[name].append(ey[mask])
                at=np.flatnonzero(segment>=offset+8)
                if len(at):
                    e=ey[at[0]:at[0]+30]
                    if len(e)==30:bins["exit"].append(e)
            val=reported[key,a]
            for name,pieces in bins.items():
                if len(pieces)!=2:
                    assert not val.get(name);continue
                actual=np.sqrt(np.mean(np.concatenate(pieces)**2))
                discrepancy=max(discrepancy,abs(float(val[name])-actual));compared+=1
    assert discrepancy<1e-9
    figures=[OUT/"figures"/name for name in ("01_handoff_timing","02_paired_paths","03_turn_trace","04_recovery")]
    plots=[OUT/"路径与跟踪误差"/(case["id"]+"_"+kind) for case in plan["scenes"] for kind in ("全程","融合")]
    for base in figures+plots:
        png=base.with_suffix(".png")
        with Image.open(png) as im:
            assert min(im.size)>750;im.verify()
        ElementTree.parse(png.with_suffix(".svg"))
    doc=OUT/"结果报告.md";links=re.findall(r'\]\(([^)]+)\)',doc.read_text())
    assert links and all((OUT/t.split("#")[0]).exists() for t in links if not t.startswith("http"))
    a=read(OUT/"verification.json")
    assert a["states"]==16 and a["baseline_routes"]==32 and a["diagonal_replays"]==16 and a["timing_replays"]==64
    assert len(list(OUT.glob("continuous/*/*/*/native_operating_point.mat")))==80
    assert len(list(OUT.glob("continuous/*/*/*/fork_states.mat")))==80
    assert len(records("actual_handoff_times.csv"))==4 and len(records("effects_by_turn.csv"))>0
    audit=dict(independent_case_phase_scores=compared,maximum_rms_difference_cm=discrepancy,
               full_route_command_samples=command_ticks,full_route_mixed_samples=mixed_ticks,
               full_route_max_command_error_rad=max_command_error,
               native_continuous_operating_points=80,valid_png=len(figures)+len(plots),valid_svg=len(figures)+len(plots),
               actual_track_and_error_plots=len(plots),checked_local_links=sum(not t.startswith("http") for t in links))
    write(OUT/"release_check.json",audit);print(audit)

if __name__=="__main__":verify()
