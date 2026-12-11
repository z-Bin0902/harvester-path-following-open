"""Offline checks on reference geometry and archived data. No new driving outcomes."""
import numpy as np
import h5py

from score import channel, lasting_return, rows, schedule, score_run, series, table
from study import OUT, PRIOR, hashfile, read, write


def reference_segments(c):
    """Mirror the construction in reference_compound_omega_path.m for a geometry-only check."""
    g=c["geometry"]; radius=g["radius"]; length=g["transitionLength"]; k=1./radius
    def segments(hold):
        return [(length,0,-k),(hold,-k,-k),(2*length,-k,k),(np.pi*radius+2*hold+length,k,k),
                (2*length,k,-k),(hold,-k,-k),(length,-k,0)]
    def row_offset(hold):
        heading=0.; y=0.
        for distance,first,last in segments(hold):
            if first==last:
                y+=(np.cos(heading)-np.cos(heading+first*distance))/first
                heading+=first*distance
            else:
                n=max(1,int(np.ceil(distance/.02))); h=distance/n
                k0=np.linspace(first,last,n+1)
                delta=h*(k0[:-1]+k0[1:])/2
                psi=heading+np.r_[0,np.cumsum(delta[:-1])]
                y+=np.sum(h*np.sin(psi+h*(3*k0[:-1]+k0[1:])/8))
                heading+=float(np.sum(delta))
        return y
    lower=0.; upper=np.pi*radius/2; target=g["rowSpacing"]
    assert 5.2<=radius<=5.8 and row_offset(lower)>target>row_offset(upper)
    for _ in range(50):
        mid=(lower+upper)/2
        if row_offset(mid)>target: lower=mid
        else: upper=mid
    turn=[s[0] for s in segments((lower+upper)/2)]
    lengths=np.r_[g["length"],turn,g["length"],turn,g["length"]]
    return np.r_[0.,np.cumsum(lengths)]


def main():
    plan=read(OUT/"protocol.json");old=read(PRIOR/"protocol.json")
    past={(r["id"],r["arm"]):r for r in rows(PRIOR/"case_scores.csv")}
    straight={(r["id"],r["arm"],r["phase"]):float(r["cm"]) for r in rows(PRIOR/"baseline_straights.csv")}
    lock=hashfile(PRIOR/"protocol.json")
    max_rms=0.; max_geo=0.; max_command=0.; max_shaper=0.; measured=0; ticks=0; checked=0;windows=0
    for c in old["scenes"]:
        base=PRIOR/"runs"/c["id"]
        sg=np.loadtxt(base/"mhe/segments.csv",delimiter=",")
        max_geo=max(max_geo,float(np.max(abs(reference_segments(c)[:-1]-sg[:,0]))))
        for a in ("fixed","mhe","rl","error"):
            r,turns,_=score_run(c,a,base/a,old,lock,None)
            measured+=1;windows+=sum(turn["exit_observed"] for turn in turns)
            archive=past[c["id"],a]
            for field,old_field in (("switch","switch"),("middle","arc"),("turn","turn"),("exit","exit"),
                                    ("initial","initial"),("straight","straight")):
                expected=straight[c["id"],a,field] if field in ("straight","initial") else float(archive[old_field])
                max_rms=max(max_rms,abs(r[field+"_rms_cm"]-expected));checked+=1
            if a=="error":
                max_command=max(max_command,r["command_error_rad"]);max_shaper=max(max_shaper,r["shaper_max_error_rad"])
                ticks+=r["fusion_ticks"]
                with h5py.File(base/a/"run.mat") as f:
                    t=series(base/a)["t_s"];diag=channel(f,"controller",t);sens=channel(f,"sensor",t)
                    _,stages,_,details=schedule(t,diag[:,2],sens[:,4],diag[:,4]>.5,sg,2.,True,plan)
                    for j,d in enumerate(details):
                        assert d["exit_mhe_command_count"]==30 and d["arc_release_tick_s"]<d["turn_exit_tick_s"]
                        assert abs(d["exit_mhe_release_s"]-d["exit_mhe_start_s"]-6)<1e-8
                        assert np.all(np.diff(stages[:,j])>=0)
    assert checked==192 and max_geo<1e-6 and max_rms<1e-8 and max_command<2e-11
    t=np.arange(31)/5
    for ey,expect in ((np.zeros(31),0.),(np.full(31,10.),None),(np.r_[np.full(25,9.),np.full(6,1.)],4.9),
                      (np.r_[np.zeros(29),10.,0.],None),(np.r_[np.zeros(30),5.01],None)):
        returned=lasting_return(t,ey,0.)["retained_s"]
        assert returned==expect or (returned is not None and expect is not None and abs(returned-expect)<1e-9)
    assert not lasting_return(t[:-1],np.zeros(30),0.)["exit_observed"]
    boundaries=[]
    for c in plan["scenes"][::2]:
        s=reference_segments(c)
        for j in range(2):
            a,m,e,b=s[8*j+np.array([1,4,5,8])]
            boundaries.append(dict(path=c["id"][0],turn=j+1,approach_m=a-plan["approach_m"],
                                   turn_in_m=a,arc_in_m=m,arc_out_m=e,turn_out_m=b,
                                   distance_from_arc_out_to_turn_out_m=b-e,route_length_m=s[-1]))
    table(OUT/"planned_boundaries.csv",boundaries)
    write(OUT/"offline_preflight.json",dict(source="results/fusion_handoff_20261202/runs",
          archived_native_runs=measured,archived_6s_windows=windows,archived_phase_rms_compared=checked,
          max_phase_rms_difference_cm=max_rms,archived_fusion_ticks=ticks,max_plant_input_residual_rad=max_command,
          max_actuator_shaper_residual_rad=max_shaper,max_archived_geometry_station_difference_m=max_geo,
          tested_recovery_edges=6,archived_measurement_traces_checked_for_exit_schedule=8,
          planned_reference_turns=len(boundaries),new_driving_outcomes_in_this_check=0))


if __name__=="__main__":
    main()
