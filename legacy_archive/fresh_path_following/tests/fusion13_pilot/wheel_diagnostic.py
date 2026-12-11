"""Retrospective sensing diagnostic on the first direction change, outside the allocator."""
import h5py
import numpy as np

from experiment import OUT, read
from score_final import phase_masks, rmean, series, table
from score_pilot import channel


def predict(angle, rate, command, wn, zeta, substeps):
    h=.2/substeps; pos=angle.copy(); speed=rate.copy()
    angle_bound=np.deg2rad(33); rate_bound=np.deg2rad(16)
    def derivative(pos,speed):
        accel=wn**2*(command-pos)-2*zeta*wn*speed
        at_rate=((speed>=rate_bound)&(accel>0))|((speed<=-rate_bound)&(accel<0))
        accel=np.where(at_rate,0,accel)
        at_angle=((pos>=angle_bound)&(speed>0))|((pos<=-angle_bound)&(speed<0))
        return np.where(at_angle,0,speed),np.where(at_angle&(speed*accel>0),0,accel)
    for _ in range(substeps):
        p1,v1=derivative(pos,speed)
        p2,v2=derivative(pos+h*p1/2,speed+h*v1/2)
        p3,v3=derivative(pos+h*p2/2,speed+h*v2/2)
        p4,v4=derivative(pos+h*p3,speed+h*v3)
        pos=np.clip(pos+h*(p1+2*p2+2*p3+p4)/6,-angle_bound,angle_bound)
        speed=np.clip(speed+h*(v1+2*v2+2*v3+v4)/6,-rate_bound,rate_bound)
    return pos


def trajectory(folder):
    tr=series(folder); t=tr["t_s"]; s=tr["s_truth_m"]; n=len(t)
    sg=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2); res=read(folder/"result.json")
    with h5py.File(folder/"run.mat") as h:
        sensor=channel(h,"sensor",t);delta=sensor[:,7]
        cmd=channel(h,"applied",t)[:,0]
        # Use the controller's declared K0 steering calibration on every condition.
        prior=h["decl/shadow/mpc_actuator_parameters"]; wn=prior["wn"][()].item();zeta=prior["zeta"][()].item()
        assert abs(wn-2.217)<1e-12 and abs(zeta-.565)<1e-12 and prior["offset_deg"][()].item()==0
    rate=np.diff(delta,prepend=delta[0])/.2
    angle=predict(delta[:-1],rate[:-1],cmd[:-1],wn,zeta,40)
    fine=predict(delta[:-1],rate[:-1],cmd[:-1],wn,zeta,80)
    error=np.r_[np.nan,np.rad2deg(delta[1:]-fine)]
    rolling=np.full(n,np.nan)
    for i in range(5,n):
        rolling[i]=rmean(error[i-4:i+1])
    masks,_=phase_masks(t,s,sg,res["complete"])
    focus=masks["switch1"]&np.isfinite(error)
    return dict(s=s,t=t,seg=sg,error=error,rolling=rolling,ey=100*tr["ey_truth_m"],complete=res["complete"],
                count=int(focus.sum()),first_switch_complete=bool(np.any(s>=sg[3,0]+sg[3,1])),
                first_switch_wheel_rms_deg=rmean(error[focus]) if focus.any() else None,
                first_switch_tracking_cm=rmean(100*tr["ey_truth_m"][focus]) if focus.any() else None,
                integration_difference_deg=float(np.max(abs(np.rad2deg(fine-angle)))))


def analyze():
    # Check against the exact unsaturated second-order step response.
    zeta=.565;wn=2.217;d=np.sqrt(1-zeta*zeta);q=wn*d*.2
    expected=1-np.exp(-zeta*wn*.2)*(np.cos(q)+zeta/d*np.sin(q))
    simulated=np.rad2deg(predict(np.zeros(1),np.zeros(1),np.deg2rad(np.ones(1)),wn,zeta,80))[0]
    assert abs(simulated-expected)<1e-9
    rows=[];traces={}
    for path in "AB":
        for suffix in ("V20","V20steer"):
            for arm in ("mhe","preview"):
                key=path+"_"+suffix;folder=OUT/"runs"/key/arm
                if not (folder/"series.csv").exists():continue
                data=trajectory(folder);traces[key,arm]=data
                rows.append(dict(id=key,arm=arm,**{k:data[k] for k in ("count","first_switch_complete",
                    "first_switch_wheel_rms_deg","first_switch_tracking_cm","integration_difference_deg")}))
    table(OUT/"first_switch_wheel_prediction.csv",rows)
    return rows,traces
