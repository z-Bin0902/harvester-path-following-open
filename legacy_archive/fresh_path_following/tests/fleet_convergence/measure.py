"""Distinguish actual critic fit, fixed-observation drift and prospective return accuracy."""
import csv
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import h5py
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
ARCHIVE=ROOT/'results/fleet_online_20261208'
OUT=ROOT/'results/fleet_convergence_20261208'
ROADS=(278017,278029); CARS=('双履带','轮式'); ARMS=('independent','shared')
DISCOUNT=.985; MEMORY=.9985; STEPS=400; DT=.2

def write_csv(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)

def dump_json(path,data):
    def scalar(v):return v.item() if isinstance(v,np.generic) else str(v)
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,default=scalar,allow_nan=False)+'\n')

def test_folder(chain,arm,r,road):
    base=ARCHIVE if r in (0,3,6) else OUT
    return base/f'chain{chain}'/arm/f'test{r:02}'/str(road)

def matrix(folder,car,cols):
    names=json.loads((folder/'columns.json').read_text())
    with h5py.File(folder/'ticks.mat') as data:
        source=data[['trackLog','wheelLog'][car]]
        return np.stack([source[names.index(c),:] for c in cols],axis=1)

def n_points(folder,car):
    with h5py.File(folder/'ticks.mat') as data:return data[['trackLog','wheelLog'][car]].shape[1]

@lru_cache(maxsize=4)
def features(road,car):
    with h5py.File(OUT/f'probe_{road}.mat') as f:array=f[['track','wheel'][car]][()].T
    assert array.shape[1]==16 and np.all(array[:,-1]==1)
    return array

def fit_and_drift():
    fits=[];drift=[];mass_error=0.
    for chain in (1,2):
        for arm in ARMS:
            base=ARCHIVE/f'chain{chain}'/arm
            with h5py.File(OUT/f'chain{chain}'/arm/'snapshots.mat') as f:
                w=f['w'][()];gram=f['gram'][()];rhs=f['rhs'][()]
            assert w.shape==(7,2,16) and np.all(w[0]==0)
            if arm=='shared':assert np.array_equal(w[:,0],w[:,1])
            for car,vehicle in enumerate(CARS):
                for road in ROADS:
                    panel=features(road,car)
                    # All compared versions see the exact same recorded observations, including preview.
                    pred=-panel@w[:,car].T
                    for r in range(7):
                        step=pred[:,r]-pred[:,max(0,r-1)]
                        drift.append(dict(chain=chain,arm=arm,vehicle=vehicle,road=road,round=r,panel_states=len(panel),
                              same_state_mean_V=float(np.mean(pred[:,r])),same_state_mean_square_V=float(np.mean(pred[:,r]**2)),
                              previous_mean_square_V=float(np.mean(pred[:,max(0,r-1)]**2)),difference_mse=float(np.mean(step**2)),
                              difference_p90_abs=float(np.quantile(abs(step),.90)),parameter_norm=float(np.linalg.norm(w[r,car])),
                              parameter_difference_norm=float(np.linalg.norm(w[r,car]-w[max(0,r-1),car]))))
            # Model residual statistics contain A and b. Reconstruct the missing scalar sum of y^2
            # from the labels used at their ORIGINAL update time, counting a shared tick only once.
            second=np.zeros(2);normalizer=np.zeros(2)
            for r in range(1,7):
                folder=base/f'round{r:02}'
                y=[matrix(folder,i,['n_step_target'])[:,0] for i in range(2)]
                nticks=max(map(len,y));sq=np.full((nticks,2),np.nan)
                for i in range(2):sq[:len(y[i]),i]=y[i]**2
                for car,vehicle in enumerate(CARS):
                    if arm=='shared':
                        counts=np.sum(np.isfinite(sq),axis=1)
                        z=np.nansum(sq,axis=1)[counts>0]/counts[counts>0]
                    else:z=sq[np.isfinite(sq[:,car]),car]
                    decay=MEMORY**np.arange(len(z)-1,-1,-1)
                    second[car]=MEMORY**len(z)*second[car]+decay@z
                    normalizer[car]=MEMORY**len(z)*normalizer[car]+decay.sum()
                    A=gram[r,car];b=rhs[r,car];coef=w[r,car];mass=normalizer[car]
                    mass_error=max(mass_error,abs(mass-A[-1,-1]))
                    assert abs(mass-A[-1,-1])<1e-7
                    sse=second[car]-2*(b@coef)+coef@A@coef
                    assert sse>=-1e-7
                    ridge=2.*np.sum(coef**2)
                    unconstrained=np.linalg.solve(A+2*np.eye(16),b)
                    minimum=(second[car]-b@unconstrained)/mass
                    actual=(sse+ridge)/mass
                    assert actual>=minimum-1e-7
                    fits.append(dict(chain=chain,arm=arm,vehicle=vehicle,round=r,valid_update_ticks=len(z),weight_mass=mass,
                         weighted_squared_residual=sse/mass,normalized_ridge=ridge/mass,actual_regularized_loss=actual,
                         unconstrained_minimum=minimum))
    return fits,drift,mass_error

def realized_returns(cost):
    # Cost at t+1 is the observed result of the command sent at t.
    assert np.isnan(cost[0]) and np.all(np.isfinite(cost[1:]))
    full=np.zeros(len(cost))
    for k in range(len(cost)-2,-1,-1):full[k]=-cost[k+1]+DISCOUNT*full[k+1]
    finite=full[:-STEPS]-DISCOUNT**STEPS*full[STEPS:]
    weights=DISCOUNT**np.arange(STEPS)
    check=np.unique([0,len(finite)//2,len(finite)-1])
    for k in check:
        assert np.isclose(finite[k],-weights@cost[k+1:k+1+STEPS],rtol=1e-11,atol=1e-10)
    return finite,full

def read_performance():
    observations=[];worst_alignment=0.
    for chain in (1,2):
        for road in ROADS:
            for car,vehicle in enumerate(CARS):
                folders={(arm,r):test_folder(chain,arm,r,road) for arm in ARMS for r in range(7)}
                # Each paired arm and checkpoint is scored over equally many valid forecast times.
                common=min(n_points(folder,car) for folder in folders.values())-STEPS
                assert common>0
                initial=None
                for (arm,r),folder in folders.items():
                    cols=['V','cost','td_cost_error','time_s','ey_m','episode','valid','meas_x','meas_y','meas_heading','meas_speed','value_updates','model_samples']
                    z=matrix(folder,car,cols);V,cost,td,t,ey=z[:,:5].T
                    assert np.all(z[:,5:7]==1) and np.max(abs(np.diff(t)-DT))<1e-8
                    if initial is None:initial=z[0,7:11]
                    assert np.max(abs(z[0,7:11]-initial))<1e-9
                    outcome=json.loads((folder/'outcome.json').read_text())[car]
                    target,full=realized_returns(cost)
                    pred=V[:common];Y=target[:common];error=pred-Y;fullerr=pred-full[:common]
                    rms=lambda a:float(np.sqrt(np.mean(a*a)))
                    td=td[np.isfinite(td)]
                    rec=dict(chain=chain,road=road,vehicle=vehicle,arm=arm,round=r,scored_predictions=common,
                        available_predictions=len(target),test_tick_count=len(V),termination=outcome['reason'],
                        forecast_RMSE=rms(error),forecast_MAE=float(np.mean(abs(error))),
                        predicted_mean=float(np.mean(pred)),realized_mean=float(np.mean(Y)),mean_bias=float(np.mean(error)),
                        within_run_R2=float(1-np.mean(error**2)/np.var(Y)),
                        to_end_RMSE=rms(fullerr),online_TD_RMSE=rms(td),path_RMS_cm_5hz=rms(100*ey),
                        reference_return_RMS=rms(Y),value_updates_in_test=int(z[-1,11]-z[0,11]),
                        local_transitions_in_test=int(z[-1,12]-z[0,12]),record=str(folder.relative_to(ROOT)))
                    worst_alignment=max(worst_alignment,abs(rec['forecast_RMSE']-rec['to_end_RMSE']))
                    observations.append(rec)
    return observations,worst_alignment

def aggregate(fits,drift,perf):
    rows=[]
    for arm in ARMS:
        for v in CARS:
            for r in range(7):
                ok=lambda e:(e['arm'],e['vehicle'],e['round'])==(arm,v,r)
                a=[q for q in drift if ok(q)];p=[q for q in perf if ok(q)];f=[q for q in fits if ok(q)]
                assert len(a)==len(p)==4 and len(f)==(0 if r==0 else 2)
                mean=lambda group,k:float(np.mean([v[k] for v in group]))
                old=mean(a,'previous_mean_square_V');diff=mean(a,'difference_mse')
                rows.append(dict(arm=arm,vehicle=v,round=r,fit_J=mean(f,'actual_regularized_loss') if f else None,
                    fit_mse=mean(f,'weighted_squared_residual') if f else None,mean_fixed_V=mean(a,'same_state_mean_V'),
                    fixed_drift_rms=np.sqrt(diff) if r else None,fixed_drift_percent=100*np.sqrt(diff/old) if old else None,
                    mean_forecast_RMSE=mean(p,'forecast_RMSE'),mean_forecast_MAE=mean(p,'forecast_MAE'),
                    mean_predicted_V=mean(p,'predicted_mean'),mean_realized_G80=mean(p,'realized_mean'),mean_bias=mean(p,'mean_bias'),
                    mean_TD_RMSE=mean(p,'online_TD_RMSE'),mean_within_run_R2=mean(p,'within_run_R2'),
                    tracking_cm=mean(p,'path_RMS_cm_5hz'),completed=sum(q['termination']=='END' for q in p),planned=len(p)))
    return rows

if __name__=='__main__':
    fits,drift,enorm=fit_and_drift()
    perf,truncation=read_performance()
    rows=aggregate(fits,drift,perf)
    write_csv('价值参数在相同状态上的变化.csv',drift)
    write_csv('实际正则化拟合损失.csv',fits)
    write_csv('实际回报检验逐场.csv',perf)
    write_csv('逐轮汇总.csv',rows)
    checkpoints=json.loads((OUT/'original_checkpoint_sha256.json').read_text())
    assert len(checkpoints)==24 and all(hashlib.sha256((ARCHIVE/k).read_bytes()).hexdigest()==v for k,v in checkpoints.items())
    assert len(perf)==112 and len(fits)==48 and len(drift)==112
    audit=dict(test_roads=list(ROADS),rounds=list(range(7)),tests=len(perf),completed=sum(x['termination']=='END' for x in perf),
               added_vehicle_tests=sum(x['round'] not in (0,3,6) for x in perf),value_forecast_seconds=STEPS*DT,
               discount=DISCOUNT,omitted_tail_discount=DISCOUNT**STEPS,max_RMSE_difference_to_actual_remaining_return=truncation,
               forgetting=MEMORY,one_observation_half_life_s=DT*np.log(.5)/np.log(MEMORY),weight_at_10_min=MEMORY**(600/DT),
               maximum_reconstructed_weight_mass_error=enorm,training_checkpoints_verified=len(checkpoints),
               fixed_probe_states={v:sum(len(features(road,i)) for road in ROADS) for i,v in enumerate(CARS)},
               conclusion_basis='Repeated predictions on identical states, actual rolling return, regularized training objective and original online control metrics; no retrospectively chosen pass threshold.')
    dump_json(OUT/'verification.json',audit);dump_json(OUT/'by_round.json',rows)
    print('Scored',len(perf),'vehicle tests;',audit['completed'],'completed. Recorded',len(fits),'actual endpoint fit losses.')
