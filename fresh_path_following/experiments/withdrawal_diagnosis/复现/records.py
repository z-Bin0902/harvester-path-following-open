"""Read-only V2 extraction. No MATLAB execution, retraining or plant calls."""
import hashlib
import json
import numpy as np
import pandas as pd
from scipy.io import loadmat

DT = .2
EPS = 1e-9
KEYS = ['route', 'seed', 'turn']

def rms(a):
    return float(np.sqrt(np.mean(np.square(a))))

def subset(v, name):
    frame = pd.read_csv(v / 'summary' / (name + '.csv'), encoding='utf-8-sig')
    return frame.query('family == "E4" and mode == "forecast"').copy()

def verify(v):
    def sha(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()
    manifest = json.loads((v/'registered_sha256.json').read_text())
    for key, expected in manifest.items():
        path = v.parents[1] / key[3:] if key.startswith('v1/') else v / key
        assert sha(path) == expected, str(path)
    index = pd.read_csv(v / 'summary/evidence_index.csv', encoding='utf-8-sig')
    for row in index.itertuples():
        assert sha(v / row.trace) == row.sha256, row.trace
        assert sha(v / row.outcome) == row.outcome_sha256, row.outcome
    assert len(manifest) == 17 and len(index) == 74
    return dict(registered=len(manifest), checked_files=2*len(index),
                summary_sha256={f.name:sha(f) for f in sorted((v/'summary').glob('*.csv'))})

def before_command(nav, prev_alpha, plans):
    """Inputs explicitly restricted to past alpha and the sensor / plan interface by t0."""
    o = nav.iloc[-1]
    peak = float(np.max(prev_alpha))
    a_prev = prev_alpha[-1]
    a_now = a_prev + np.clip(plans.alphaTarget - a_prev, -.15, .15)
    a_hold = min(a_prev+.15, peak)
    stale = bool(o.vMeas == nav.vMeas.iloc[-2] and o.latMeas == nav.latMeas.iloc[-2])
    speed_y = o.vMeas*np.sin(o.measHeading) + o.latMeas*np.cos(o.measHeading)
    gap = np.array([plans[f'mpcPlan_{j:02d}'] - plans[f'rlPlan_{j:02d}'] for j in range(1,14)])
    assert abs(gap[0] - (o.uBase-o.uRL)) < 1e-10
    u_now = (1-a_now)*o.uBase + a_now*o.uRL
    u_hold = (1-a_hold)*o.uBase + a_hold*o.uRL
    out = dict(meas_ey_cm=100*o.measEy, meas_heading_rad=o.measHeading,
               v_mps=o.vMeas, lat_mps=o.latMeas, lateral_rate_mps=speed_y, yaw_radps=o.yawMeas,
               speed_repeat=stale, alpha_peak=peak, alpha_prev=a_prev, alpha_target=plans.alphaTarget,
               alpha_now=a_now, alpha_hold=a_hold, drop_pp=100*(peak-a_now),
               step_down=a_prev-a_now > EPS, physical_weight=plans.physicalWeight,
               replay_m=plans.replayMSE_M, replay_r=plans.replayMSE_R,
               u_prev_mps=o.uPrev, u_mpc_mps=o.uBase, u_rl_mps=o.uRL,
               now_cmd_mps=u_now, hold_cmd_mps=u_hold, cmd_gap_mps=u_now-u_hold,
               cmd_diff=bool(abs(u_now-u_hold)>EPS), gap1_mps=gap[0], gap3_mean_mps=gap[:3].mean())
    out.update({f'plan_gap_{j+1:02d}_mps':x for j,x in enumerate(gap)})
    return out

def read(v):
    files = subset(v, 'evidence_index').sort_values(['scene','seed'])
    scores = subset(v, 'withdrawal_forks')
    assert len(files)==12 and len(scores)==195 and scores.complete.eq(1).all()
    traces, decisions, forks, outcomes, turns, evidence = {}, [], [], [], [], []
    for x in files.itertuples():
        d = loadmat(v/x.trace, simplify_cells=True)
        z = pd.DataFrame(d['trace'], columns=d['names'])
        a = pd.DataFrame(d['audit'], columns=d['auditNames'])
        gates, f = d['gates'], d['retreatForks']
        road, seed = int(x.scene[1:7]), int(x.seed)
        traces[road,seed] = (z, gates, d['reference'])
        assert not a.probeDelivered.any() and d['result']['complete'] and x.stop=='END'
        assert len(z)==x.ticks and np.allclose(np.diff(z.t),DT)
        # The simulator flag is used ONLY to audit the measurement proxy.
        assert np.array_equal((z.vMeas.diff()==0)&(z.latMeas.diff()==0),z['fix']==0)
        starts = np.unique(f[:,0])
        assert (np.diff(starts)>3.2+1e-8).all()
        arc_mask = np.zeros(len(z), bool)
        for turn,(left,s0,s1,right) in enumerate(gates,1):
            arc = (z.station>=s0)&(z.station<s1)
            arc_mask |= arc.to_numpy()
            real = z[(z.station>=left)&(z.station<right)]
            je = np.flatnonzero(z.station.values>=right-1e-10)[0]
            window = z.iloc[je:je+31]
            assert len(window)==31
            returned = np.all(np.abs(window.ey.values[-6:])<=.05+1e-13)
            turns.append(dict(route=road,seed=seed,turn=turn,start_s=real.t.min(),exit_s=z.t[je],
                          arc_RMS_cm=100*rms(z.ey[arc]),arc_peak_cm=100*z.ey[arc].abs().max(),
                          turn_RMS_cm=100*rms(real.ey),turn_peak_cm=100*real.ey.abs().max(),
                          exit_RMS_cm=100*rms(window.ey),retained=int(returned)))
        evidence.append(dict(route=road,seed=seed,ticks=len(z),complete=int(d['result']['complete']),
                       RMS_cm=100*rms(z.ey),whole_peak_cm=100*z.ey.abs().max(),arc_RMS_cm=100*rms(z.ey[arc_mask]),
                       n_events=len(starts),retained=sum(q['retained'] for q in turns[-6:]),raw_mat=x.trace,
                       sha256=x.sha256,outcome=x.outcome,outcome_sha256=x.outcome_sha256))
        # Check original, offline event membership independently of the fork outcomes.
        selected = []
        for _,s0,s1,_ in gates:
            valid = np.flatnonzero((z.station.values>=s0)&(z.station.values<s1))
            assert np.all(np.diff(valid)==1)
            for i in valid[5:]:
                if selected and i-selected[-1] <= 16:
                    continue
                peak = z.alpha.values[i-5:i].max()
                if peak>=.5 and peak-z.alpha.values[i]>=.25-EPS:
                    selected.append(i)
        np.testing.assert_allclose(z.t.values[selected], starts, atol=1e-8, rtol=0)
        allowed = ['vMeas','latMeas','measHeading','measEy','yawMeas','uBase','uRL','uPrev']
        allowed_plans = ['physicalWeight','replayMSE_M','replayMSE_R','alphaTarget'] + [
            f'{branch}Plan_{j:02d}' for branch in ('mpc','rl') for j in range(1,14)]
        for i,t0 in zip(selected,starts):
            ft = before_command(z[allowed].iloc[i-1:i+1], z.alpha.values[i-5:i], a[allowed_plans].iloc[i])
            decisions.append(ft)
            # Everything below is validation, reporting or paired scoring only.
            sub = f[f[:,0]==t0]
            turn = int(sub[0,2])
            assert len(sub)==17 and np.allclose(sub[:,1], t0+np.arange(17)*DT)
            assert np.array_equal(sub[:,[4,6]], z[['ey','alpha']].values[i:i+17])
            assert abs(sub[0,4]-sub[0,5])<1e-11
            assert abs(ft['alpha_peak']-sub[0,3])<1e-10
            assert z.station.iloc[i-5:i+1].between(gates[turn-1,1],gates[turn-1,2],inclusive='left').all()
            assert a.scored[i]==1 and z.rlValid[i]==1 and z.mheValid[i]==1
            hold = np.minimum(ft['alpha_prev']+.15*np.arange(1,6),ft['alpha_peak'])
            np.testing.assert_allclose(hold,sub[:5,7],atol=1e-10)
            np.testing.assert_allclose([ft['alpha_now'],ft['alpha_hold'],ft['now_cmd_mps']],
                                       [sub[0,6],sub[0,7],z.command[i]],atol=1e-10,rtol=0)
            e0,e1 = sub[:,4]*100,sub[:,5]*100
            now,delay = rms(e0),rms(e1)
            delta = now-delay
            ss = scores.loc[(scores.scene==x.scene)&(scores.seed==seed)&(np.isclose(scores.start_s,t0,atol=1e-7,rtol=0))]
            assert len(ss)==1 and int(ss.iloc[0].turn)==turn
            actual = ss.iloc[0][['as_driven_cm','hold_1s_cm','harm_cm']].to_numpy(float)
            np.testing.assert_allclose(actual,[now,delay,delta],atol=1e-10,rtol=0)
            uid = f'F{len(decisions):03d}'
            outcomes.append(dict(id=uid,route=road,seed=seed,turn=turn,t0_s=t0,trace_row=i+1,
                       fork_row=1+np.where(f[:,0]==t0)[0][0],now_cm=now,hold_cm=delay,delta_cm=delta,
                       label=int(delta>1)-int(delta< -1),now_peak_cm=abs(e0).max(),hold_peak_cm=abs(e1).max(),
                       now_first_cm=rms(e0[:6]),hold_first_cm=rms(e1[:6]),
                       now_tail_cm=rms(e0[6:]),hold_tail_cm=rms(e1[6:]),truth_at_t0_cm=e0[0],
                       nav_fix_audit=int(z['fix'][i]),mat_relative=x.trace))
            for l,y in enumerate(sub):
                forks.append(dict(id=uid,dt_s=l*DT,t_s=y[1],ey_now_cm=100*y[4],ey_hold_cm=100*y[5],
                         alpha_now=y[6],alpha_hold=y[7],x_now_m=z.x[i+l],y_now_m=z.y[i+l],
                         ref_x_now_m=z.refX[i+l],ref_y_now_m=z.refY[i+l]))
    o, c, w, b, runs = map(pd.DataFrame,[outcomes,decisions,forks,turns,evidence])
    assert len(o)==195 and o.label.value_counts().to_dict()=={1:33,0:111,-1:51}
    raw = subset(v, 'turns')
    raw['route'] = raw.scene.str[1:7].astype(int)
    cols = ['arc_RMS_cm','arc_peak_cm','turn_RMS_cm','turn_peak_cm','exit_RMS_cm','retained']
    np.testing.assert_allclose(b.sort_values(KEYS)[cols],raw.sort_values(KEYS)[cols],atol=1e-8)
    assert b.retained.sum()==54 and len(b)==72
    return o,c,w,b,runs,traces
