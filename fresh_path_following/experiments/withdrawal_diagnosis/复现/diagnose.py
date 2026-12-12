"""Recreate the V2 diagnostic tables, figures and local curve atlas."""
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd
from records import KEYS, EPS, read, verify

def plans(c):
    gap = c[[f'plan_gap_{i:02d}_mps' for i in range(1,14)]].values
    avg = gap.cumsum(axis=1)/np.arange(1,14)
    rev = (gap[:,0:1]*avg<0)
    assert np.array_equal(rev[:,2], c.gap1_mps*c.gap3_mean_mps<0)
    return c.cmd_diff.to_numpy(), c.speed_repeat.to_numpy(), rev

def candidates(c, require_change=False):
    diff, stale, rev = plans(c)
    sets = {'now':np.zeros(len(c),bool)}
    if require_change:
        sets['D'] = diff
    else:
        sets['all'] = np.ones(len(c),bool)
    for guard, prefix in [(diff,'D'), (np.ones(len(c),bool),'')]:
        if require_change and not prefix:
            continue
        sets[prefix+'S'] = guard & stale
        for i in range(1,13):
            sets[prefix+'R'+str(i+1)] = guard & rev[:,i]
            sets[prefix+'SR'+str(i+1)] = guard & (stale | rev[:,i])
    return sets

def summarize(o, p):
    p = np.asarray(p,bool)
    h,b = o.label.values==1,o.label.values==-1
    save = np.where(p, o.delta_cm, 0.)
    rms = np.where(p,o.hold_cm,o.now_cm)
    return dict(n=len(o),harm=int(h.sum()),benefit=int(b.sum()),small=int((~(h|b)).sum()),
                flags=int(p.sum()),hit_harm=int(sum(p&h)),lost_benefit=int(sum(p&b)),flag_small=int(sum(p&~h&~b)),
                missed_harm=int(sum(~p&h)),kept_benefit=int(sum(~p&b)),
                mean_now_cm=o.now_cm.mean(),mean_hold_cm=o.hold_cm.mean(),mean_delta_cm=o.delta_cm.mean(),
                median_delta_cm=o.delta_cm.median(),mean_policy_cm=rms.mean(),gain_cm=save.mean(),
                mean_gain_flagged_cm=save[p].mean() if p.any() else np.nan,
                mean_peak_policy_cm=np.where(p,o.hold_peak_cm,o.now_peak_cm).mean(),
                positive_gain=int(sum(save>EPS)),negative_gain=int(sum(save< -EPS)))

def folds(o,method):
    fields = ['route','seed'] if method=='both' else [method]
    for key, sub in o.groupby(fields, sort=True):
        train = np.ones(len(o),bool)
        for k in fields:
            train &= (o[k].values != sub.iloc[0][k])
        test = sub.index.values
        assert not train[test].any()
        yield '/'.join(map(str,key)),train,test

def auc(y, score):
    a = np.asarray(score)
    pos = np.asarray(y)==1
    if pos.all() or not pos.any():
        return np.nan
    gap = a[pos,None]-a[~pos]
    return ((gap>0)+.5*(gap==0)).mean()

def logistic(c, labels, train, test):
    """Class-balanced conditional comparison on material events. Score every test episode."""
    x = np.c_[c.physical_weight,c.alpha_peak,c.drop_pp,c.alpha_prev-c.alpha_now,
              c.gap1_mps.abs(),c.meas_ey_cm.abs(),c.lateral_rate_mps.abs(),c.replay_m,c.replay_r]
    train = train & (labels!=0)
    x = (x-x[train].mean(0))/np.maximum(x[train].std(0),1e-8)
    x = np.column_stack([np.ones(len(x)),np.clip(x,-4,4)])
    a,y = x[train],labels[train]
    wt = np.where(y==1,.5/sum(y==1),.5/sum(y==-1))
    regularizer = np.diag([0]+[.25]*(a.shape[1]-1))
    coef = np.zeros(a.shape[1])
    for _ in range(30):
        p = 1/(1+np.exp(-a@coef))
        grad = a.T@(wt*(p-(y>0)))+regularizer@coef
        step = np.linalg.solve((a.T*(wt*p*(1-p)))@a+regularizer,grad)
        coef -= step
        if np.linalg.norm(step)<1e-9:
            break
    return x[test]@coef

def validate(o,c):
    detail, results, calls = [], [], {}
    for case in ['choose','require_D','net_count','logistic']:
        opts = candidates(c,case=='require_D')
        mat = np.stack(list(opts.values()))
        y = o.label.values if case=='net_count' else o.delta_cm.values
        for group in ['route','seed','both']:
            select = np.zeros(len(o),bool)
            scores = np.zeros(len(o))
            visits = np.zeros(len(o),int)
            for key, train, test in folds(o,group):
                visits[test] += 1
                if case=='logistic':
                    rule = 'logistic'
                    scores[test] = logistic(c,o.label.values,train,test)
                    select[test] = scores[test]>0
                else:
                    gains = mat[:,train]@y[train]
                    win = min(np.flatnonzero(gains==gains.max()),key=lambda j:mat[j,train].sum())
                    rule = list(opts)[win]
                    select[test] = mat[win,test]
                detail.append(dict(test=case,split=group,held_out=key,train_n=int(train.sum()),
                                 rule=rule,**summarize(o.iloc[test],select[test])))
            assert (visits==1).all()
            calls[case+'_'+group] = select
            row = dict(test=case,split=group,**summarize(o,select))
            if case=='logistic':
                active = o.label!=0
                row['auc_84'] = auc(o.label[active],scores[active])
                row['auc_harm_195'] = auc(o.label,scores)
            results.append(row)
    return pd.DataFrame(detail),pd.DataFrame(results),pd.DataFrame(calls)

def describe(o,c,fixed):
    strata = []
    for cols in [[],['route'],['seed'],['turn'],['route','seed'],KEYS]:
        chunks = o.groupby(cols) if cols else [((),o)]
        for key, sub in chunks:
            s = dict(zip(cols,key))
            mask = fixed[sub.index]
            strata.append(dict(dimension='+'.join(cols) or 'all',**s,**summarize(sub,mask)))
    for h in ['route','seed','turn']:
        assert sum(z['n'] for z in strata if z['dimension']==h)==len(o)
    table = pd.DataFrame(strata)
    for col in KEYS:
        table[col] = table[col].astype('Int64')
    features = []
    for col, val in {'abs_meas_ey_cm':c.meas_ey_cm.abs(),'abs_lateral_rate_mps':c.lateral_rate_mps.abs(),
                    'peak_pct':100*c.alpha_peak,'now_pct':100*c.alpha_now,'drop_pp':c.drop_pp,
                    'physical_weight_pct':100*c.physical_weight,'abs_gap1_mps':c.gap1_mps.abs(),
                    'abs_cmd_gap_mps':c.cmd_gap_mps.abs(),'replay_m':c.replay_m,'replay_r':c.replay_r}.items():
        for dim in ['all','route','seed','turn']:
            for key,sub in [(0,o)] if dim=='all' else o.groupby(dim):
                idx = sub.index[sub.label!=0]
                line = dict(signal=col,group=dim,key=key,auc_high_harm=auc(o.label[idx],val[idx]))
                for label,lbl in [(1,'harm'),(-1,'benefit'),(0,'small')]:
                    data = val[sub.index[sub.label==label]]
                    line[lbl+'_n'] = len(data)
                    for p in [.25,.5,.75]:
                        line[lbl+f'_q{round(100*p)}'] = data.quantile(p)
                features.append(line)
    return table,pd.DataFrame(features)

def main(v, out, graphics=True):
    assert not out.is_relative_to(v), 'Choose a separate output directory'
    data = out/'数据'
    figures = out/'图'
    data.mkdir(exist_ok=True,parents=True)
    figures.mkdir(exist_ok=True,parents=True)
    checks = verify(v)
    o,c,w,turns,runs,traces = read(v)
    diff,stale,rev = plans(c)
    rules = candidates(c)
    flagged = rules['DSR3']
    strata, feat = describe(o,c,flagged)
    detail, estimates, calls = validate(o,c)
    event = pd.concat([o,c,pd.DataFrame(dict(reversal3=rev[:,2],flag=flagged))],axis=1)
    event['gain_cm'] = np.where(flagged,o.delta_cm,0)
    full = summarize(o,flagged)
    assert (full['flags'],full['hit_harm'],full['lost_benefit'])==(30,13,3)
    turns = turns.merge(strata[strata.dimension=='route+seed+turn'].drop(columns='dimension'),on=KEYS,how='left')
    for col in ['n','harm','benefit','small','flags','hit_harm','lost_benefit','flag_small',
                'missed_harm','kept_benefit','positive_gain','negative_gain']:
        turns[col] = turns[col].fillna(0).astype(int)
    assert len(turns)==72 and turns.n.sum()==195
    masks = dict(all=np.ones(len(o),bool),step_down=c.step_down,level_or_up=~c.step_down,
                 S=stale,no_S=~stale,D=diff,no_D=~diff,R3=rev[:,2],S_and_D=stale&diff,
                 S_and_no_D=stale&~diff,R3_and_D_not_S=rev[:,2]&diff&~stale,
                 flagged=flagged,unflagged=~flagged,flagged_down=flagged&c.step_down,
                 not_F072=o.id!='F072',neither_extreme=~o.id.isin(['F072','F180']))
    for label,name in [(1,'harm'),(-1,'benefit'),(0,'small')]:
        masks[name] = o.label==label
    rows = []
    for name,mask in masks.items():
        sub = o[mask]
        row = dict(group=name,**summarize(sub,flagged[mask]))
        for col in ['now_peak_cm','hold_peak_cm','now_first_cm','hold_first_cm','now_tail_cm','hold_tail_cm']:
            row['mean_'+col] = sub[col].mean()
        rows.append(row)
    tests = [dict(rule=rule,**summarize(o,p)) for rule,p in rules.items()]
    for tol in [.001,.005,.01,.02]:
        p = (c.cmd_gap_mps.abs()>tol)&(stale|rev[:,2])
        tests.append(dict(rule=f'DSR3_tol_{tol}',**summarize(o,p)))
    tables = {'events':event, 'curves':w, 'turns':turns, 'runs':runs, 'subsets':pd.DataFrame(rows),
              'groups':strata[strata.dimension!='route+seed+turn'], 'signals':feat, 'rules':pd.DataFrame(tests),
              'cv_folds':detail,'cv_summary':estimates,'cv_decisions':pd.concat([o[['id']],calls],axis=1)}
    for name,frame in tables.items():
        frame.to_csv(data/(name+'.csv'),index=False,encoding='utf-8-sig',float_format='%.12g')
    from os.path import relpath
    checks.update(v2=relpath(v, out),runs=len(runs),ticks=int(runs.ticks.sum()),events=len(o),curve_rows=len(w),
                  scored_as_reported=True,speed_repeat_agrees_with_fix=True,retained=int(turns.retained.sum()),
                  planned_exits=len(turns),both_labels_in_same_turn=int(((turns.harm>0)&(turns.benefit>0)).sum()),
                  oracle_3p2_s_cm=float(np.minimum(o.now_cm,o.hold_cm).mean()),
                  fixed_rule=full)
    (data/'audit.json').write_text(json.dumps(checks,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    if graphics:
        from plots import create
        create(figures,event,w,traces,strata,estimates)
        from atlas import create as atlas
        atlas(out,v,event,w,traces)
    print(f'{len(o)} pairs, {len(w)} samples, {len(runs)} runs, {turns.retained.sum()}/{len(turns)} exits')
    print(estimates[['test','split','flags','hit_harm','lost_benefit','mean_policy_cm','gain_cm','auc_84']].round(5).to_string(index=False))

if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('v2',type=Path,help='.../fresh_path_following/experiments/counterfactual_v2')
    parser.add_argument('out',type=Path,help='separate folder with no V2 files')
    parser.add_argument('--no-plots', action='store_true')
    args = parser.parse_args()
    assert not args.out.resolve().is_relative_to(args.v2.resolve())
    main(args.v2.expanduser().resolve(),args.out.expanduser().resolve(),not args.no_plots)
