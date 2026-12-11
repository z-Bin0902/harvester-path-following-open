"""Independently reconstruct header tracking and matched, fully observed phase scores."""
import argparse
import csv
from collections import defaultdict
import hashlib
import itertools
import json
from pathlib import Path
import re
import sys
import time

import h5py
import numpy as np
from launch_final import ROOT, OUT, hashfile, write

ARMS=('fixed','mhe','rl')
NAMES={'fixed':'Fixed-MPC','mhe':'MHE-MPC','rl':'RL（ppo15）'}
PHASES=('initial','straight','turn','exit','turn_exit','switch','switch1','switch2','switch3','switch4','middle','turn1','turn2','exit1','exit2','whole')
MAIN=('initial','straight','turn','exit')
KEYS=('cm','peak_cm','heading_deg','within5_pct','n')
SOURCES=(OUT,OUT/'mirrored_pulse',OUT/'wave_exact')
POLICY=json.loads((ROOT/'models/final_rl_controller.json').read_text())['policy']['sha256']
SCORE_VERSION=2
PAPER=ROOT.parent/'论文'
DEST=PAPER/'定版三控制器_20261201'

def load(p):return json.loads(p.read_text())

def inventory():
    scenarios={};members=defaultdict(dict);loc={}
    for root in SOURCES:
        p=load(root/'protocol.json');lock=load(root/'lock.json')['protocol'];assert lock==hashfile(root/'protocol.json')
        for c in p['scenes']:
            key=c['id']
            if key in scenarios:
                assert key in p.get('supersedes',()) and p['parent_protocol']==loc[key][1]
                assert all(c[k]==v for k,v in scenarios[key].items() if k not in ('slow_phase','fast_phase'))
            scenarios[key]=c;loc[key]=(root,lock)
        for x in p['membership']:
            pair=members[x['suite']];assert x['label'] not in pair or pair[x['label']]==x['id'];pair[x['label']]=x['id']
    return scenarios,members,loc

def table(file,rows,fields=None):
    rows=list(rows)
    fields=fields or list(dict.fromkeys(k for r in rows for k in r))
    tmp=file.with_suffix('.csv.partial')
    with tmp.open('w',encoding='utf-8-sig',newline='') as g:
        w=csv.DictWriter(g,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rows)
    tmp.replace(file)

def series(folder):return np.genfromtxt(folder/'series.csv',delimiter=',',names=True,ndmin=1)

def band(error):
    inside=np.abs(error)<=5.+1e-9
    last=np.flatnonzero(~inside);start=last[-1]+1 if len(last) else 0
    kept=.2*int(start) if len(error)-start>=6 else None
    first=next((.2*i for i in range(len(inside)-5) if np.all(inside[i:i+6])),None)
    return first,kept,first is not None and bool(np.any(~inside[round(first/.2)+6:]))

def phase_masks(t,s,sg,complete):
    n=len(t);empty=np.zeros(n,dtype=bool)
    masks={p:empty.copy() for p in PHASES};ended={p:False for p in PHASES}
    masks['initial']=t<6-1e-9;ended['initial']=int(masks['initial'].sum())==30
    masks['whole'][:]=True;ended['whole']=complete
    if len(sg)==17: bounds=[(sg[1,0],sg[8,0]),(sg[9,0],sg[16,0])]
    else:bounds=[(i[0],i[0]+i[1]) for i in sg if np.max(np.abs(i[2:]))>1e-10]
    assert len(bounds)<=2
    for j,(start,end) in enumerate(bounds,1):
        turn=(s>=start-1e-10)&(s<end-1e-10);arrival=np.flatnonzero(s>=end-1e-10)
        mask=empty.copy()
        if len(arrival):
            mask[arrival[0]:arrival[0]+30]=True
            if j<len(bounds): mask &= s<bounds[j][0]-1e-10
        phase='turn'+str(j);exit_phase='exit'+str(j)
        masks[phase]=turn;ended[phase]=bool(len(arrival) and turn.any())
        masks[exit_phase]=mask;ended[exit_phase]=bool(mask.sum()==30)
    for key in ['turn','exit']:
        parts=[key+str(j+1) for j in range(len(bounds))]
        if parts:masks[key]=np.logical_or.reduce([masks[p] for p in parts]);ended[key]=all(ended[p] for p in parts)
    masks['turn_exit']=masks['turn']|masks['exit'];ended['turn_exit']=ended['turn'] and ended['exit']
    masks['straight']=~(masks['initial']|masks['turn_exit']);ended['straight']=complete and masks['straight'].any()
    assert not np.any(masks['turn'] & masks['exit'])
    if len(sg)==17:
        eligible=[]
        for j,i in enumerate((3,5,11,13),1):
            a,l,_,_=sg[i];field='switch'+str(j)
            masks[field]=(s>=a)&(s<a+l);ended[field]=bool(np.any(s>=a+l) and np.any(masks[field]));eligible.append(field)
        masks['switch']=np.logical_or.reduce([masks[k] for k in eligible]);ended['switch']=all(ended[k] for k in eligible)
        mid=[];mid_end=[]
        for i in (4,12):
            a,l,_,_=sg[i];mid.append((s>=a)&(s<a+l));mid_end.append(bool(np.any(s>=a+l)))
        masks['middle']=mid[0]|mid[1];ended['middle']=all(mid_end) and masks['middle'].any()
    return masks,ended

def decoded(obj):
    if isinstance(obj,h5py.Group):
        return ' '.join(decoded(v) for k,v in obj.items() if k in ('message','message_en','detail','report','identifier'))
    if obj.attrs.get('MATLAB_class',b'')==b'char':
        return ''.join(chr(int(n)) for n in np.ravel(obj[()]) if n)
    return ''

def native_error(folder, row):
    target=folder/'run.mat'; msg=''
    with h5py.File(target) as h:
        r=h['r']; msg=' '.join(decoded(r[k]) for k in ('error','termination') if k in r).strip()
    if not msg or row['termination']=='SIMULATION_EXCEPTION':
        # Recover MATLAB's object-encoded Simulink error before classifying.
        import re,zlib
        blob=target.read_bytes()
        chunks=[blob]
        if len(blob)<10_000_000:
            for m in re.finditer(rb'\x78[\x01\x5e\x9c\xda]',blob):
                try: chunks.append(zlib.decompress(blob[m.start():]))
                except zlib.error:continue
        for b in chunks:
            for parity in (0,1):
                ss=b[parity:].decode('utf-16le',errors='replace')
                f=re.search(r'Nonlinear iteration is not converging[^\x00\r\n]{0,180}?at time\s+([0-9.eE+\-]+)[^\x00\r\n]{0,160}',ss)
                if f:
                    return 'ODE_SOLVER_NONCONVERGENCE',f[0].split('Try reducing')[0].strip(),float(f[1].rstrip('.'))
    return row['termination'],msg or row.get('error_detail',''),None

def rmean(x):return float(np.sqrt(np.mean(np.square(x))))

def evaluate(c,a,folder,lock):
    key=c['id']; d=load(folder/'result.json'); assert d['id']==key and d['arm']==a and d['study_hash']==lock and d['policy_sha256']==POLICY
    assert load(folder/'request.json')['scene']==c
    q=dict(id=key,arm=a,path=c['path'],speed_mps=c['speed_mps'],known=d['known'],complete=d['complete'],safe=d['safe'],
           termination=d['termination'],elapsed_s=d['wall_s'],stop_s=d.get('logical_time_s'),action_n=d.get('action_n',0),action_max=d.get('max_action_error'))
    for key1 in ('faults','fallback','activity','heading_rms_deg','peak_cm','command_peak_deg','wheel_peak_deg'):q[key1]=d.get(key1)
    q['violations']=sum(d['violations']) if 'violations' in d else None
    q['disabled_reference_ticks']=None
    scores={};exits=[]
    with h5py.File(folder/'run.mat','r') as h:
        r=h['r']
        if not d['known']:
            cause,msg,reported=native_error(folder,d)
            q.update(error_detail=msg,error_cause=cause,runner_logical_end_s=q['stop_s'],stop_s=reported,
                     reported_solver_time_s=reported)
            return dict(run=q,phases=scores,exits=exits)
        sg=np.loadtxt(folder/'segments.csv',delimiter=',',ndmin=2)
        assert np.all(sg[:,1]>0) and np.allclose(sg[1:,0],sg[:-1,0]+sg[:-1,1],atol=1e-8,rtol=0)
        q['segments_sha256']=hashlib.sha256(np.round(sg,11).tobytes()).hexdigest()
        tr=series(folder);t=tr['t_s'];s=tr['s_truth_m'];tt=r['logs/truth/t'][()].ravel()
        truth=r['logs/truth/values'][()];ids=[0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]
        q['initial_state']=[float(x) for x in truth[ids,0]]
        assert np.all(np.isfinite(tr['ey_truth_m'])) and np.allclose(t,np.arange(len(t))*.2,rtol=0,atol=1e-8)
        assert abs(float(tr['ey_truth_m'][0])-c['ey_m'])<1e-8 and abs(np.rad2deg(tr['epsi_truth_rad'][0])-c['heading_deg'])<1e-8
        psi=np.interp(t,tt,np.unwrap(truth[2]));lever=r['refCfg/controlPointX'][()].item()-np.interp(t,tt,truth[39])
        hx=np.interp(t,tt,truth[0])+lever*np.cos(psi);hy=np.interp(t,tt,truth[1])+lever*np.sin(psi)
        err=-(hx-tr['ref_x_m'])*np.sin(tr['ref_psi_rad'])+(hy-tr['ref_y_m'])*np.cos(tr['ref_psi_rad'])
        q['rebuild_m']=float(np.max(np.abs(err-tr['ey_truth_m'])));assert q['rebuild_m']<1e-7,(folder,q['rebuild_m'])
        q['progress_m']=float(s[-1]);q['coverage_pct']=float(np.clip((s[-1]-c['s0'])/(sg[-1,:2].sum()-c['s0'])*100,0,100))
        assert d['complete']==(d['termination']=='PATH_END_REACHED')
        angle=np.rad2deg(tr['epsi_truth_rad']);ey=100*tr['ey_truth_m'];masks,ended=phase_masks(t,s,sg,d['complete'])
        cmd=np.rad2deg(tr['delta_cmd_rad']);velocity=np.interp(t,tt,truth[3]);wheel=np.rad2deg(np.interp(t,tt,truth[6]))
        q['vx_p05'],q['vx_p95']=[float(np.percentile(velocity,z)) for z in (5,95)]
        q['cmd_wheel_rms_deg']=rmean(cmd-wheel);q['max_cmd_wheel_deg']=float(np.max(np.abs(cmd-wheel)))
        gate=r['logs/controller/values'][:,:len(t)];en=gate[10]>.5
        assert len(t)==gate.shape[1] and np.allclose(cmd,np.rad2deg(gate[12]),rtol=0,atol=1e-5)
        q['disabled_reference_ticks']=int(np.sum(en & (gate[4]<.5)))
        lat=1000*gate[7,en];lat=lat[np.isfinite(lat)]
        if len(lat):
            q['controller_p95_ms']=float(np.quantile(lat,.95));q['controller_max_ms']=float(np.max(lat))
        if a=='mhe':
            for k in ('attempt_count','deadline_exceeded_count','solve_time_p95_ms','solve_time_max_ms'):q['mhe_'+k]=d['mhe'][k]
        for ph in PHASES:
            m=masks[ph]
            if not ended[ph] or not m.any():continue
            scores[ph]=dict(n=int(m.sum()),cm=rmean(ey[m]),peak_cm=float(np.max(abs(ey[m]))),heading_deg=rmean(angle[m]),within5_pct=float(100*np.mean(abs(ey[m])<=5)))
            if ph in ('exit1','exit2'):
                first,kept,left=band(ey[m]);exits.append(dict(exit=int(ph[-1]),first_s=first,retained_s=kept,re_exited=left,end_cm=float(ey[m][-1])))
        if c['side_n']!=0:
            on=c['onset_s'];off=on+2;window=(t>=on-1e-9)&(t<=off+8+1e-9);rec=(t>=off-1e-9)&(t<=off+8+1e-9)
            if rec.sum()==41:
                first,kept,left=band(ey[rec]);q.update(pulse_peak_cm=float(np.max(abs(ey[window]))),pulse_recovery_s=first,pulse_retained_s=kept,pulse_reexited=left)
    return dict(run=q,phases=scores,exits=exits)

def observations(check=None):
    cases,member,loc=inventory(); known={}
    pend=[]
    for key,c in cases.items():
        for a in ARMS:
            root,lock=loc[key];folder=root/'runs'/key/a;cache=OUT/'scores'/key/(a+'.json')
            if cache.exists():
                existing=load(cache)
                if existing['lock']!=lock:
                    assert root==OUT/'wave_exact' and existing['lock']==load(OUT/'lock.json')['protocol']
                    archived=root/'rounded_score_archive'/key/(a+'.json')
                    archived.parent.mkdir(parents=True,exist_ok=True)
                    if not archived.exists():cache.rename(archived)
                    else:assert load(archived)==existing
                elif existing.get('version')==SCORE_VERSION and (existing['data']['run']['known'] or 'error_cause' in existing['data']['run']):
                    known[key,a]=existing['data'];continue
            if (folder/'result.json').exists():
                new=evaluate(c,a,folder,lock)
                write(cache,dict(lock=lock,version=SCORE_VERSION,data=new));known[key,a]=new
            else:pend.append((key,a))
    return cases,member,loc,known,pend

def groups_for(cases,members):
    groups={}
    for su,m in members.items():
        ids=list(dict.fromkeys(m.values()));groups[su]=ids
        for path in sorted({cases[i]['path'] for i in ids}):
            groups[f'{su}/path/{path}']=[i for i in ids if cases[i]['path']==path]
        for v in sorted({cases[i]['speed_mps'] for i in ids}):
            groups[f'{su}/speed/{v:g}']=[i for i in ids if cases[i]['speed_mps']==v]
    for cond in ('K0','P2','P1B'):
        ids=[i for label,i in members['paper'].items() if label.startswith(cond+'_')];groups['paper/'+cond]=ids
        for v in (.8,1.,1.25,2.):groups[f'paper/{cond}/v{v:g}']=[i for i in ids if cases[i]['speed_mps']==v]
    for k in range(5):
        groups['predictor/K'+str(k)]=[i for label,i in members['predictor'].items() if label.startswith('K'+str(k)+'_')]
    for suite in ('omegaH','omegaN','omegaG','omega48','quarter120','quarter36','unified'):
        ids=groups[suite]
        for v in sorted({cases[i]['speed_mps'] for i in ids}):
            for fx in sorted({cases[i]['force_n'] for i in ids}):
                groups[f'{suite}/v{v:g}/fx{fx:g}']=[i for i in ids if cases[i]['speed_mps']==v and cases[i]['force_n']==fx]
        if suite in ('omega48','quarter120','quarter36','unified'):
            for label,i in members[suite].items():
                if suite=='unified':lev=label.split('_p')[0]
                else:lev=label.split('_')[-1]
                groups.setdefault(suite+'/'+lev,[]).append(i)
    groups['all']=list(cases)
    return groups

def summarize(known,groups):
    mean=lambda v:float(np.mean(v)) if len(v) else None
    means=[];pairs=[];reliability=[];recovery=[]
    for g,ids in groups.items():
        for a in ARMS:
            runs=[known[i,a]['run'] for i in ids];good=[r for r in runs if r['known']]
            reliability.append(dict(group=g,arm=a,planned=len(ids),known=len(good),complete=sum(r['complete'] for r in runs),safe=sum(r['safe'] for r in runs),fault_runs=sum(r['faults']>0 for r in good),fallback_runs=sum(r['fallback']>0 for r in good),constraint_runs=sum(r['violations']>0 for r in good)))
        for ph in PHASES:
            able=[i for i in ids if all(ph in known[i,a]['phases'] for a in ARMS)]
            row=dict(group=g,phase=ph,total=len(ids),n=len(able))
            for a in ARMS:row[a]=mean([known[i,a]['phases'][ph]['cm'] for i in able])
            means.append(row)
            for a,b in (('rl','fixed'),('rl','mhe'),('mhe','fixed')):
                paired=[i for i in ids if all(ph in known[i,h]['phases'] for h in (a,b))]
                ds=[known[i,a]['phases'][ph]['cm']-known[i,b]['phases'][ph]['cm'] for i in paired]
                pairs.append(dict(group=g,phase=ph,arm=a,other=b,total=len(ids),n=len(paired),
                    arm_cm=mean([known[i,a]['phases'][ph]['cm'] for i in paired]),other_cm=mean([known[i,b]['phases'][ph]['cm'] for i in paired]),
                    change_cm=mean(ds),wins=sum(x < -1e-6 for x in ds),ties=sum(abs(x)<=1e-6 for x in ds)))
        for a in ARMS:
            eligible=[(i,k) for i in ids for k in (1,2) if all('exit'+str(k) in known[i,h]['phases'] for h in ARMS)]
            res=[next(e for e in known[i,a]['exits'] if e['exit']==k) for i,k in eligible]
            yes=[e['retained_s'] for e in res if e['retained_s'] is not None]
            recovery.append(dict(group=g,arm=a,complete_exits=len(res),retained=len(yes),median_confirmed_s=float(np.median(yes)) if yes else None))
    return means,pairs,reliability,recovery

def aggregate(data):
    cases,member,loc,known,pend=data
    assert not pend
    groups=groups_for(cases,member)
    for key in cases:
        rows=[known[key,a]['run'] for a in ARMS if known[key,a]['run']['known']]
        if len(rows)>1:
            assert len({r['segments_sha256'] for r in rows})==1
            assert np.max(np.abs(np.array([r['initial_state'] for r in rows])-np.array(rows[0]['initial_state'])))<1e-8,(key,'unequal initial states')
    means,pairs,status,recovered=summarize(known,groups)
    table(OUT/'scenario_index.csv',[dict(id=i,**{k:v for k,v in c.items() if k not in ('id','geometry')},geometry=json.dumps(c['geometry']),memberships=' | '.join(su+':'+tag for su,m in member.items() for tag,j in m.items() if j==i)) for i,c in cases.items()])
    runrows=[];phase=[];exits=[]
    for (i,a),item in known.items():
        r=item['run'];runrows.append({k:v for k,v in r.items() if k!='initial_state'})
        for ph in PHASES:
            p=item['phases'].get(ph,{})
            phase.append(dict(id=i,arm=a,phase=ph,complete_window=bool(p),**p))
        exits.extend(dict(id=i,arm=a,**e) for e in item['exits'])
    for name,data in [('runs',runrows),('phase_scores',phase),('paired_three',means),('paired_two',pairs),('completion',status),('exit_recovery',exits),('paired_exit_recovery',recovered)]:
        table(OUT/(name+'.csv'),data)
    eligible=[r for r in runrows if r['known']]; actions=[r for r in eligible if r['arm']=='rl']
    write(OUT/'audit.json',dict(unique_cases=len(cases),runs=len(known),usable_logs=len(eligible),initial_state_and_segments_paired=True,
        reconstructed_header_max_m=max(r['rebuild_m'] for r in eligible),verified_policy_actions=sum(r['action_n'] for r in actions),
        max_policy_action_deviation=max((r['action_max'] or 0) for r in actions),protocol_hashes=[hashfile(p/'protocol.json') for p in SOURCES]))

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--watch',action='store_true');args=parser.parse_args()
    while True:
        ds=observations();print('Independently audited',len(ds[3]),'of',3*len(ds[0]),flush=True)
        if not ds[4]:
            aggregate(ds);return
        if not args.watch:return
        time.sleep(50)

if __name__=='__main__':main()
