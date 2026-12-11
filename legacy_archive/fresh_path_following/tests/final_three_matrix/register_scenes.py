"""Register existing, whole-route independent-controller scenarios by their physical inputs."""
from collections import Counter
from copy import deepcopy
import json
import math
from pathlib import Path
from launch_final import CODE, ROOT, OUT, hashfile, write

RESULTS=ROOT/'results'
SPEEDS=(.8,1.,1.25,2.)
PATHS=('turn_left','turn_right','s_bend','compound_omega')
SEED=2026082501
cases={}
sources={}
membership=[]
labels={}
conditions={'K0':{},'P2':dict(payload=2300),'P1B':dict(tire=.94)}

def read(rel):
    p=RESULTS/rel;sources[str(p.relative_to(ROOT))]=hashfile(p);return json.loads(p.read_text())

def geom(path,r=5.8,lead=20,tail=20,insert=15,line=60,spacing=3,transition=3):
    if path=='straight':return {'length':float(line)}
    if path=='compound_omega':return dict(radius=float(r),length=float(line),rowSpacing=float(spacing),transitionLength=float(transition))
    g=dict(radius=float(r),leadIn=float(lead),leadOut=float(tail))
    if path=='s_bend':g['insert']=float(insert)
    return g

def add(suite,label,path,v,g,**kwargs):
    c=dict(path=path,speed_mps=float(v),geometry=g,s0=2.,ey_m=-.3,heading_deg=5.,seed=SEED,sensor='SENS-IDEAL-SYNC',
           tire=1.1,nom_tire=1.1,wn=2.671,zeta=.503,payload=0.,load_kind='constant',side_n=0.,onset_s=1.,
           force_n=0.,slow_phase=0.,fast_phase=0.,controller_level=0)
    c.update(kwargs)
    if c['force_n']==0:c.update(slow_phase=0.,fast_phase=0.)
    if c['side_n']==0:c['onset_s']=1.
    for k in ['speed_mps','s0','ey_m','heading_deg','tire','nom_tire','wn','zeta','payload','side_n','onset_s','force_n','slow_phase','fast_phase']:
        c[k]=round(float(c[k]),12)
    c['seed']=int(c['seed'])
    key=json.dumps(c,sort_keys=True,separators=(',',':'))
    if key not in cases:
        name=suite+'_'+label
        assert name not in labels,name
        labels[name]=True;cases[key]=dict(id=name,**c)
    ident=cases[key]['id']
    membership.append(dict(suite=suite,label=label,id=ident))
    return ident

def ordinary():
    for j,path in enumerate(PATHS):
        for z,v in enumerate(SPEEDS,1):
            for lev,adj in conditions.items():add('paper',f'{lev}_p{j+1}v{z}',path,v,geom(path),**adj)
            for k in range(5):add('predictor',f'K{k}_p{j+1}v{z}',path,v,geom(path),controller_level=k)
    paths=('straight','turn_left','turn_right','compound_omega','s_bend')
    for j,path in enumerate(paths):
        for v in (.8,1.25,2.):
            for name,adj in [('empty',{}),('load1200',dict(payload=1200)),('ramp_force',dict(load_kind='ramp_force',payload=1200)),('ramp',dict(load_kind='ramp_only',payload=1200))]:
                add('unified',f'{name}_p{j+1}v{v:g}',path,v,geom(path,5.2,insert=10),ey_m=.4,heading_deg=0,**adj)
    # Add the fourth target speed to the straight-only reference.
    add('straight','v1','straight',1.,geom('straight'),ey_m=.4,heading_deg=0)
    for scene in [4,9,14]:
        path,v={4:('turn_left',.8),9:('turn_right',2.),14:('s_bend',1.25)}[scene]
        for variant,(ey,ang) in enumerate([(.4,0),(-.4,0),(.2,5),(-.2,-5)],1):
            add('rf_hold',f's{scene}v{variant}',path,v,geom(path,5.2,insert=10),ey_m=ey,heading_deg=ang)
    for n,path,v in [(2,'turn_left',1.),(6,'turn_right',1.),(16,'compound_omega',2.)]:
        old=read('rl_initial_error_sweep_20261125/protocol.json')
        for s in old['cases']+old['baselines']:
            if s.get('arm')!='RL' or s.get('scene')!=n:continue
            add('initial',s.get('id',f'E0_s{n:02}').replace('_RL',''),path,v,geom(path),ey_m=s.get('ey_m',-.3),heading_deg=s.get('psi_deg',5))
    for s in read('force_switch_20261127/protocol.json')['cases']:
        if s['arm']=='RL':
            path='turn_left' if s['scene']==2 else 'turn_right'
            add('pulse',s['id'][:-3],path,1.,geom(path),onset_s=s['onset_s'],side_n=s['force_n'])
    for rel in ['rl_closed_loop_search_20261124/protocol.json','rl_hidden_closed_loop_20261124/protocol.json']:
        p=read(rel);group='hold48' if 'sets' in p else 'hold12'
        for s in (p['sets']['blind'] if 'sets' in p else p['holdout']):
            path=s['path'];g=geom(path,s['radius'],s['lead'],s['tail'],s['insert'],s['line'])
            if path=='s_bend':g['arcAngle']=math.radians(s['angle'])
            add(group,s['id'],path,s['speed'],g,seed=s['seed'],ey_m=s['ey'],heading_deg=s['psi'],**conditions[s['condition']])

def quarters():
    globs=[('mirror90','headland_90_20261127/runs/*_RL/declaration.json'),
           ('mirror90','symmetric_rl_90/evaluation/runs/holdout*_NEW/declaration.json'),
           ('dense90','dense_preview_90/confirmation/runs/*_dense13/declaration.json')]
    for suite,pattern in globs:
        files=sorted(RESULTS.glob(pattern));assert files,pattern
        for file in files:
            s=read(file.relative_to(RESULTS));path='turn_left' if s['side']=='L' else 'turn_right';i=s['initial_errors']
            add(suite,s['id'],path,s['speed_mps'],geom(path,s['radius_m'],s['lead_in_m'],s['lead_out_m']),seed=s['random_seed'],s0=i['s'],ey_m=i['ey'],heading_deg=math.degrees(i['ePsi']),onset_s=s.get('onset_s',1),side_n=s.get('force_n',0))
    plan=read('rl13_self_drive_20261128/protocol.json')
    for key,suite in [('regression','quarter120'),('fresh','quarter36')]:
        for s in plan[key]:
            path='turn_left' if s['side']=='L' else 'turn_right'
            add(suite,s['case_id']+'_'+s['level'],path,s['speed_mps'],geom(path,s['R_m'],s['lead_in_m'],s['lead_out_m']),
                seed=s['seed'],ey_m=s['ey_m'],heading_deg=s['heading_deg'],payload=s['payload'],tire=s['tire'],wn=s['wn'],zeta=s['zeta'])

def add_omega(suite,s):
    return add(suite,s['case_id']+'_'+s['level'],'compound_omega',s['speed_mps'],
        geom('compound_omega',s['R_m'],line=s['row_m'],spacing=s['spacing_m'],transition=s['transition_m']),
        ey_m=s['ey_m'],heading_deg=s['heading_deg'],seed=s['seed'],tire=s['tire'],payload=s['payload'],wn=s['wn'],zeta=s['zeta'],
        force_n=s.get('force_n',0),slow_phase=s.get('slow_phase',0),fast_phase=s.get('fast_phase',0))

def omega():
    for pkg,file,suite in [('rl13_shared_omega_20261130','protocol.json','omegaH'),('rl13_omega_focus_20261128','effective_protocol.json','omega48'),('rl13_omega_reversals_20261129','protocol.json','omegaG')]:
        p=read(pkg+'/'+file)
        for s in p['test']:add_omega(suite,s)
        for s in p.get('canonical',[]):add_omega('omegaC1',s)
    for s in read('rl13_single_weight_20261130/protocol.json')['cells']:add_omega('omegaN',s['scene'])
    for pkg,suite in [('rl13_speed_fluctuation_20261130','waveN'),('rl13_speed_omega_20261130','scheduleN')]:
        for s in read(pkg+'/protocol.json')['test']:add_omega(suite,s)

def register():
    ordinary();quarters();omega()
    mandatory=['src/fixed_mpc_scenario_runner.m','load_final_rl_controller.m','models/final_rl_controller.json','tests/rl13_speed_fluctuation/wave_force_input.m',
               'results/rl13_speed_fluctuation_20261130/runtime/wave_mpc_runner.m','tests/rl13_mismatch_90/mismatch90_bind.m',
               'tests/mpc_confirm_c1/c1_scenes.m','tests/unified_four_algorithm_20261023/unified_scenes.m']
    release=json.loads((ROOT/'models/final_rl_controller.json').read_text())
    for x in [release['policy'],release['actor_weights'],*release['runtime']]:
        assert hashfile(ROOT/x['file'])==x['sha256'];mandatory.append(x['file'])
    for k in range(5):
        for a,n in [('fg',13),('mpg',13),('f',16),('mp5h',16)]: mandatory.append(f'results/mpc_confirm_c1_20261028/matrix/{a}_k{k}_s{n:02d}/predeclared.mat')
    for f in mandatory:sources[f]=hashfile(ROOT/f)
    scenes=list(cases.values());assert len(scenes)==len({s['id'] for s in scenes})
    # Prioritize the paper cases. Thereafter interleave by duration-independent family
    # so each archived benchmark obtains new native records as the matrix progresses.
    groups={}
    for c in scenes:groups.setdefault(c['id'].split('_')[0],[]).append(c)
    priority=groups.pop('paper');order=priority+[g[i] for i in range(max(map(len,groups.values()))) for g in groups.values() if i<len(g)]
    protocol=dict(date='2026-12-01',roles=['fixed','mhe','rl'],checkpoint='ppo15',scenes=order,membership=membership,inputs=sources,
        scope='Previously specified full-route, independent three-controller comparison families. Full data-collection, teaching, checkpoint selection and forced-action replay are separate from freely controlled whole routes.',
        paths='Retired 60 and 120 degree agricultural single-turn cases replaced by left/right 90 degree. Prior variable-angle headland holdouts standardized to 90; double Omega contains two opposite 180-degree turns. Curvature steps in historical single and S bends versus continuous transitions in double Omega.',
        phases='First 6 s acquisition; settled straight outside acquisition, turns and each six-second exit; complete geometric turn(s), and first 30 control samples from exit. On double Omega also score four individual reversal windows and middle long arcs. Report completed windows and paired denominators, including incomplete routes independently.',
        sensor='Archived ideal synchronized sensor in current independent evaluation matrices.', repeats='New raw simulations for every physical scenario and controller. Identical inputs across test aliases counted once per controller; simulations that fail remain in completion denominators.')
    target=OUT/'protocol.json'
    if target.exists():assert json.loads(target.read_text())==protocol
    else:write(target,protocol)
    write(OUT/'lock.json',dict(protocol=hashfile(target),conditions=len(order),fresh_runs=3*len(order),policy=release['policy']['sha256']))
    print(len(order),len(membership),Counter(c['id'].split('_')[0] for c in order))

if __name__=='__main__':register()
