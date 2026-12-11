"""One reward-trained symmetric neural steering law for all task speeds and waves."""
from pathlib import Path
import sys
import numpy as np

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT/'results/rl13_shared_omega_20261130'
WAVE = ROOT/'results/rl13_speed_fluctuation_20261130/runtime'
sys.path.insert(0, str(ROOT/'tests/rl13_speed_fluctuation'))
from experiment import baseline, fleet, read, save, digest, record_solver_failure
from omega_plan import case, available_spacing
START = baseline.BASE/'ppo/u16/actor.json'
SPEEDS = baseline.SPEEDS
WAVES = ('B','W1','W2')
ARMS = ('before','trained','fixed','mhe')
SW = tuple(f'switch{i}' for i in range(1,5))
SEARCH_ROUNDS, PPO_ROUNDS = 12, 20
FORCE = dict(B=0,W1=1500,W2=3000)


def immutable(path, data):
    if path.exists():
        assert read(path)==data, path
    else:
        save(path,data)


def bind():
    runtime=OUT/'runtime'
    runtime.mkdir(parents=True,exist_ok=True)
    def derive(src,name,changes):
        code=src.read_text()
        for old,new in changes:
            assert code.count(old)==1,old
            code=code.replace(old,new)
        file=runtime/name
        if file.exists():assert file.read_text()==code
        else:file.write_text(code)
        return file
    original=ROOT/'results/rl13_self_drive_20261128/runtime/selfdrive_training_runner.m'
    tagged=next(line.strip() for line in original.read_text().splitlines() if 'tagged exploration episode' in line)
    native=derive(WAVE/'wave_rl_runner.m','shared_training_runner.m',[
        ('function run = wave_rl_runner(','function run = shared_training_runner('),
        ("assert(~runContext.training_exploration,'PFCS:MismatchPlant:Exploration','Mismatch evaluation requires a frozen policy without exploration.');",tagged)])
    extra="""et=r.logs.environment.t(:);ev=r.logs.environment.values;
fx=interp1(longitudinalForce(:,1),longitudinalForce(:,2),min(max(et,0),longitudinalForce(end,1)),'linear');
fxError=max(abs(fx-ev(:,2)));
assert(fxError<1e-7 && max(abs(ev(:,1)-c.speed_mps))<1e-8);
summary.force_input_max_error_n=fxError;
summary.speed_range_mps=[min(truth(:,4)),max(truth(:,4))];
"""
    worker=derive(WAVE/'wave_native_worker.m','shared_native_worker.m',[
       ('function wave_native_worker(','function shared_native_worker('),('runner=@selfdrive_training_runner;','runner=@shared_training_runner;'),
       ("writeJson(fullfile(job.directory,'result.json'),summary);",extra+"writeJson(fullfile(job.directory,'result.json'),summary);")])
    return {str(f.relative_to(ROOT)):digest(f) for f in [native,worker,original,*WAVE.glob('*.m'),CODE/'shared_omega_worker.m',ROOT/'tests/rl13_speed_fluctuation/wave_force_input.m']}


def design(sources):
    files,radii,seeds,shapes=baseline.archive()
    historical=read(baseline.OUT/'protocol.json')
    files.add(baseline.OUT/'protocol.json')
    for g in historical['geometries']:
        radii.add(round(g['R_m'],4));shapes.add(tuple(g[k] for k in baseline.KEYS))
    rng=np.random.default_rng(30119753)
    geometries=[];poses=[(-.3,5),(.3,-5),(-.6,-10),(.6,10),(-.6,10),(.6,-10),(-.3,-5),(.3,5)]
    def geom(name,i,n,pose,kind):
        lo,hi=np.linspace(5.26,5.79,n+1)[i:i+2]
        while True:
            shape=(round(rng.uniform(lo,hi),5),round(rng.uniform(36,58),2),round(rng.uniform(2.80,3.43),3),round(rng.uniform(2.72,3.15),3))
            if round(shape[0],4) not in radii and shape not in shapes and available_spacing(shape[0],shape[3])-shape[2]>=.12:break
        radii.add(round(shape[0],4));shapes.add(shape)
        g=dict(case_id=name,**dict(zip(baseline.KEYS,shape)))
        geometries.append(g)
        return name,shape,poses[pose],kind,tuple(rng.uniform(0,2*np.pi,2))
    def scenes(g,speeds,waves):
        name,shape,pose,kind,phases=g
        result=[]
        for v in speeds:
            sd=int(rng.integers(70000000,99999999))
            assert sd not in seeds
            seeds.add(sd)
            source=f'{name}v{SPEEDS.index(v)+1}'
            for wave in waves:
                c=case(source+'_'+wave,*shape,v,*pose,'aligned',sd,kind)
                c.update(source_id=source,wave=wave,force_n=FORCE[wave],slow_phase=phases[0],fast_phase=phases[1])
                result.append(c)
        return result
    test=[];dev=[]
    for tag,n,target,kind in [('H',8,test,'blind'),('D',3,dev,'development')]:
        order=rng.permutation(8)
        for i in range(n):
            target.extend(scenes(geom(f'{tag}{i+1:02}',i,n,order[i],kind),SPEEDS,WAVES))
    def batch(tag,i):
        panel=[]
        for j,v in enumerate((2.,2.,2.,.8,1.,1.25)):
            w=WAVES[(i+j)%3]
            g=geom(f'{tag}{i+1:02}p{j+1}',int(rng.integers(0,4)),4,int(rng.integers(8)),'train')
            panel.extend(scenes(g,[v],[w]))
        return panel
    bank=[batch('G',i) for i in range(4)]
    ppo=[batch('P',i) for i in range(PPO_ROUNDS)]
    return dict(start=str(START.relative_to(ROOT)),start_sha256=digest(START),mat_sha256=digest(baseline.BASE/'candidate.mat'),
        bank=bank,ppo=ppo,development=dev,test=test,geometries=geometries,arms=list(ARMS),native_sources=sources,
        archive_sha256={str(f.relative_to(ROOT)):digest(f) for f in sorted(files)},seed=30119753,
        physics='Same nominal empty plant, synchronous sensors, physical and MPC steering priors matched. 5 Hz, thirteen preview points through 2.6 s. Command 32 deg, wheel 33 deg, both 16 deg/s. Longitudinal plant force 0 / 1500 / 3000 N times the registered 16 s + 5 s waveform. No force or force plans in policy input.',
        training='One continuously shared symmetric actor. Twelve paired return search rounds in eight output-weight directions derived from its own sensor observations. Two positive and negative direction pairs and a center on six shared episodes per round. Then twenty clipped PPO updates of all layers, each on six fresh on-policy trajectories. Three high-speed and one each lower speed per batch. No MPC actions, imitation epochs, extra inputs, speed-dependent weights or online updates.',
        reward='Sensor RMS in cm. At 2 m/s 0.48 mean four individual reversal RMS + 0.17 worst + 0.24 exits + 0.08 turns + 0.02 settled straight + 0.01 initial. Lower speeds 0.62 turns plus exits pooled + 0.25 exits + 0.08 reversals + 0.04 straight + 0.01 initial. Per-speed normalization from starting actor training rollouts; safety/incomplete terminal cost 1000 before scaling.',
        select='Evaluate base, search4/8/12, PPO5/10/15/20. PPO starts at best protected development search checkpoint or base. Also evaluate two steps (0.5,0.25) from base toward the best trained raw development checkpoint. Rank safe candidates protecting low operational tracking and exits in each speed/wave cell (0.25 cm or 5%, whichever greater), low settled straight (0.15 cm or 5%), and high exit per wave (0.75 cm or 3%). Require every high reversal and union improve across waves and prefer smallest high reversal union. If none qualify, freeze best trained candidate by number/magnitude of guard excesses plus high-reversal performance and explicitly report failure.',
        scoring='96 new paired conditions, 8 geometries x 4 speeds x 3 strengths, identical geometry, starting state, seed and disturbance for all four arms. True header RMS in cm, per path then equal-path means. Acquisition first 6s, settled straight, each of four switches, two middle arcs and turns, two 6s exits, pooled turns and exits. Preserve failure/partial denominators; report pairwise as well as four-way common conditions. Select, hash, export before any blind trajectories.')


def register():
    OUT.mkdir(parents=True,exist_ok=True)
    src=bind(); assert digest(START)==baseline.BASE_HASH
    proto=OUT/'protocol.json'
    if not proto.exists():save(proto,design(src))
    p=read(proto)
    assert p['native_sources']==src and p['start_sha256']==digest(START) and p['mat_sha256']==digest(baseline.BASE/'candidate.mat')
    immutable(OUT/'geometry_cases.json',p['geometries'])
    immutable(OUT/'design_lock.json',dict(protocol_sha256=digest(proto),start_sha256=digest(START)))
    return p


def job(phase,c,actor,folder,arm='trained',sigma=0,seed=0,native=False):
    j=fleet.task(phase,c,actor,folder,sigma,seed,native,study=OUT)
    j.update(arm=arm,measure_switches=arm in ('before','trained'))
    return j


def dispatch(jobs):
    from shared_failures import resolved
    for j in jobs:
        folder=Path(j['directory'])
        if not (folder/'result.json').exists() and (folder/'request.json').exists() and read(folder/'request.json')==j:
            for ack in sorted(folder.glob('ack*.json')):
                reply=read(ack)
                if not reply['ok'] and resolved(j,reply):break
    fleet.dispatch(jobs,study=OUT,timeout_s=7200,handle_failure=resolved)


def warm(p):
    import time
    while not (OUT/'workers/current.json').exists():time.sleep(.5)
    assert read(OUT/'native_geometry.json')['count']==len(p['geometries'])
    jobs=[job('train',p['bank'][0][2],START,OUT/'pilot',sigma=.15,seed=30119901)]
    for panel in p['bank']:
        jobs.extend(job('reference',c,START,OUT/'bank'/c['case_id']) for c in panel)
    jobs.extend(job('dev',c,START,OUT/'dev/before'/c['case_id']) for c in p['development'])
    dispatch(jobs)
    from learn import episode
    episode(OUT/'pilot')
    immutable(OUT/'warm_done.json',dict(jobs=len(jobs),protocol_sha256=digest(OUT/'protocol.json')))
    print('Training references and initial development complete',len(jobs),flush=True)


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='serve':fleet.serve(6,study=OUT,code=CODE,entry='shared_omega_worker',prepare=register)
    elif mode=='stop':fleet.halt(OUT)
    else:
        p=register()
        if mode=='warm':warm(p)
        else:print('Registered',len(p['geometries']),len(p['test']),digest(OUT/'protocol.json'),flush=True)
