"""Standalone cross-chassis experiment. Only the normalization of the action changes."""
import os,json
from pathlib import Path
from design import root as H,seeds
P=Path(os.environ.get('P',H.parents[1]))
T=P/'tests/adaptive_shared';J=H/'+joint11'
def sub(t,a,b,c):
    i=t.index(a);return t[:i]+c+t[t.index(b,i):]
specs={}
for j in json.loads((T/'protocol.json').read_text())['jobs']:
    if j['family']=='E1':specs[j['scene']]=j['case']
assert len(specs)==8
jobs=[dict(scene=k,case=c,seed=seed,mode=arm,route=c['seed'],cohort='wheel',pattern='wheel') for k,c in specs.items()
    for seed in seeds for arm in ['fixed','mhe','rl','rlhold','rlmodel']]
(H/'wheel.json').write_text(json.dumps(jobs,indent=1)+'\n')
(J/'Wheel.m').write_text((J/'Learner.m').read_text().replace('Learner','Wheel').replace('"dualtrack"','"wheeled"'))
t=(T/'shared_trial.m').read_text().replace('shared_trial(job,root,folder)','wheel11(job,folder)')
t=sub(t,'isTrack=','n=ceil','''arm=string(job.mode);Ts=.2;maxT=road.length/2+30;
''')
t=sub(t,'if isTrack','    params=','''rs=RandStream('mt19937ar','Seed',c.seed+job.seed);noise=randn(rs,8,n);
''')
t=sub(t,'end\nstate.raw','    state.nom=','''state.raw=[xy;h;2;0;0;2;2];scale=-deg2rad(32)/1.05;
fixed=arm=="fixed";mhe=arm=="mhe";
limits=struct('command_max_rad',deg2rad(32),'command_increment_max_rad',deg2rad(3.2));
if mhe
    state.base=adaptive_shared.LowPriorBaseline("wheeled");
elseif fixed
''')
t=sub(t,'    if arm=="schedule"','names={','''    state.rl=joint11.Wheel(job.seed,path,"adaptive");
    state.rl.learnValue=arm~="rlmodel";
end
''')
t=sub(t,'forks=zeros','trace=trace(1:tick','''paramsLog=nan(n,44);rawNav=nan(n,8);
for tick=1:n
    rawNav(tick,:)=state.raw';
    [state,trace(tick,:)]=advance(state,tick);
    if ~fixed && ~mhe
        learner=state.rl;
        paramsLog(tick,[1:34 37:44])=[learner.model(:)' learner.weights(:)' learner.speedFit(:)'];
    end
    if ~state.active,break;end
end
paramsLog=paramsLog(1:tick,:);rawNav=rawNav(1:tick,:);noise=noise(:,1:tick)';
''')
t=t.replace("job.arm","job.mode").replace("'family',job.family","'cohort','wheel','route',c.seed,'mode',arm,'family','E1'").replace("'forks','result'","'paramsLog','job','rawNav','noise','result'").replace('advance(st,j,override)','advance(st,j)')
t=sub(t,'        if isTrack','        z(1:11)','''        % Equivalent channels represent a single measured axle angle. Their
        % common component is the same longitudinal measurement, not slip.
        [nav,fix]=track_nav(raw,noise(:,j),time,false,0,[]);
        proxy=.5*(raw(8)-raw(7))+.004*noise(7,j);
        nav(7:8)=nav(4)+[-proxy;proxy];
''')
t=sub(t,'        if legacy','        elseif fixed','''        if mhe
            timer=tic;
            [st.fixedIndex,sm,e0,h0]=track_project(path,nav(1:2),st.fixedIndex);
            hm=atan2(sin(nav(3)-h0),cos(nav(3)-h0));
            a=struct('s',sm,'e',e0,'h',hm,'v',nav(4),'z',[nav(6);nav(5);proxy],...
                'k',adaptive_shared.LowPriorBaseline.curvature(path,sm+(0:38)'*.2*max(.2,nav(4))));
            st.base.observe(nav,a,st.applied,path);
            [u,epsM,ok]=st.base.propose(a,limits);st.base.commitApplied(u,a);
            z([9 10 13 15 19 33 35 36 37])=[e0 hm u 0 epsM ok st.base.fallback st.base.solveMs 1000*toc(timer)];
''')
t=sub(t,'            z([9 10 13 15 35 37])','        z(16)=u;','''            u=max(-deg2rad(32),min(deg2rad(32),st.applied+max(-deg2rad(3.2),min(deg2rad(3.2),u-st.applied))));
            z([9 10 13 15 35 37])=[e0 hm u 0 ds.fallbackCode 1000*toc(timer)];
        else
            timer=tic;rl=st.rl;rl.learning=arm~="rlhold" || j-1<=300;
            a=rl.observe(nav,st.applied);[u,ok]=rl.propose(time);rl.commitApplied(u);
            z([9 10 14 15 27:32 34 35 37])=[a.e a.h u 1 rl.transitions rl.modelVersion rl.valueVersion ...
               rl.ledger(1:3) ok 0 1000*toc(timer)];
        end
        assert(abs(u-st.applied)<=deg2rad(3.2)+1e-10 && abs(u)<=deg2rad(32)+1e-10);
''')
t=sub(t,'        if isTrack','            q=min','')
t=t.replace("        end\n        z(38)","        z(38)")
(H/'wheel11.m').write_text(t)
(H/'wheelbatch.m').write_text((H/'batch11.m').read_text().replace('batch11(','wheelbatch(').replace('trial11(t,folder)','wheel11(t,folder)'))
(H/'wheel.sh').write_text((H/'launch.sh').read_text().replace('batch11(','wheelbatch('))
