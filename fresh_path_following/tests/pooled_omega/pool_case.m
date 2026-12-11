function pool_case(root,out,job,base,policy,release)
folder=char(job.directory);assert(startsWith(string(folder)+filesep,string(out)+filesep));
p=jsondecode(fileread(fullfile(out,'protocol.json')));
assert(strcmp(p.release.sha256,release.policy.sha256));w=jsondecode(fileread(fullfile(root,p.actor.file)));
c=job.scene;path=bend_path(c.geometry,c.turns);ts=path.totalLength/2+30;
d=base.d;d.path=path;d.row.path_id=string(c.id);d.row.path_library_name="compound_omega";
d.row.speed_mps=2;d.row.sensor_profile_id="SENS-IDEAL-SYNC";d.row.random_seed=c.seed;
d.row.requested_duration_s=ts;d.row.path_total_length_m=path.totalLength;d.row.path_segment_count=path.nSegments;
g=path.segments;sg=[[g.s0]',[g.length]',[g.kappa0]',[g.kappa1]'];
writematrix(sg,fullfile(folder,'segments.csv'));
v=init_pfcs18_params();v.plant.Calpha0=c.tire*v.plant.Calpha0;
v.plant.steerWn=c.wn;v.plant.steerZeta=c.zeta;
fy=struct('time_s',ts*p.side_fraction(:),'lateral_force_n',c.side_values(:),'application_height_m',1);
plant=pfcs_mismatch_plant('time_varying_disturbed_mismatch',v,ts*p.load_fraction(:),c.loads(:),fy);
fx=wave_force_input(ts,c);init=struct('s',2,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
ctx=base.decl.run_context;ctx.training_exploration=false;
sc=struct('delta_rad',policy.cfg.scale.delta_rad,'epsi_rad',policy.cfg.scale.epsi_rad,'step',policy.cfg.action_step_rad);
learner=PoolPPO(w,job,p.learner,sg,ts,sc);startVer=learner.state.ver;
joint_learner(learner);guard=onCleanup(@()joint_learner([]));
watch=tic;
try
    r=joint_rl_runner(path,2,"variant","SENS-IDEAL-SYNC",c.seed,init,ts,policy,struct(),ctx,plant,fx);
catch ex
    detail=getReport(ex,'extended','hyperlinks','off');
    if ~contains(lower(detail),'step size') && ~contains(lower(detail),'nonlinear iteration'),rethrow(ex);end
    r=struct('error',detail);
end
wall=toc(watch);known=isfield(r,'logs') && isfield(r,'termination') && isfinite(r.termination.logical_time_s);
s=struct('id',c.id,'origin',job.origin,'mode',job.mode,'study_hash',job.study_hash, ...
    'known',known,'complete',false,'reason',"SIMULATION_EXCEPTION",'start_ver',startVer, ...
    'wall_s',wall,'faults',[],'fallback',[],'violations',[],'command_error',[]);
if known
    s.reason=string(r.termination.logical_reason);s.complete=s.reason=="PATH_END_REACHED";
    stop=r.termination.logical_time_s;learner.trimToMission(stop);learner.finish(s.reason);s.stop_s=stop;
    r.meta.pooled_policy=struct('origin',job.origin,'parent_sha256',job.parent_sha256, ...
        'version_at_departure',startVer,'native_interface_release_sha256',release.policy.sha256, ...
        'action_source',"PoolPPO 31x64x64 mirror actor");
    assert(r.meta.truth_isolation_wiring_verified && ~r.meta.controller_summary.runtime_truth_reads_allowed);
    assert(max(abs(r.meta.plant_summary.calpha0_n_per_rad(:)-v.plant.Calpha0(:)))<1e-7);
    tr=r.logs.truth;env=r.logs.environment;tt=min(tr.t(:),ts);et=min(env.t(:),ts);
    assert(max(abs(tr.values(:,43)-interp1(ts*p.load_fraction(:),c.loads(:),tt)))<1e-5);
    assert(max(abs(env.values(:,3)-interp1(fy.time_s,fy.lateral_force_n,et)))<1e-5);
    assert(max(abs(env.values(:,2)-interp1(fx(:,1),fx(:,2),min(et,fx(end,1)))))<1e-5);
    assert(all(abs(env.values(:,1)-2)<1e-8));
end
n=learner.last;ticks=learner.log(1:n,:);obs=learner.obs(:,1:n);updates=learner.updates;windows=learner.windows;
if known
    assert(all(ticks(:,1)<=stop+1e-7));
    a=r.logs.applied;[at,ix]=unique(a.t(:),'last');use=at<=stop+1e-8;at=at(use);ix=ix(use);
    [match,j]=ismembertol(ticks(:,1),at,1e-8,'DataScale',1);
    assert(nnz(match)>=numel(at)-1 && any(match));s.command_error=max(abs(ticks(match,10)-a.values(ix(j(match)),1)));
    assert(s.command_error<1e-10);
    [row,~,series]=restored_shared_rl_baseline_analysis('metrics',r,d,"RL",wall);
    cts=series.controller;truth=[cts.t_s(:),cts.sstar_truth_m(:),100*cts.ey_truth_m(:)];
    assert(max(truth(:,1))<=stop+1e-7);
    s.faults=row.fault_count;s.fallback=row.fallback_count;
    s.violations=[row.command_angle_violations,row.command_rate_violations,row.physical_angle_violations,row.physical_rate_violations];
    if string(job.mode)~="train"
        [st,idx]=unique(tr.t(:),'last');[hit,j]=ismembertol(truth(:,1),st,1e-8,'DataScale',1);assert(all(hit));
        phy=tr.values(idx(j),:);off=r.refCfg.controlPointX-phy(:,40);ref=zeros(size(truth,1),3);
        for k=1:size(truth,1)
            line=reference_path_eval(path,truth(k,2));ref(k,:)=[line.X,line.Y,line.psi];
        end
        hx=phy(:,1)+off.*cos(phy(:,3));hy=phy(:,2)+off.*sin(phy(:,3));
        ey=100*(-(hx-ref(:,1)).*sin(ref(:,3))+(hy-ref(:,2)).*cos(ref(:,3)));
        assert(max(abs(ey-truth(:,3)))<1e-6);
        trajectory=table(truth(:,1),truth(:,2),truth(:,3),hx,hy,ref(:,1),ref(:,2),phy(:,7), ...
            'VariableNames',{'time_s','station_m','ey_cm','x_m','y_m','ref_x_m','ref_y_m','actual_rear_rad'});
        writetable(trajectory,fullfile(folder,'trajectory.csv'));
    end
    writematrix(truth,fullfile(folder,'truth_score.csv'));
end
state=learner.state;s.end_ver=state.ver;s.updates=size(updates,1);s.steps=max(0,n-1);
s.observed_actions=sum(ticks(1:max(0,n-1),5));s.fit_actions=sum(updates(:,3));s.warm_parity_ticks=learner.checks;
s.return_sum=learner.returnSum;s.road_length_m=path.totalLength;s.planned_turns=job.scene.turns;
tmp=fullfile(folder,'state.partial.mat');save(tmp,'state','-v7');movefile(tmp,fullfile(folder,'state.mat'),'f');
tmp=fullfile(folder,'run.partial.mat');save(tmp,'r','job','ticks','obs','windows','updates','-v7.3');movefile(tmp,fullfile(folder,'run.mat'),'f');
writematrix(ticks,fullfile(folder,'ticks.csv'));writematrix(updates,fullfile(folder,'updates.csv'));
writematrix(windows,fullfile(folder,'windows.csv'));bend_json(fullfile(folder,'result.json'),s);
end
