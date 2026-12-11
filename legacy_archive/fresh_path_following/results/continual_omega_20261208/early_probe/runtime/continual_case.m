function continual_case(out,job,p,d,policy)
folder=char(job.directory); assert(startsWith(string(folder)+filesep,string(out)+filesep));
if isfield(job,'ru'), p.learner.ru=job.ru; end
c=job.scene; path=bend_path(c.geometry,c.turns); ts=path.totalLength/2+30;
d.path=path; d.row.path_id=string(c.id); d.row.path_library_name="compound_omega";
d.row.speed_mps=2; d.row.sensor_profile_id="SENS-IDEAL-SYNC"; d.row.random_seed=c.seed;
d.row.requested_duration_s=ts; d.row.path_total_length_m=path.totalLength; d.row.path_segment_count=path.nSegments;
g=path.segments; segments=[[g.s0]',[g.length]',[g.kappa0]',[g.kappa1]'];
writematrix(segments,fullfile(folder,'segments.csv'));
v=init_pfcs18_params(); v.plant.Calpha0=c.tire*v.plant.Calpha0;
v.plant.steerWn=c.wn; v.plant.steerZeta=c.zeta;
fy=struct('time_s',ts*p.side_fraction(:),'lateral_force_n',c.side_values(:),'application_height_m',1);
plant=pfcs_mismatch_plant('time_varying_disturbed_mismatch',v,ts*p.load_fraction(:),c.loads(:),fy);
fx=wave_force_input(ts,c); init=struct('s',2,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
ctx=struct('study_purpose',"RANDOM_START_ONLINE_BELLMAN",'plant_solver',"ode23t", ...
    'policy_artifact',struct('run_id',"random_"+string(job.chain_seed),'role',"NEW_RANDOM_POLICY", ...
    'content_tree_sha256',string(job.study_hash)));
p.learner.stride=job.stride; p.learner.probe_end=job.probe_end; learner=ForecastOmega(policy.cfg,p.learner,job,segments,ceil(ts/.2)+5);
initialK=learner.K; joint_learner(learner); guard=onCleanup(@()joint_learner([]));
timer=tic;
try
    r=fast_native_runner(path,2,"variant","SENS-IDEAL-SYNC",c.seed,init,ts,policy,struct(),ctx,plant,fx);
catch ex
    detail=getReport(ex,'extended','hyperlinks','off');
    if ~contains(lower(detail),'step size') && ~contains(lower(detail),'nonlinear iteration'), rethrow(ex); end
    r=struct('error',detail);
end
wall=toc(timer); known=isfield(r,'logs') && isfield(r,'termination') && isfinite(r.termination.logical_time_s);
s=struct('id',c.id,'study_hash',job.study_hash,'known',known,'complete',false,'reason',"SIMULATION_EXCEPTION", ...
    'rule',job.rule,'seed',job.chain_seed,'planned_turns',c.turns,'road_length_m',path.totalLength, ...
    'wall_s',wall,'stop_s',[],'first_update_s',[],'updates',0,'steps',0,'return_sum',0, ...
    'last_fit_s',[],'fit_samples',0,'faults',[],'fallback',[],'violations',[],'command_error',[]);
n=learner.last;
if known
    s.reason=string(r.termination.logical_reason); s.complete=s.reason=="PATH_END_REACHED";
    s.stop_s=r.termination.logical_time_s; n=find(learner.log(1:n,1)<=s.stop_s+1e-7,1,'last');
    assert(r.meta.truth_isolation_wiring_verified && ~r.meta.controller_summary.runtime_truth_reads_allowed);
    assert(max(abs(r.meta.plant_summary.calpha0_n_per_rad(:)-v.plant.Calpha0(:)))<1e-7);
    r.meta.controller_summary.controller_classification="Continuing online "+string(job.algorithm);
    tr=r.logs.truth; env=r.logs.environment; tt=min(tr.t(:),ts); et=min(env.t(:),ts);
    assert(max(abs(tr.values(:,43)-interp1(ts*p.load_fraction(:),c.loads(:),tt)))<1e-5);
    assert(max(abs(env.values(:,3)-interp1(fy.time_s,fy.lateral_force_n,et)))<1e-5);
    assert(max(abs(env.values(:,2)-interp1(fx(:,1),fx(:,2),min(et,fx(end,1)))))<1e-5);
    a=r.logs.applied; [at,ix]=unique(a.t(:),'last');
    [hit,j]=ismembertol(learner.log(1:n,1),at,1e-8,'DataScale',1); assert(all(hit));
    s.command_error=max(abs(learner.log(1:n,9)-a.values(ix(j),1))); assert(s.command_error<1e-10);
    [row,~,series]=restored_shared_rl_baseline_analysis('metrics',r,d,"RL",wall);
    s.faults=row.fault_count; s.fallback=row.fallback_count;
    s.violations=[row.command_angle_violations,row.command_rate_violations,row.physical_angle_violations,row.physical_rate_violations];
    ct=series.controller; truth=[ct.t_s(:),ct.sstar_truth_m(:),100*ct.ey_truth_m(:)];
    assert(max(truth(:,1))<=s.stop_s+1e-7);
    writematrix(truth,fullfile(folder,'truth_score.csv'));
    [st,idx]=unique(tr.t(:),'last'); [hit,j]=ismembertol(truth(:,1),st,1e-8,'DataScale',1); assert(all(hit));
    phy=tr.values(idx(j),:); off=r.refCfg.controlPointX-phy(:,40); ref=zeros(size(truth,1),3);
    for k=1:size(truth,1)
        line=reference_path_eval(path,truth(k,2));ref(k,:)=[line.X,line.Y,line.psi];
    end
    hx=phy(:,1)+off.*cos(phy(:,3)); hy=phy(:,2)+off.*sin(phy(:,3));
    ey=100*(-(hx-ref(:,1)).*sin(ref(:,3))+(hy-ref(:,2)).*cos(ref(:,3)));
    assert(max(abs(ey-truth(:,3)))<1e-6);
    trajectory=table(truth(:,1),truth(:,2),truth(:,3),hx,hy,ref(:,1),ref(:,2),phy(:,7), ...
        'VariableNames',{'time_s','station_m','ey_cm','x_m','y_m','ref_x_m','ref_y_m','actual_rear_rad'});
    writetable(trajectory,fullfile(folder,'trajectory.csv'));
end
ticks=learner.log(1:n,:); features=learner.features(1:n,:); s.steps=max(0,n-1);
updates=learner.gains(learner.gains(:,1)<=ticks(end,1)+1e-8,:); matrices=learner.matrices(1:size(updates,1));
s.updates=size(updates,1); s.fit_samples=ticks(end,10);
if s.updates>0, s.first_update_s=updates(1,1); s.last_fit_s=updates(end,1); end
u=ticks(:,9)-ticks(:,6); loss=p.learner.qy*ticks(:,3).^2+p.learner.qh*ticks(:,4).^2+p.learner.ru*u.^2;
valid=ticks(1:max(0,n-1),14)>.5; de=diff(ticks(:,3))/policy.cfg.Ts; scored=loss(1:end-1)+job.weight*de.^2; s.return_sum=-sum(scored(valid));
futureSpeed=learner.nextSpeed(1:n,:); diagnostics=learner.diagnostics(1:n,:); sequences=learner.sequences(1:n,:);
checkpoint=learner.checkpointAt(n);
s.start_version=learner.starting.version; s.end_version=checkpoint.version;
s.start_count=learner.starting.count; s.end_count=checkpoint.count;
s.start_exposure=learner.starting.exposure; s.end_exposure=checkpoint.exposure;
assert(s.end_version-s.start_version==s.updates);
if known && strcmp(job.phase,'train')
    save(fullfile(folder,'checkpoint.mat'),'checkpoint','-v7');
    for target=p.early_steps(:)'
        k=1+target-learner.starting.exposure;
        if k>=1 && k<=n
            checkpoint=learner.checkpointAt(k);
            save(fullfile(folder,sprintf('step%d.mat',target)),'checkpoint','-v7');
        end
    end
end
if strcmp(job.phase,'frozen'), assert(s.updates==0 && s.start_count==s.end_count); end
save(fullfile(folder,'run.mat'),'r','job','initialK','ticks','features','diagnostics','sequences','futureSpeed','matrices','updates','-v7.3');
writematrix(ticks,fullfile(folder,'ticks.csv')); writematrix(updates,fullfile(folder,'updates.csv'));
bend_json(fullfile(folder,'result.json'),s);
end
