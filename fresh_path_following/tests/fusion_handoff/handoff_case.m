function handoff_case(job,policy,release,out)
folder=char(job.directory);arm=string(job.arm);scene=job.scene;
protocol=jsondecode(fileread(fullfile(out,'protocol.json')));
assert(strcmp(protocol.checkpoint,release.policy.sha256) && ~policy.UseExplorationPolicy);
src=load(fullfile(job.base_directory,'run.mat'),'d','decl');d=src.d;decl=src.decl;
assert(isequaln(decl.scene,scene) && string(decl.arm)=="mhe" && strcmp(decl.release_sha256,release.policy.sha256));
assert(scene.speed_mps==2 && scene.payload==0 && scene.tire==scene.nom_tire && scene.side_n==0);
rule=protocol.old_error;
cfg=struct('mode',"error",'policy',policy,'sha256',release.policy.sha256,'cap',protocol.preview.max_alpha, ...
    'speed_low',protocol.preview.speed_low_mps,'speed_high',protocol.preview.speed_high_mps, ...
    'preview_samples',protocol.preview.preview_samples,'constant_fraction',protocol.half);
cfg.trust=struct('alpha_initial',rule.initial,'alpha_max',rule.cap,'trust_window',rule.window, ...
    'trust_weights',rule.weights(:),'trust_threshold',rule.threshold,'trust_eta',rule.eta);
params=init_pfcs18_params();prior=params;plant=params;
prior.plant.Calpha0=scene.nom_tire*params.plant.Calpha0;plant.plant.Calpha0=scene.tire*params.plant.Calpha0;
plant.plant.steerWn=scene.wn;plant.plant.steerZeta=scene.zeta;
pair=struct('nominal',pfcs_mismatch_plant('constant_load_force_test',prior,0,0,decl.force), ...
    'actual',pfcs_mismatch_plant('constant_load_force_test',plant,0,scene.payload,decl.force));
sg=d.path.segments;mid=5+8*(job.turn-1);
settings=struct('intervene',startsWith(arm,"lead"),'lead_s',job.lead_s,'checkpoint_s',job.checkpoint_s, ...
    'fraction',protocol.fraction,'arc_start',sg(mid).s0,'arc_end',sg(mid+1).s0);
handoff_schedule("set",settings);
handoff_runner("reset");
timer=tic;
r=handoff_runner(d.path,scene.speed_mps,"variant",scene.sensor,scene.seed,decl.initial_errors,struct(), ...
    d.row.requested_duration_s,decl.run_context,decl.shadow,pair,decl.longitudinal_force,cfg,job);
elapsed=toc(timer);
if string(r.execution_status)~="COMPLETED"
    error('PFCS:Handoff:Simulation','%s',strjoin([string(r.error.message);r.error.cause_messages(:)]," "));
end
assert(r.meta.truth_isolation_wiring_verified && ~r.meta.controller_summary.runtime_truth_reads_allowed);
assert(r.meta.controller_summary.frozen_before_plant_override);
decl.arm=arm;decl.study_hash=job.study_hash;decl.intervention=settings;
native=fullfile(folder,'run.mat');partial=[native '.partial.mat'];save(partial,'r','d','decl','job','elapsed','-v7.3');movefile(partial,native,'f');
summary=struct('id',scene.id,'arm',arm,'turn',job.turn,'study_hash',job.study_hash,'wall_s',elapsed, ...
    'termination',r.termination.logical_reason,'logical_time_s',r.termination.logical_time_s, ...
    'checkpoint_s',job.checkpoint_s,'checkpoint_file',job.checkpoint_file,'policy_sha256',release.policy.sha256);
if arm=="capture"
    assert(isfile(job.checkpoint_file) && abs(r.termination.logical_time_s-job.checkpoint_s)<1e-8);
else
    summary=exportWindow(r,d,job,folder,summary);
end
dest=fullfile(folder,'result.json');f=fopen([dest '.partial'],'w');assert(f>=0);
clean=onCleanup(@()fclose(f));fwrite(f,jsonencode(summary),'char');clear clean;movefile([dest '.partial'],dest,'f');
end

function summary=exportWindow(r,d,job,folder,summary)
log=r.logs;[t,idx]=unique(log.authority.t(:),'last');
keep=(t>job.checkpoint_s+1e-7 & t<=r.termination.logical_time_s+1e-8 & abs(t/.2-round(t/.2))<1e-7);
t=t(keep);z=log.authority.values(idx(keep),:);assert(~isempty(t) && all(abs(diff(t)-.2)<1e-8));
assert(abs(t(1)-ceil(job.checkpoint_s/.2)*.2)<1e-8,'Incomplete first control interval.');
truth=atGrid(log.truth,t);sensors=atGrid(log.sensor,t);diag=atGrid(log.controller,t);
u=atGrid(log.applied,t);u=u(:,1);
assert(max(abs(u-z(:,5)))<1e-11 && all(abs(z(2:end,1)-u(1:end-1))<1e-11));
valid=z(:,14)>.5;
if any(valid),assert(max(abs((1-z(valid,7)).*z(valid,3)+z(valid,7).*z(valid,4)-u(valid)))<1e-11);end
assert(all(abs(u)<=deg2rad(32)+1e-8) && all(abs(u-z(:,1))<=deg2rad(3.2)+1e-8));
sh=log.truth.t<=r.termination.logical_time_s+1e-8;phys=log.truth.values(sh,:);
assert(all(abs(phys(:,7))<=deg2rad(33)+1e-8) && all(abs(phys(:,8))<=deg2rad(16)+1e-8));
state=struct('initialized',true,'sPrev',job.prior_station,'suspectCount',0,'latchedInvalid',false);
n=numel(t);refs=zeros(n,7);h=r.refCfg.controlPointX-truth(:,40);
hx=truth(:,1)+h.*cos(truth(:,3));hy=truth(:,2)+h.*sin(truth(:,3));
for i=1:n
    [ref,state]=reference_error(d.path,[hx(i),hy(i),truth(i,3)],truth(i,4),state,r.refCfg);
    q=reference_path_eval(d.path,ref.sStar);
    refs(i,:)=[ref.ey,ref.ePsi,ref.sStar,q.X,q.Y,q.psi,ref.refValid];
end
series=array2table([t,refs,u,truth(:,[7 8 4 5 6]),hx,hy,truth(:,3),sensors(:,5),diag(:,[3 7 10 30])], ...
    'VariableNames',{'t_s','ey_truth_m','epsi_truth_rad','s_truth_m','ref_x_m','ref_y_m','ref_psi_rad', ...
    'ref_valid','delta_cmd_rad','wheel_rad','wheel_rate_rad_s','speed_m_s','vy_m_s','yaw_rate_rad_s', ...
    'header_x_m','header_y_m','body_yaw_rad','measured_speed_m_s','measured_station_m','solver_exit','fallback','fault'});
writetable(series,fullfile(folder,'series.csv'));
writetable(array2table([t,z],'VariableNames',cellstr(["time_s",handoff_trace_names()])),fullfile(folder,'authority.csv'));
summary.samples=n;summary.fault_ticks=nnz(diag(:,30));summary.fallback_ticks=nnz(diag(:,10));
summary.max_command_deg=rad2deg(max(abs(u)));summary.max_step_deg=rad2deg(max(abs(u-z(:,1))));
summary.max_wheel_deg=rad2deg(max(abs(phys(:,7))));summary.max_wheel_rate_deg_s=rad2deg(max(abs(phys(:,8))));
summary.actual_last_station=refs(end,3);
end

function values=atGrid(channel,t)
[times,idx]=unique(channel.t(:),'last');
grid=interp1(times,1:numel(times),t,'nearest');assert(all(isfinite(grid)) && max(abs(times(grid)-t))<1e-8);
values=channel.values(idx(grid),:);
end
