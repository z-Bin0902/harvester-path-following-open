function final_matrix_case(job,base,policy,release,refs,out)
c=job.scene; arm=string(job.arm); folder=char(job.directory);
assert(startsWith(string(folder)+filesep,string(out)+filesep));
d=base.d; opt=c.geometry;
if ismember(string(c.path),["turn_left","turn_right"]),opt.arcAngle=pi/2;end
d.path=reference_path_library(c.path,opt); ts=d.path.totalLength/c.speed_mps+30;
d.row.path_id=string(c.id);d.row.path_library_name=string(c.path);d.row.speed_mps=c.speed_mps;
d.row.sensor_profile_id=string(c.sensor);d.row.random_seed=c.seed;d.row.requested_duration_s=ts;
d.row.path_total_length_m=d.path.totalLength;d.row.path_segment_count=d.path.nSegments;
init=struct('s',c.s0,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
raw=init_pfcs18_params(); nominal=raw;nominal.plant.Calpha0=c.nom_tire*raw.plant.Calpha0;
actual=raw;actual.plant.Calpha0=c.tire*raw.plant.Calpha0;
actual.plant.steerWn=c.wn;actual.plant.steerZeta=c.zeta;
on=c.onset_s;force=struct('time_s',[0;on;on+.2;on+1.8;on+2;ts], ...
    'lateral_force_n',[0;0;c.side_n;c.side_n;0;0],'application_height_m',1);
if startsWith(c.load_kind,'ramp')
    times=unique([0;min((2300-1200)/(7*c.speed_mps),ts);ts]); mass=min(2300,1200+7*c.speed_mps*times);
    if strcmp(c.load_kind,'ramp_force')
        force=run_time_varying_disturbed_mismatch_comparison('force_schedule',c.speed_mps,ts,1000);
        plant=pfcs_mismatch_plant('time_varying_disturbed_mismatch',actual,times,mass,force);
    else
        plant=pfcs_mismatch_plant('time_varying_mismatch',actual,times,mass,[]);
    end
else
    plant=pfcs_mismatch_plant('constant_load_force_test',actual,0,c.payload,force);
end
% The predictor receives the nominal parameter snapshot plus the same exogenous
% input time series as the physical plant. No true time-varying parameters enter it.
prior=pfcs_mismatch_plant('constant_load_force_test',nominal,0,0,force);
fx=wave_force_input(ts,c);sg=d.path.segments;
if isfield(sg,'kappa0'),k0=[sg.kappa0]';k1=[sg.kappa1]';else,k0=[sg.kappa]';k1=k0;end
writematrix([[sg.s0]',[sg.length]',k0,k1],fullfile(folder,'segments.csv'));
ctx=base.decl.run_context;ctx.training_exploration=false;shadow=[];
if arm~="rl"
    mode="low";if c.speed_mps>1.25,mode="high";end
    ref=refs.(mode).(arm).(sprintf('K%d',c.controller_level));ctx=ref.run_context;shadow=ref.shadow;
end
decl=struct('scene',c,'arm',arm,'initial_errors',init,'run_context',ctx,'shadow',shadow, ...
    'release_sha256',release.policy.sha256,'force',force,'longitudinal_force',fx,'study_hash',job.study_hash);
native=fullfile(folder,'run.mat');
if isfile(native)
    saved=load(native,'r','decl','elapsed');assert(isequaln(saved.decl,decl));r=saved.r;elapsed=saved.elapsed;
else
    started=tic;
    if arm=="rl"
        r=wave_rl_runner(d.path,c.speed_mps,"variant",c.sensor,c.seed,init,ts,policy,struct(),ctx,plant,fx);
    elseif strcmp(c.load_kind,'ramp_only')
        assert(c.force_n==0 && c.tire==c.nom_tire);
        fixed_mpc_scenario_runner('reset');
        r=fixed_mpc_scenario_runner(d.path,c.speed_mps,"variant",c.sensor,c.seed,init,struct(),ts,ctx,shadow,plant);
    else
        wave_mpc_runner('reset');pair=struct('nominal',prior,'actual',plant);
        r=wave_mpc_runner(d.path,c.speed_mps,"variant",c.sensor,c.seed,init,struct(),ts,ctx,shadow,pair,fx);
    end
    elapsed=toc(started);tmp=fullfile(folder,'run.partial.mat');save(tmp,'r','d','decl','elapsed','-v7.3');movefile(tmp,native);
end
s=struct('id',c.id,'arm',arm,'checkpoint',release.checkpoint,'policy_sha256',release.policy.sha256,'study_hash',job.study_hash, ...
    'wall_s',elapsed,'execution_status',r.execution_status,'termination',r.termination.logical_reason, ...
    'logical_time_s',r.termination.logical_time_s,'known',false,'complete',false,'safe',false);
if ~isfield(r,'logs') || isempty(r.logs.truth.t)
    if isfield(r,'error_message'),s.error=r.error_message;end
    if isfield(r,'reason'),s.reason=r.reason;end
    saveJson(fullfile(folder,'result.json'),s);return
end
assert(r.meta.truth_isolation_wiring_verified); tt=r.logs.truth.t(:);truth=r.logs.truth.values;
s.initial_state=truth(1,1:18);s.initial_payload=truth(1,43);s.final_payload=truth(end,43);
assert(max(abs(r.meta.plant_summary.calpha0_n_per_rad(:)-actual.plant.Calpha0(:)))<1e-7);
if numel(plant.time_s)>1, mass=interp1(plant.time_s,plant.payload_kg,min(tt,ts),'linear');else,mass=plant.payload_kg;end
assert(max(abs(truth(:,43)-mass))<1e-5);
et=r.logs.environment.t(:);env=r.logs.environment.values;
assert(max(abs(env(:,1)-c.speed_mps))<1e-8);
fxv=interp1(fx(:,1),fx(:,2),min(et,fx(end,1)),'linear');
assert(max(abs(fxv-env(:,2)))<1e-6);
if numel(plant.disturbance.time_s)>1
    fy=interp1(plant.disturbance.time_s,plant.disturbance.lateral_force_n,min(et,ts),'linear');
else,fy=0;end
assert(max(abs(fy-env(:,3)))<1e-5);
label="RL";
if arm~="rl"
    meta=pm1_meta(r); s.mpc_prior=meta.nominal;assert(meta.nominal.nominal_mass_kg==7800 && r.meta.controller_summary.frozen_before_plant_override && ~r.meta.controller_summary.runtime_truth_reads_allowed);
    label="A";if arm=="mhe",label="D";end
else
    [pt,ix]=unique(r.logs.policy_trace.t(:),'last');valid=pt<=s.logical_time_s+1e-8;
    z=r.logs.policy_trace.values(ix(valid),:);assert(size(z,2)==24 && ~r.meta.training_exploration);
    y=double(extractdata(predict(policy.actor,dlarray(single(z(:,1:22)'),'CB'))));
    [tc,ic]=unique(r.logs.controller.t(:),'last');dgn=r.logs.controller.values(ic(tc<=s.logical_time_s+1e-8),:);
    assert(isequal(pt(valid),tc(tc<=s.logical_time_s+1e-8)) && size(dgn,1)==size(z,1));
    usable=dgn(:,5)>.5 & dgn(:,11)>.5;
    s.action_n=sum(usable);s.max_action_error=max(abs(y(usable)'-z(usable,23)),[],'omitnan');
    if any(usable),assert(s.max_action_error<2e-6 && max(abs(z(usable,24)-dgn(usable,13)))<1e-7);end
end
u=unified_analyze(r,d,label,elapsed,1,folder,[]);
assert(u.mhe.enabled==(arm=="mhe"));
s.known=true;s.complete=logical(u.path_completed);s.faults=u.fault_count;s.fallback=u.fallback_count;
s.violations=[u.command_angle_violations,u.command_rate_violations,u.physical_angle_violations,u.physical_rate_violations];
s.safe=s.complete && strcmp(u.outcome,'SUCCESS') && ~any([s.faults,s.fallback,s.violations]);
s.peak_cm=100*u.peak_m;s.full_cm=100*u.full_rmse_m;s.activity=u.command_tv_deg_s;
s.mhe_enabled=u.mhe.enabled;s.mhe=u.mhe;s.heading_rms_deg=u.heading_rmse_deg;
s.command_peak_deg=u.command_peak_deg;s.wheel_peak_deg=u.actual_angle_peak_deg;
keep=tt<=s.logical_time_s+1e-8;
writematrix([tt(keep),truth(keep,[4 5 6 7 8 38 43])],fullfile(folder,'vehicle.csv'));
saveJson(fullfile(folder,'result.json'),s);
end

function saveJson(file,data)
tmp=[char(file) '.tmp'];fid=fopen(tmp,'w');assert(fid>=0);guard=onCleanup(@()fclose(fid));fwrite(fid,jsonencode(data),'char');clear guard;movefile(tmp,file,'f');
end
