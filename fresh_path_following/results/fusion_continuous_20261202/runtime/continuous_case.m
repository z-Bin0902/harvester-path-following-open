function continuous_case(job,policy,release)
folder=char(job.directory); mode=string(job.arm);
assert(ismember(mode,["entry","early","exit_mhe"]));
source=load(fullfile(job.base_directory,'run.mat'),'d','decl');
d=source.d; original=source.decl; c=job.scene;
assert(isequaln(original.scene,c) && string(original.arm)=="mhe" && strcmp(original.release_sha256,release.policy.sha256));
assert(strcmp(c.load_kind,'constant') && c.controller_level==0);
out=fileparts(fileparts(fileparts(folder)));
p=jsondecode(fileread(fullfile(out,'protocol.json')));
assert(strcmp(release.policy.sha256,p.checkpoint));
rule=p.old_error; cfg=struct('mode',"error",'arm',mode,'policy',policy,'sha256',release.policy.sha256, ...
    'cap',p.preview.max_alpha,'speed_low',p.preview.speed_low_mps,'speed_high',p.preview.speed_high_mps, ...
    'preview_samples',p.preview.preview_samples,'constant_fraction',p.half);
cfg.trust=struct('alpha_initial',rule.initial,'alpha_max',rule.cap,'trust_window',rule.window, ...
    'trust_weights',rule.weights(:),'trust_threshold',rule.threshold,'trust_eta',rule.eta);
assert(cfg.preview_samples==numel(policy.cfg.preview_times_s) && cfg.trust.trust_window==3);
sg=d.path.segments;
cfg.approach=[sg([2,10]).s0]-p.approach_m;
cfg.arc_in=[sg([5,13]).s0]; cfg.arc_out=[sg([6,14]).s0];
cfg.turn_out=[sg([9,17]).s0]; cfg.lead=p.leads_s.(mode);
cfg.fraction=p.fraction; cfg.exit_s=p.exit_s; cfg.exit_mhe=(mode=="exit_mhe");
params=init_pfcs18_params(); nominal=params; actual=params;
nominal.plant.Calpha0=c.nom_tire*params.plant.Calpha0;
actual.plant.Calpha0=c.tire*params.plant.Calpha0;
actual.plant.steerWn=c.wn; actual.plant.steerZeta=c.zeta;
pair=struct('nominal',pfcs_mismatch_plant('constant_load_force_test',nominal,0,0,original.force), ...
    'actual',pfcs_mismatch_plant('constant_load_force_test',actual,0,c.payload,original.force));
decl=original; decl.arm=mode; decl.study_hash=job.study_hash;
native=fullfile(folder,'run.mat');
if isfile(native)
    saved=load(native,'r','elapsed','decl'); assert(isequaln(decl,saved.decl)); r=saved.r; elapsed=saved.elapsed;
else
    continuous_runner('reset'); started=tic;
    r=continuous_runner(d.path,c.speed_mps,"variant",c.sensor,c.seed,original.initial_errors,struct(), ...
        d.row.requested_duration_s,original.run_context,original.shadow,pair,original.longitudinal_force,cfg);
    elapsed=toc(started);
    if string(r.execution_status)=="FAILED"
        detail=strjoin([string(r.error.message);r.error.cause_messages(:)]," ");
        if ~contains(lower(detail),'step size') && ~contains(lower(detail),'nonlinear iteration')
            artifact=[tempname(folder) '.mat']; save(artifact,'r','decl','-v7.3');
            error('PFCS:Fusion13:Wiring','%s. Saved %s',detail,artifact);
        end
    end
    temp=fullfile(folder,'run.partial.mat'); save(temp,'r','d','decl','elapsed','-v7.3'); movefile(temp,native);
end
summary=struct('id',c.id,'arm',mode,'study_hash',job.study_hash,'policy_sha256',release.policy.sha256, ...
    'wall_s',elapsed,'execution_status',r.execution_status,'termination',r.termination.logical_reason, ...
    'logical_time_s',r.termination.logical_time_s,'known',false,'complete',false,'safe',false);
if isempty(r.logs.truth.t)
    summary.error=r.error; writeJson(fullfile(folder,'result.json'),summary); return
end
assert(r.meta.truth_isolation_wiring_verified && r.meta.controller_summary.frozen_before_plant_override && ...
    ~r.meta.controller_summary.runtime_truth_reads_allowed && r.meta.allocation_rule==mode);
trace=r.logs.authority; [time,idx]=unique(trace.t(:),'last'); keep=time<=summary.logical_time_s+1e-8;
z=trace.values(idx(keep),:); time=time(keep);
assert(size(z,2)==numel(continuous_trace_names()));
u=r.logs.applied; [tu,ui]=unique(u.t(:),'last'); good=tu<=summary.logical_time_s+1e-8;
assert(isequal(time,tu(good)) && max(abs(z(:,5)-u.values(ui(good),1)))<1e-12);
assert(max(abs(z(:,1)-[0;z(1:end-1,5)]))<1e-12);
assert(all(isfinite(z(:,[1:16,18:end])),'all') && all(z(:,7)>=0 & z(:,7)<=1));
valid=z(:,11)>.5; observation=z(:,19:40);
actions=double(extractdata(predict(policy.actor,dlarray(single(observation(valid,:)'),'CB'))));
summary.action_n=nnz(valid);
summary.max_action_error=max(abs(actions(:)-z(valid,12)));
assert(summary.max_action_error<2e-6);
normal=z(:,14)>.5;
replay=(1-z(:,7)).*z(:,3)+z(:,7).*z(:,4);
summary.mix_error_rad=max(abs(replay(normal)-z(normal,5)));
if mode~="zero", assert(summary.mix_error_rad<1e-11); end
names=["time_s",continuous_trace_names()];
writetable(array2table([time,z],'VariableNames',cellstr(names)),fullfile(folder,'authority.csv'));
writematrix(readmatrix(fullfile(job.base_directory,'segments.csv')),fullfile(folder,'segments.csv'));
stats=unified_analyze(r,d,"D",elapsed,1,folder,[]);
summary.known=true; summary.complete=logical(stats.path_completed); summary.faults=stats.fault_count;
summary.fallback=stats.fallback_count; summary.violations=[stats.command_angle_violations, ...
    stats.command_rate_violations,stats.physical_angle_violations,stats.physical_rate_violations];
summary.safe=summary.complete && strcmp(stats.outcome,'SUCCESS') && ~any([summary.violations,summary.faults,summary.fallback]);
summary.alpha_mean=mean(z(:,7)); summary.alpha_max=max(z(:,7));
summary.max_correction_deg=max(abs(rad2deg(z(:,5)-z(:,3))));
summary.max_mpc_projection_deg=max(abs(rad2deg(z(:,13))));
writeJson(fullfile(folder,'result.json'),summary);
end

function writeJson(file,data)
tmp=[char(file) '.tmp']; f=fopen(tmp,'w'); assert(f>=0); guard=onCleanup(@()fclose(f));
fwrite(f,jsonencode(data),'char'); clear guard; movefile(tmp,file,'f');
end
