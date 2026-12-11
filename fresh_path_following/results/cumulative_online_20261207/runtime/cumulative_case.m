function cumulative_case(job,base,policy,release,refs,out)
c=job.scene; arm=string(job.arm); folder=char(job.directory);
assert(startsWith(string(folder)+filesep,string(out)+filesep));
p=jsondecode(fileread(fullfile(out,'protocol.json')));
assert(strcmp(release.policy.sha256,p.starting_policy.sha256));
d=base.d; opts=c.geometry;
if ismember(string(c.path),["turn_left","turn_right"]),opts.arcAngle=pi/2;end
d.path=reference_path_library(c.path,opts); ts=d.path.totalLength/c.speed_mps+30;
d.row.path_id=string(c.id); d.row.path_library_name=string(c.path); d.row.speed_mps=c.speed_mps;
d.row.sensor_profile_id=string(c.sensor);d.row.random_seed=c.seed;d.row.requested_duration_s=ts;
d.row.path_total_length_m=d.path.totalLength;d.row.path_segment_count=d.path.nSegments;
init=struct('s',c.s0,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
raw=init_pfcs18_params(); nominal=raw; actual=raw;
nominal.plant.Calpha0=c.nom_tire*raw.plant.Calpha0;
actual.plant.Calpha0=c.tire*raw.plant.Calpha0;
actual.plant.steerWn=c.wn;actual.plant.steerZeta=c.zeta;
fy=struct('time_s',p.side_fraction(:)*ts,'lateral_force_n',p.side_shape(:)*c.side_n,'application_height_m',1);
prior=pfcs_mismatch_plant('constant_load_force_test',nominal,0,0,fy);
if strcmp(c.condition,'gap')
    plant=pfcs_mismatch_plant('time_varying_disturbed_mismatch',actual,p.load_fraction(:)*ts,c.loads(:),fy);
else
    plant=pfcs_mismatch_plant('constant_load_force_test',actual,0,0,fy);
end
fx=wave_force_input(ts,c);pair=struct('nominal',prior,'actual',plant);
sg=d.path.segments;
if isfield(sg,'kappa0'),k0=[sg.kappa0]';k1=[sg.kappa1]';else,k0=[sg.kappa]';k1=k0;end
segments=[[sg.s0]',[sg.length]',k0,k1]; writematrix(segments,fullfile(folder,'segments.csv'));
isRL=startsWith(arm,"rl_"); fused=startsWith(arm,"fusion_"); component=isRL || fused;
ctx=base.decl.run_context;ctx.training_exploration=false;shadow=[];
if ~isRL
    speed="low";if c.speed_mps>1.25,speed="high";end
    source="mhe";if arm=="fixed",source="fixed";end
    m=refs.(speed).(source).(sprintf('K%d',c.controller_level));ctx=m.run_context;shadow=m.shadow;
end
decl=struct('scene',c,'arm',arm,'initial_errors',init,'run_context',ctx,'shadow',shadow, ...
    'release_sha256',release.policy.sha256,'force',fy,'longitudinal_force',fx,'study_hash',job.study_hash);
decl.inherited_head=job.head(:); decl.parent=job.parent;
native=fullfile(folder,'run.mat'); learned=[];
if isfile(native)
    saved=load(native,'r','decl','elapsed','learned');assert(isequaln(saved.decl,decl));
    r=saved.r; elapsed=saved.elapsed; learned=saved.learned;
else
    if component
        weights=jsondecode(fileread(fullfile(fileparts(fileparts(out)),p.actor.file)));
        speedScales=[1.881673761666466,1.699603970490948,1.2589539053092853,.3114818980211695];
        scale=speedScales(c.speed_mps==[.8,1,1.25,2]);assert(isscalar(scale));
        learner=OnlineSteering(weights,p.learner,extractAfter(arm,"_"),c.noise_seed,c.speed_mps,scale,segments,ts);
        head=job.head(:);
        assert(numel(head)==65 && all(isfinite(head)) && norm(head-learner.theta0)<=p.learner.max_head_norm+1e-9);
        learner.theta=head; learner.heads=head;
        joint_learner(learner); cleanup=onCleanup(@()joint_learner([]));
    end
    started=tic;
    if isRL
        try
            r=joint_rl_runner(d.path,c.speed_mps,"variant",c.sensor,c.seed,init,ts,policy,struct(),ctx,plant,fx);
        catch ex
            msg=string(getReport(ex,'extended','hyperlinks','off'));
            if ~contains(lower(msg),"step size") && ~contains(lower(msg),"nonlinear iteration"),rethrow(ex);end
            r=struct('execution_status',"FAILED",'error',struct('message',msg), ...
                'termination',struct('logical_reason',"SIMULATION_EXCEPTION",'logical_time_s',NaN));
        end
    elseif fused
        old=p.old_error; pv=p.preview;
        cfg=struct('mode',"error",'arm',arm,'policy',policy,'sha256',release.policy.sha256, ...
            'cap',pv.max_alpha,'speed_low',pv.speed_low_mps,'speed_high',pv.speed_high_mps, ...
            'preview_samples',pv.preview_samples,'constant_fraction',p.half,'lead',2,'fraction',.8,'exit_s',6,'exit_mhe',true);
        cfg.trust=struct('alpha_initial',old.initial,'alpha_max',old.cap,'trust_window',old.window, ...
            'trust_weights',old.weights(:),'trust_threshold',old.threshold,'trust_eta',old.eta);
        cfg.approach=[Inf Inf];cfg.arc_in=cfg.approach;cfg.arc_out=cfg.approach;cfg.turn_out=cfg.approach;
        if size(segments,1)==17
            cfg.approach=[sg([2 10]).s0]-6;cfg.arc_in=[sg([5 13]).s0];cfg.arc_out=[sg([6 14]).s0];cfg.turn_out=[sg([9 17]).s0];
        end
        joint_fusion_runner('reset');
        r=joint_fusion_runner(d.path,c.speed_mps,"variant",c.sensor,c.seed,init,struct(),ts,ctx,shadow,pair,fx,cfg);
    else
        wave_mpc_runner('reset');
        r=wave_mpc_runner(d.path,c.speed_mps,"variant",c.sensor,c.seed,init,struct(),ts,ctx,shadow,pair,fx);
    end
    elapsed=toc(started);
    if component,learned=learner.record();end
    detail="";
    if isfield(r,'execution_status') && string(r.execution_status)=="FAILED" && isfield(r,'error')
        detail=string(r.error.message);
        if isfield(r.error,'cause_messages'),detail=strjoin([detail;r.error.cause_messages(:)]," ");end
        if ~contains(lower(detail),"step size") && ~contains(lower(detail),"nonlinear iteration")
            incident=[tempname(folder) '.mat'];save(incident,'r','decl','learned','-v7.3');
            error('PFCS:Joint:Implementation','%s; incident %s',detail,incident);
        end
    end
    tmp=fullfile(folder,'run.partial.mat');save(tmp,'r','d','decl','learned','elapsed','-v7.3');movefile(tmp,native);
end
s=struct('id',c.id,'arm',arm,'study_hash',job.study_hash,'policy_sha256',release.policy.sha256, ...
    'wall_s',elapsed,'execution_status',r.execution_status,'termination',r.termination.logical_reason, ...
    'logical_time_s',r.termination.logical_time_s,'known',false,'complete',false,'safe',false, ...
    'updates',0,'changed_steering_ticks',0,'eligible_ticks',0,'max_head_l2',0);
if component
    T=learned.ticks; changes=learned.updates;
    if isfield(r,'logs') && ~isempty(r.logs.truth.t) && isfinite(s.logical_time_s)
        T=T(T(:,1)<=s.logical_time_s+1e-8,:); changes=changes(changes(:,1)<=s.logical_time_s+1e-8,:);
    end
    writetable(array2table(T,'VariableNames',learned.columns),fullfile(folder,'learning.csv'));
    writetable(array2table(changes,'VariableNames',learned.update_columns),fullfile(folder,'updates.csv'));
    s.updates=size(changes,1);
    if ~isempty(T)
        s.eligible_ticks=nnz(T(:,5)>0 & T(:,4)>.5); s.max_head_l2=max(T(:,14));
        s.changed_steering_ticks=nnz(T(:,5)>0 & abs(T(:,8)-T(:,7))>1e-6);
    end
end
if ~isfield(r,'logs') || isempty(r.logs.truth.t)
    if isfield(r,'error'),s.error=r.error;end
    writeJson(folder,s);return
end
assert(r.meta.truth_isolation_wiring_verified);
tt=r.logs.truth.t(:); tr=r.logs.truth.values; e=r.logs.environment; et=e.t(:);
if numel(plant.time_s)>1, m=interp1(plant.time_s,plant.payload_kg,min(tt,ts));else,m=0;end
assert(max(abs(tr(:,43)-m))<1e-5 && max(abs(e.values(:,1)-c.speed_mps))<1e-8);
assert(max(abs(e.values(:,2)-interp1(fx(:,1),fx(:,2),min(et,fx(end,1)))))<1e-6);
assert(max(abs(e.values(:,3)-interp1(fy.time_s,fy.lateral_force_n,min(et,ts))))<1e-5);
s.initial_state=tr(1,1:18);s.initial_payload=tr(1,43);s.final_payload=tr(end,43);
assert(max(abs(r.meta.plant_summary.calpha0_n_per_rad(:)-actual.plant.Calpha0(:)))<1e-7);
label="RL";
if ~isRL
    info=pm1_meta(r);s.mpc_prior=info.nominal;
    assert(r.meta.controller_summary.frozen_before_plant_override && ~r.meta.controller_summary.runtime_truth_reads_allowed);
    label="D";if arm=="fixed",label="A";end
end
if component
    [ta,i]=unique(r.logs.applied.t(:),'last');used=ta<=s.logical_time_s+1e-8; ta=ta(used);i=i(used); u=r.logs.applied.values(i,1);
    % The final zero-crossing can end simulation between Update and Outputs.
    [present,at]=ismembertol(T(:,1),ta,1e-8,'DataScale',1);observed=T(present,:);at=at(present);
    assert(numel(at)>=numel(ta)-1 && ~isempty(at));
    s.issued_error_rad=max(abs(observed(:,12)-u(at)));assert(s.issued_error_rad<1e-10);
    if fused
        z=r.logs.authority;[tz,iz]=unique(z.t(:),'last');keep=tz<=s.logical_time_s+1e-8;z=z.values(iz(keep),:);
        assert(max(abs(z(:,5)-u))<1e-10);valid=z(:,14)>.5;
        s.mix_error_rad=max(abs((1-z(valid,7)).*z(valid,3)+z(valid,7).*z(valid,4)-z(valid,5)),[],'omitnan');
        assert(isempty(s.mix_error_rad) || s.mix_error_rad<1e-10);
        writetable(array2table([tz(keep),z],'VariableNames',cellstr(["time_s",continuous_trace_names()])),fullfile(folder,'authority.csv'));
    end
end
stats=unified_analyze(r,d,label,elapsed,1,folder,[]);s.known=true;
s.complete=logical(stats.path_completed);s.faults=stats.fault_count;s.fallback=stats.fallback_count;
s.violations=[stats.command_angle_violations,stats.command_rate_violations,stats.physical_angle_violations,stats.physical_rate_violations];
s.safe=s.complete && strcmp(stats.outcome,'SUCCESS') && ~any([s.faults,s.fallback,s.violations]);
writeJson(folder,s);
end
function writeJson(folder,s)
file=fullfile(folder,'result.json');tmp=[file '.tmp'];fid=fopen(tmp,'w');g=onCleanup(@()fclose(fid));
fwrite(fid,jsonencode(s),'char');clear g;movefile(tmp,file,'f');
end
