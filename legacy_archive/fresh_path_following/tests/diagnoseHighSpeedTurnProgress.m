function report=diagnoseHighSpeedTurnProgress(action,sourceDir)
%DIAGNOSEHIGHSPEEDTURNPROGRESS Bounded diagnostics for the approved case.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'src'));
validating=false;
if nargin>0
    assert(nargin==2);
    if string(action)=="local_validation"
        report=validateLocalPlant(root,sourceDir); return;
    end
    if string(action)=="boundary"
        report=inspectBoundary(root,sourceDir); return;
    end
    assert(string(action)=="validate_fix");
    localAudit=pfcs_result_lifecycle('inspect',fileparts(sourceDir),sourceDir);
    assert(localAudit.manifest_verified);
    local=load(fullfile(sourceDir,'report.mat'),'report'); assert(local.report.passed);
    validating=true;
end
source=fullfile(root,'results','fixed_prediction_weight_validation','review_20260910_212950_321');
audit=pfcs_result_lifecycle('inspect',fileparts(source),source); assert(audit.manifest_verified);
d=load(fullfile(source,'predeclared.mat'),'declaration'); declaration=d.declaration;
before=hashSources(root,declaration.protected_sources.path);
if validating
    assert(isequal(before,local.report.source_hashes));
    changed=before.sha256~=declaration.protected_sources.sha256;
    assert(nnz(changed)==1 && endsWith(before.path(changed),'plant_known_18state_sfun.m'));
else
    assert(isequal(before,declaration.protected_sources));
end
scenario=declaration.scenarios{6}; a=scenario.row;
assert(a.path_id=="turn_left_R52" && a.speed_mps==2);
c=declaration.candidate_table;
weights=table2struct(removevars(c(c.candidate=="heading_motion",:),'candidate'));
context=struct('tuning_set_id',"PAPER_MODEL_WEIGHT_ONLY_20260910", ...
    'candidate_id',"heading_motion",'phase',"NOMINAL_CANDIDATE",'weights',weights);
resultRoot=fullfile(root,'results','high_speed_turn_diagnosis');
if ~isfolder(resultRoot), mkdir(resultRoot); end
out=fullfile(resultRoot,['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
identity=struct('purpose','BOUNDED_HIGH_SPEED_LEFT_TURN_PROGRESS','conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out,identity);
leaseCleanup=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
wallLimit=180; progress=struct([]); timedOut=false;
declaration.diagnostic_wall_limit_s=wallLimit;
declaration.repair_validation=validating;
if validating
    declaration.local_validation_source=sourceDir;
    declaration.common_prefix_position_tolerance_m=1e-4;
    declaration.common_prefix_angle_tolerance_rad=1e-5;
    declaration.common_prefix_command_tolerance_rad=1e-5;
    declaration.accepted_state_bound_tolerance_rad=1e-10;
    declaration.requested_final_time_tolerance_s=1e-8;
end
declaration.diagnostic_entry_source=fileread([mfilename('fullpath') '.m']);
guard('declaration.mat'); save(fullfile(out,'declaration.mat'),'declaration','scenario','context');
fixed_mpc_scenario_runner('reset');
harnessCleanup=onCleanup(@() fixed_mpc_scenario_runner('reset'));
wallClock=tic;
watchdog=timer('ExecutionMode','fixedSpacing','Period',5,'TimerFcn',@observe,'BusyMode','drop');
timerCleanup=onCleanup(@() dispose(watchdog));
start(watchdog);
run=fixed_mpc_scenario_runner(scenario.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
    a.random_seed,struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad), ...
    struct('rhoCalpha',a.rho_calpha),a.requested_duration_s,context);
dispose(watchdog); clear timerCleanup;
wallSeconds=toc(wallClock);
guard('raw.mat'); save(fullfile(out,'raw.mat'),'run','progress','timedOut','wallSeconds','-v7.3');
assert(string(run.execution_status)=="COMPLETED",'Retained raw run contains simulation exception.');
after=hashSources(root,before.path); assert(isequal(before,after));
metrics=pfcs_metrics(run); series=pfcs_performance_series(run,metrics);
t=run.logs.truth.t; truth=run.logs.truth.values;
ct=series.controller;
last=truth(end,:);
step=diff(t); positive=step(step>0);
stats=struct('wall_seconds',wallSeconds,'timed_out',timedOut, ...
    'simulation_final_time_s',run.termination.simulation_final_time_s, ...
    'requested_time_s',a.requested_duration_s,'logical_reason',run.termination.logical_reason, ...
    'logical_time_s',run.termination.logical_time_s,'truth_samples',numel(t), ...
    'minimum_positive_logged_step_s',min(positive),'last_angle_deg',rad2deg(last(7)), ...
    'last_rate_deg_s',rad2deg(last(8)),'last_hysteresis_deg',rad2deg(last(34)), ...
    'last_ey_m',ct.ey_truth_m(end),'last_command_deg',rad2deg(ct.delta_cmd_rad(end)), ...
    'qp_success_fraction',mean(ct.exitflag==1),'fallback_count',sum(ct.fallback_code~=0), ...
    'plant_valid_last',last(31),'plant_residual_last',last(32), ...
    'protected_sources_unchanged',true,'conclusion_allowed',false);
report=struct('directory',out,'stats',stats,'metrics',metrics,'series',series, ...
    'source',source,'source_hashes',after,'progress',progress,'conclusion_allowed',false);
if validating
    old=load(fullfile(local.report.source,'raw.mat'),'run');
    oldReport=load(fullfile(local.report.source,'report.mat'),'report');
    oldSeries=oldReport.report.series;
    common=oldSeries.controller.t_s;
    common=common(common<=min(ct.t_s(end),9.2)+1e-10);
    oldY=interp1(old.run.logs.truth.t,old.run.logs.truth.values,common,'linear');
    newY=interp1(t,truth,common,'linear');
    oldU=interp1(oldSeries.controller.t_s,oldSeries.controller.delta_cmd_rad,common,'previous');
    newU=interp1(ct.t_s,ct.delta_cmd_rad,common,'previous');
    positionError=max(abs(newY(:,1:2)-oldY(:,1:2)),[],'all');
    angleError=max(abs(newY(:,[3 7 8])-oldY(:,[3 7 8])),[],'all');
    commandError=max(abs(newU-oldU));
    p=init_pfcs18_params(); p=p.plant;
    cfg=run.meta.controller_summary; oldCfg=old.run.meta.controller_summary;
    checks=struct('local_checks_passed',true, ...
        'completed_requested_time',~timedOut && abs(t(end)-a.requested_duration_s)<=1e-8, ...
        'path_end_reached',string(run.termination.logical_reason)=="PATH_END_REACHED", ...
        'all_logged_plant_valid',all(truth(:,31)==1), ...
        'physical_limits_pass',all(abs(truth(:,7))<=p.deltaMax+1e-10) && ...
            all(abs(truth(:,8))<=p.deltaRateMax+1e-10), ...
        'all_scored_qp_success_no_fallback',all(ct.exitflag==1) && all(ct.fallback_code==0), ...
        'common_prefix_complete',abs(common(end)-9.2)<1e-8, ...
        'common_prefix_position_equivalent',positionError<=declaration.common_prefix_position_tolerance_m, ...
        'common_prefix_angles_equivalent',angleError<=declaration.common_prefix_angle_tolerance_rad, ...
        'common_prefix_command_equivalent',commandError<=declaration.common_prefix_command_tolerance_rad, ...
        'same_controller_config',string(cfg.controller_config_hash)==string(oldCfg.controller_config_hash), ...
        'same_initial_snapshot',string(cfg.initial_parameter_snapshot_sha256)==string(oldCfg.initial_parameter_snapshot_sha256), ...
        'truth_isolation',run.meta.truth_isolation_wiring_verified && ...
            ~cfg.runtime_truth_reads_allowed && ~cfg.runtime_plant_parameter_reads_allowed);
    report.validation=struct('checks',checks,'passed',all(structfun(@(x)logical(x),checks)), ...
        'common_prefix_position_max_difference_m',positionError, ...
        'common_prefix_angle_rate_max_difference',angleError, ...
        'common_prefix_command_max_difference_rad',commandError, ...
        'local_source',sourceDir,'old_source',local.report.source, ...
        'changed_runtime_source',before.path(changed));
    disp(jsonencode(report.validation));
end
guard('report.mat'); save(fullfile(out,'report.mat'),'report','-v7.3');
guard('summary.csv'); writetable(struct2table(stats),fullfile(out,'summary.csv'));
fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 10 7]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile; plot(series.reference.x_m,series.reference.y_m,'k--','LineWidth',1.1); hold on;
plot(series.truth.control_point_x_m,series.truth.control_point_y_m,'Color',[0 .32 .7],'LineWidth',1.3);
axis equal; xlabel('X (m)'); ylabel('Y (m)'); legend('Reference','Available trajectory','Location','best'); style(ax);
ax=nexttile; plot(ct.t_s,ct.ey_truth_m,'Color',[0 .32 .7],'LineWidth',1.3); yline(0,'k:');
xlabel('Time (s)'); ylabel('e_y (m)'); style(ax);
ax=nexttile; stairs(ct.t_s,rad2deg(ct.delta_cmd_rad),'k--','LineWidth',1); hold on;
plot(series.truth.t_s,rad2deg(series.truth.delta_rad),'Color',[0 .32 .7],'LineWidth',1.3);
yline(-33,':'); yline(33,':'); xlabel('Time (s)'); ylabel('Steering (deg)');
legend('Command','Actual','Location','best'); style(ax);
ax=nexttile; plot(series.truth.t_s,rad2deg(series.truth.delta_dot_rad_s),'Color',[0 .32 .7],'LineWidth',1.3);
yline(-16,'k:'); yline(16,'k:'); xlabel('Time (s)'); ylabel('Actual rate (deg/s)'); style(ax);
sgtitle(sprintf('High-speed left turn, 2.0 m/s | tracking interval to %.3f s',ct.t_s(end)));
guard('available_tracking.png'); exportgraphics(fig,fullfile(out,'available_tracking.png'),'Resolution',450); close(fig);
pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit=pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(out); disp(jsonencode(stats));
    function observe(~,~)
        models=find_system('SearchDepth',0,'Type','block_diagram');
        models=models(startsWith(string(models),'PFCS_FMPSR_'));
        if numel(models)~=1, return; end
        model=models{1};
        point=struct('wall_s',toc(wallClock),'simulation_s',get_param(model,'SimulationTime'), ...
            'truth',nan(1,43),'controller',nan(1,30),'state',nan(1,18),'read_error',"");
        try
            plantBlock=get_param([model '/Plant'],'RuntimeObject');
            controlBlock=get_param([model '/Controller'],'RuntimeObject');
            point.truth=plantBlock.OutputPort(1).Data(:)';
            point.controller=controlBlock.OutputPort(2).Data(:)';
            point.state=plantBlock.ContStates.Data(:)';
        catch exception
            point.read_error=string(exception.message);
        end
        progress=[progress;point];
        guard('progress.mat'); save(fullfile(out,'progress.mat'),'progress');
        disp(jsonencode(struct('wall_s',point.wall_s,'simulation_s',point.simulation_s, ...
            'delta_deg',rad2deg(point.truth(7)),'rate_deg_s',rad2deg(point.truth(8)), ...
            'ey_feedback_m',point.controller(1),'exitflag',point.controller(7),'read_error',point.read_error)));
        if point.wall_s>=wallLimit
            timedOut=true; set_param(model,'SimulationCommand','stop');
        end
    end
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
end

function report=validateLocalPlant(root,sourceDir)
% Exercise the actual S-function, not a copied actuator implementation.
resultRoot=fullfile(root,'results','high_speed_turn_diagnosis');
audit=pfcs_result_lifecycle('inspect',resultRoot,sourceDir); assert(audit.manifest_verified);
d=load(fullfile(sourceDir,'raw.mat'),'run');
old=load(fullfile(sourceDir,'report.mat'),'report');
before=hashSources(root,old.report.source_hashes.path);
changed=before.sha256~=old.report.source_hashes.sha256;
assert(nnz(changed)==1 && endsWith(before.path(changed),'plant_known_18state_sfun.m'));
base=init_pfcs18_params(); p=base.plant;
p.massModel.time=0; p.massModel.payload=min(p.massModel.payload(:));
p.Calpha0=1.1*p.Calpha0;
props=pfcs_mass_properties(p.massModel,0);
for name={'m','lf','lr','hG','Iz'}, p.(name{1})=props.(name{1}); end
v=d.run.logs.truth.values(end,:);
stopped=[v(1:6) v(9:12) v(13:16) v(7:8) v(34:35)]';
out=fullfile(resultRoot,['local_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','ACTUAL_PLANT_LOCAL_INTEGRATION_VALIDATION','conclusion_allowed',false));
leaseCleanup=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
criteria=struct('wall_limit_s',30,'bound_tolerance_rad',1e-10, ...
    'interior_analytic_tolerance',2e-6,'final_time_tolerance_s',1e-8, ...
    'release_check','Leave original signed rate boundary and enter its interior', ...
    'require_all_plant_valid',true,'solver','ode15s','max_step',0.01, ...
    'rel_tol',1e-6,'abs_tol',1e-8);
report=struct('directory',out,'source',sourceDir,'criteria',criteria, ...
    'source_hashes',before,'cases',struct([]),'passed',false,'conclusion_allowed',false);
report.entry_source=fileread([mfilename('fullpath') '.m']);
guard('predeclared.mat'); save(fullfile(out,'predeclared.mat'),'report');
names=["interior","negative_rate_release","positive_rate_release"];
for k=1:numel(names)
    p.x0=stopped;
    if k==1
        p.x0(15:17)=0; command=deg2rad(3); duration=0.05;
    else
        sg=2*k-5; p.x0(15:17)=sg*abs(stopped(15:17));
        command=-sg*deg2rad(10); duration=0.6;
    end
    model=['PFCS_RATE_LOCAL_' char(names(k))]; new_system(model);
    modelCleanup=onCleanup(@() bdclose(model));
    mw=get_param(model,'ModelWorkspace'); assignin(mw,'p',p);
    set_param(model,'SolverType','Variable-step','Solver','ode15s', ...
        'MaxStep','0.01','RelTol','1e-6','AbsTol','1e-8', ...
        'ReturnWorkspaceOutputs','on','SignalLogging','off','StopTime',num2str(duration,17));
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
        [model '/Plant'],'FunctionName','plant_known_18state_sfun','Parameters','p');
    add_block('simulink/Sources/Constant',[model '/Command'],'Value',num2str(command,17));
    env=[2 0 0 0 0 0 base.environment.mu_x base.environment.mu_y];
    add_block('simulink/Sources/Constant',[model '/Environment'],'Value',mat2str(env,17));
    add_block('simulink/Sinks/To Workspace',[model '/Truth'],'VariableName','truth', ...
        'SaveFormat','Structure With Time','MaxDataPoints','inf','Decimation','1');
    add_line(model,'Command/1','Plant/1'); add_line(model,'Environment/1','Plant/2');
    add_line(model,'Plant/1','Truth/1');
    wall=tic; timedOut=false;
    watchdog=timer('ExecutionMode','fixedSpacing','Period',1,'TimerFcn',@stopLocal,'BusyMode','drop');
    timerCleanup=onCleanup(@() dispose(watchdog)); start(watchdog);
    output=sim(model); dispose(watchdog); clear timerCleanup;
    wallSeconds=toc(wall); truth=output.get('truth'); t=truth.time; y=truth.signals.values;
    analyticError=NaN;
    if k==1
        A=[0 1 0; -p.steerWn^2 -2*p.steerZeta*p.steerWn p.steerWn^2;0 0 -p.hysteresisRate];
        b=[0;0;p.hysteresisRate*(command-p.hysteresisHalfWidth)];
        exact=zeros(numel(t),3);
        for j=1:numel(t)
            z=expm([A b;zeros(1,4)]*t(j))*[p.x0(15:17);1]; exact(j,:)=z(1:3)';
        end
        analyticError=max(abs(y(:,[7 8 34])-exact),[],'all');
    end
    finalReached=abs(t(end)-duration)<=criteria.final_time_tolerance_s;
    valid=all(y(:,31)==1);
    limits=all(abs(y(:,7))<=p.deltaMax+criteria.bound_tolerance_rad) && ...
        all(abs(y(:,8))<=p.deltaRateMax+criteria.bound_tolerance_rad);
    % Release means leaving the initial signed boundary, not requiring the
    % reversing actuator to remain away from BOTH limits at the final time.
    released=k==1 || (sg*y(end,8)<p.deltaRateMax-1e-3 && ...
        any(abs(y(:,8))<p.deltaRateMax-1e-3));
    passed=~timedOut && finalReached && valid && limits && released && ...
        (k~=1 || analyticError<=criteria.interior_analytic_tolerance);
    item=struct('name',names(k),'wall_seconds',wallSeconds,'final_time_s',t(end), ...
        'timed_out',timedOut,'all_valid',valid,'physical_limits_pass',limits, ...
        'released',released,'analytic_max_error',analyticError,'passed',passed);
    report.cases=[report.cases;item];
    guard(char(names(k)+".mat")); save(fullfile(out,names(k)+".mat"),'truth','p','command','item');
    disp(jsonencode(item)); clear modelCleanup;
    if ~passed, break; end
end
assert(isequal(before,hashSources(root,before.path)));
report.passed=numel(report.cases)==3 && all([report.cases.passed]);
guard('report.mat'); save(fullfile(out,'report.mat'),'report');
guard('summary.csv'); writetable(struct2table(report.cases),fullfile(out,'summary.csv'));
pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit=pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(out); disp(report.passed);
    function stopLocal(~,~)
        if toc(wall)>=criteria.wall_limit_s
            timedOut=true; set_param(model,'SimulationCommand','stop');
        end
    end
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
end

function dispose(t)
if ~isempty(t) && isvalid(t), stop(t); delete(t); end
end

function style(ax)
set(ax,'FontName','Times New Roman','FontSize',11,'Box','on'); grid(ax,'on');
end

function tbl=hashSources(root,paths)
sha=strings(size(paths));
for k=1:numel(paths)
    f=fopen(fullfile(root,paths(k)),'rb'); assert(f>=0);
    cleanup=onCleanup(@() fclose(f)); data=fread(f,Inf,'*uint8'); clear cleanup;
    md=java.security.MessageDigest.getInstance('SHA-256'); md.update(data);
    sha(k)=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
tbl=table(paths,sha,'VariableNames',{'path','sha256'});
end

function report=inspectBoundary(root,sourceDir)
% Saved-data algebraic probe only; no new Plant or controller integration.
resultRoot=fullfile(root,'results','high_speed_turn_diagnosis');
audit=pfcs_result_lifecycle('inspect',resultRoot,sourceDir); assert(audit.manifest_verified);
d=load(fullfile(sourceDir,'raw.mat'),'run','progress'); run=d.run;
r=load(fullfile(sourceDir,'report.mat'),'report');
after=hashSources(root,r.report.source_hashes.path); assert(isequal(after,r.report.source_hashes));
base=init_pfcs18_params(); p=base.plant;
truth=run.logs.truth.values; t=run.logs.truth.t;
last=truth(end,:); delta=last(7); zh=last(34);
assert(abs(delta)<p.deltaMax-0.1,'Probe assumes angle limit inactive.');
threshold=-p.deltaRateMax+p.projectionTolerance;
offset=[-1e-8;-1e-11;0;1e-11;1e-8]; rawRate=threshold+offset;
clippedRate=min(max(rawRate,-p.deltaRateMax),p.deltaRateMax);
free=p.steerWn^2*(zh-delta)-2*p.steerZeta*p.steerWn*clippedRate;
limited=free;
limited(clippedRate<=threshold & free<0)=0;
validRate=abs(rawRate)<=p.deltaRateMax+p.projectionTolerance;
probe=table(offset,rawRate,free,limited,validRate,'VariableNames', ...
    {'offset_from_switch_rad_s','raw_rate_rad_s','free_acceleration_rad_s2', ...
    'limited_acceleration_rad_s2','raw_rate_validity'});
psi=truth(:,3); offsetX=run.refCfg.controlPointX-truth(:,40);
xc=truth(:,1)+offsetX.*cos(psi)-run.refCfg.controlPointY.*sin(psi);
yc=truth(:,2)+offsetX.*sin(psi)+run.refCfg.controlPointY.*cos(psi);
state=[];
% Reuse the normal controller-time error sequence, then append the actual stop state.
ct=r.report.series.controller.t_s;
sampled=interp1(t,truth,ct,'linear');
for k=1:numel(ct)
    ps=sampled(k,3); ox=run.refCfg.controlPointX-sampled(k,40);
    x=sampled(k,1)+ox*cos(ps)-run.refCfg.controlPointY*sin(ps);
    y=sampled(k,2)+ox*sin(ps)+run.refCfg.controlPointY*cos(ps);
    [~,state]=reference_error(run.path,[x y ps],sampled(k,4),state,run.refCfg);
end
[endpoint,~]=reference_error(run.path,[xc(end) yc(end) psi(end)],last(4),state,run.refCfg);
progress=d.progress; useful=find([progress.simulation_s]>9.398,1);
wallSpan=progress(end).wall_s-progress(useful).wall_s;
simulationSpan=progress(end).simulation_s-progress(useful).simulation_s;
step=diff(t); near=t(2:end)>=9.39827 & step>0;
stats=struct('stop_time_s',t(end),'last_control_time_s',ct(end), ...
    'last_control_ey_m',r.report.series.controller.ey_truth_m(end), ...
    'stop_time_ey_m',endpoint.ey,'stop_time_ref_valid',endpoint.refValid, ...
    'wall_span_s',wallSpan,'simulation_span_s',simulationSpan, ...
    'median_near_boundary_logged_step_s',median(step(near)), ...
    'free_acceleration_at_stop_rad_s2',p.steerWn^2*(zh-delta)-2*p.steerZeta*p.steerWn*last(8), ...
    'local_smooth_branch_rate_slope',-2*p.steerZeta*p.steerWn, ...
    'cross_boundary_difference_quotient',(limited(4)-limited(2))/(2e-11), ...
    'full_plant_jacobian_tested',false,'solver_rejected_steps_measured',false, ...
    'runtime_sources_unchanged',true,'conclusion_allowed',false);
out=fullfile(resultRoot,['boundary_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','SAVED_RATE_BOUNDARY_ALGEBRAIC_PROBE','conclusion_allowed',false));
cleanup=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
report=struct('source_directory',sourceDir,'directory',out,'stats',stats,'probe',probe, ...
    'endpoint',endpoint,'source_hashes',after,'entry_source',fileread([mfilename('fullpath') '.m']));
guard('boundary.mat'); save(fullfile(out,'boundary.mat'),'report');
guard('boundary_probe.csv'); writetable(probe,fullfile(out,'boundary_probe.csv'));
guard('boundary_summary.csv'); writetable(struct2table(stats),fullfile(out,'boundary_summary.csv'));
fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 10 7]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
s=r.report.series;
ax=nexttile; plot(s.reference.x_m,s.reference.y_m,'k--','LineWidth',1.1); hold on;
plot(xc,yc,'Color',[0 .32 .7],'LineWidth',1.3); plot(xc(end),yc(end),'ro','MarkerFaceColor','r');
axis equal; xlabel('X (m)'); ylabel('Y (m)'); legend('Reference','Available trajectory','Stopped','Location','best'); style(ax);
ax=nexttile; plot([ct;t(end)],[s.controller.ey_truth_m;endpoint.ey],'Color',[0 .32 .7],'LineWidth',1.3); hold on;
plot(t(end),endpoint.ey,'ro','MarkerFaceColor','r'); yline(0,'k:'); xlabel('Time (s)'); ylabel('e_y (m)'); style(ax);
ax=nexttile; stairs([ct;t(end)],rad2deg([s.controller.delta_cmd_rad;s.controller.delta_cmd_rad(end)]),'k--','LineWidth',1); hold on;
plot(t,rad2deg(truth(:,7)),'Color',[0 .32 .7],'LineWidth',1.3); xlabel('Time (s)'); ylabel('Steering (deg)');
legend('Held command','Actual','Location','best'); style(ax);
ax=nexttile; plot(t,rad2deg(truth(:,8)),'Color',[0 .32 .7],'LineWidth',1.3); hold on;
plot(t(end),rad2deg(last(8)),'ro','MarkerFaceColor','r'); yline(-16,'k:'); yline(16,'k:');
xlabel('Time (s)'); ylabel('Actual rate (deg/s)'); style(ax);
sgtitle(sprintf('High-speed left turn | actual stop at %.6f s | incomplete trajectory',t(end)));
guard('tracking_to_stop.png'); exportgraphics(fig,fullfile(out,'tracking_to_stop.png'),'Resolution',450); close(fig);
pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit=pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(out); disp(jsonencode(stats)); disp(jsonencode(probe));
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
end
