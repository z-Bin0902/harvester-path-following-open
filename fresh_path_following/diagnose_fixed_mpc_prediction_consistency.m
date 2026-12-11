function report = diagnose_fixed_mpc_prediction_consistency()
%DIAGNOSE_FIXED_MPC_PREDICTION_CONSISTENCY Analysis-only sealed-data replay.
% No Plant simulation, controller retuning, or writes to source evidence.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
sourceRoot=fullfile(root,'results','fixed_mpc_path_speed_matrix');
source=fullfile(sourceRoot,'run_20260826_175936_888');
before=pfcs_result_lifecycle('inspect',sourceRoot,source);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
manifest=readtable(fullfile(source,'predeclared_scenario_manifest.csv'),'TextType','string');
provenance=readtable(fullfile(source,'code_provenance.csv'),'TextType','string');
provenance.current_sha256=strings(height(provenance),1);
for k=1:height(provenance),provenance.current_sha256(k)=fileHash(provenance.path(k));end
provenance.matches_recorded=provenance.current_sha256==provenance.sha256;
% The nominal initializer is NOT called: use the numeric snapshot stored in
% each original run. Record historical source differences without hiding them.
required=["src/controller_core_step.m","src/controller_sfun.m", ...
    "src/controller_config.m","src/controller_linearize.m", ...
    "src/controller_terminal_weight.m","src/reference_error.m", ...
    "src/reference_path_eval.m","src/plant_known_18state_sfun.m","src/sensor_sfun.m"];
assert(all(provenance.matches_recorded(ismember(provenance.relative_path,required))));
codeFiles=["controller_core_step","controller_config","controller_preprocess", ...
    "controller_nl_dynamics","controller_linearize","controller_discretize", ...
    "controller_qp","controller_terminal_weight","controller_warm_start", ...
    "sensor_config","sensor_synchronizer","sensor_measurement_model", ...
    "sensor_provenance_reconstruct","sensor_synchronizer_rebuild", ...
    "reference_error","reference_preview","reference_path_eval", ...
    "pfcs_metrics","pfcs_performance_series"];
codePaths=strings(numel(codeFiles),1); hashes=codePaths;
for k=1:numel(codeFiles),codePaths(k)=string(which(codeFiles(k)));hashes(k)=fileHash(codePaths(k));end
resultRoot=fullfile(root,'results','fixed_mpc_prediction_diagnosis');
if ~isfolder(resultRoot),mkdir(resultRoot);end
directory=fullfile(resultRoot,char("run_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"FIXED_PREDICTION_DIAGNOSIS_V1", ...
    'source',string(source),'source_sha256',before.content_tree_sha256, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'replay_action_tolerance_rad',1e-6,'sensor_rebuild_tolerance',1e-12, ...
    'one_step_seconds',0.2,'nonlinear_rk4_steps',40, ...
    'truth_usage',"ANALYSIS_ONLY_NO_PLANT_OR_CONTROLLER_FEEDBACK_MUTATION");
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
guard=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
ccfg=controller_config(); fingerprint=pfcs_controller_config_fingerprint(ccfg);
ccfg.captureQpSnapshots=true; % in-memory diagnostic output only
rows=table(); data=cell(height(manifest),1); longRows=table();
for j=1:height(manifest)
    loaded=load(fullfile(source,'scenarios',manifest.scenario_id(j),'raw_scenario_record.mat'),'record');
    run=loaded.record.run; c=run.logs.controller.values; t=run.logs.controller.t(:);
    assert(string(run.meta.controller_summary.controller_config_hash)==string(fingerprint.controller_config_hash));
    scfg=sensor_config(run.config.sensor_profile); nom=savedNominal(run);
    [streams,~]=sensor_provenance_reconstruct(run.logs.provenance,scfg);
    rebuilt=sensor_synchronizer_rebuild(streams,run.logs.sensor.t,scfg);
    rebuildResidual=abs(rebuilt-run.logs.sensor.values);
    rebuildError=max(rebuildResidual,[],'all');
    % A failed diagnostic is a finding, not permission to replace the input.
    % Preserve its original threshold and continue replaying recorded Sensor/1.
    s=sampleLog(run.logs.sensor,t,'previous'); tr=sampleLog(run.logs.truth,t,'linear');
    applied=sampleLog(run.logs.applied,t,'previous');
    assert(max(abs(applied(:,1)-c(:,13)))<1e-12);
    assert(max(abs(diff(t)-ccfg.Ts))<1e-9);
    n=numel(t); cp=tr(:,1:2)+(run.refCfg.controlPointX-tr(:,40)).*[cos(tr(:,3)),sin(tr(:,3))];
    vyRef=tr(:,5)+(scfg.xRef-tr(:,40)).*tr(:,6);
    stateErrors=[s(:,2:3)-cp,wrap(s(:,4)-tr(:,3)),s(:,5)-tr(:,4), ...
        s(:,6)-vyRef,s(:,7)-tr(:,6),s(:,8)-tr(:,7)];
    measuredRate=[0;diff(s(:,8))/ccfg.Ts];
    xTruth=zeros(n,6); truthState=[]; fbState=[]; referenceReplay=zeros(n,5);
    for k=1:n
        [r,truthState]=reference_error(run.path,[cp(k,:),tr(k,3)],tr(k,4),truthState,run.refCfg);
        xTruth(k,:)=[r.ey,r.ePsi,tr(k,5:8)];
        [r,fbState]=reference_error(run.path,s(k,2:4),s(k,5),fbState,run.refCfg);
        referenceReplay(k,:)=[r.ey,r.ePsi,r.sStar,r.kappaRef,r.refValid];
    end
    referenceReplayError=max(abs(referenceReplay-c(:,1:5)),[],'all');
    assert(referenceReplayError<1e-8);
    xFeedback=[c(:,1:2),s(:,6:8),measuredRate];
    qpPrediction=nan(n,6); nonlinearTrue=qpPrediction; nonlinearFeedback=qpPrediction;
    actuatorTrue=nan(n,2); replayU=zeros(n,1); slack=nan(n,3); mem=[];
    trueKinematics=nan(n,2); modelKinematics=trueKinematics;
    integrationCheck=zeros(n,1); curvatureProgressError=nan(n,1);
    for k=1:n
        prev=reference_preview(run.path,c(k,3),s(k,5),ccfg.Np,run.refCfg);
        fb=struct('e_y',c(k,1),'e_psi',c(k,2),'vy',s(k,6),'r',s(k,7), ...
            'delta',s(k,8),'deltaDot',measuredRate(k),'vx',s(k,5), ...
            'kappaPrev',prev.kappa,'enable',c(k,5)>0.5 && s(k,1)>0.5);
        [replayU(k),out,mem]=controller_core_step(fb,nom.modelGain,mem,nom,ccfg);
        if isfield(out,'qpSnapshot') && out.qpSnapshot.success
            q=out.qpSnapshot; prediction=q.c0+q.Gu*q.U;
            qpPrediction(k,:)=prediction(1:6).'; slack(k,:)=out.slack.';
        end
        if k==n || ~fb.enable || c(k+1,5)<0.5,continue;end
        nonlinearTrue(k,:)=rkPredict(xTruth(k,:).',c(k,13),c(k,4),tr(k,4),nom,ccfg,40).';
        nonlinearFeedback(k,:)=rkPredict(xFeedback(k,:).',c(k,13),c(k,4),s(k,5),nom,ccfg,40).';
        if mod(k,25)==1
            fine=rkPredict(xTruth(k,:).',c(k,13),c(k,4),tr(k,4),nom,ccfg,80);
            integrationCheck(k)=max(abs(fine-nonlinearTrue(k,:).'));
        end
        A=[0,1;-nom.steerWn^2,-2*nom.steerZeta*nom.steerWn];
        M=expm([A,[0;nom.steerWn^2];zeros(1,3)]*ccfg.Ts);
        actuatorTrue(k,:)=(M(1:2,1:2)*tr(k,7:8).'+M(1:2,3)*c(k,13)).';
        dx=controller_nl_dynamics(xTruth(k,:).',c(k,13),c(k,4),nom.modelGain,tr(k,4),nom,ccfg);
        modelKinematics(k,:)=dx(1:2).';
        vcp=tr(k,5)+nom.lc*tr(k,6); e=xTruth(k,2); kap=c(k,4);
        trueKinematics(k,:)=[tr(k,4)*sin(e)+vcp*cos(e), ...
            tr(k,6)-kap*(tr(k,4)*cos(e)-vcp*sin(e))/(1-kap*xTruth(k,1))];
        curvatureProgressError(k)=(c(k+1,3)-c(k,3))-s(k,5)*ccfg.Ts;
    end
    replayError=max(abs(replayU-c(:,13))); assert(replayError<identity.replay_action_tolerance_rad);
    assert(max(integrationCheck)<1e-5);
    mask=c(:,5)>0.5 & c(:,11)>0.5 & t>=loaded.record.metrics.scoring_start_time_s-1e-9 ...
        & t<=loaded.record.metrics.scoring_end_time_s+1e-9;
    pair=mask & [mask(2:end);false]; nextTruth=[xTruth(2:end,:);nan(1,6)];
    qpError=qpPrediction-nextTruth; nlTrueError=nonlinearTrue-nextTruth;
    nlFeedbackError=nonlinearFeedback-nextTruth;
    rateError=measuredRate-tr(:,8); cmdRate=[c(1,13);diff(c(:,13))]/ccfg.Ts;
    lim=run.analysis_meta; shaping=c(:,13)-tr(:,34);
    cmdSat=abs(c(:,13))>=lim.uMax-1e-6;
    cmdSlew=abs(cmdRate)>=lim.rateMax-1e-6;
    actualSat=abs(tr(:,7))>=lim.deltaPhysicalMax-1e-6;
    actualSlew=abs(tr(:,8))>=lim.physicalRateMax-1e-6;
    tyre=max(hypot(tr(:,21:24),tr(:,25:28))./(min(lim.mu_x,lim.mu_y)*tr(:,17:20)),[],2);
    curve=mask & abs(c(:,4))>0.01;
    firstCurve=find(curve,1); firstNl=find(mask & c(:,6)>0.5,1);
    kinError=modelKinematics-trueKinematics;
    row=struct('path',manifest.path_library_name(j),'speed_mps',manifest.speed_mps(j), ...
        'completed',run.termination.path_end_reached,'termination',string(run.termination.logical_reason), ...
        'ey_rmse_m',loaded.record.metrics.tracking_true_ey_rmse_m, ...
        'sensor_rebuild_max',rebuildError, ...
        'sensor_rebuild_pass_all',rebuildError<1e-12, ...
        'sensor_rebuild_scored_max',max(rebuildResidual(mask,:),[],'all'), ...
        'stale_sensor_ticks_all',sum(s(:,12)>1e-9), ...
        'stale_sensor_ticks_scored',sum(s(mask,12)>1e-9), ...
        'sensor_pose_max_m',max(abs(stateErrors(mask,1:2)),[],'all'), ...
        'sensor_heading_max_deg',rad2deg(max(abs(stateErrors(mask,3)))), ...
        'sensor_velocity_max_mps',max(abs(stateErrors(mask,4:5)),[],'all'), ...
        'sensor_yaw_rate_max_deg_s',rad2deg(max(abs(stateErrors(mask,6)))), ...
        'sensor_steering_max_deg',rad2deg(max(abs(stateErrors(mask,7)))), ...
        'feedback_ey_max_m',max(abs(c(mask,1)-xTruth(mask,1))), ...
        'feedback_epsi_max_deg',rad2deg(max(abs(wrap(c(mask,2)-xTruth(mask,2))))), ...
        'rate_estimate_rmse_deg_s',rad2deg(rms(rateError(mask))), ...
        'rate_estimate_peak_deg_s',rad2deg(max(abs(rateError(mask)))),'replay_command_max_rad',replayError, ...
        'qp_next_ey_rmse_m',rms(qpError(pair,1)), ...
        'qp_next_yaw_rate_rmse_deg_s',rad2deg(rms(qpError(pair,4))), ...
        'qp_next_delta_rmse_deg',rad2deg(rms(qpError(pair,5))), ...
        'nl_true_next_ey_rmse_m',rms(nlTrueError(pair,1)), ...
        'nl_true_next_yaw_rate_rmse_deg_s',rad2deg(rms(nlTrueError(pair,4))), ...
        'nl_true_next_delta_rmse_deg',rad2deg(rms(nlTrueError(pair,5))), ...
        'nl_feedback_next_delta_rmse_deg',rad2deg(rms(nlFeedbackError(pair,5))), ...
        'command_limit_percent',100*mean(cmdSat(mask)), ...
        'command_slew_percent',100*mean(cmdSlew(mask)), ...
        'physical_angle_limit_percent',100*mean(actualSat(mask)), ...
        'physical_rate_limit_percent',100*mean(actualSlew(mask)), ...
        'curve_command_slew_percent',100*mean(cmdSlew(curve)), ...
        'curve_physical_rate_percent',100*mean(actualSlew(curve)), ...
        'shaping_gap_peak_deg',rad2deg(max(abs(shaping(mask)))), ...
        'physical_angle_peak_deg',rad2deg(max(abs(tr(mask,7)))), ...
        'physical_rate_peak_deg_s',rad2deg(max(abs(tr(mask,8)))), ...
        'tire_utilization_peak',max(tyre(mask)), ...
        'prediction_rate_slack_peak_deg_s',rad2deg(max(slack(mask,2))), ...
        'fallback_count',sum(c(mask,30)>0),'solver_bad_count',sum(c(mask,7)~=1), ...
        'nonlinear_mode_lead_s',lead(t,firstCurve,firstNl), ...
        'kinematic_formula_max',max(abs(kinError(pair,:)),[],'all'), ...
        'arc_progress_step_rmse_m',rms(curvatureProgressError(pair)), ...
        'rk4_refinement_max',max(integrationCheck), ...
        'cg_vs_sensor_station_max_m',max(abs(tr(mask,40)-scfg.xRef)));
    d=struct('time',t,'controller',c,'sensor',s,'truth',tr,'x_truth',xTruth, ...
        'mask',mask,'pair',pair,'rate_estimate',measuredRate, ...
        'qp_prediction',qpPrediction,'nl_true_prediction',nonlinearTrue, ...
        'nl_feedback_prediction',nonlinearFeedback,'qp_error',qpError, ...
        'nl_true_error',nlTrueError,'actuator_true_initial_prediction',actuatorTrue, ...
        'slack',slack,'sensor_rebuild_residual',rebuildResidual, ...
        'source_scenario',manifest.scenario_id(j),'summary',row);
    % Five-step recorded-input model rollout, never an alternative controller.
    for k=1:5:n-5
        if ~all(mask(k:k+5)),continue;end
        xx=xTruth(k,:).';
        for h=0:4
            xx=rkPredict(xx,c(k+h,13),c(k+h,4),tr(k,4),nom,ccfg,40);
        end
        err=xx-xTruth(k+5,:).';
        lr=table(row.path,row.speed_mps,t(k),err(1),rad2deg(err(2)),rad2deg(err(4)),rad2deg(err(5)), ...
            'VariableNames',{'path','speed_mps','time_s','one_second_ey_error_m', ...
            'one_second_heading_error_deg','one_second_yaw_rate_error_deg_s','one_second_delta_error_deg'});
        longRows=[longRows;lr]; %#ok<AGROW>
    end
    rows=[rows;struct2table(row)]; data{j}=d; %#ok<AGROW>
    target=fullfile(directory,manifest.scenario_id(j)+"_diagnosis.mat"); writable(g,target);save(target,'d');
    fprintf('DONE %s | sensor ey %.3g m | rate estimate %.3f deg/s | QP delta %.3f deg | replay %.3g\n', ...
        manifest.scenario_id(j),row.feedback_ey_max_m,row.rate_estimate_rmse_deg_s,row.qp_next_delta_rmse_deg,replayError);
end
target=fullfile(directory,'scenario_diagnosis.csv');writable(g,target);writetable(rows,target);
target=fullfile(directory,'one_second_recorded_input_rollouts.csv');writable(g,target);writetable(longRows,target);
target=fullfile(directory,'historical_code_provenance.csv');writable(g,target);writetable(provenance,target);
codeTable=table(codePaths,hashes,'VariableNames',{'path','sha256'});
target=fullfile(directory,'diagnosis_code_provenance.csv');writable(g,target);writetable(codeTable,target);
plotDiagnosis(data(4:6),g,"left_turn_diagnosis");
plotDiagnosis(data(10:12),g,"double_omega_diagnosis");
after=pfcs_result_lifecycle('inspect',sourceRoot,source);
assert(string(after.integrity_status)=="MATCH" && string(after.content_tree_sha256)==string(before.content_tree_sha256));
for k=1:numel(codePaths),assert(fileHash(codePaths(k))==hashes(k));end
report=struct('directory',string(directory),'source',identity,'summary',rows, ...
    'source_unchanged',true,'runtime_sources_unchanged',true,'conclusion_allowed',false);
target=fullfile(directory,'report.mat');writable(g,target);save(target,'report');
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
disp(directory);disp(rows(:,[1:2,5:9,13:19,23:29]));
end

function nom=savedNominal(run)
s=run.meta.controller_summary.initial_parameter_snapshot;
nom=struct('m',s.mass_kg,'Iz',s.yaw_inertia_kg_m2,'lf',s.lf_m,'lr',s.lr_m, ...
    'Cf',s.front_axle_calpha_n_per_rad,'Cr',s.rear_axle_calpha_n_per_rad, ...
    'lc',s.cg_to_control_point_m,'steerWn',s.steering_natural_frequency_rad_s, ...
    'steerZeta',s.steering_damping_ratio,'modelGain',s.prediction_model_gain(:));
assert(abs(nom.m-run.meta.plant_summary.mass_kg)<1e-10);
assert(abs(nom.lr-run.meta.plant_summary.lr_m)<1e-12);
end

function value=sampleLog(log,t,method)
[lt,index]=unique(log.t(:),'last'); v=log.values(index,:);
if size(v,2)==43,v(:,3)=unwrap(v(:,3));end
value=interp1(lt,v,t,method,NaN);assert(all(isfinite(value),'all'));
end

function x=rkPredict(x,u,kap,vx,nom,cfg,count)
h=cfg.Ts/count;
for ii=1:count
    a=controller_nl_dynamics(x,u,kap,nom.modelGain,vx,nom,cfg);
    b=controller_nl_dynamics(x+h*a/2,u,kap,nom.modelGain,vx,nom,cfg);
    c=controller_nl_dynamics(x+h*b/2,u,kap,nom.modelGain,vx,nom,cfg);
    d=controller_nl_dynamics(x+h*c,u,kap,nom.modelGain,vx,nom,cfg);
    x=x+h*(a+2*b+2*c+d)/6;
end
end

function v=wrap(v),v=atan2(sin(v),cos(v));end
function value=lead(t,curve,mode)
value=NaN;if ~isempty(curve) && ~isempty(mode),value=t(curve)-t(mode);end
end
function h=fileHash(path)
fid=fopen(path,'rb');assert(fid>=0);g=onCleanup(@()fclose(fid)); %#ok<NASGU>
bytes=fread(fid,Inf,'*uint8');md=java.security.MessageDigest.getInstance('SHA-256');md.update(bytes);
h=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
function writable(g,path),pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,path);end

function plotDiagnosis(data,g,name)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,18,19]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(4,3,'TileSpacing','compact','Padding','compact');
for col=1:3
    d=data{col};m=d.mask;t=d.time(m);c=d.controller(m,:);tr=d.truth(m,:);
    nexttile(col);plot(t,c(:,1),'Color',[0,.35,.65]);hold on;yline(0,':k');
    ylabel('Lateral error (m)');title(sprintf('%.2f m/s',d.summary.speed_mps));
    nexttile(3+col);plot(t,rad2deg(c(:,13)),'k--',t,rad2deg(tr(:,7)), ...
        'Color',[0,.35,.65]);hold on;plot(t,rad2deg(tr(:,34)),':','Color',[.85,.33,.1]);
    yline(32,':');yline(-32,':');ylabel('Steering (deg)');
    if col==1,legend('Command','Actual angle','Shaped command','Location','best','FontSize',6);end
    nexttile(6+col);plot(t,rad2deg(tr(:,8)),'Color',[0,.35,.65]);hold on;
    plot(t,rad2deg(d.rate_estimate(m)),'--','Color',[.85,.33,.1]);
    yline(16,':k');yline(-16,':k');ylabel('Steering rate (deg/s)');
    if col==1,legend('Actual','Controller estimate','Location','best','FontSize',6);end
    nexttile(9+col);p=d.pair;plot(d.time(p),rad2deg(d.qp_error(p,5)), ...
        'Color',[0,.35,.65]);hold on;
    plot(d.time(p),rad2deg(d.nl_true_error(p,5)),'--','Color',[.85,.33,.1]);
    yline(0,':k');ylabel('Next-step angle error (deg)');
    if col==1,legend('QP prediction','Model with true initial state','Location','best','FontSize',6);end
end
axs=findall(f,'Type','axes');set(axs,'FontName','Times New Roman','FontSize',7);
for k=1:numel(axs),grid(axs(k),'on');xlabel(axs(k),'Time (s)');end
for ext=["png","pdf"]
    p=fullfile(g.directory,name+"."+ext);writable(g,p);
    if ext=="png",exportgraphics(f,p,'Resolution',600);else,exportgraphics(f,p,'ContentType','vector');end
end
end
