function report=runMheRealtimeAssessment(action)
%RUNMHEREALTIMEASSESSMENT Sensor-to-command replay, never a Plant simulation.
% No runtime source replacement or path shadowing. The test-only adapter
% below mirrors the enabled, joint-MHE branch of the two S-functions.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
action=string(action); assert(ismember(action,["smoke","replay"]));
resultRoot=fullfile(root,'results','mhe_joint_validation');
source=fullfile(resultRoot,'single_20260912_172525_772');
pfcs_result_lifecycle("inspect",resultRoot,source);
raw=load(fullfile(source,'scenarios','case_1_2.mat'),'record');
frozen=load(fullfile(source,'predeclared.mat'),'declaration');
original=frozen.declaration.source_hashes;
original=original(~startsWith(original.path,"tests/"),:);
assert(isequal(original,hashes(root,original.path)),'Runtime source changed since saved trace.');
files=[original.path;"src/reference_config.m";"src/reference_error.m"; ...
    "src/reference_preview.m";"src/reference_path_eval.m";"src/sensor_config.m"; ...
    "src/sensor_mhe_batch_decode.m";"src/sensor_mhe_batch_schema.m"; ...
    "tests/runMheRealtimeAssessment.m";"tests/mheRealtimeAssessmentTest.m"];
sourceHashes=hashes(root,unique(files,'stable'));
run=raw.record.run; [ctx,data]=prepare(run);
count=numel(data.t); passes=2;
if action=="smoke", count=min(12,count); passes=1; end
out=fullfile(resultRoot,"independent_"+action+"_"+ ...
    string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
declaration=struct('source',string(source),'source_hashes',sourceHashes, ...
    'budget_ms',1000*ctx.acfg.Ts,'maximum_pass_wall_s',210, ...
    'passes',passes,'tick_count',count,'model_tolerance',1e-12, ...
    'estimate_tolerance',1e-9,'command_tolerance',1e-10, ...
    'timed_scope',"AVAILABLE_SENSOR_INPUT_TO_COMMITTED_COMMAND_AND_STATE", ...
    'excluded',"MATLAB_LAUNCH_FILE_IO_SENSOR_ACQUISITION_TRANSPORT_SIMULINK_SCHEDULER_PLANT", ...
    'warmup_policy',"NO_HIDDEN_WARMUP_FIRST_PASS_COLD_SECOND_PASS_JIT_WARM_STATE_RESET", ...
    'mathematical_problem_changed',false,'runtime_sources_changed',false, ...
    'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,out, ...
    struct('purpose',"INDEPENDENT_CONTROL_CYCLE_AND_COMPILER_ASSESSMENT", ...
    'conclusion_allowed',false));
cleanup=onCleanup(@()pfcs_result_lifecycle("release",resultRoot,out,lease));
write('predeclared.mat','declaration',declaration);
report=struct('directory',out,'declaration',declaration,'passes',{{}}, ...
    'numerical_passed',false,'conclusion_allowed',false,'error',[]);
if action=="replay"
    report.environment=environment();
    % The approved branch is existing-tool evaluation only: never install,
    % select/configure a compiler, or claim unbuilt code was benchmarked.
    report.compiled_comparison_performed=false;
    if ~report.environment.compiler_detected
        report.compilation_status="BLOCKED_NO_MATLAB_DETECTED_C_CPP_COMPILER";
    else
        report.compilation_status="COMPILER_AVAILABLE_REQUIRES_BUILD_EVALUATION";
    end
    write('environment.mat','environment',report.environment);
end
disp("OUTPUT "+out);
try
    for p=1:passes
        initClock=tic;
        anmpc_terminal_weight("reset");
        state=initialize(ctx); initializationMs=1000*toc(initClock);
        E=zeros(count,15); C=zeros(count,1); flag=zeros(count,1);
        times=zeros(count,3); theta=zeros(count,4); used=0; passClock=tic;
        for k=1:count
            [state,E(k,:),C(k),flag(k),times(k,:),theta(k,:)]= ...
                cycle(state,ctx,data.t(k),data.sync(k,:),data.batch(k,:));
            used=k;
            if toc(passClock)>declaration.maximum_pass_wall_s, break; end
        end
        E=E(1:used,:); C=C(1:used); flag=flag(1:used);
        times=times(1:used,:); theta=theta(1:used,:); t=data.t(1:used);
        difference=struct('estimate',max(abs(E-data.estimate(1:used,:)),[],'all'), ...
            'command',max(abs(C-data.command(1:used))), ...
            'solver_status',max(abs(flag-data.solverFlag(1:used))));
        valid=E(:,2)>.5;
        direct=max(abs(theta(valid,:)-E(valid,7:10)),[],'all');
        [peak,peakIndex]=max(times(:,3));
        summary=struct('pass',p,'ticks',used,'initialization_ms',initializationMs, ...
            'first_tick_ms',times(1,3),'mhe_chain_median_ms',median(times(:,1)), ...
            'mpc_chain_median_ms',median(times(:,2)), ...
            'cycle_median_ms',median(times(:,3)),'cycle_max_ms',peak, ...
            'peak_time_s',t(peakIndex),'over_budget_count',sum(times(:,3)>declaration.budget_ms), ...
            'over_budget_fraction',mean(times(:,3)>declaration.budget_ms), ...
            'completed',used==count,'timer_covers_children',all(times(:,3)>=sum(times(:,1:2),2)), ...
            'difference',difference,'direct_parameter_difference',direct, ...
            'all_observed_cycles_within_budget',all(times(:,3)<=declaration.budget_ms));
        summary.numerical_passed=used==count && difference.estimate<=declaration.estimate_tolerance && ...
            difference.command<=declaration.command_tolerance && difference.solver_status==0 && ...
            direct<=declaration.model_tolerance && summary.timer_covers_children;
        report.passes{p}=struct('summary',summary,'t',t,'estimate',E,'command',C, ...
            'solver_flag',flag,'timing_ms',times,'theta_applied',theta);
        samples=table(t,times(:,1),times(:,2),times(:,3), ...
            times(:,3)>declaration.budget_ms,C, ...
            'VariableNames',{'time_s','mhe_chain_ms','mpc_chain_ms', ...
            'full_cycle_ms','over_budget','command_rad'});
        target=fullfile(out,"pass_"+p+"_timing.csv"); writable(target); writetable(samples,target);
        write('report.mat','report',report); disp(jsonencode(summary));
        if ~summary.numerical_passed, break; end
    end
    report.numerical_passed=numel(report.passes)==passes && ...
        all(cellfun(@(p)p.summary.numerical_passed,report.passes));
catch problem
    report.error=struct('identifier',string(problem.identifier),'message',string(problem.message));
end
report.sources_unchanged=isequal(sourceHashes,hashes(root,sourceHashes.path));
report.numerical_passed=report.numerical_passed && report.sources_unchanged;
write('report.mat','report',report);
pfcs_result_lifecycle("seal",resultRoot,out,lease);
disp("NUMERICAL_PASSED "+report.numerical_passed);
if ~isempty(report.error), disp(report.error); end
    function writable(target)
        pfcs_result_lifecycle("assert_writable",resultRoot,out,lease,target);
    end
    function write(relative,name,value)
        target=fullfile(out,relative); writable(target);
        payload=struct(); payload.(name)=value; save(target,'-struct','payload','-v7.3');
    end
end

function [ctx,data]=prepare(run)
ctx.mcfg=run.meta.mhe_joint_config;
ctx.acfg=anmpc_config(); w=run.meta.controller_summary.weights;
names=fieldnames(w); for j=1:numel(names), ctx.acfg.(names{j})=w.(names{j}); end
ctx.acfg.captureQpSnapshots=false;
ctx.scfg=sensor_config(run.meta.request.sensor_profile); ctx.refCfg=reference_config();
ctx.path=run.meta.request.path;
s=run.meta.controller_summary.initial_parameter_snapshot;
% Saved controller t0 snapshot only. No Plant constructor or Truth input.
ctx.nom=struct('m',s.mass_kg,'Iz',s.yaw_inertia_kg_m2,'lf',s.lf_m,'lr',s.lr_m, ...
    'Cf',s.front_axle_calpha_n_per_rad,'Cr',s.rear_axle_calpha_n_per_rad, ...
    'lc',s.cg_to_control_point_m,'steerWn',s.steering_natural_frequency_rad_s, ...
    'steerZeta',s.steering_damping_ratio,'modelGain',s.prediction_model_gain(:));
assert(isequal(ctx.nom.modelGain,ctx.mcfg.theta0));
assert(ctx.acfg.Ts==ctx.mcfg.Tsync && ctx.scfg.Tsync==ctx.mcfg.Tsync);
t=run.logs.sensor.t;
assert(isequal(t,run.logs.mhe.arrivals.t,run.logs.mhe.estimate.t,run.logs.controller.t));
keep=t<=run.termination.logical_time_s+1e-9;
data=struct('t',t(keep),'sync',run.logs.sensor.values(keep,:), ...
    'batch',run.logs.mhe.arrivals.values(keep,:), ...
    'estimate',run.logs.mhe.estimate.values(keep,:), ...
    'command',run.logs.controller.named.deltaCmd(keep), ...
    'solverFlag',run.logs.controller.named.exitflag(keep));
assert(all(data.sync(:,1)>.5),'This assessment is restricted to the saved enabled-sensor path.');
end

function state=initialize(ctx)
m=mhe_joint_runtime("init",ctx.mcfg);
state=struct('mhePacked',mhe_joint_runtime("pack",ctx.mcfg,m), ...
    'theta',ctx.nom.modelGain,'hasTheta',false,'reference',[], ...
    'previousDelta',[],'mpc',[]);
end

function [state,estimate,command,exitflag,times,theta]=cycle(state,ctx,t,sync,batch)
% Timing starts before input marshalling and ends after state commit.
whole=tic;
u=sync(:); batch=batch(:); mclock=tic;
m=mhe_joint_runtime("unpack",ctx.mcfg,state.mhePacked);
[m,estimate,~]=mhe_joint_runtime("step",ctx.mcfg,m,t,u,batch, ...
    ctx.path,ctx.refCfg,ctx.scfg);
state.mhePacked=mhe_joint_runtime("pack",ctx.mcfg,m);
mheMs=1000*toc(mclock); cclock=tic;
meas=struct('enable',u(1)>.5,'Xc',u(2),'Yc',u(3),'psi',u(4), ...
    'vx',u(5),'vy',u(6),'r',u(7),'deltaCal',u(8),'VX',u(9),'VY',u(10));
[theta,state.theta,state.hasTheta]=anmpc_parameter_input(estimate,ctx.mcfg, ...
    state.theta,state.hasTheta,ctx.nom.modelGain);
previousDelta=state.previousDelta;
if isempty(previousDelta), previousDelta=meas.deltaCal; end
fb0=anmpc_preprocess(meas,previousDelta,ctx.scfg,ctx.acfg);
[ref,state.reference]=reference_error(ctx.path,[fb0.Xc,fb0.Yc,fb0.psi], ...
    fb0.vx,state.reference,ctx.refCfg);
preview=reference_preview(ctx.path,ref.sStar,fb0.vx,ctx.acfg.Np,ctx.refCfg);
fb=struct('e_y',ref.ey,'e_psi',ref.ePsi,'vy',fb0.vy,'r',fb0.r, ...
    'delta',fb0.delta,'deltaDot',fb0.deltaDot,'vx',fb0.vx, ...
    'kappaPrev',preview.kappa,'enable',ref.refValid>.5);
assert(abs(estimate(12)-ref.sStar)<=1e-8 && estimate(14)==ref.refValid);
if estimate(2)>.5
    fb.e_y=estimate(3); fb.e_psi=estimate(4); fb.vy=estimate(5); fb.r=estimate(6);
end
[command,result,state.mpc]=anmpc_core_step(fb,theta,state.mpc,ctx.nom,ctx.acfg);
state.previousDelta=meas.deltaCal; exitflag=result.exitflag;
theta=theta'; estimate=estimate';
mpcMs=1000*toc(cclock); totalMs=1000*toc(whole);
times=[mheMs,mpcMs,totalMs];
end

function e=environment()
products=ver;
e=struct('matlab_version',string(version),'computer',string(computer), ...
    'coder_installed',any(strcmp({products.Name},'MATLAB Coder')), ...
    'coder_license_test',logical(license('test','MATLAB_Coder')), ...
    'coder_config_path',string(which('coder.config')));
e.c_selected_count=numel(mex.getCompilerConfigurations('C','Selected'));
e.c_installed_count=numel(mex.getCompilerConfigurations('C','Installed'));
e.cpp_selected_count=numel(mex.getCompilerConfigurations('C++','Selected'));
e.cpp_installed_count=numel(mex.getCompilerConfigurations('C++','Installed'));
e.compiler_detected=e.c_installed_count+e.cpp_installed_count>0;
e.installed_or_reconfigured_anything=false;
end

function T=hashes(root,paths)
paths=string(paths(:)); digest=strings(size(paths));
for j=1:numel(paths)
    file=fullfile(root,paths(j)); fid=fopen(file,'rb'); assert(fid>=0,'Missing source: %s',file);
    bytes=fread(fid,inf,'*uint8'); fclose(fid);
    md=java.security.MessageDigest.getInstance('SHA-256'); md.update(bytes);
    digest(j)=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
T=table(paths,digest,'VariableNames',{'path','sha256'});
end
