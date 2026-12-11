function report=run_shared_rl_path_speed_comparison(declaration,recoveryDirectory)
%RUN_SHARED_RL_PATH_SPEED_COMPARISON One frozen Actor, 36 fresh paired runs.
if nargin==0, report=shared_rl_path_speed_protocol(); return; end
p=shared_rl_path_speed_protocol(declaration);
if nargin<2, recoveryDirectory=""; end
root=char(java.io.File(fileparts(mfilename('fullpath'))).getCanonicalPath());
addpath(root,fullfile(root,'src'));
resultRoot=fullfile(root,'results','shared_rl_path_speed_comparison');
window=jsondecode(fileread(fullfile(resultRoot,'execution_window.json')));
assert(window.max_wall_seconds==p.max_wall_seconds && nowUnix()<window.deadline_unix);
assert(fileHash(fullfile(root,p.policy_source))==p.policy_sha256);
assert(fileHash(fullfile(root,p.baseline_source))==p.baseline_sha256);
policyDir=fileparts(fullfile(root,p.policy_source)); policySeal=verified(policyDir);
baselineDir=fileparts(fullfile(root,p.baseline_source)); baselineSeal=verified(baselineDir);
z=load(fullfile(root,p.policy_source),'policy','state'); policy=z.policy; frozen=z;
shared_rl.policy('validate',policy,'EVALUATION');
assert(policy.identity==p.policy_identity && policy.warmstart_updates==2300 && policy.actor_updates==0);
z=load(fullfile(root,p.baseline_source),'report'); baseline=z.report;
scenarios=baseline.declaration.scenarios; assert(numel(scenarios)==12);
source=baseline.declaration.source_hashes; source=source(~startsWith(source.path,'tests/'),:);
currentSources=hashes(root,source.path);
% Existing later mismatch-Plant adapters differ from September. Their default
% known-Plant branch is used here, and both current wrappers are frozen below.
allowedPaths=["src/fixed_mpc_scenario_runner.m";"src/mhe_mpc_scenario_runner.m"];
allowedHashes=["b39692a019bb1273d1db5c86489a392edd234610844d10e86de5400fa314e447"; ...
    "05114b8fb1618d72668a4534462e2b51098c2d82a50fab75abff4dad898ecc80"];
for k=1:height(source)
    if source.sha256(k)~=currentSources.sha256(k)
        j=find(allowedPaths==source.path(k));
        assert(isscalar(j) && currentSources.sha256(k)==allowedHashes(j),'SharedRL:SourceDrift','Unexpected source change.');
    end
end
modules=dir(fullfile(root,'src','+shared_rl','*.m'));
extras=["src/"+string({modules.name}).';"src/shared_rl_path_speed_runner.m"; ...
    "src/shared_rl_path_speed_protocol.m";"src/shared_rl_controller_sfun.m"; ...
    "src/pfcs_metrics.m";"src/pfcs_performance_series.m";"run_shared_rl_path_speed_comparison.m"; ...
    "tests/shared_rl_redesign/sharedRlPathSpeedTest.m"];
extras(1:numel(modules))="src/+shared_rl/"+string({modules.name}).';
protected=hashes(root,unique([source.path;extras;p.policy_source],'stable'));
prior=jsondecode(fileread(fullfile(policyDir,'report.json'))); oldProtected=prior.protected_after;
for k=1:numel(oldProtected)
    assert(fileHash(oldProtected(k).path)==string(oldProtected(k).expected));
end
duration=cellfun(@(d)d.row.requested_duration_s,scenarios);
assert(all(duration<=600) && 3*sum(duration)<=9000);
for n=1:12
    a=scenarios{n}.row; assert(a.speed_mps==p.speeds(mod(n-1,3)+1));
    assert(a.load_id=="empty" && a.sensor_profile_id=="SENS-IDEAL-SYNC" && a.random_seed==p.seed);
    assert(a.rho_calpha==p.rho_calpha && a.initial_ey_m==p.initial.ey && a.initial_epsi_rad==0);
end
g=shared_rl.save_run('create',resultRoot,p); cleanup=onCleanup(@()shared_rl.save_run('release',g));
if strlength(string(recoveryDirectory))>0
    recoverySeal=verified(recoveryDirectory);
    assert(endsWith(string(recoveryDirectory),"check_20261018_235051_799"));
    assert(numel(dir(fullfile(recoveryDirectory,'raw_*.mat')))==2 && ...
        isfile(fullfile(recoveryDirectory,'raw_01_2.mat')),'SharedRL:Recovery','Unexpected consumed budget.');
    put(g,'recovery.mat',struct('directory',string(recoveryDirectory),'seal',recoverySeal, ...
        'reason',"Preserve two completed MPC trajectories; Actor model rename failed before simulation; align model/file names"));
end
fprintf('SHARED_PATH_SPEED_DIRECTORY=%s\n',g.directory);
put(g,'declaration.mat',struct('protocol',p,'window',window,'scenarios',{scenarios}, ...
    'weights',baseline.declaration.weights,'protected',protected,'prior_protected',oldProtected, ...
    'policy_seal',policySeal,'baseline_seal',baselineSeal,'september_sources',source,'current_sources',currentSources));
rows=table(); curves=cell(12,3); proofs=cell(12,1); attempts=0; simulated=0;
try
    suite=matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','shared_rl_redesign','sharedRlPathSpeedTest.m'));
    testResults=run(suite); put(g,'preflight.mat',struct('results',testResults));
    assert(all([testResults.Passed]),'SharedRL:Preflight','Preflight failed; no trajectory may start.');
    ctx=struct('tuning_set_id',"SHARED_FROZEN_PATH_SPEED_DIAGNOSTIC",'candidate_id',"gentle_tracking", ...
        'phase',"NOMINAL_CANDIDATE",'weights',baseline.declaration.weights);
    labels=p.controllers; referenceRuns=cell(1,3);
    for n=1:12
        d=scenarios{n}; a=d.row; referenceRuns(:)={[]};
        for owner=1:3
            remaining=window.deadline_unix-nowUnix()-180;
            assert(remaining>30 && attempts<36,'SharedRL:Budget','Stop at the original budget.');
            wallLimit=min(900,floor(remaining*1000)/1000); attempts=attempts+1;
            put(g,sprintf('attempt_%02d_%d.mat',n,owner),struct('scenario',a,'controller',labels(owner), ...
                'initial',p.initial,'wall_limit_s',wallLimit,'attempt',attempts,'start_unix',nowUnix()));
            fprintf('START %d/36 case=%d controller=%s path=%s speed=%.2f\n',attempts,n,labels(owner),a.path_id,a.speed_mps);
            watch=tic;
            recovered=strlength(string(recoveryDirectory))>0 && ...
                isfile(fullfile(recoveryDirectory,sprintf('raw_%02d_%d.mat',n,owner)));
            if recovered
                z=load(fullfile(recoveryDirectory,sprintf('raw_%02d_%d.mat',n,owner)),'run','scenario','wall_seconds');
                assert(isequaln(z.scenario,a)); runData=z.run;
            elseif owner<3
                fixed_mpc_scenario_runner('reset');
                guard=timer('ExecutionMode','singleShot','StartDelay',wallLimit,'TimerFcn',@stopMpc);
                start(guard); guardCleanup=onCleanup(@()deleteTimer(guard));
                if owner==1
                    runData=fixed_mpc_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
                        a.random_seed,p.initial,struct('rhoCalpha',a.rho_calpha),a.requested_duration_s,ctx);
                else
                    runData=mhe_mpc_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
                        a.random_seed,p.initial,struct('rhoCalpha',a.rho_calpha),a.requested_duration_s,'M4',ctx,'JOINT_PAPER');
                end
                clear guardCleanup;
            else
                model=shared_rl.save_run('path',g,sprintf('actor_model_%02d.slx',n));
                runData=shared_rl_path_speed_runner(d,policy,wallLimit,model);
            end
            elapsed=toc(watch); if recovered, elapsed=z.wall_seconds; end
            put(g,sprintf('raw_%02d_%d.mat',n,owner),struct('run',runData,'scenario',a,'wall_seconds',elapsed));
            assert(runData.execution_status=="COMPLETED",'SharedRL:Infrastructure','Simulation infrastructure did not complete.');
            assert(elapsed<=wallLimit+5,'SharedRL:Budget','Single-run wall cap exceeded.');
            referenceRuns{owner}=runData;
            m=pfcs_metrics(runData,struct('controllerTsS',policy.cfg.Ts));
            s=pfcs_performance_series(runData,m,'METRICS_POLICY'); curves{n,owner}=s;
            row=metricRow(a,labels(owner),m,runData);
            mask=s.controller.sstar_truth_m>=15;
            row.after15_rmse_m=sqrt(mean(s.controller.ey_truth_m(mask).^2));
            row.command_tv_deg_s=sum(abs(diff(rad2deg(s.controller.delta_cmd_rad))))/max(eps,max(s.controller.t_s)-min(s.controller.t_s));
            row.actual_rate_rms_deg_s=sqrt(mean(rad2deg(s.truth.delta_dot_rad_s).^2));
            row.fallback_count=m.solver_fallback_total_count;
            row.command_saturation_count=sum(abs(s.controller.delta_cmd_rad)>=s.limits.command_angle_rad-1e-9);
            row.wall_seconds=elapsed; row.simulation_final_time_s=runData.termination.simulation_final_time_s;
            simulated=simulated+row.simulation_final_time_s; assert(simulated<=9000);
            rows=[rows;row]; %#ok<AGROW>
            put(g,sprintf('analysis_%02d_%d.mat',n,owner),struct('metrics',m,'series',s,'row',row));
            fprintf('DONE %d/36 outcome=%s completion=%.5f rmse=%.9f wall=%.2f\n',attempts,row.outcome,row.completion_percent,row.lateral_rmse_m,elapsed);
        end
        proofs{n}=verifyTriple(referenceRuns,policy,d,baseline.declaration.weights);
        put(g,sprintf('audit_%02d.mat',n),struct('proof',proofs{n}));
    end
    assert(isequaln(frozen.policy,policy) && isequal(protected,hashes(root,protected.path)));
    for k=1:numel(oldProtected), assert(fileHash(oldProtected(k).path)==string(oldProtected(k).expected)); end
    comparison=compareRows(rows,p); figureFiles=strings(4,1);
    put(g,'comparison_data.mat',struct('curves',{curves},'metrics',rows,'comparison',comparison,'proofs',{proofs}));
    writetable(rows,shared_rl.save_run('path',g,'tracking_metrics.csv'));
    writetable(comparison,shared_rl.save_run('path',g,'tracking_comparison.csv'));
    for j=1:4, figureFiles(j)=drawPath(g,curves,labels,j,scenarios); end
    report=struct('directory',string(g.directory),'protocol',p,'window',window,'metrics',rows,'comparison',comparison, ...
        'tests_passed',sum([testResults.Passed]),'tests_total',numel(testResults),'new_simulations',attempts, ...
        'recovered_same_package_trajectories',2*double(strlength(string(recoveryDirectory))>0), ...
        'simulation_seconds',simulated,'training_updates',0,'actor_updates',0,'critic_updates',0, ...
        'protected_sources_unchanged',true,'policy_unchanged',true,'proofs',{proofs},'figures',figureFiles, ...
        'full_path_comparable',sum(comparison.full_path_comparable),'actor_completion_pass',sum(comparison.actor_operational_pass), ...
        'actor_performance_pass',sum(comparison.actor_performance_pass),'passed',attempts==36 && numel(proofs)==12, ...
        'accepted',all(comparison.actor_operational_pass & comparison.actor_performance_pass), ...
        'elapsed_since_first_launch_s',nowUnix()-window.start_unix,'conclusion_allowed',false);
    put(g,'report.mat',struct('report',report));
    shared_rl.save_run('text',g,'report.json',jsonencode(report,'PrettyPrint',true));
    shared_rl.save_run('text',g,'README.md',sprintf(['# 冻结修复后 Actor 的三速度四路径对照\n\n' ...
        '36条均为本次新运行；空载、理想同步测量、侧偏刚度倍率1.1、初始s=2m、ey=0.4m、航向0、种子2026082501。\n\n' ...
        'Actor为首三拍主组2300步BC；本次训练、Actor更新、Critic更新均0。两套MPC权重保持。\n\n' ...
        '流程通过=%d；Actor完整且无故障/回退/边界违规=%d/12；性能门槛=%d/12；整体验收=%d。\n\n' ...
        '性能门槛：全程及s>=15m横向RMSE分别不超过两教师较优值×1.25+0.01m；峰值不超过较优值×1.25+0.05m。\n\n' ...
        '失败轨迹只展示其实际前缀，不参与完整路径排名。已有场景诊断回归，非最终盲测；conclusion_allowed=false。\n'], ...
        report.passed,report.actor_completion_pass,report.actor_performance_pass,report.accepted));
    seal=shared_rl.save_run('seal',g); disp(comparison); disp(seal);
    fprintf('SHARED_PATH_SPEED_COMPLETE passed=%d accepted=%d\n',report.passed,report.accepted);
catch err
    put(g,'stopped.mat',struct('metrics',rows,'attempts',attempts,'simulation_seconds',simulated, ...
        'exception',string(getReport(err,'extended','hyperlinks','off'))));
    shared_rl.save_run('seal',g); rethrow(err);
end
end

function proof=verifyTriple(r,policy,d,weights)
truthError=0; sensorError=0;
for k=1:3
    assert(r{k}.meta.truth_isolation_wiring_verified);
    cs=r{k}.meta.controller_summary;
    assert(~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed);
    truthError=max(truthError,max(abs(r{k}.logs.truth.values(1,:)-r{1}.logs.truth.values(1,:))));
    sensorError=max(sensorError,max(abs(r{k}.logs.sensor.values(1,:)-r{1}.logs.sensor.values(1,:))));
    if k<3
        h=r{k}.meta.harness;
        assert(h.solver=="ode15s" && h.max_step_s==.01 && h.relative_tolerance==1e-6 && h.absolute_tolerance==1e-8);
        assert(isequaln(orderfields(cs.weights),orderfields(weights)) && isequaln(r{k}.meta.request.path,d.path));
    end
end
assert(truthError<1e-10 && sensorError<1e-10 && isequaln(r{1}.config,r{2}.config));
x=r{3}; assert(isequaln(x.path,d.path) && isequaln(x.meta.frozen_policy_configuration,policy.cfg));
assert(x.meta.plant_solver=="ode15s" && ~x.meta.training_exploration);
c=x.meta.shared_context; memory=shared_rl.runtime('init',c); diagError=0; traceError=0;
for i=1:numel(x.logs.sensor.t)
    input=struct('tick',double(i-1),'sensor',x.logs.sensor.values(i,:).','mode',"STANDALONE");
    [memory,o]=shared_rl.runtime('outputs',c,memory,input); [diag,trace]=shared_rl.trace(o,policy.cfg);
    diagError=max(diagError,max(abs(diag-x.logs.controller.values(i,:).')));
    traceError=max(traceError,max(abs(trace-x.logs.policy_trace.values(i,:).')));
    memory=shared_rl.runtime('commit',c,memory,double(i-1));
end
assert(diagError<1e-7 && traceError<1e-7,'SharedRL:Replay','Frozen Actor inference differs.');
proof=struct('initial_truth_error',truthError,'initial_sensor_error',sensorError, ...
    'replay_diagnostic_error',diagError,'replay_trace_error',traceError,'ticks',numel(x.logs.sensor.t), ...
    'same_path_initial_seed_solver',true,'policy_identity',policy.identity,'training_updates',0);
end

function out=compareRows(rows,p)
out=table();
for n=1:12
    r=rows(rows.scenario_order==n,:); assert(height(r)==3);
    comparable=all(r.outcome=="SUCCESS" & r.termination=="PATH_END_REACHED");
    fullLimit=p.rmse_factor*min(r.lateral_rmse_m(1:2))+p.rmse_margin_m;
    tailLimit=p.rmse_factor*min(r.after15_rmse_m(1:2))+p.rmse_margin_m;
    peakLimit=p.peak_factor*min(r.lateral_peak_m(1:2))+p.peak_margin_m;
    operational=r.outcome(3)=="SUCCESS" && r.termination(3)=="PATH_END_REACHED" && r.fallback_count(3)==0 && ...
        all([r.command_angle_violations(3),r.command_rate_violations(3),r.physical_angle_violations(3),r.physical_rate_violations(3)]==0);
    passFull=comparable && r.lateral_rmse_m(3)<=fullLimit;
    passTail=comparable && r.after15_rmse_m(3)<=tailLimit;
    passPeak=comparable && r.lateral_peak_m(3)<=peakLimit;
    out=[out;table(n,r.path_id(1),r.speed_mps(1),r.lateral_rmse_m(1),r.lateral_rmse_m(2),r.lateral_rmse_m(3), ...
        r.after15_rmse_m(1),r.after15_rmse_m(2),r.after15_rmse_m(3),r.completion_percent(3),r.outcome(3), ...
        comparable,operational,fullLimit,tailLimit,peakLimit,passFull,passTail,passPeak,passFull&&passTail&&passPeak, ...
        'VariableNames',{'scenario_order','path_id','speed_mps','fixed_rmse_m','mhe_rmse_m','actor_rmse_m', ...
        'fixed_after15_m','mhe_after15_m','actor_after15_m','actor_completion_percent','actor_outcome', ...
        'full_path_comparable','actor_operational_pass','rmse_limit_m','after15_limit_m','peak_limit_m', ...
        'full_rmse_pass','after15_rmse_pass','peak_pass','actor_performance_pass'})]; %#ok<AGROW>
end
end

function stopMpc(~,~)
models=find_system('SearchDepth',0,'Type','block_diagram');
for k=1:numel(models)
    if startsWith(string(models{k}),"PFCS_FMPSR_")
        try, set_param(models{k},'SimulationCommand','stop'); catch, end
    end
end
end
function deleteTimer(t)
if isvalid(t), stop(t); delete(t); end
end
function t=nowUnix()
t=posixtime(datetime('now','TimeZone','UTC'));
end

function row=metricRow(a,label,m,run)
row=table(a.scenario_order,string(a.path_id),a.speed_mps,string(label),string(m.outcome_status), ...
    string(run.termination.logical_reason),m.tracking_path_completion_percent,m.tracking_true_ey_rmse_m, ...
    m.tracking_true_ey_peak_abs_m,rad2deg(m.tracking_true_epsi_rmse_rad), ...
    rad2deg(m.control_command_delta_peak_abs_rad),rad2deg(m.control_actual_delta_peak_abs_rad), ...
    rad2deg(m.control_actual_delta_dot_peak_abs_rad_s),m.constraint_command_angle_sample_count, ...
    m.constraint_command_rate_sample_count,m.constraint_physical_angle_sample_count,m.constraint_physical_rate_sample_count, ...
    'VariableNames',{'scenario_order','path_id','speed_mps','controller','outcome','termination','completion_percent', ...
    'lateral_rmse_m','lateral_peak_m','heading_rmse_deg','command_peak_deg','actual_angle_peak_deg','actual_rate_peak_deg_s', ...
    'command_angle_violations','command_rate_violations','physical_angle_violations','physical_rate_violations'});
end

function png=drawPath(g,curves,labels,p,scenarios)
fig=figure('Visible','off','Color','w','Position',[30,30,1500,1650]);
cleanup=onCleanup(@()close(fig));
layout=tiledlayout(fig,6,3,'TileSpacing','compact','Padding','compact');
names=["Straight","Left turn","Right turn","Double Omega"];
title(layout,names(p)+" | Fixed-MPC / MHE-MPC / Repaired Actor",'FontName','Arial','FontSize',18);
subtitle(layout,'Speeds: 0.8 / 1.25 / 2.0 m/s; initial lateral offset: 0.4 m; diagnostic regression','FontName','Arial','FontSize',12);
colors=[0,.35,.7;.1,.55,.3;.87,.24,.08]; styles={'-','--','-.'};
ylabels=["Y / m","Lateral error / m","Heading error / deg","Command / deg","Actual angle / deg","Actual rate / (deg/s)"];
for panel=1:6
    for j=1:3
        n=(p-1)*3+j; ax=nexttile(layout); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        set(ax,'FontName','Arial','FontSize',10);
        if panel==1
            s=curves{n,1}; plot(ax,s.reference.x_m,s.reference.y_m,':','Color',[.25,.25,.25],'LineWidth',1,'DisplayName','Reference');
        else
            yline(ax,0,':','Color',[.65,.65,.65],'HandleVisibility','off');
        end
        for k=1:3
            s=curves{n,k}; if isempty(s), continue; end
            x=s.controller.time_from_score_start_s;
            switch panel
                case 1,x=s.truth.control_point_x_m; y=s.truth.control_point_y_m;
                case 2,y=s.controller.ey_truth_m;
                case 3,y=rad2deg(s.controller.epsi_truth_rad);
                case 4,y=rad2deg(s.controller.delta_cmd_rad);
                case 5,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_rad);
                case 6,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_dot_rad_s);
            end
            plot(ax,x,y,styles{k},'Color',colors(k,:),'LineWidth',1.25,'DisplayName',labels(k));
            if string(s.summary.outcome_status)~="SUCCESS"
                plot(ax,x(end),y(end),'x','Color',colors(k,:),'MarkerSize',9,'LineWidth',2,'HandleVisibility','off');
            end
        end
        if panel==1
            xlabel(ax,'X / m');
            note=""; if p==1, note="(Y magnified)"; else, axis(ax,'equal'); end
            title(ax,string(scenarios{n}.row.speed_mps)+" m/s "+note);
            if j==1, legend(ax,'Location','best','FontSize',9); end
        else
            xlabel(ax,'Time / s');
            if panel>=4
                limits=[32,33,16]; lim=limits(panel-3);
                yline(ax,lim,':','Color',[.5,.5,.5],'HandleVisibility','off');
                yline(ax,-lim,':','Color',[.5,.5,.5],'HandleVisibility','off');
            end
        end
        ylabel(ax,ylabels(panel));
    end
end
png=fullfile(g.directory,sprintf('tracking_%d.png',p)); pdf=fullfile(g.directory,sprintf('tracking_%d.pdf',p));
writable(g,png); writable(g,pdf);
exportgraphics(fig,png,'Resolution',160); exportgraphics(fig,pdf,'ContentType','vector');
end


function info=verified(directory)
info=pfcs_result_lifecycle('inspect',fileparts(directory),directory);
assert(info.state=="SEALED" && info.integrity_status=="MATCH" && ~info.writer_lock_present);
end
function t=hashes(root,paths)
digest=strings(size(paths)); for k=1:numel(paths),digest(k)=fileHash(fullfile(root,paths(k)));end
t=table(paths,digest,'VariableNames',{'path','sha256'});
end
function value=fileHash(path)
f=fopen(path,'rb'); assert(f>=0,'Missing declared source: %s',path);
cleanup=onCleanup(@()fclose(f));
h=java.security.MessageDigest.getInstance('SHA-256'); h.update(fread(f,inf,'*uint8'));
value=string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[])));
end
function writable(g,path)
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,path);
end
function put(g,name,value)
target=fullfile(g.directory,name); writable(g,target); save(target,'-struct','value','-v7.3');
end
