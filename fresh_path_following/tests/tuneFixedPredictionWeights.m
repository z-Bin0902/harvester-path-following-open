function report = tuneFixedPredictionWeights(action,sourceDir)
%TUNEFIXEDPREDICTIONWEIGHTS Bounded weight-only exploration, model immutable.
% Approved 2026-09-10. No source configuration is installed or frozen here.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'src'));
if nargin>0
    assert(nargin==2);
    if string(action)=="resume_bends"
        report=resumeBends(root,sourceDir); return;
    end
    if string(action)=="gentle_matrix"
        report=gentleMatrix(root,sourceDir); return;
    end
    assert(string(action)=="review_saved");
    report=reviewSaved(root,sourceDir); return;
end
cfg = controller_config(); fp = pfcs_controller_config_fingerprint(cfg);
afp = pfcs_controller_config_fingerprint(anmpc_config());
assert(fp.controller_config_hash==afp.controller_config_hash);
source = fullfile(root,'results','fixed_mpc_path_speed_matrix','run_20260910_173525_499');
audit = pfcs_result_lifecycle('inspect',fileparts(source),source);
assert(audit.manifest_verified);
manifest = readtable(fullfile(source,'scenario_summary.csv'),'TextType','string');
manifest = manifest(ismember(manifest.path_id,["straight_L60","turn_left_R52","turn_right_R52"]),:);
manifest = sortrows(manifest,{'path_id','speed_mps'});
assert(height(manifest)==9);
baseline = cell(9,1); declarations = cell(9,1);
for j=1:9
    d = load(fullfile(source,manifest.raw_mat_relative_path(j)),'record');
    baseline{j} = pfcs_performance_series(d.record.run,d.record.metrics);
    declarations{j} = struct('path',d.record.run.path,'row',d.record.declaration);
    assert(string(d.record.run.meta.controller_summary.controller_config_hash)==fp.controller_config_hash);
end
weights = fp.behavior_snapshot.weight_set;
names = ["original","smooth_50","smooth_200","smooth_800","smooth_3200","heading_motion","gentle_tracking"];
candidates = repmat(weights,7,1);
increments=[50 200 800 3200];
for k=2:5, candidates(k).rDu = increments(k-1); end
candidates(6).rDu=200; candidates(6).qEpsi=120; candidates(6).qVy=2; candidates(6).qR=16;
candidates(7).rDu=200; candidates(7).qEy=6.25; candidates(7).qEpsi=7.5;
candidateTable = addvars(struct2table(candidates),names','Before',1,'NewVariableNames','candidate');
hashes = strings(7,1);
for k=1:7
    c=cfg; fields=fieldnames(weights);
    for n=1:numel(fields), c.(fields{n})=candidates(k).(fields{n}); end
    f=pfcs_controller_config_fingerprint(c);
    assert(f.nonweight_config_hash==fp.nonweight_config_hash);
    hashes(k)=f.controller_config_hash;
end
protected = ["init_pfcs18_params.m";"src/fixed_mpc_scenario_runner.m"; ...
    "src/plant_known_18state_sfun.m";"src/controller_config.m";"src/anmpc_config.m"; ...
    "src/controller_core_step.m";"src/anmpc_core_step.m";"src/controller_nl_dynamics.m"; ...
    "src/anmpc_nl_dynamics.m";"src/controller_prediction_step.m";"src/anmpc_prediction_step.m"; ...
    "src/controller_prediction_linearize.m";"src/anmpc_prediction_linearize.m"; ...
    "src/controller_qp.m";"src/anmpc_qp.m";"src/controller_terminal_weight.m"; ...
    "src/anmpc_terminal_weight.m";"src/anmpc_parameter_input.m";"src/mhe_mpc_measurement_fusion.m"];
before = sourceHashes(root,protected);
resultRoot=fullfile(root,'results','fixed_prediction_weight_validation');
if ~isfolder(resultRoot), mkdir(resultRoot); end
out=fullfile(resultRoot,['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','FIXED_PREDICTION_WEIGHT_ONLY_TUNING','conclusion_allowed',false));
clean=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
harnessClean=onCleanup(@() fixed_mpc_scenario_runner('reset'));
guard('runs'); mkdir(fullfile(out,'runs'));
rules=struct('straight_low_tail_rmse_max_m',0.01,'straight_mid_high_tail_rmse_max_m',0.05, ...
    'straight_tail_peak_max_m',0.10,'straight_tail_window_s',10, ...
    'straight_max_settling_time_s',25,'settling_band_m',0.05, ...
    'max_bend_candidates',2,'bend_rmse_relative_allowance',0.10,'bend_rmse_absolute_allowance_m',0.005, ...
    'bend_peak_absolute_allowance_m',0.05,'max_simulations',42, ...
    'selector',"Among straight-pass candidates: worst whole-run RMSE, then mean RMSE, then declaration order; test top two on both bends; choose passing candidate by worst nine-case RMSE. No further search.", ...
    'mhe_rule',"Only if Fixed passes straight and bend checks: run same weights on all nine cases; do not retune from MHE results.");
declaration=struct('candidate_table',candidateTable,'config_hashes',hashes,'base_fingerprint',fp, ...
    'scenarios',{declarations},'rules',rules,'protected_sources',before,'baseline_source',source, ...
    'prediction_model_unchanged',true,'conclusion_allowed',false,'status',"TUNING_SET", ...
    'source_text',string(fileread([mfilename('fullpath') '.m'])));
guard('predeclared.mat'); save(fullfile(out,'predeclared.mat'),'declaration','-v7.3');
guard('candidates.csv'); writetable(candidateTable,fullfile(out,'candidates.csv'));
guard('protected_sources.csv'); writetable(before,fullfile(out,'protected_sources.csv'));
rows=struct([]); series=cell(7,9); mheSeries=cell(1,9); eligible=false(7,1);
score=inf(7,2); selected=0; bendPass=false(7,1);
for k=1:7
    for j=1:3
        [r,s]=execute(k,j,false); rows=[rows;r]; series{k,j}=s; checkpoint(); %#ok<AGROW>
    end
    block=struct2table(rows(end-2:end));
    eligible(k)=all(block.completed & block.qp_ok & block.tail_rmse_m <= [0.01;0.05;0.05] ...
        & block.tail_peak_m<=0.1 & block.settling_time_s<=25);
    score(k,:)=[max(block.ey_rmse_m),mean(block.ey_rmse_m)];
end
ranking=sortrows(table((1:7)',eligible,score(:,1),score(:,2), ...
    'VariableNames',{'index','straight_pass','worst_rmse','mean_rmse'}), ...
    {'straight_pass','worst_rmse','mean_rmse','index'},{'descend','ascend','ascend','ascend'});
good=ranking.index(ranking.straight_pass & ranking.index~=1);
testedBends=good(1:min(2,numel(good)));
for k=testedBends'
    for j=4:9
        [r,s]=execute(k,j,false); rows=[rows;r]; series{k,j}=s; checkpoint(); %#ok<AGROW>
    end
    block=struct2table(rows(end-5:end)); ok=block.completed & block.qp_ok;
    for j=4:9
        b=baseline{j};
        if b.scoring.end_reason=="PATH_END"
            ok(j-3)=ok(j-3) && block.ey_rmse_m(j-3)<=1.1*b.summary.ey_rmse_m+0.005 ...
                && block.ey_peak_m(j-3)<=b.summary.ey_peak_abs_m+0.05;
        end
    end
    bendPass(k)=all(ok);
end
pass=find(eligible & bendPass);
if ~isempty(pass)
    total=struct2table(rows); costs=zeros(numel(pass),1);
    for n=1:numel(pass), costs(n)=max(total.ey_rmse_m(total.candidate==names(pass(n)))); end
    [~,p]=min(costs); selected=pass(p);
    for j=1:9
        [r,s]=execute(selected,j,true); rows=[rows;r]; mheSeries{j}=s; checkpoint(); %#ok<AGROW>
    end
end
after=sourceHashes(root,protected); assert(isequal(before,after),'Protected runtime source changed.');
report=struct('directory',out,'declaration',declaration,'summary',struct2table(rows), ...
    'ranking',ranking,'straight_pass',eligible,'bend_candidates',testedBends,'bend_pass',bendPass, ...
    'selected_index',selected,'names',names,'series',{series},'mhe_series',{mheSeries}, ...
    'baseline',{baseline},'protected_sources_unchanged',true,'conclusion_allowed',false);
guard('report.mat'); save(fullfile(out,'report.mat'),'report','-v7.3');
guard('summary.csv'); writetable(report.summary,fullfile(out,'summary.csv'));
guard('ranking.csv'); writetable(ranking,fullfile(out,'ranking.csv'));
displayIndex=selected;
if displayIndex==0, displayIndex=ranking.index(1); end
plotComparison('straight_tracking.png',1:3,displayIndex,false);
if ~isempty(testedBends)
    bendIndex=displayIndex; if ~ismember(bendIndex,testedBends), bendIndex=testedBends(1); end
    plotComparison('left_turn_tracking.png',4:6,bendIndex,false);
    plotComparison('right_turn_tracking.png',7:9,bendIndex,false);
end
if selected>0
    plotComparison('fixed_vs_mhe_straight.png',1:3,selected,true);
    plotComparison('fixed_vs_mhe_left.png',4:6,selected,true);
    plotComparison('fixed_vs_mhe_right.png',7:9,selected,true);
end
pfcs_result_lifecycle('seal',resultRoot,out,lease);
check=pfcs_result_lifecycle('inspect',resultRoot,out); assert(check.manifest_verified);
disp(jsonencode(struct('directory',out,'selected_index',selected,'straight_pass',eligible, ...
    'bend_pass',bendPass,'protected_sources_unchanged',true)));

    function [row,s] = execute(k,j,isMhe)
        d=declarations{j}; a=d.row;
        chain="Fixed-MPC"; if isMhe, chain="MHE-MPC"; end
        key=chain+"_"+names(k)+"_"+manifest.path_id(j)+"_"+string(j);
        disp("RUN "+key);
        ctx=struct('tuning_set_id',"PAPER_MODEL_WEIGHT_ONLY_20260910",'candidate_id',names(k), ...
            'phase',"NOMINAL_CANDIDATE",'weights',candidates(k));
        options=[];
        if isMhe, options=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC"); end
        run=fixed_mpc_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
            a.random_seed,struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad), ...
            struct('rhoCalpha',a.rho_calpha),a.requested_duration_s,ctx,options);
        file=fullfile('runs',key+".mat"); guard(file);
        save(fullfile(out,file),'run','ctx','a','-v7.3'); % retain even if analysis fails
        assert(string(run.execution_status)=="COMPLETED",'Simulation exception: inspect retained raw run.');
        assert(string(run.meta.controller_summary.controller_config_hash)==hashes(k));
        assert(run.meta.truth_isolation_wiring_verified);
        metrics=pfcs_metrics(run); s=pfcs_performance_series(run,metrics);
        t=s.controller.t_s; ey=s.controller.ey_truth_m; tail=t>=t(end)-10;
        last=find(abs(ey)>0.05,1,'last'); settling=0;
        if ~isempty(last)
            settling=Inf; if last<numel(t), settling=t(last+1); end
        end
        row=struct('controller',chain,'candidate',names(k),'path',manifest.path_id(j), ...
            'speed_mps',a.speed_mps,'completed',s.scoring.end_reason=="PATH_END", ...
            'end_reason',s.scoring.end_reason,'end_time_s',t(end),'ey_rmse_m',s.summary.ey_rmse_m, ...
            'ey_peak_m',max(abs(ey)),'tail_rmse_m',sqrt(mean(ey(tail).^2)), ...
            'tail_peak_m',max(abs(ey(tail))),'settling_time_s',settling, ...
            'qp_ok',all(s.controller.exitflag==1 & s.controller.fallback_code==0), ...
            'angle_peak_deg',rad2deg(max(abs(s.truth.delta_rad))), ...
            'rate_peak_deg_s',rad2deg(max(abs(s.truth.delta_dot_rad_s))), ...
            'raw_file',file);
        assert(abs(sqrt(mean(ey.^2))-row.ey_rmse_m)<1e-10);
        assert(row.angle_peak_deg<=33+1e-5 && row.rate_peak_deg_s<=16+1e-5);
        if k==1 && j<=3 && ~isMhe
            b=baseline{j}; assert(isequal(t,b.controller.t_s));
            assert(max(abs(ey-b.controller.ey_truth_m))<1e-8,'Baseline trajectory mismatch.');
            assert(max(abs(s.controller.delta_cmd_rad-b.controller.delta_cmd_rad))<1e-8);
        end
        save(fullfile(out,file),'run','ctx','a','metrics','row','-v7.3');
        disp(jsonencode(row));
    end
    function checkpoint()
        guard('progress.mat'); save(fullfile(out,'progress.mat'),'rows','eligible','selected','-v7.3');
        guard('progress.csv'); writetable(struct2table(rows),fullfile(out,'progress.csv'));
    end
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
    function plotComparison(filename,js,k,withMhe)
        fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 11.5 8]);
        tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
        for col=1:3
            plotIndex=js(col); b=baseline{plotIndex}; s=series{k,plotIndex};
            labels=["Original weights","Candidate weights"];
            if withMhe, b=s; s=mheSeries{plotIndex}; labels=["Fixed-MPC","MHE-MPC"]; end
            ax=nexttile(col);
            plot(b.reference.x_m,b.reference.y_m,'k:','LineWidth',1); hold on;
            plot(b.truth.control_point_x_m,b.truth.control_point_y_m,'--','Color',[.5 .5 .5],'LineWidth',1);
            plot(s.truth.control_point_x_m,s.truth.control_point_y_m,'Color',[0 .32 .7],'LineWidth',1.2);
            if js(1)>1, axis equal; end
            xlabel('X (m)'); ylabel('Y (m)'); title(sprintf('v = %.2f m/s',manifest.speed_mps(plotIndex))); style(ax);
            if col==1, legend(["Reference",labels],'Location','best'); end
            ax=nexttile(3+col);
            plot(b.controller.t_s,b.controller.ey_truth_m,'--','Color',[.5 .5 .5],'LineWidth',1.1); hold on;
            plot(s.controller.t_s,s.controller.ey_truth_m,'Color',[0 .32 .7],'LineWidth',1.2);
            yline(0,'k:','HandleVisibility','off'); ylabel('e_y (m)'); xlabel('Time (s)'); style(ax);
            ax=nexttile(6+col);
            plot(b.truth.t_s,rad2deg(b.truth.delta_rad),'--','Color',[.5 .5 .5],'LineWidth',1.1); hold on;
            plot(s.truth.t_s,rad2deg(s.truth.delta_rad),'Color',[0 .32 .7],'LineWidth',1.2);
            ylabel('Actual steering (deg)'); xlabel('Time (s)'); style(ax);
        end
        sgtitle("Unchanged prediction model | "+replace(names(k),"_"," ")+" | exploratory tuning");
        guard(filename); exportgraphics(fig,fullfile(out,filename),'Resolution',450); close(fig);
    end
end

function report=resumeBends(root,sourceDir)
% Approved bounded continuation: nine Fixed runs only, never dispatch MHE.
resultRoot=fullfile(root,'results','fixed_prediction_weight_validation');
audit=pfcs_result_lifecycle('inspect',resultRoot,sourceDir); assert(audit.manifest_verified);
saved=load(fullfile(sourceDir,'report.mat'),'report'); previous=saved.report;
declaration=previous.declaration; candidates=declaration.candidate_table;
anchorDir=fullfile(root,'results','high_speed_turn_diagnosis','run_20260910_221624_418');
audit=pfcs_result_lifecycle('inspect',fileparts(anchorDir),anchorDir); assert(audit.manifest_verified);
anchor=load(fullfile(anchorDir,'report.mat'),'report'); assert(anchor.report.validation.passed);
before=sourceHashes(root,declaration.protected_sources.path);
assert(isequal(before,anchor.report.source_hashes));
changed=before.sha256~=declaration.protected_sources.sha256;
assert(nnz(changed)==1 && endsWith(before.path(changed),'plant_known_18state_sfun.m'));
plantIndex=find(endsWith(before.path,'plant_known_18state_sfun.m'));
newPlant=before.sha256(plantIndex); oldPlant=declaration.protected_sources.sha256(plantIndex);
names=["heading_motion","gentle_tracking"]; indices=zeros(2,1);
for k=1:2
    indices(k)=find(candidates.candidate==names(k));
    assert(previous.straight_pass(indices(k)));
end
% Preserve the original top-two straight ranking, not a new selection.
ranking=groupsummary(previous.summary(previous.summary.path=="straight_L60",:), ...
    'candidate',{'max','mean'},'ey_rmse_m');
ranking=sortrows(ranking,{'max_ey_rmse_m','mean_ey_rmse_m'});
assert(isequal(ranking.candidate(1:2),names'));
pendingK=[ones(3,1);2*ones(6,1)]; pendingJ=[(7:9)';(4:9)'];
out=fullfile(resultRoot,['resume_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','REMAINING_NINE_FIXED_WEIGHT_BEND_CASES','conclusion_allowed',false));
clean=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
harnessClean=onCleanup(@() fixed_mpc_scenario_runner('reset'));
guard('runs'); mkdir(fullfile(out,'runs'));
resumeDeclaration=struct('source',sourceDir,'anchor',anchorDir,'original',declaration, ...
    'pending_candidate',names(pendingK)','pending_scenario_index',pendingJ, ...
    'wall_limit_per_case_s',180,'protected_sources',before, ...
    'mixed_plant_numerical_versions',true,'mhe_authorized',false, ...
    'install_weights_authorized',false,'conclusion_allowed',false, ...
    'entry_source',fileread([mfilename('fullpath') '.m']));
guard('predeclared.mat'); save(fullfile(out,'predeclared.mat'),'resumeDeclaration','-v7.3');
series=cell(2,9); rows=struct([]); baseline=cell(9,1);
baselineDir=declaration.baseline_source;
audit=pfcs_result_lifecycle('inspect',fileparts(baselineDir),baselineDir); assert(audit.manifest_verified);
manifest=readtable(fullfile(baselineDir,'scenario_summary.csv'),'TextType','string');
for j=1:9
    a=declaration.scenarios{j}.row;
    hit=find(manifest.path_id==a.path_id & manifest.speed_mps==a.speed_mps); assert(isscalar(hit));
    raw=load(fullfile(baselineDir,manifest.raw_mat_relative_path(hit)),'record');
    baseline{j}=pfcs_performance_series(raw.record.run,raw.record.metrics);
end
% Reuse the two candidates' six straights and the two completed left bends.
for n=1:height(previous.summary)
    oldRow=previous.summary(n,:); k=find(names==oldRow.candidate);
    if isempty(k), continue; end
    j=find(cellfun(@(d) d.row.path_id==oldRow.path && d.row.speed_mps==oldRow.speed_mps,declaration.scenarios));
    assert(isscalar(j));
    file=fullfile(sourceDir,oldRow.raw_file); raw=load(file,'run');
    [row,s]=summarize(raw.run,k,j,string(file),"REUSED_PRE_FIX",oldPlant,NaN,false);
    assert(abs(row.ey_rmse_m-oldRow.ey_rmse_m)<1e-10);
    rows=[rows;row]; series{k,j}=s; %#ok<AGROW>
end
raw=load(fullfile(anchorDir,'raw.mat'),'run');
[row,s]=summarize(raw.run,1,6,string(fullfile(anchorDir,'raw.mat')), ...
    "REUSED_POST_FIX",newPlant,anchor.report.stats.wall_seconds,false);
rows=[rows;row]; series{1,6}=s;
assert(numel(rows)==9); checkpoint();
stopReason=""; runsExecuted=0;
for n=1:9
    k=pendingK(n); j=pendingJ(n); assert(isempty(series{k,j}));
    d=declaration.scenarios{j}; a=d.row;
    ctx=struct('tuning_set_id',"PAPER_MODEL_WEIGHT_ONLY_20260910",'candidate_id',names(k), ...
        'phase',"NOMINAL_CANDIDATE",'weights',table2struct(removevars(candidates(indices(k),:),'candidate')));
    key=names(k)+"_"+a.path_id+"_"+string(j);
    disp("RUN "+key); timedOut=false; wall=tic;
    watchdog=timer('ExecutionMode','fixedSpacing','Period',5,'TimerFcn',@observe,'BusyMode','drop');
    timerClean=onCleanup(@() disposeResumeTimer(watchdog)); start(watchdog);
    run=fixed_mpc_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
        a.random_seed,struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad), ...
        struct('rhoCalpha',a.rho_calpha),a.requested_duration_s,ctx);
    disposeResumeTimer(watchdog); clear timerClean; wallSeconds=toc(wall);
    file=fullfile('runs',key+".mat"); guard(file);
    save(fullfile(out,file),'run','ctx','a','wallSeconds','timedOut','-v7.3');
    runsExecuted=runsExecuted+1;
    if string(run.execution_status)~="COMPLETED"
        stopReason="SIMULATION_EXCEPTION: "+key; break;
    end
    [row,s]=summarize(run,k,j,string(fullfile(out,file)),"NEW_POST_FIX",newPlant,wallSeconds,timedOut);
    rows=[rows;row]; series{k,j}=s; checkpoint(); disp(jsonencode(row)); %#ok<AGROW>
    if timedOut
        stopReason="WALL_LIMIT: "+key; break;
    end
end
summary=struct2table(rows); assessments=struct([]);
for k=1:2
    block=summary(summary.candidate==names(k) & summary.path~="straight_L60",:);
    allAvailable=height(block)==6;
    numericalPass=allAvailable && all(block.original_bend_rule_pass);
    assessments=[assessments;struct('candidate',names(k),'available_bends',height(block), ...
        'original_numeric_rules_pass',numericalPass,'all_sources_same_plant_version', ...
        numel(unique(summary.plant_sha256(summary.candidate==names(k))))==1, ...
        'validated_for_default_installation',false)]; %#ok<AGROW>
end
after=sourceHashes(root,before.path); assert(isequal(before,after));
report=struct('directory',out,'summary',summary,'assessment',struct2table(assessments), ...
    'series',{series},'baseline',{baseline},'declaration',resumeDeclaration, ...
    'new_runs',runsExecuted,'stop_reason',stopReason,'protected_sources_unchanged',true, ...
    'mhe_runs',0,'selected_weights_installed',false,'conclusion_allowed',false);
guard('report.mat'); save(fullfile(out,'report.mat'),'report','-v7.3');
guard('summary.csv'); writetable(summary,fullfile(out,'summary.csv'));
guard('assessment.csv'); writetable(report.assessment,fullfile(out,'assessment.csv'));
plotBends();
pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit=pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(out); disp(jsonencode(report.assessment)); disp("STOP_REASON="+stopReason);
    function [row,s]=summarize(run,k,j,file,origin,plantHash,wallSeconds,timeout)
        cfg=run.meta.controller_summary;
        assert(string(cfg.controller_config_hash)==declaration.config_hashes(indices(k)));
        assert(string(cfg.nonweight_config_hash)==declaration.base_fingerprint.nonweight_config_hash);
        assert(string(cfg.initial_parameter_snapshot_sha256)==previous.initial_snapshot_sha256);
        assert(run.meta.truth_isolation_wiring_verified && ~cfg.runtime_truth_reads_allowed && ...
            ~cfg.runtime_plant_parameter_reads_allowed && ~cfg.runtime_parameter_updates_allowed);
        metrics=pfcs_metrics(run); s=pfcs_performance_series(run,metrics);
        t=s.controller.t_s; ey=s.controller.ey_truth_m; tail=t>=t(end)-declaration.rules.straight_tail_window_s;
        last=find(abs(ey)>declaration.rules.settling_band_m,1,'last'); settling=0;
        if ~isempty(last), settling=Inf; if last<numel(t), settling=t(last+1); end, end
        a=declaration.scenarios{j}.row; limits=rad2deg(max(abs(s.truth.delta_rad)))<=33+1e-5 && ...
            rad2deg(max(abs(s.truth.delta_dot_rad_s)))<=16+1e-5;
        row=struct('candidate',names(k),'path',a.path_id,'speed_mps',a.speed_mps, ...
            'completed',s.scoring.end_reason=="PATH_END",'end_reason',s.scoring.end_reason, ...
            'end_time_s',t(end),'ey_rmse_m',s.summary.ey_rmse_m,'ey_peak_m',max(abs(ey)), ...
            'tail_rmse_m',sqrt(mean(ey(tail).^2)),'tail_peak_m',max(abs(ey(tail))), ...
            'final_ey_m',ey(end),'settling_time_s',settling, ...
            'qp_ok',all(s.controller.exitflag==1 & s.controller.fallback_code==0), ...
            'fallback_count',sum(s.controller.fallback_code~=0),'physical_limits_pass',limits, ...
            'scored_plant_valid',all(run.logs.truth.values(run.logs.truth.t<=t(end)+1e-10,31)==1), ...
            'angle_peak_deg',rad2deg(max(abs(s.truth.delta_rad))), ...
            'rate_peak_deg_s',rad2deg(max(abs(s.truth.delta_dot_rad_s))), ...
            'original_bend_rule_pass',false,'baseline_rmse_m',baseline{j}.summary.ey_rmse_m, ...
            'rmse_limit_m',NaN,'peak_limit_m',NaN,'origin',origin,'plant_sha256',plantHash, ...
            'wall_seconds',wallSeconds,'timed_out',timeout,'raw_file',file);
        assert(abs(sqrt(mean(ey.^2))-row.ey_rmse_m)<1e-10);
        if j>=4
            row.original_bend_rule_pass=row.completed && row.qp_ok && ~timeout;
            if baseline{j}.scoring.end_reason=="PATH_END"
                row.rmse_limit_m=(1+declaration.rules.bend_rmse_relative_allowance)*row.baseline_rmse_m + ...
                    declaration.rules.bend_rmse_absolute_allowance_m;
                row.peak_limit_m=baseline{j}.summary.ey_peak_abs_m+declaration.rules.bend_peak_absolute_allowance_m;
                row.original_bend_rule_pass=row.original_bend_rule_pass && ...
                    row.ey_rmse_m<=row.rmse_limit_m && row.ey_peak_m<=row.peak_limit_m;
            end
        end
    end
    function observe(~,~)
        if toc(wall)<resumeDeclaration.wall_limit_per_case_s, return; end
        models=find_system('SearchDepth',0,'Type','block_diagram');
        models=models(startsWith(string(models),'PFCS_FMPSR_'));
        if numel(models)==1
            timedOut=true; set_param(models{1},'SimulationCommand','stop');
        end
    end
    function checkpoint()
        guard('progress.mat'); save(fullfile(out,'progress.mat'),'rows','-v7.3');
        guard('progress.csv'); writetable(struct2table(rows),fullfile(out,'progress.csv'));
    end
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
    function plotBends()
        colors=[0 .32 .7;.82 .28 .08]; labels=["Heading/motion weights","Gentle tracking weights"];
        fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 11 7]);
        tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
        for plotJ=4:9
            ax=nexttile; b=baseline{plotJ}; plot(b.reference.x_m,b.reference.y_m,'k:','LineWidth',1.2); hold on;
            plot(b.truth.control_point_x_m,b.truth.control_point_y_m,'--','Color',[.6 .6 .6], ...
                'LineWidth',1,'DisplayName','Original (pre-fix)');
            for plotK=1:2
                s=series{plotK,plotJ}; if isempty(s), continue; end
                label=labels(plotK); if plotK==1 && plotJ<=5, label=label+" (pre-fix)"; end
                plot(s.truth.control_point_x_m,s.truth.control_point_y_m,'Color',colors(plotK,:), ...
                    'LineWidth',1.3,'DisplayName',label);
                if s.scoring.end_reason~="PATH_END"
                    plot(s.truth.control_point_x_m(end),s.truth.control_point_y_m(end),'x', ...
                        'Color',colors(plotK,:),'HandleVisibility','off');
                end
            end
            axis equal; xlabel('X (m)'); ylabel('Y (m)');
            title(sprintf('%s, %.2f m/s',erase(string(declaration.scenarios{plotJ}.row.path_id),"_R52"), ...
                declaration.scenarios{plotJ}.row.speed_mps),'Interpreter','none'); style(ax);
            h=findobj(ax,'Type','line'); set(h(end),'DisplayName','Reference'); legend('Location','best','FontSize',7);
        end
        sgtitle('Fixed prediction model | bend trajectories | pre-fix sources explicitly labelled');
        exportFigure(fig,'bend_trajectories');
        for side=1:2
            fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 11.5 8]);
            tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
            for col=1:3
                plotJ=3+(side-1)*3+col;
                for metric=1:3
                    ax=nexttile((metric-1)*3+col); hold on;
                    for plotK=0:2
                        if plotK==0, s=baseline{plotJ}; color=[.6 .6 .6]; ls='--'; label="Original (pre-fix)";
                        else
                            s=series{plotK,plotJ}; color=colors(plotK,:); ls='-'; label=labels(plotK);
                            if plotK==1 && plotJ<=5, label=label+" (pre-fix)"; end
                        end
                        if isempty(s), continue; end
                        if metric==1
                            t=s.controller.t_s; y=s.controller.ey_truth_m;
                        elseif metric==2
                            t=s.truth.t_s; y=rad2deg(s.truth.delta_rad);
                        else
                            t=s.truth.t_s; y=rad2deg(s.truth.delta_dot_rad_s);
                        end
                        plot(t,y,'LineStyle',ls,'Color',color,'LineWidth',1.1,'DisplayName',label);
                    end
                    if metric==1
                        ylabel('e_y (m)'); yline(0,'k:','HandleVisibility','off');
                    elseif metric==2
                        ylabel('Actual steering (deg)');
                    else
                        ylabel('Actual rate (deg/s)'); yline(-16,'k:','HandleVisibility','off'); yline(16,'k:','HandleVisibility','off');
                    end
                    xlabel('Time (s)'); style(ax);
                    if metric==1
                        title(sprintf('v = %.2f m/s',declaration.scenarios{plotJ}.row.speed_mps));
                        if col==1, legend('Location','best','FontSize',7); end
                    end
                end
            end
            sideNames=["Left turn","Right turn"]; fileNames=["left_bend_responses","right_bend_responses"];
            sgtitle(sideNames(side)+" | unchanged prediction model | mixed-version exploratory comparison");
            exportFigure(fig,fileNames(side));
        end
    end
    function exportFigure(fig,name)
        guard(name+".png"); exportgraphics(fig,fullfile(out,name+".png"),'Resolution',450);
        guard(name+".pdf"); exportgraphics(fig,fullfile(out,name+".pdf"),'ContentType','vector'); close(fig);
    end
end

function disposeResumeTimer(t)
if ~isempty(t) && isvalid(t), stop(t); delete(t); end
end

function report=gentleMatrix(root,sourceDir)
% Approved 2026-09-11: fresh twelve-case Fixed-only evaluation, no install.
resultRoot=fullfile(root,'results','fixed_mpc_path_speed_matrix');
audit=pfcs_result_lifecycle('inspect',resultRoot,sourceDir); assert(audit.manifest_verified);
weightDir=fullfile(root,'results','fixed_prediction_weight_validation','resume_20260910_223330_896');
audit=pfcs_result_lifecycle('inspect',fileparts(weightDir),weightDir); assert(audit.manifest_verified);
old=load(fullfile(weightDir,'report.mat'),'report');
original=old.report.declaration.original;
candidate=original.candidate_table(original.candidate_table.candidate=="gentle_tracking",:);
assert(height(candidate)==1);
weights=table2struct(removevars(candidate,'candidate'));
assert(weights.qEy==6.25 && weights.qEpsi==7.5 && weights.qVy==0.5 && ...
    weights.qR==4 && weights.rDu==200 && weights.qDelta==0.001 && ...
    weights.qDeltaDot==0.001 && weights.rTerminalInput==50 && weights.slackWeight==1e5);
before=sourceHashes(root,old.report.declaration.protected_sources.path);
assert(isequal(before,old.report.declaration.protected_sources));
config=controller_config(); fields=fieldnames(weights);
for f=1:numel(fields), config.(fields{f})=weights.(fields{f}); end
fingerprint=pfcs_controller_config_fingerprint(config);
manifest=readtable(fullfile(sourceDir,'scenario_summary.csv'),'TextType','string');
manifest=sortrows(manifest,'scenario_order');
paths=["straight_L60","turn_left_R52","turn_right_R52","compound_omega_L60_S3_R52"];
assert(height(manifest)==12 && numel(unique(manifest.scenario_id))==12);
for p=1:4
    assert(isequal(sort(manifest.speed_mps(manifest.path_id==paths(p))),[0.8;1.25;2]));
end
scenarios=cell(12,1);
for n=1:12
    d=load(fullfile(sourceDir,manifest.raw_mat_relative_path(n)),'record');
    scenarios{n}=struct('path',d.record.run.path,'row',d.record.declaration);
end
out=fullfile(resultRoot,['gentle_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','GENTLE_FIXED_TWELVE_SCENARIOS','conclusion_allowed',false));
leaseClean=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
harnessClean=onCleanup(@() fixed_mpc_scenario_runner('reset'));
guard('scenarios'); mkdir(fullfile(out,'scenarios'));
guard('figures'); mkdir(fullfile(out,'figures'));
declaration=struct('source_scenarios',sourceDir,'weight_source',weightDir,'weights',weights, ...
    'config_fingerprint',fingerprint,'scenarios',{scenarios},'protected_sources',before, ...
    'wall_limits_s',max(180,2*manifest.requested_duration_s),'stagnation_window_s',60, ...
    'stagnation_progress_s',1e-4,'all_simulations_fresh',true,'conclusion_allowed',false, ...
    'entry_source',fileread([mfilename('fullpath') '.m']));
guard('predeclared.mat'); save(fullfile(out,'predeclared.mat'),'declaration','-v7.3');
guard('weights.csv'); writetable(candidate,fullfile(out,'weights.csv'));
guard('protected_sources.csv'); writetable(before,fullfile(out,'protected_sources.csv'));
rows=struct([]); series=cell(12,1); stopReason="";
for n=1:12
    d=scenarios{n}; a=d.row; disp("RUN GENTLE "+a.scenario_id);
    directory=fullfile('scenarios',a.scenario_id); guard(directory); mkdir(fullfile(out,directory));
    file=fullfile(directory,'raw_scenario_record.mat');
    ctx=struct('tuning_set_id',"PAPER_MODEL_WEIGHT_ONLY_20260910", ...
        'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',weights);
    timedOut=false; stalled=false; progress=zeros(0,2); wall=tic;
    currentWallLimit=declaration.wall_limits_s(n);
    watchdog=timer('ExecutionMode','fixedSpacing','Period',5,'BusyMode','drop','TimerFcn',@observeMatrix);
    timerClean=onCleanup(@() disposeResumeTimer(watchdog)); start(watchdog);
    run=fixed_mpc_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
        a.random_seed,struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad), ...
        struct('rhoCalpha',a.rho_calpha),a.requested_duration_s,ctx);
    disposeResumeTimer(watchdog); clear timerClean; wallSeconds=toc(wall);
    record=struct('schema_version',"PFCS_GENTLE_FIXED_MATRIX_RECORD_V1", ...
        'status',"EXPLORATORY_NOT_OFFICIAL",'dataset_role',"DIAGNOSTIC_ONLY", ...
        'controller_classification',"Fixed-MPC",'conclusion_allowed',false, ...
        'declaration',a,'run_context',ctx,'run',run,'wall_seconds',wallSeconds, ...
        'timed_out',timedOut,'stalled',stalled,'progress',progress);
    guard(file); save(fullfile(out,file),'record','-v7.3');
    row=struct('scenario_order',a.scenario_order,'scenario_id',a.scenario_id,'path_id',a.path_id, ...
        'speed_mps',a.speed_mps,'execution_status',string(run.execution_status), ...
        'outcome_status',"FAILURE",'termination_reason',string(run.termination.logical_reason), ...
        'path_completion_percent',NaN,'truth_ey_rmse_m',NaN,'truth_ey_peak_abs_m',NaN, ...
        'truth_epsi_rmse_rad',NaN,'tail_ey_rmse_m',NaN,'final_ey_m',NaN, ...
        'scoring_end_time_s',NaN,'qp_success_fraction',NaN,'fallback_count',NaN, ...
        'plant_valid',false,'constraints_ok',false,'angle_peak_deg',NaN,'rate_peak_deg_s',NaN, ...
        'config_hash',"",'initial_snapshot_sha256',"",'truth_isolation_verified',false, ...
        'wall_seconds',wallSeconds,'timed_out',timedOut,'stalled',stalled, ...
        'simulation_reused',false,'raw_mat_relative_path',string(file),'conclusion_allowed',false);
    if string(run.execution_status)=="COMPLETED"
        cfg=run.meta.controller_summary;
        assert(string(cfg.controller_config_hash)==fingerprint.controller_config_hash);
        assert(string(cfg.nonweight_config_hash)==fingerprint.nonweight_config_hash);
        isolation=run.meta.truth_isolation_wiring_verified && ~cfg.runtime_truth_reads_allowed && ...
            ~cfg.runtime_plant_parameter_reads_allowed && ~cfg.runtime_parameter_updates_allowed;
        assert(isolation);
        assert(string(cfg.initial_parameter_snapshot_sha256)== ...
            "df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f");
        metrics=pfcs_metrics(run); s=pfcs_performance_series(run,metrics); series{n}=s;
        ct=s.controller; tail=ct.t_s>=ct.t_s(end)-10;
        row.outcome_status=string(metrics.outcome_status);
        row.path_completion_percent=metrics.tracking_path_completion_percent;
        row.truth_ey_rmse_m=metrics.tracking_true_ey_rmse_m;
        row.truth_ey_peak_abs_m=metrics.tracking_true_ey_peak_abs_m;
        row.truth_epsi_rmse_rad=metrics.tracking_true_epsi_rmse_rad;
        row.tail_ey_rmse_m=sqrt(mean(ct.ey_truth_m(tail).^2)); row.final_ey_m=ct.ey_truth_m(end);
        row.scoring_end_time_s=s.scoring.end_time_s;
        row.qp_success_fraction=mean(ct.exitflag==1); row.fallback_count=sum(ct.fallback_code~=0);
        row.plant_valid=all(s.truth.valid==1);
        row.angle_peak_deg=rad2deg(max(abs(s.truth.delta_rad)));
        row.rate_peak_deg_s=rad2deg(max(abs(s.truth.delta_dot_rad_s)));
        row.constraints_ok=row.angle_peak_deg<=33+1e-5 && row.rate_peak_deg_s<=16+1e-5 && ...
            max(abs(ct.delta_cmd_rad))<=deg2rad(32)+1e-8 && ...
            max(abs(ct.delta_cmd_rate_rad_s))<=deg2rad(16)+1e-8;
        row.config_hash=string(cfg.controller_config_hash);
        row.initial_snapshot_sha256=string(cfg.initial_parameter_snapshot_sha256);
        row.truth_isolation_verified=isolation;
        assert(abs(sqrt(mean(ct.ey_truth_m.^2))-row.truth_ey_rmse_m)<1e-10);
        record.metrics=metrics; record.artifact_policy=pfcs_run_artifact_policy(run);
    end
    record.summary=row; guard(file); save(fullfile(out,file),'record','-v7.3');
    rows=[rows;row]; %#ok<AGROW>
    guard('progress.csv'); writetable(struct2table(rows),fullfile(out,'progress.csv'));
    disp(jsonencode(row));
    if ~isempty(series{n}), plotGentleScenario(series{n},a); end
    if timedOut || stalled || string(run.execution_status)~="COMPLETED"
        stopReason="Execution stopped at "+a.scenario_id; break;
    end
end
assert(isequal(before,sourceHashes(root,before.path)));
summary=struct2table(rows);
report=struct('directory',out,'declaration',declaration,'summary',summary,'series',{series}, ...
    'complete_coverage',height(summary)==12,'stop_reason',stopReason, ...
    'protected_sources_unchanged',true,'default_weights_installed',false, ...
    'mhe_runs',0,'conclusion_allowed',false);
guard('report.mat'); save(fullfile(out,'report.mat'),'report','-v7.3');
guard('scenario_summary.csv'); writetable(summary,fullfile(out,'scenario_summary.csv'));
for p=1:4, plotGentlePath(paths(p)); end
pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit=pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(out); disp(jsonencode(struct('complete_coverage',report.complete_coverage, ...
    'success_count',sum(summary.outcome_status=="SUCCESS"),'stop_reason',stopReason)));
    function observeMatrix(~,~)
        models=find_system('SearchDepth',0,'Type','block_diagram');
        models=models(startsWith(string(models),'PFCS_FMPSR_'));
        if numel(models)~=1, return; end
        model=models{1}; elapsed=toc(wall); time=get_param(model,'SimulationTime');
        progress=[progress;elapsed time];
        prior=find(progress(:,1)<=elapsed-declaration.stagnation_window_s & progress(:,2)>0,1,'last');
        stalled=~isempty(prior) && time-progress(prior,2)<declaration.stagnation_progress_s;
        timedOut=elapsed>=currentWallLimit;
        if stalled || timedOut, set_param(model,'SimulationCommand','stop'); end
    end
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
    function plotGentleScenario(s,a)
        fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 10.5 9]);
        tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
        ax=nexttile; drawTrajectory(ax,s,a.path_id);
        for metric=1:5
            ax=nexttile; drawResponse(ax,s,metric);
        end
        sgtitle(sprintf('Fixed-MPC | %s | %.2f m/s | %s',prettyPath(a.path_id),a.speed_mps,s.scoring.end_reason), ...
            'Interpreter','none');
        exportGentle(fig,fullfile('figures',a.scenario_id));
    end
    function plotGentlePath(pathId)
        ids=find(manifest.path_id==pathId); available=ids(~cellfun(@isempty,series(ids)));
        if isempty(available), return; end
        fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 11.5 10.5]);
        tiledlayout(4,3,'TileSpacing','compact','Padding','compact');
        for col=1:3
            ix=ids(col); s=series{ix}; ax=nexttile(col);
            if isempty(s), text(.1,.5,'Not executed'); axis off; continue; end
            drawTrajectory(ax,s,pathId); title(sprintf('v = %.2f m/s',manifest.speed_mps(ix)));
            for metric=1:3
                ax=nexttile(metric*3+col);
                responseIndices=[1 3 4]; drawResponse(ax,s,responseIndices(metric));
            end
        end
        sgtitle("Fixed-MPC, gentle weights | "+prettyPath(pathId),'Interpreter','none');
        exportGentle(fig,fullfile('figures',pathId+"_tracking"));
    end
    function drawTrajectory(ax,s,pathId)
        plot(ax,s.reference.x_m,s.reference.y_m,'k--','LineWidth',1.1); hold(ax,'on');
        plot(ax,s.truth.control_point_x_m,s.truth.control_point_y_m,'Color',[0 .32 .7],'LineWidth',1.3);
        if s.scoring.end_reason~="PATH_END"
            plot(ax,s.truth.control_point_x_m(end),s.truth.control_point_y_m(end),'rx','LineWidth',1.5, ...
                'MarkerSize',8,'HandleVisibility','off');
        end
        if pathId~="straight_L60", axis(ax,'equal'); end
        xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); legend(ax,'Reference','Actual','Location','best','FontSize',8); style(ax);
    end
    function drawResponse(ax,s,metric)
        ct=s.controller; tr=s.truth; hold(ax,'on');
        switch metric
            case 1
                plot(ax,ct.t_s,ct.ey_truth_m,'Color',[0 .32 .7],'LineWidth',1.2);
                yline(ax,0,'k:'); ylabel(ax,'e_y (m)');
            case 2
                plot(ax,ct.t_s,rad2deg(ct.epsi_truth_rad),'Color',[0 .32 .7],'LineWidth',1.2);
                yline(ax,0,'k:'); ylabel(ax,'e_{\psi} (deg)');
            case 3
                stairs(ax,ct.t_s,rad2deg(ct.delta_cmd_rad),'k--','LineWidth',1);
                plot(ax,tr.t_s,rad2deg(tr.delta_rad),'Color',[0 .32 .7],'LineWidth',1.2);
                yline(ax,-33,':','HandleVisibility','off'); yline(ax,33,':','HandleVisibility','off');
                ylabel(ax,'Steering (deg)'); legend(ax,'Command','Actual','Location','best','FontSize',8);
            case 4
                plot(ax,tr.t_s,rad2deg(tr.delta_dot_rad_s),'Color',[0 .32 .7],'LineWidth',1.2);
                yline(ax,-16,'k:'); yline(ax,16,'k:'); ylabel(ax,'Actual rate (deg/s)');
            case 5
                plot(ax,tr.t_s,rad2deg(tr.yaw_rate_rad_s),'Color',[0 .32 .7],'LineWidth',1.2);
                ylabel(ax,'Yaw rate (deg/s)');
        end
        xlabel(ax,'Time (s)'); style(ax);
    end
    function exportGentle(fig,name)
        guard(name+".png"); exportgraphics(fig,fullfile(out,name+".png"),'Resolution',450);
        guard(name+".pdf"); exportgraphics(fig,fullfile(out,name+".pdf"),'ContentType','vector'); close(fig);
    end
end

function name=prettyPath(pathId)
names=["Straight","Left turn","Right turn","Double Omega (3 m row spacing)"];
ids=["straight_L60","turn_left_R52","turn_right_R52","compound_omega_L60_S3_R52"];
name=names(ids==pathId); assert(isscalar(name));
end

function style(ax)
set(ax,'FontName','Times New Roman','FontSize',10,'LineWidth',0.8,'Box','on'); grid(ax,'on');
end

function tbl=sourceHashes(root,paths)
sha=strings(size(paths));
for k=1:numel(paths)
    f=fopen(fullfile(root,paths(k)),'rb'); assert(f>=0);
    c=onCleanup(@() fclose(f)); data=fread(f,Inf,'*uint8'); clear c;
    md=java.security.MessageDigest.getInstance('SHA-256'); md.update(data);
    sha(k)=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
tbl=table(paths,sha,'VariableNames',{'path','sha256'});
end

function report=reviewSaved(root,sourceDir)
% No simulation: preserve and seal completed records from an interrupted batch.
sourceDir=char(sourceDir);
d=load(fullfile(sourceDir,'predeclared.mat'),'declaration'); declaration=d.declaration;
p=load(fullfile(sourceDir,'progress.mat'),'rows','eligible');
rows=p.rows; summary=struct2table(rows);
assert(height(summary)==23,'This recovery is scoped to the 23 completed records.');
after=sourceHashes(root,declaration.protected_sources.path);
assert(isequal(after,declaration.protected_sources));
resultRoot=fullfile(root,'results','fixed_prediction_weight_validation');
out=fullfile(resultRoot,['review_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','PARTIAL_WEIGHT_TUNING_REVIEW','conclusion_allowed',false));
clean=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
guard('runs'); mkdir(fullfile(out,'runs'));
series=cell(height(summary),1); snapshot=strings(height(summary),1);
for n=1:height(summary)
    raw=load(fullfile(sourceDir,summary.raw_file(n)),'run','metrics','row');
    metrics=pfcs_metrics(raw.run); s=pfcs_performance_series(raw.run,metrics);
    assert(abs(metrics.tracking_true_ey_rmse_m-summary.ey_rmse_m(n))<1e-10);
    assert(string(raw.run.meta.controller_summary.nonweight_config_hash)==declaration.base_fingerprint.nonweight_config_hash);
    assert(~raw.run.meta.controller_summary.runtime_truth_reads_allowed);
    assert(~raw.run.meta.controller_summary.runtime_plant_parameter_reads_allowed);
    assert(~raw.run.meta.controller_summary.runtime_parameter_updates_allowed);
    snapshot(n)=string(raw.run.meta.controller_summary.initial_parameter_snapshot_sha256);
    series{n}=s;
    guard(summary.raw_file(n)); copyfile(fullfile(sourceDir,summary.raw_file(n)),fullfile(out,summary.raw_file(n)));
end
assert(numel(unique(snapshot))==1);
assert(snapshot(1)=="df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f");
originalHashes=sourceHashes(sourceDir,summary.raw_file);
copiedHashes=sourceHashes(out,summary.raw_file); assert(isequal(originalHashes,copiedHashes));
report=struct('directory',out,'source_directory',sourceDir,'summary',summary,'series',{series}, ...
    'declaration',declaration,'straight_pass',p.eligible,'protected_sources_unchanged',true, ...
    'initial_snapshot_sha256',snapshot(1),'raw_copies_verified',true,'raw_hashes',copiedHashes, ...
    'completed_simulations',height(summary),'interrupted_scenario',"heading_motion / turn_left_R52 / 2.0 m/s", ...
    'interruption_reason',"Externally stopped after approximately five minutes without scenario completion; no final raw trajectory for this scenario.", ...
    'selected_weights_installed',false,'mhe_runs',0,'conclusion_allowed',false);
guard('report.mat'); save(fullfile(out,'report.mat'),'report','-v7.3');
guard('summary.csv'); writetable(summary,fullfile(out,'summary.csv'));
guard('raw_hashes.csv'); writetable(copiedHashes,fullfile(out,'raw_hashes.csv'));
guard('protected_sources.csv'); writetable(after,fullfile(out,'protected_sources.csv'));
guard('candidates.csv'); writetable(declaration.candidate_table,fullfile(out,'candidates.csv'));
guard('predeclared.mat'); copyfile(fullfile(sourceDir,'predeclared.mat'),fullfile(out,'predeclared.mat'));
for candidate=["smooth_200","heading_motion"]
    fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 11.5 8]);
    tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
    speeds=[0.8 1.25 2];
    for col=1:3
        b=series{find(summary.candidate=="original" & summary.speed_mps==speeds(col),1)};
        s=series{find(summary.candidate==candidate & summary.path=="straight_L60" & summary.speed_mps==speeds(col),1)};
        ax=nexttile(col); plot(b.reference.x_m,b.reference.y_m,'k:','LineWidth',1); hold on;
        plot(b.truth.control_point_x_m,b.truth.control_point_y_m,'--','Color',[.6 .2 .15],'LineWidth',1.1);
        plot(s.truth.control_point_x_m,s.truth.control_point_y_m,'Color',[0 .32 .7],'LineWidth',1.2);
        xlabel('X (m)'); ylabel('Y (m)'); title(sprintf('v = %.2f m/s',speeds(col))); style(ax);
        if col==1, legend('Reference','Original weights','Candidate weights','Location','best'); end
        ax=nexttile(3+col); plot(b.controller.t_s,b.controller.ey_truth_m,'--','Color',[.6 .2 .15],'LineWidth',1.1); hold on;
        plot(s.controller.t_s,s.controller.ey_truth_m,'Color',[0 .32 .7],'LineWidth',1.2);
        yline(0,'k:','HandleVisibility','off'); xlabel('Time (s)'); ylabel('e_y (m)'); style(ax);
        ax=nexttile(6+col); plot(b.truth.t_s,rad2deg(b.truth.delta_rad),'--','Color',[.6 .2 .15],'LineWidth',1.1); hold on;
        plot(s.truth.t_s,rad2deg(s.truth.delta_rad),'Color',[0 .32 .7],'LineWidth',1.2);
        xlabel('Time (s)'); ylabel('Actual steering (deg)'); style(ax);
    end
    if candidate=="smooth_200", heading="Fixed prediction model: only input-increment weight 12.5 to 200";
    else, heading="Fixed prediction model: input-increment, heading and lateral-motion weights adjusted"; end
    sgtitle(heading);
    filename="straight_"+candidate+".png"; guard(filename);
    exportgraphics(fig,fullfile(out,filename),'Resolution',450); close(fig);
end
% Do not silently present incomplete bend/MHE coverage as a successful package.
pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit=pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(jsonencode(struct('directory',out,'copied_raw_count',height(summary), ...
    'raw_copies_verified',true,'protected_sources_unchanged',true,'mhe_runs',0)));
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
end
