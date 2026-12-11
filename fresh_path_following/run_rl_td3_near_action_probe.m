function varargout=run_rl_td3_near_action_probe(action,varargin)
%RUN_RL_TD3_NEAR_ACTION_PROBE Eight TRAIN-only frozen-policy interventions.
% Only 'run' performs simulations. No optimizer or policy-selection operation.
if nargin>0 && isa(action,'Simulink.MSFcnRunTimeBlock')
    localController(action); return;
end
if nargin==0,action="static";end
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
switch string(action)
    case "static"
        messages=checkcode(mfilename('fullpath'),'-id');
        disp(messages); proof=prepare(root);
        varargout={struct('messages',messages,'proof',proof)};
    case "preflight"
        varargout={prepare(root)};
    case "run"
        varargout={runProbe(root)};
    otherwise
        error('PFCS:NearAction:Operation','Only static, preflight and run are supported.');
end
end

function [proof,source,old,bases,plan,inputFiles]=prepare(root)
oldDir=fullfile(root,'results','rl_td3_preview_training','current_policy_direction_20260916_230545_505');
sourceFile=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat');
s=load(sourceFile,'state'); source=s.state; cfg=source.cfg;
z=load(fullfile(oldDir,'declaration.mat'),'identity','plan','cfg','source','runtime_hashes');
w=load(fullfile(oldDir,'training_data.mat'),'data'); old=w.data;
hash=fingerprints(root,string(strrep(sourceFile,[root filesep],'')));
assert(hash.sha256=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6", ...
    'PFCS:NearAction:Source','Adopted policy identity changed.');
assert(source.actor_step==30 && cfg.Ts==.2 && cfg.observation_dimension==12 && ...
    cfg.learn.gamma==.99 && cfg.learn.batch_size==128 && ...
    abs(cfg.action_step_rad-deg2rad(3.2))<1e-12 && ...
    abs(cfg.action_upper_rad-deg2rad(32))<1e-12 && cfg.action_lower_rad==-cfg.action_upper_rad && ...
    abs(cfg.action_rate_limit_rad_s-deg2rad(16))<1e-12, ...
    'PFCS:NearAction:Config','Frozen configuration changed.');
assert(isequaln(z.cfg,cfg) && isequaln(z.source.actor,source.actor) && ...
    z.identity.source_sha256==hash.sha256,'PFCS:NearAction:Source','Original experiment used another source.');
expected=sort({'role';'obs';'action';'returns';'time';'intervened';'trajectory_id'; ...
    'pairs';'next';'reward';'done';'remaining';'next_remaining'});
assert(isequal(sort(fieldnames(old)),expected) && old.role=="TRAIN" && ...
    size(old.obs,2)==2080 && numel(old.pairs.base_index)==8, ...
    'PFCS:NearAction:Split','Expected only the original TRAIN pool.');
p=z.plan(z.plan.role=="TRAIN",:);
assert(height(p)==10 && isequal(unique(p.group).',[1,2]) && ...
    isequal(p.trajectory_id(p.action_offset==0).',[1,6]), ...
    'PFCS:NearAction:Plan','Original TRAIN identity differs.');
bases=cell(1,2); plan=table(); id=100;
for group=1:2
    bp=p(p.group==group & p.action_offset==0,:);
    raw=fullfile(oldDir,sprintf('raw_%03d.mat',bp.trajectory_id));
    q=load(raw,'run','declaration'); bases{group}=q.run;
    assert(isequaln(q.declaration,bp) && string(q.run.dataset_role)=="TRAIN" && ...
        string(q.run.termination.logical_reason)=="PATH_END_REACHED");
    c=q.run.config;
    assert(c.vx_ref_mps==1.25 && c.initial_s_m==2 && ...
        c.initial_ey_m==bp.ey_m && c.initial_epsi_rad==0 && c.random_seed==bp.seed && ...
        c.rho_calpha==1.10 && c.requested_duration_s==76.4 && ...
        string(c.load_id)=="empty" && string(c.sensor_profile)=="SENS-IDEAL-SYNC");
    assert(q.run.path.totalLength==60 && q.run.meta.plant_solver=="ode15s" && ...
        q.run.meta.wall_clock_limit_s==180 && ~q.run.meta.training_exploration);
    for time=[0,16]
        i=find(old.trajectory_id==bp.trajectory_id & abs(old.time-time)<1e-10);
        assert(isscalar(i));
        pair=find(old.pairs.base_index==i); j=old.pairs.alt_index(pair);
        assert(numel(j)==2 && max(abs(sort(double(old.action(j)-old.action(i)))-[-.025,.025]))<1e-6);
        ob=aligned(q.run.logs.policy_trace,time);
        assert(max(abs(ob(1:12).'-double(old.obs(:,i))))<1e-6);
        for offset=[-.0125,.0125]
            id=id+1;
            row=table(id,group,"TRAIN",bp.ey_m,0,bp.seed,bp.trajectory_id,time,offset, ...
                'VariableNames',{'trajectory_id','group','role','ey_m','epsi_rad','seed', ...
                'baseline_id','probe_time_s','action_offset'});
            plan=[plan;row]; %#ok<AGROW>
        end
    end
end
assert(height(plan)==8 && numel(unique(plan.trajectory_id))==8);
normalize=@(s)strtrim(strrep(s,sprintf('\r\n'),sprintf('\n')));
reference=normalize(fileread(fullfile(root,'run_rl_td3_current_policy_direction.m')));
own=normalize(fileread(fullfile(root,'run_rl_td3_near_action_probe.m')));
refTail=extractAfter(string(reference),"% BEGIN CURRENT POLICY RUNNER COPY"+newline);
ownTail=extractAfter(string(own),"% BEGIN CURRENT POLICY RUNNER COPY"+newline);
refTail=strrep(refTail,"'run_rl_td3_current_policy_direction'","'run_rl_td3_near_action_probe'");
assert(strcmp(refTail,ownTail),'PFCS:NearAction:Copy','Runner/controller changed outside callback routing.');
protected=["run_rl_td3_current_policy_direction.m","audit_rl_td3_current_policy_direction.m", ...
    "src/rl_td3_preview_learner.m"];
current=fingerprints(root,protected);
for k=1:numel(current)
    match=find(string({z.runtime_hashes.name})==current(k).name);
    assert(isscalar(match) && z.runtime_hashes(match).sha256==current(k).sha256, ...
        'PFCS:NearAction:Runtime','A protected source changed since the baseline.');
end
inputFiles=[string(sourceFile),string(fullfile(oldDir,'declaration.mat')), ...
    string(fullfile(oldDir,'training_data.mat')),string(fullfile(oldDir,'raw_001.mat')), ...
    string(fullfile(oldDir,'raw_006.mat')),string(fullfile(root,protected)), ...
    string(fullfile(root,'run_rl_td3_near_action_probe.m'))];
proof=struct('source_file',string(sourceFile),'source_sha256',hash.sha256, ...
    'old_directory',string(oldDir),'old_train_samples',2080,'old_pairs',8, ...
    'new_attempt_limit',8,'actor_updates',0,'critic_updates',0,'validation_reads',0, ...
    'runner_and_controller_copy_match',true,'protected_source_match',true, ...
    'plan',plan,'conclusion_allowed',false);
end

function report=runProbe(root)
[proof,source,old,bases,plan,inputFiles]=prepare(root); cfg=source.cfg;
inputHashes=absoluteHashes(inputFiles);
stamp=string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("near_action_probe_"+stamp));
identity=struct('status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'purpose',"TRAIN_NEAR_ACTION_LABELS_ONLY",'maximum_attempts',8, ...
    'actor_updates',0,'critic_updates',0,'optimizer_updates',0,'validation_reads',0, ...
    'source_sha256',proof.source_sha256,'ranking_tolerance',1e-4, ...
    'new_normalized_offsets',[-.0125,.0125],'command_offsets_deg',[-.04,.04], ...
    'data_usage',"PAIRED_RETURN_DIFFERENCE_ONLY_NOT_TD_OR_MC_POOL", ...
    'stop_rule',"FAILED_ATTEMPT_STOPS_NO_RETRY_NO_EXTRA_SAMPLING");
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
g=struct('root',resultRoot,'directory',directory,'lease',lease);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',g.root,g.directory,g.lease)); %#ok<NASGU>
originalRng=rng; restoreRng=onCleanup(@()rng(originalRng)); %#ok<NASGU>
put(g,'declaration.mat',struct('identity',identity,'proof',proof,'plan',plan, ...
    'cfg',cfg,'input_hashes_before',inputHashes));
writeTable(g,'trajectory_plan.csv',plan);
attempts=table(); admission=table(); pairs=table(); data=cell(1,8); metricsRows=table();
fprintf('NEAR_ACTION_DIRECTORY=%s\n',directory);
try
    for group=1:2
        metrics=pfcs_metrics(bases{group},struct('controllerTsS',cfg.Ts));
        metricsRows=[metricsRows;metricRow(plan.baseline_id(find(plan.group==group,1)),group,NaN,0,metrics)]; %#ok<AGROW>
    end
    for z=1:height(plan)
        item=plan(z,:); base=bases{item.group};
        policy=rl_td3_preview_learner('policy',source);
        policy.probe_enabled=true; policy.probe_time_s=item.probe_time_s;
        trace=aligned(base.logs.policy_trace,item.probe_time_s);
        policy.expected_probe_observation=trace(1:12).';
        policy.probe_action=trace(13)+item.action_offset;
        previous=trace(8)*cfg.action_upper_rad;
        assert(abs(policy.probe_action)<1 && ...
            previous+cfg.action_step_rad*policy.probe_action>cfg.action_lower_rad && ...
            previous+cfg.action_step_rad*policy.probe_action<cfg.action_upper_rad, ...
            'PFCS:NearAction:Saturation','The declared probe would be clipped.');
        context=struct('dataset_role',"TRAIN",'study_purpose',"FROZEN_PI0_NEAR_ACTION_LABELS", ...
            'conclusion_allowed',false,'plant_solver',"ode15s",'wall_clock_limit_s',180, ...
            'training_exploration',false,'policy_artifact',struct('role',"FROZEN_ADOPTED_PI0", ...
            'run_id',"small_joint_20260914_212745_527"));
        errors=struct('ey',item.ey_m,'ePsi',item.epsi_rad,'s',2);
        attempts=[attempts;table(item.trajectory_id,"STARTED","", ...
            'VariableNames',{'trajectory_id','status','termination'})]; %#ok<AGROW>
        put(g,'attempts.mat',struct('attempts',attempts));
        fprintf('NEAR_ACTION_ATTEMPT %d/8 ey=%+.2f t=%.0f command=%+.3f deg\n', ...
            z,item.ey_m,item.probe_time_s,rad2deg(item.action_offset*cfg.action_step_rad));
        run=localRollout(base.path,1.25,'empty','SENS-IDEAL-SYNC',item.seed,errors, ...
            76.4,policy,struct('rhoCalpha',1.10),context);
        put(g,sprintf('raw_%03d.mat',item.trajectory_id),struct('run',run,'declaration',item));
        attempts.termination(end)=string(run.termination.logical_reason);
        assert(string(run.termination.logical_reason)=="PATH_END_REACHED" && ...
            ~run.meta.wall_clock_timeout_observed,'PFCS:NearAction:Terminal','Attempt did not complete.');
        metrics=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
        violation=[metrics.constraint_command_angle_sample_count,metrics.constraint_command_rate_sample_count, ...
            metrics.constraint_physical_angle_sample_count,metrics.constraint_physical_rate_sample_count];
        assert(all(violation==0),'PFCS:NearAction:Constraint','A physical constraint was violated.');
        clean=struct('path',run.path,'refCfg',run.refCfg, ...
            'termination',struct('logical_reason',run.termination.logical_reason, ...
            'logical_time_s',run.termination.logical_time_s), ...
            'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
            'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
        [batch,c,contextProof]=run_rl_td3_frozen_critic_diagnosis('context',clean,cfg);
        prefix=prefixProof(base,run,item.probe_time_s);
        b=run_rl_td3_current_policy_direction('suffix',batch,c,item,cfg);
        pi0=double(extractdata(predict(source.actor,dlarray(b.obs,'CB'))));
        expected=pi0; expected(b.intervened)=expected(b.intervened)+item.action_offset;
        actionError=max(abs(expected-double(b.action)));
        assert(actionError<5e-6,'PFCS:NearAction:Policy','Unexpected policy action.');
        tr=double(run.logs.policy_trace.values); applied=double(run.logs.applied.values);
        assert(isequal(run.logs.applied.t,run.logs.policy_trace.t));
        rebuilt=min(max([0;applied(1:end-1)]+cfg.action_step_rad*tr(:,13),cfg.action_lower_rad),cfg.action_upper_rad);
        commandError=max(abs(rebuilt-applied)); assert(commandError<1e-9);
        atProbe=aligned(run.logs.applied,item.probe_time_s)-aligned(base.logs.applied,item.probe_time_s);
        physicalDifferenceError=abs(atProbe-item.action_offset*cfg.action_step_rad);
        assert(physicalDifferenceError<1e-9);
        rewards=double(batch.reward); independent=zeros(size(rewards)); acc=0;
        for k=numel(rewards):-1:1,acc=rewards(k)+cfg.learn.gamma*acc;independent(k)=acc;end
        keep=c.time>=b.time(1)-1e-10; returnError=max(abs(b.returns-independent(keep)));
        assert(returnError<1e-8);
        i=find(old.trajectory_id==item.baseline_id & abs(old.time-item.probe_time_s)<1e-10);
        assert(isscalar(i) && max(abs(double(old.obs(:,i))-double(b.obs(:,1))))<1e-7 && ...
            abs(old.remaining(i)-b.remaining(1))<1e-8);
        newPair=table(item.trajectory_id,item.group,item.ey_m,item.probe_time_s, ...
            item.action_offset,rad2deg(atProbe),double(old.returns(i)),double(b.returns(1)), ...
            double(b.returns(1)-old.returns(i)), ...
            'VariableNames',{'trajectory_id','group','initial_ey_m','probe_time_s','action_offset', ...
            'command_offset_deg','baseline_return','intervention_return','delta_return'});
        pairs=[pairs;newPair]; data{z}=b; %#ok<AGROW>
        arow=table(item.trajectory_id,numel(b.action),contextProof.progress_error_m, ...
            contextProof.observation_error,actionError,commandError,physicalDifferenceError,returnError, ...
            prefix.initial_error,prefix.prefix_error,prefix.probe_observation_error, ...
            'VariableNames',{'trajectory_id','suffix_samples','progress_error_m','observation_error', ...
            'policy_error','command_error_rad','command_difference_error_rad','return_error', ...
            'initial_error','prefix_error','probe_observation_error'});
        admission=[admission;arow]; %#ok<AGROW>
        put(g,sprintf('clean_%03d.mat',item.trajectory_id),struct('data',b,'metrics',metrics, ...
            'context_proof',contextProof,'prefix',prefix,'declaration',item, ...
            'usage',"EVIDENCE_SUFFIX_ONLY_NOT_ADDED_TO_TD_OR_MC_POOL"));
        metricsRows=[metricsRows;metricRow(item.trajectory_id,item.group,item.probe_time_s,item.action_offset,metrics)]; %#ok<AGROW>
        attempts.status(end)="COMPLETED"; put(g,'attempts.mat',struct('attempts',attempts));
        fprintf('NEAR_ACTION_COMPLETED %d/8 delta_return=%+.12g RMSE=%.9f\n', ...
            z,newPair.delta_return,metrics.tracking_true_ey_rmse_m);
    end
    [direction,allPairs]=compareLabels(old,plan,pairs);
    pairTargets=makeTargets(old,plan,data);
    put(g,'paired_labels.mat',struct('pair_targets',pairTargets,'directions',direction, ...
        'original_td_mc_pool_unchanged',true,'training_only',true));
    writeTable(g,'new_action_pairs.csv',pairs); writeTable(g,'all_action_pairs.csv',allPairs);
    writeTable(g,'direction_comparison.csv',direction); writeTable(g,'admission_checks.csv',admission);
    writeTable(g,'tracking_metrics.csv',metricsRows);
    plotTracking(g,plan,bases);
    plotReturns(g,allPairs);
    after=absoluteHashes(inputFiles);
    assert(isequaln(inputHashes,after),'PFCS:NearAction:InputChange','Input fingerprints changed.');
    report=struct('directory',string(directory),'attempts',height(attempts), ...
        'completed',sum(attempts.status=="COMPLETED"),'directions',direction, ...
        'label_admission_pass',all(direction.resolved & direction.amplitude_consistent), ...
        'all_single_sided_resolved',all(abs(allPairs.delta_return)>1e-4), ...
        'actor_updates',0,'critic_updates',0,'optimizer_updates',0,'validation_reads',0, ...
        'ready_for_actor_updates',false,'policy_replaced',false,'conclusion_allowed',false, ...
        'input_hashes_unchanged',true,'admission',admission,'tracking_metrics',metricsRows);
    put(g,'report.mat',struct('report',report,'input_hashes_after',after));
    writeReport(g,report);
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    fprintf('NEAR_ACTION_FINISHED attempts=%d completed=%d label_pass=%d Actor=0 Critic=0\n', ...
        report.attempts,report.completed,report.label_admission_pass);
    disp(direction);
catch err
    if ~isempty(attempts) && attempts.status(end)=="STARTED",attempts.status(end)="STOPPED";end
    stopped=struct('status',"STOPPED_WITH_EVIDENCE",'attempts',attempts, ...
        'exception',string(getReport(err,'extended','hyperlinks','off')), ...
        'actor_updates',0,'critic_updates',0,'optimizer_updates',0,'conclusion_allowed',false, ...
        'label_admission_pass',false,'ready_for_actor_updates',false);
    put(g,'stopped.mat',struct('report',stopped));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    fprintf('NEAR_ACTION_STOPPED: %s\n',err.message); rethrow(err);
end
end

function [direction,allPairs]=compareLabels(old,plan,pairs)
direction=table(); allPairs=pairs; allPairs.origin=repmat("NEW_NEAR_TRAIN",height(pairs),1);
for group=1:2
    for time=[0,16]
        item=plan(find(plan.group==group & plan.probe_time_s==time,1),:);
        i=find(old.trajectory_id==item.baseline_id & abs(old.time-time)<1e-10);
        js=old.pairs.alt_index(old.pairs.base_index==i);
        offsets=double(old.action(js)-old.action(i));
        [~,order]=sort(offsets); js=js(order); offsets=offsets(order);
        large=double(old.returns(js(2))-old.returns(js(1)));
        pp=pairs(pairs.group==group & pairs.probe_time_s==time,:);
        small=pp.intervention_return(pp.action_offset>0)-pp.intervention_return(pp.action_offset<0);
        resolved=all(isfinite([large,small])) && abs(large)>1e-4 && abs(small)>1e-4;
        consistent=resolved && sign(large)==sign(small);
        direction=[direction;table(group,item.ey_m,time,large,small,large/.05,small/.025, ...
            resolved,consistent,'VariableNames',{'group','initial_ey_m','probe_time_s', ...
            'central_return_difference_008deg','central_return_difference_004deg', ...
            'secant_008deg','secant_004deg','resolved','amplitude_consistent'})]; %#ok<AGROW>
        for k=1:2
            row=table(old.trajectory_id(js(k)),group,item.ey_m,time,offsets(k), ...
                offsets(k)*3.2,double(old.returns(i)),double(old.returns(js(k))), ...
                double(old.returns(js(k))-old.returns(i)),"REUSED_WIDE_TRAIN", ...
                'VariableNames',allPairs.Properties.VariableNames);
            allPairs=[allPairs;row]; %#ok<AGROW>
        end
    end
end
allPairs=sortrows(allPairs,{'group','probe_time_s','action_offset'});
end

function targets=makeTargets(old,plan,data)
targets=struct('role',"TRAIN",'usage',"PAIRED_RETURN_DIFFERENCE_ONLY", ...
    'obs',zeros(12,8,'single'),'baseline_action',zeros(1,8), ...
    'alternative_action',zeros(1,8),'baseline_return',zeros(1,8), ...
    'alternative_return',zeros(1,8),'remaining',zeros(1,8), ...
    'time',zeros(1,8),'baseline_trajectory_id',zeros(1,8),'alternative_trajectory_id',zeros(1,8));
for z=1:8
    item=plan(z,:); i=find(old.trajectory_id==item.baseline_id & abs(old.time-item.probe_time_s)<1e-10);
    b=data{z}; targets.obs(:,z)=b.obs(:,1);
    targets.baseline_action(z)=double(old.action(i));targets.alternative_action(z)=double(b.action(1));
    targets.baseline_return(z)=double(old.returns(i));targets.alternative_return(z)=double(b.returns(1));
    targets.remaining(z)=b.remaining(1); targets.time(z)=item.probe_time_s;
    targets.baseline_trajectory_id(z)=item.baseline_id;targets.alternative_trajectory_id(z)=item.trajectory_id;
end
end

function row=metricRow(id,group,time,offset,m)
row=table(id,group,time,offset,m.tracking_true_ey_rmse_m, ...
    m.constraint_command_angle_sample_count,m.constraint_command_rate_sample_count, ...
    m.constraint_physical_angle_sample_count,m.constraint_physical_rate_sample_count, ...
    'VariableNames',{'trajectory_id','group','probe_time_s','action_offset','ey_rmse_m', ...
    'command_angle_violations','command_rate_violations','physical_angle_violations','physical_rate_violations'});
end

function plotTracking(g,plan,bases)
for group=1:2
    for time=[0,16]
        chosen=plan(plan.group==group & plan.probe_time_s==time,:);
        f=figure('Visible','off','Position',[30,30,1500,1100],'Color','w');
        closer=onCleanup(@()close(f)); tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
        ax=gobjects(1,6); labels={'实际轨迹','横向误差 / m','航向误差 / °','转角命令 / °','实际转角 / °','实际转角速率 / (°/s)'};
        for k=1:6,ax(k)=nexttile;hold(ax(k),'on');grid(ax(k),'on');ylabel(ax(k),labels{k});xlabel(ax(k),'时间 / s');end
        xlabel(ax(1),'X / m');ylabel(ax(1),'Y / m');
        plot(ax(1),[0,60],[0,0],'k:','DisplayName','参考路径','LineWidth',1);
        colors=[.10,.40,.72;.90,.38,.15;.12,.62,.38]; styles={'-','--',':'};
        for z=0:2
            if z==0
                run=bases{group};m=pfcs_metrics(run,struct('controllerTsS',.2)); label="原冻结 RL";
            else
                item=chosen(z,:);q=load(fullfile(g.directory,sprintf('raw_%03d.mat',item.trajectory_id)),'run');
                run=q.run;q=load(fullfile(g.directory,sprintf('clean_%03d.mat',item.trajectory_id)),'metrics');m=q.metrics;
                label=sprintf('单拍命令偏移 %+.2f°',item.action_offset*3.2);
            end
            s=pfcs_performance_series(run,m,'METRICS_POLICY');
            args={'Color',colors(z+1,:),'LineStyle',styles{z+1},'LineWidth',1.25,'DisplayName',char(label)};
            plot(ax(1),s.truth.control_point_x_m,s.truth.control_point_y_m,args{:});
            plot(ax(2),s.controller.t_s,s.controller.ey_truth_m,args{:});
            plot(ax(3),s.controller.t_s,rad2deg(s.controller.epsi_truth_rad),args{:});
            plot(ax(4),s.controller.t_s,rad2deg(s.controller.delta_cmd_rad),args{:});
            plot(ax(5),s.truth.t_s,rad2deg(s.truth.delta_rad),args{:});
            plot(ax(6),s.truth.t_s,rad2deg(s.truth.delta_dot_rad_s),args{:});
        end
        for k=2:6,xline(ax(k),time,'k:','单拍干预','HandleVisibility','off');end
        legend(ax(1),'Location','best');
        sgtitle(sprintf('冻结 RL 近动作对照 | 1.25 m/s | 初始横向 %+.2f m | 干预 %.0f s\n训练侧诊断；只改变一拍 ±0.04°，Actor 未更新；XY 非等比例',chosen.ey_m(1),time));
        target=fullfile(g.directory,sprintf('tracking_group_%d_t%02d.png',group,time));
        pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
        exportgraphics(f,target,'Resolution',160);clear closer;
    end
end
end

function plotReturns(g,pairs)
f=figure('Visible','off','Position',[30,30,1200,760],'Color','w');
closer=onCleanup(@()close(f));tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
for group=1:2
    for time=[0,16]
        p=pairs(pairs.group==group & pairs.probe_time_s==time,:);
        nexttile;hold on;grid on;
        plot(p.command_offset_deg,p.delta_return,'o','MarkerSize',8,'LineWidth',1.3,'DisplayName','真实单拍对照');
        plot(0,0,'ks','MarkerFaceColor','k','DisplayName','原动作基线');
        xline(0,'k:','HandleVisibility','off');yline(0,'k:','HandleVisibility','off');
        xlabel('单拍转角命令偏移 / °');ylabel('实际剩余折扣回报差');
        title(sprintf('初始横向 %+.2f m，干预 %.0f s',p.initial_ey_m(1),time));
        legend('Location','best');
    end
end
sgtitle('两种动作幅度的真实 TRAIN 回报标签 | 正值表示回报改善；未拟合 Critic');
target=fullfile(g.directory,'actual_return_differences.png');
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);exportgraphics(f,target,'Resolution',160);
clear closer;
end

function writeReport(g,r)
text=sprintf(['# 冻结 RL 近动作训练标签\n\n' ...
    '本包完成 %d 次尝试，其中 %d 条完整到达终点。标签准入=%d；Actor/Critic/优化器更新均为0，未读取验证原始记录。conclusion_allowed=false。\n\n' ...
    '只补同一冻结策略在原四个TRAIN位置的±0.04°单拍命令干预，原基线与±0.08°标签复用。每条从原完整初态重新运行，前后使用同一pi0；Truth仅用于Analysis。两种幅度的中央回报差须均超过1e-4且同号。该检查不等于真实无穷小导数或Critic梯度已获证。\n\n' ...
    'paired_labels.mat只导出因果配对字段；新后缀保存为核对证据，不加入原2080条TD/完整回报池，不重算训练尺度。原数据、来源策略及本包核验的输入源码指纹前后一致；不存在新策略或新控制收益结论。\n\n' ...
    '四张tracking_group图包含实际轨迹、横向/航向误差、控制命令、实际转角和速率。XY非等比例；曲线接近是单拍小扰动的结果，不代表振荡已经改善。actual_return_differences仅显示真实标签点，不用预测或插值造标签。\n\n' ...
    '## 下一步设计，尚未授权\n\n' ...
    '若标签准入通过，下一最小拟合仅把新近幅度标签加入动作差监督，原2080条TD/完整回报样本、3000×128采样序列、尺度67.12080786533916与1、三项权重1、原初始化及每个Critic3000次更新均固定，Actor保持冻结。需另列数据接口和验证工作包。\n\n' ...
    '训练侧最低条件：16个可分辨动作对均排序正确；四点双幅度方向一致，两个Critic基线导数均同号；原数据全程和末10m价值RMSE不恶化超过5%%。未通过不延长、不调阈值、不选中间检查点。仍需冻结候选后的新条件诊断，既有验证不进入训练或选择。\n\n' ...
    '价值方向及小步闭环稳定性另行满足后，可讨论累计Critic更新1000/10000/50000、Actor最多500/5000/25000的三档训练预算；这是待批准的量级设计，不是已证明的收敛要求。各档使用同一预声明训练分布、网络、动作尺度与损失，分别记录新环境步和更新比。轨迹失败或物理约束异常按预声明规则停止，验证仅用于冻结后评价，不决定梯度、尺度或检查点。当前不具备直接启动该Actor训练的准入。\n'],r.attempts,r.completed,r.label_admission_pass);
writeText(g,'README.md',text);
end

function writeTable(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);writetable(value,target);
end
function writeText(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
f=fopen(target,'w','n','UTF-8');assert(f>=0);c=onCleanup(@()fclose(f));fprintf(f,'%s',value);
end
function out=absoluteHashes(files)
out=struct('name',{},'sha256',{});
for k=1:numel(files)
    [folder,name,ext]=fileparts(files(k));h=fingerprints(folder,string(name)+string(ext));
    out(k)=struct('name',files(k),'sha256',h.sha256);
end
end
function a=probeAction(policy,t,obs,a)
assert(~policy.UseExplorationPolicy,'PFCS:NearAction:Exploration','Exploration is forbidden.');
if policy.probe_enabled && abs(t-policy.probe_time_s)<1e-10
    assert(max(abs(double(obs(:))-double(policy.expected_probe_observation(:))))<1e-10, ...
        'PFCS:NearAction:ProbeState','Probe observation differs from its baseline.');
    a=policy.probe_action;
end
end

function p=prefixProof(base,alt,time)
bt=double(base.logs.controller.t); at=double(alt.logs.controller.t);
b=bt<=time+1e-10; a=at<=time+1e-10;
assert(isequal(bt(b),at(a)),'PFCS:CurrentPolicy:Prefix','Control grids differ before the probe.');
pre=bt(b)<time-1e-10;
bc=base.logs.controller.values(b,:); ac=alt.logs.controller.values(a,:);
bc(:,8)=0; ac(:,8)=0; % Inference time is not a control output.
delta=[bc(pre,:)-ac(pre,:)];
fields={'sensor','applied','policy_trace'};
for k=1:numel(fields)
    name=fields{k}; bv=aligned(base.logs.(name),bt(b)); av=aligned(alt.logs.(name),bt(b));
    delta=[delta(:);reshape(bv(pre,:)-av(pre,:),[],1)]; %#ok<AGROW>
end
truthBase=alignedLinear(base.logs.truth,bt(b)); truthAlt=alignedLinear(alt.logs.truth,bt(b));
delta=[delta(:);reshape(truthBase(pre,:)-truthAlt(pre,:),[],1)];
initial=max(abs(base.logs.truth.values(1,:)-alt.logs.truth.values(1,:)));
ob=aligned(base.logs.policy_trace,time); oa=aligned(alt.logs.policy_trace,time);
p=struct('initial_error',initial,'prefix_error',max([0;abs(delta(:))]), ...
    'probe_observation_error',max(abs(ob(1:12)-oa(1:12))));
assert(max([p.initial_error,p.prefix_error,p.probe_observation_error])<1e-10, ...
    'PFCS:CurrentPolicy:Prefix','Identical pre-intervention conditions were not reproduced.');
end

function v=aligned(log,t)
[s,j]=unique(double(log.t(:)),'last'); v=interp1(s,double(log.values(j,:)),t,'previous','extrap');
end
function v=alignedLinear(log,t)
[s,j]=unique(double(log.t(:)),'last'); v=interp1(s,double(log.values(j,:)),t,'linear','extrap');
end

function out=fingerprints(directory,names)
out=struct('name',{},'sha256',{});
for k=1:numel(names)
    f=fopen(fullfile(directory,names(k)),'rb'); assert(f>=0);
    closer=onCleanup(@()fclose(f)); bytes=fread(f,inf,'*uint8');
    h=java.security.MessageDigest.getInstance('SHA-256'); h.update(bytes);
    out(k)=struct('name',names(k),'sha256', ...
        string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[]))));
    clear closer;
end
end

function put(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end

% BEGIN CURRENT POLICY RUNNER COPY
function run = localRollout(path, vxRef, loadId, sensorProfile, ...
        seed, initialErrors, tEnd, agent, plantOverride, runContext, plantVariant)
%RL_TD3_SCENARIO_RUNNER Plant-Known closed-loop runner for one TD3 policy.
%
% This runner is deliberately independent of fixed_mpc_scenario_runner.
% The controller receives Sensor/1 only; Plant Truth is connected only to
% Sensor and Analysis logs.  It creates an in-memory harness per scenario
% and never changes Fixed-MPC, MHE, Plant-Known or Sensor configuration.
% Optional PLANTOVERRIDE currently accepts only rhoCalpha.  Optional
% RUNCONTEXT supplies immutable exploratory labels and sealed-policy
% provenance; neither optional input is connected to the controller port.

if nargin < 9 || isempty(plantOverride)
    plantOverride = struct();
end
if nargin < 10 || isempty(runContext)
    runContext = struct();
end
if nargin<11,plantVariant=[];end
usingMismatch=~isempty(plantVariant);

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir, fullfile(rootDir, 'src'));
validateattributes(vxRef, {'numeric'}, {'real','finite','scalar','positive'}, ...
    mfilename, 'vxRef');
validateattributes(seed, {'numeric'}, {'real','finite','scalar','nonnegative','integer'}, ...
    mfilename, 'seed');
validateattributes(tEnd, {'numeric'}, {'real','finite','scalar','positive'}, ...
    mfilename, 'tEnd');
if ~isstruct(initialErrors) || ~isscalar(initialErrors) || ...
        ~isfield(initialErrors, 'ey') || ~isfield(initialErrors, 'ePsi')
    error('PFCS:RLTD3Runner:InitialErrors', ...
        'initialErrors must declare finite ey and ePsi scalars.');
end
validateattributes(initialErrors.ey, {'numeric'}, {'real','finite','scalar'});
validateattributes(initialErrors.ePsi, {'numeric'}, {'real','finite','scalar'});
initialProgressM = 2.0;
if isfield(initialErrors, 's')
    validateattributes(initialErrors.s, {'numeric'}, ...
        {'real','finite','scalar','nonnegative'});
    initialProgressM = double(initialErrors.s);
end
loadId = lower(string(loadId));
if usingMismatch
    assert(loadId=="variant",'PFCS:MismatchPlant:LoadId','Use loadId="variant" with a mismatch Plant.');
elseif loadId ~= "empty"
    error('PFCS:RLTD3Runner:Load', ...
        'This approved RL evaluation runner accepts only the empty load.');
end

refCfg = reference_config();
pathReport = reference_path_validate(path, refCfg);
if ~pathReport.pass
    error('PFCS:RLTD3Runner:Path', 'Reference-path validation failed.');
end
cfg = rl_td3_config();
isPreview = isstruct(agent) && isfield(agent, 'schema_version') && ...
    string(agent.schema_version) == "PFCS_RL_TD3_PREVIEW_POLICY_V1";
if isPreview
    cfg = agent.cfg;
end
scfg = sensor_config(sensorProfile);
if abs(cfg.Ts - scfg.Tsync) > 1e-12
    error('PFCS:RLTD3Runner:SampleTime', ...
        'RL-TD3 and Sensor/1 synchronization periods must agree.');
end

base = init_pfcs18_params();
if usingMismatch
    assert(isempty(plantOverride) || (isstruct(plantOverride) && isempty(fieldnames(plantOverride))), ...
        'PFCS:MismatchPlant:DoubleOverride','Declare actual parameters in the Plant variant only.');
    [plant,~,mismatchForcing,plantVariant]=pfcs_mismatch_plant_bind(plantVariant,tEnd);
    [~,overrideInfo]=applyPlantOverride(base.plant,struct());
    overrideInfo.rho_calpha=plant.Calpha0(1)/base.plant.Calpha0(1);
else
    [plant, overrideInfo] = applyPlantOverride(base.plant, plantOverride);
end
plant = initializePlant(plant, path, double(vxRef), initialErrors, refCfg, ...
    double(tEnd), initialProgressM,usingMismatch);
runContext = normalizeRunContext(runContext);
if usingMismatch
    assert(~runContext.training_exploration,'PFCS:MismatchPlant:Exploration','Mismatch evaluation requires a frozen policy without exploration.');
end
previousExploration = agent.UseExplorationPolicy;
agent.UseExplorationPolicy = runContext.training_exploration;
variables = struct('plant', plant, 'scfg', scfg, 'seed', double(seed), ...
    'tEnd', double(tEnd), 'path', path, 'refCfg', refCfg, 'cfg', cfg, ...
    'agent', agent, 'vxRef', double(vxRef), ...
    'muX', base.environment.mu_x, 'muY', base.environment.mu_y, ...
    'initialErrors', initialErrors, 'loadId', loadId, ...
    'initialProgressM', initialProgressM, ...
    'overrideInfo', overrideInfo, 'runContext', runContext);
variables.mismatch_enabled=usingMismatch;
if usingMismatch
    variables.mismatch_forcing=mismatchForcing;
    variables.plant_variant=rmfield(plantVariant,{'plant','nominal_pfcs'});
end

model = uniqueModelName();
cleanupExploration = onCleanup(@() restoreExploration( ...
    agent, previousExploration));
try
    buildHarness(model, variables);
    cleanupModel = onCleanup(@() closeHarness(model));
    simulation = Simulink.SimulationInput(model);
    simulation = simulation.setModelParameter('StartTime', '0', ...
        'StopTime', num2str(tEnd, '%.15g'), 'SimulationMode', 'normal');
    [watchdog, watchdogKey] = startWallClockGuard( ...
        model, runContext.wall_clock_limit_s);
    cleanupWatchdog = onCleanup(@() closeWallClockGuard( ...
        watchdog, watchdogKey));
    wallTimer = tic;
    simOut = sim(simulation);
    wallClockS = toc(wallTimer);
    timeoutObserved = wallClockGuardFired(watchdogKey);
    runtimeInfo = struct('wall_clock_s', wallClockS, ...
        'wall_clock_limit_s', runContext.wall_clock_limit_s, ...
        'wall_clock_timeout_observed', timeoutObserved, ...
        'training_exploration', runContext.training_exploration);
    logs = parseLogs(simOut);
    if usingMismatch,logs.environment=readLog(simOut,'rleval_environment',8);end
    if isPreview
        logs.policy_trace = readLog(simOut, 'rleval_policy_trace', 14);
    end
    run = makeRun(logs, path, refCfg, cfg, variables, pathReport, ...
        runtimeInfo);
    if isPreview
        run.meta.policy_schema = agent.schema_version;
        run.meta.policy_trace_schema = "OBS12_REQUESTED_INCREMENT_APPLIED_COMMAND";
    end
    clear cleanupWatchdog;
    closeWallClockGuard(watchdog, watchdogKey);
    clear cleanupModel;
    closeHarness(model);
catch exception
    closeHarness(model);
    rethrow(exception);
end
clear cleanupExploration;
restoreExploration(agent, previousExploration);
end

function [plant, info] = applyPlantOverride(basePlant, rawOverride)
if isempty(rawOverride)
    rawOverride = struct();
end
if ~isstruct(rawOverride) || ~isscalar(rawOverride)
    error('PFCS:RLTD3Runner:PlantOverride', ...
        'plantOverride must be empty or a scalar struct.');
end
fieldNames = string(fieldnames(rawOverride));
unsupported = setdiff(fieldNames, "rhoCalpha");
if ~isempty(unsupported)
    error('PFCS:RLTD3Runner:PlantOverrideField', ...
        'Unsupported plantOverride field %s.', unsupported(1));
end
rho = 1.0;
if isfield(rawOverride, 'rhoCalpha')
    validateattributes(rawOverride.rhoCalpha, {'numeric'}, ...
        {'real','finite','scalar','positive'}, mfilename, ...
        'plantOverride.rhoCalpha');
    rho = double(rawOverride.rhoCalpha);
end
plant = basePlant;
plant.Calpha0 = rho * plant.Calpha0;
if any(~isfinite(plant.Calpha0(:))) || any(plant.Calpha0(:) >= 0)
    error('PFCS:RLTD3Runner:CorneringStiffness', ...
        'The overridden Plant must preserve finite negative Calpha0 values.');
end
info = struct('rho_calpha', rho, ...
    'runtime_plant_parameter_reads_allowed', false, ...
    'runtime_truth_reads_allowed', false);
end

function context = normalizeRunContext(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:RLTD3Runner:RunContext', ...
        'runContext must be empty or a scalar struct.');
end
context = struct('status', "EXPLORATORY_NOT_OFFICIAL", ...
    'dataset_role', "DIAGNOSTIC_ONLY", ...
    'study_purpose', "RL_TD3_CONTROLLER_EVALUATION", ...
    'conclusion_allowed', false, ...
    'policy_artifact', defaultPolicyArtifact(), ...
    'wall_clock_limit_s', inf, 'training_exploration', false, ...
    'plant_solver', "ode23t");
names = {'status','dataset_role','study_purpose','conclusion_allowed', ...
    'policy_artifact'};
for k = 1:numel(names)
    if isfield(raw, names{k})
        context.(names{k}) = raw.(names{k});
    end
end
context.status = requireTextScalar(context.status, 'runContext.status');
context.dataset_role = requireTextScalar(context.dataset_role, ...
    'runContext.dataset_role');
context.study_purpose = requireTextScalar(context.study_purpose, ...
    'runContext.study_purpose');
if ~islogical(context.conclusion_allowed) || ...
        ~isscalar(context.conclusion_allowed) || context.conclusion_allowed
    error('PFCS:RLTD3Runner:RunContextConclusion', ...
        'runContext.conclusion_allowed must be scalar logical false.');
end
context.policy_artifact = normalizePolicyArtifact(context.policy_artifact);
% Explicit evaluation-only alignment; historical callers retain ode23t.
if isfield(raw, 'plant_solver')
    context.plant_solver = requireTextScalar(raw.plant_solver, 'plant_solver');
    if ~ismember(context.plant_solver, ["ode23t", "ode15s"])
        error('PFCS:RLTD3Runner:PlantSolver', 'Unsupported Plant solver.');
    end
end
if isfield(raw, 'wall_clock_limit_s')
    validateattributes(raw.wall_clock_limit_s, {'numeric'}, ...
        {'real','scalar','positive'});
    context.wall_clock_limit_s = double(raw.wall_clock_limit_s);
end
if isfield(raw, 'training_exploration')
    if ~islogical(raw.training_exploration) || ...
            ~isscalar(raw.training_exploration)
        error('PFCS:RLTD3Runner:TrainingExploration', ...
            'training_exploration must be scalar logical.');
    end
    context.training_exploration = raw.training_exploration;
end
end

function artifact = normalizePolicyArtifact(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:RLTD3Runner:PolicyArtifact', ...
        'runContext.policy_artifact must be a scalar struct.');
end
artifact = defaultPolicyArtifact();
names = fieldnames(artifact);
for k = 1:numel(names)
    if isfield(raw, names{k})
        artifact.(names{k}) = raw.(names{k});
    end
    artifact.(names{k}) = requireTextScalar(artifact.(names{k}), ...
        "runContext.policy_artifact." + names{k});
end
end

function artifact = defaultPolicyArtifact()
artifact = struct('role', "UNSPECIFIED_TD3_POLICY", 'run_id', "", ...
    'directory', "", 'lifecycle_state', "", 'integrity_status', "", ...
    'content_tree_sha256', "", 'training_config_sha256', "");
end

function value = requireTextScalar(value, label)
if ~((ischar(value) && isrow(value)) || ...
        (isstring(value) && isscalar(value)))
    error('PFCS:RLTD3Runner:TextScalar', '%s must be a text scalar.', label);
end
value = string(value);
end

function plant = initializePlant(plant, path, vxRef, errors, refCfg, tEnd, ...
        initialProgressM,usingMismatch)
% Keep the same Plant-Known empty-load initialization as the RL trainer.
if ~usingMismatch
    plant.massModel.time = [0; tEnd];
    plant.massModel.payload = [0; 0];
end
props = pfcs_mass_properties(plant.massModel, 0);
maximumProgress = max(0.0, path.totalLength - refCfg.tolEdge);
if initialProgressM > maximumProgress
    error('PFCS:RLTD3Runner:InitialProgress', ...
        'Initial path progress must lie inside the declared path.');
end
q0 = reference_path_eval(path, initialProgressM);
psi0 = q0.psi + double(errors.ePsi);
Xc0 = q0.X - double(errors.ey) * sin(q0.psi);
Yc0 = q0.Y + double(errors.ey) * cos(q0.psi);
controlPointLever = refCfg.controlPointX - props.lr;
x0 = zeros(18, 1);
x0(1) = Xc0 - controlPointLever * cos(psi0);
x0(2) = Yc0 - controlPointLever * sin(psi0);
x0(3) = psi0;
x0(4) = vxRef;
wheelRadius = double(plant.wheelRadius(:));
if isscalar(wheelRadius)
    wheelRadius = repmat(wheelRadius, 4, 1);
end
if numel(wheelRadius) ~= 4 || any(~isfinite(wheelRadius)) || ...
        any(wheelRadius <= 0)
    error('PFCS:RLTD3Runner:WheelRadius', ...
        'Plant-Known wheel radii must be four positive finite values.');
end
x0(7:10) = vxRef ./ wheelRadius;
plant.x0 = x0;
plant.m = props.m;
plant.lf = props.lf;
plant.lr = props.lr;
plant.hG = props.hG;
plant.Iz = props.Iz;
end

function model = uniqueModelName()
[~, token] = fileparts(tempname);
token = regexprep(token, '[^A-Za-z0-9_]', '_');
model = ['PFCS_RLTD3_EVAL_' token];
end

function buildHarness(model, v)
new_system(model);
mw = get_param(model, 'ModelWorkspace');
assignin(mw, 'rleval_plant', v.plant);
assignin(mw, 'rleval_scfg', v.scfg);
assignin(mw, 'rleval_seed', v.seed);
assignin(mw, 'rleval_tEnd', v.tEnd);
assignin(mw, 'rleval_path', v.path);
assignin(mw, 'rleval_refCfg', v.refCfg);
assignin(mw, 'rleval_cfg', v.cfg);
assignin(mw, 'rleval_agent', v.agent);
assignin(mw, 'rleval_vxRef', v.vxRef);
assignin(mw, 'rleval_muX', v.muX);
assignin(mw, 'rleval_muY', v.muY);
if v.mismatch_enabled
    assignin(mw,'rleval_lateral_force',v.mismatch_forcing.lateral_force_data);
    assignin(mw,'rleval_force_height',v.mismatch_forcing.height_m);
end
set_param(model, 'SolverType', 'Variable-step', 'Solver', char(v.runContext.plant_solver), ...
    'MaxStep', '0.01', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off', ...
    'FastRestart', 'off', 'SimulationMode', 'normal');

add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Plant'], 'FunctionName', 'plant_known_18state_sfun', ...
    'Parameters', 'rleval_plant', 'Position', [650 180 830 280]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Sensor'], 'FunctionName', 'sensor_sfun', ...
    'Parameters', 'rleval_scfg,rleval_seed,rleval_tEnd', ...
    'Position', [650 350 830 430]);
controllerFunction = 'rl_td3_controller_sfun';
if isstruct(v.agent)
    controllerFunction = 'run_rl_td3_near_action_probe';
end
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/RL TD3 Controller'], 'FunctionName', controllerFunction, ...
    'Parameters', 'rleval_agent,rleval_path,rleval_refCfg,rleval_cfg', ...
    'Position', [340 350 540 450]);
add_block('simulink/Sources/Constant', [model '/vxRef'], ...
    'Value', 'rleval_vxRef', 'Position', [420 140 480 160]);
for k = 1:5
    if v.mismatch_enabled && k==2
        add_block('simulink/Sources/From Workspace',[model '/Disturbance 2'], ...
            'VariableName','rleval_lateral_force','Interpolate','on', ...
            'OutputAfterFinalValue','Holding final value');
        continue;
    end
    add_block('simulink/Sources/Constant', [model sprintf('/Disturbance %d', k)], ...
        'Value', '0', 'Position', [420 170 + 25*k 480 190 + 25*k]);
end
if v.mismatch_enabled
    set_param([model '/Disturbance 5'],'Value','rleval_force_height');
    addLog(model,'Environment Log','rleval_environment',[890 110 1010 150]);
end
add_block('simulink/Sources/Constant', [model '/muX'], ...
    'Value', 'rleval_muX', 'Position', [420 320 480 340]);
add_block('simulink/Sources/Constant', [model '/muY'], ...
    'Value', 'rleval_muY', 'Position', [420 345 480 365]);
add_block('simulink/Signal Routing/Mux', [model '/Plant Inputs'], ...
    'Inputs', '8', 'Position', [550 170 560 340]);
addLog(model, 'Truth Log', 'rleval_truth', [890 190 1010 220]);
addLog(model, 'Sensor Log', 'rleval_sensor', [890 360 1010 390]);
addLog(model, 'Controller Log', 'rleval_controller', [570 450 700 480]);
addLog(model, 'Applied Log', 'rleval_applied', [510 100 630 130]);
addLog(model, 'Provenance Log', 'rleval_provenance', [890 400 1030 430]);
addFailureStop(model);

add_line(model, 'RL TD3 Controller/1', 'Plant/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/1', 'Applied Log/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/2', 'Controller Log/1', 'autorouting', 'on');
if isstruct(v.agent)
    addLog(model, 'Policy Trace Log', 'rleval_policy_trace', [570 640 700 670]);
    add_line(model, 'RL TD3 Controller/3', 'Policy Trace Log/1', 'autorouting', 'on');
end
add_line(model, 'vxRef/1', 'Plant Inputs/1', 'autorouting', 'on');
for k = 1:5
    add_line(model, sprintf('Disturbance %d/1', k), ...
        sprintf('Plant Inputs/%d', k + 1), 'autorouting', 'on');
end
add_line(model, 'muX/1', 'Plant Inputs/7', 'autorouting', 'on');
add_line(model, 'muY/1', 'Plant Inputs/8', 'autorouting', 'on');
add_line(model, 'Plant Inputs/1', 'Plant/2', 'autorouting', 'on');
if v.mismatch_enabled
    add_line(model,'Plant Inputs/1','Environment Log/1','autorouting','on');
end
add_line(model, 'Plant/1', 'Sensor/1', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Truth Log/1', 'autorouting', 'on');
add_line(model, 'Sensor/1', 'RL TD3 Controller/1', 'autorouting', 'on');
add_line(model, 'Sensor/1', 'Sensor Log/1', 'autorouting', 'on');
add_line(model, 'Sensor/2', 'Provenance Log/1', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Failure Truth Demux/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/2', ...
    'Failure Controller Demux/1', 'autorouting', 'on');
assertHarnessIntegrity(model, controllerFunction);
end

function addFailureStop(model)
% Stop only after a failure event that already closes the scoring window.
% No path-end or time-horizon event is shortened by this monitor.
add_block('simulink/Signal Routing/Demux', ...
    [model '/Failure Truth Demux'], 'Outputs', '43', ...
    'Position', [1060 170 1065 350]);
add_block('simulink/Signal Routing/Demux', ...
    [model '/Failure Controller Demux'], 'Outputs', '30', ...
    'Position', [760 450 765 610]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Plant Invalid'], 'const', '0.5', 'relop', '<=', ...
    'Position', [1120 280 1190 310]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Reference Invalid'], 'const', '0.5', 'relop', '<=', ...
    'Position', [820 470 900 500]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Controller Fault'], 'const', '0.5', 'relop', '>', ...
    'Position', [820 525 900 555]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Sensor Enabled'], 'const', '0.5', 'relop', '>', ...
    'Position', [820 580 900 610]);
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Enabled Reference Invalid'], 'Operator', 'AND', ...
    'Inputs', '2', 'Position', [940 470 990 515]);
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Any Failure'], 'Operator', 'OR', 'Inputs', '3', ...
    'Position', [1230 430 1280 500]);
add_block('simulink/Sinks/Stop Simulation', ...
    [model '/Stop On Failure'], 'Position', [1320 440 1400 490]);

add_line(model, 'Failure Truth Demux/31', 'Plant Invalid/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/5', 'Reference Invalid/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/10', 'Controller Fault/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/11', 'Sensor Enabled/1', ...
    'autorouting', 'on');
add_line(model, 'Reference Invalid/1', ...
    'Enabled Reference Invalid/1', 'autorouting', 'on');
add_line(model, 'Sensor Enabled/1', ...
    'Enabled Reference Invalid/2', 'autorouting', 'on');
add_line(model, 'Plant Invalid/1', 'Any Failure/1', 'autorouting', 'on');
add_line(model, 'Controller Fault/1', 'Any Failure/2', ...
    'autorouting', 'on');
add_line(model, 'Enabled Reference Invalid/1', 'Any Failure/3', ...
    'autorouting', 'on');
add_line(model, 'Any Failure/1', 'Stop On Failure/1', ...
    'autorouting', 'on');
end

function addLog(model, name, variableName, position)
add_block('simulink/Sinks/To Workspace', [model '/' name], ...
    'VariableName', variableName, 'SaveFormat', 'Structure With Time', ...
    'Decimation', '1', 'MaxDataPoints', 'inf', 'Position', position);
end

function assertHarnessIntegrity(model, controllerFunction)
expected = {'Plant','plant_known_18state_sfun'; 'Sensor','sensor_sfun'; ...
    'RL TD3 Controller',controllerFunction};
for k = 1:size(expected, 1)
    if ~strcmp(get_param([model '/' expected{k,1}], 'FunctionName'), expected{k,2})
        error('PFCS:RLTD3Runner:HarnessFunction', ...
            'Unexpected S-function for %s.', expected{k,1});
    end
end
plant = get_param([model '/Plant'], 'PortHandles');
sensor = get_param([model '/Sensor'], 'PortHandles');
controller = get_param([model '/RL TD3 Controller'], 'PortHandles');
if sourceOf(controller.Inport(1)) ~= string([model '/Sensor']) || ...
        sourceOf(plant.Inport(1)) ~= string([model '/RL TD3 Controller']) || ...
        sourceOf(sensor.Inport(1)) ~= string([model '/Plant'])
    error('PFCS:RLTD3Runner:TruthIsolation', ...
        'The controller must see only Sensor/1; Truth is Analysis-only.');
end
expectedOutputCount = 2 + strcmp(controllerFunction, 'run_rl_td3_near_action_probe');
if numel(sensor.Outport) ~= 3 || numel(controller.Outport) ~= expectedOutputCount
    error('PFCS:RLTD3Runner:PortSchema', ...
        'The Sensor and RL controller port schemas are inconsistent.');
end
end

function name = sourceOf(inputPort)
line = get_param(inputPort, 'Line');
if line == -1
    name = "";
else
    name = string(get_param(get_param(line, 'SrcPortHandle'), 'Parent'));
end
end

function logs = parseLogs(simOut)
logs.truth = readLog(simOut, 'rleval_truth', 43);
logs.controller = readLog(simOut, 'rleval_controller', 30);
logs.sensor = readLog(simOut, 'rleval_sensor', 12);
logs.applied = readLog(simOut, 'rleval_applied', 1);
logs.provenance = readLog(simOut, 'rleval_provenance', []);
end

function channel = readLog(simOut, name, width)
raw = simOut.get(name);
if ~isstruct(raw) || ~isfield(raw, 'time') || ~isfield(raw, 'signals') || ...
        ~isfield(raw.signals, 'values')
    error('PFCS:RLTD3Runner:LogFormat', '%s is not a Structure With Time log.', name);
end
t = double(raw.time(:));
v = squeeze(double(raw.signals.values));
if isempty(width)
    width = numel(v) / max(numel(t), 1);
end
if width == 1
    v = v(:);
elseif ismatrix(v) && size(v, 1) == numel(t) && size(v, 2) == width
    % already time-by-channel
elseif ismatrix(v) && size(v, 2) == numel(t) && size(v, 1) == width
    v = v.';
elseif numel(t) == 1 && numel(v) == width
    v = reshape(v, 1, width);
else
    error('PFCS:RLTD3Runner:LogWidth', ...
        '%s has an unexpected logged signal orientation.', name);
end
if isempty(t) || any(~isfinite(t)) || any(diff(t) < 0) || ...
        size(v, 1) ~= numel(t) || size(v, 2) ~= width
    error('PFCS:RLTD3Runner:LogData', '%s log is incomplete or malformed.', name);
end
channel.t = t;
channel.values = v;
end

function run = makeRun(logs, path, refCfg, cfg, v, pathReport, runtimeInfo)
props = pfcs_mass_properties(v.plant.massModel, 0);
termination = determineLogicalTermination(logs, path, refCfg, v.tEnd, ...
    runtimeInfo);
analysisMeta = struct('run_status', "COMPLETED", ...
    'logical_end_time', termination.logical_time_s, ...
    'requested_duration', v.tEnd, ...
    'path_length', path.totalLength, ...
    'path_start_s', v.initialProgressM, ...
    'mu_x', v.muX, 'mu_y', v.muY, ...
    'uMax', cfg.action_upper_rad, ...
    'rateMax', v.plant.deltaRateMax, ...
    'deltaPhysicalMax', v.plant.deltaMax, ...
    'physicalRateMax', v.plant.deltaRateMax, ...
    'budgetSeconds', cfg.Ts);
run.status = v.runContext.status;
run.dataset_role = v.runContext.dataset_role;
run.study_purpose = v.runContext.study_purpose;
run.conclusion_allowed = v.runContext.conclusion_allowed;
run.execution_status = "COMPLETED";
run.path = path;
run.refCfg = refCfg;
run.logs = logs;
run.analysis_meta = analysisMeta;
run.config = struct('vx_ref_mps', v.vxRef, 'load_id', v.loadId, ...
    'sensor_profile', string(v.scfg.profile), 'random_seed', v.seed, ...
    'rho_calpha', v.overrideInfo.rho_calpha, ...
    'initial_ey_m', double(v.initialErrors.ey), ...
    'initial_epsi_rad', double(v.initialErrors.ePsi), ...
    'initial_s_m', v.initialProgressM, ...
    'requested_duration_s', v.tEnd, ...
    'policy_training_run', v.runContext.policy_artifact.run_id, ...
    'policy_content_tree_sha256', ...
        v.runContext.policy_artifact.content_tree_sha256);
run.meta = struct('status', run.status, 'dataset_role', run.dataset_role, ...
    'study_purpose', run.study_purpose, ...
    'conclusion_allowed', run.conclusion_allowed, ...
    'path_summary', struct('profile_id', string(path.name), ...
        'total_length_m', path.totalLength, 'validation_pass', pathReport.pass), ...
    'sensor_summary', struct('profile_id', v.scfg.profile, ...
        'sync_period_s', v.scfg.Tsync), ...
    'plant_summary', struct('mass_kg', props.m, 'payload_kg', props.mg, ...
        'yaw_inertia_kg_m2', props.Iz, 'lf_m', props.lf, 'lr_m', props.lr, ...
        'calpha0_n_per_rad', double(v.plant.Calpha0(:)).', ...
        'rho_calpha', v.overrideInfo.rho_calpha), ...
    'controller_summary', struct('sample_period_s', cfg.Ts, ...
        'ey_soft_limit_m', refCfg.eyMax, 'controller_classification', "RL-TD3", ...
        'solver_semantics', "NOT_APPLICABLE", ...
        'inference_timing_semantics', ...
            "RL_POLICY_INFERENCE_SECONDS_DIAGNOSTIC_FIELD_8", ...
        'inference_timing_available', true, ...
        'controller_runtime_dependency', "INDEPENDENT_RL_TD3_STACK", ...
        'runtime_plant_parameter_reads_allowed', false, ...
        'runtime_truth_reads_allowed', false, ...
        'action_lower_rad', cfg.action_lower_rad, ...
        'action_upper_rad', cfg.action_upper_rad, ...
        'action_rate_limit_rad_s', cfg.action_rate_limit_rad_s, ...
        'policy_content_tree_sha256', ...
            v.runContext.policy_artifact.content_tree_sha256), ...
    'agent_artifact_role', v.runContext.policy_artifact.role, ...
    'policy_artifact', v.runContext.policy_artifact, ...
    'failure_stop_policy', ...
        "STOP_AFTER_PLANT_CONTROLLER_OR_REFERENCE_FAILURE", ...
    'wall_clock_limit_s', runtimeInfo.wall_clock_limit_s, ...
    'wall_clock_s', runtimeInfo.wall_clock_s, ...
    'wall_clock_timeout_observed', ...
        runtimeInfo.wall_clock_timeout_observed, ...
    'training_exploration', runtimeInfo.training_exploration, ...
    'logical_termination_reason', termination.logical_reason, ...
    'truth_isolation_wiring_verified', true);
run.termination = termination;
run.meta.plant_solver = v.runContext.plant_solver;
run.meta.plant_solver_settings = struct('MaxStep',0.01,'RelTol',1e-6,'AbsTol',1e-8);
if v.mismatch_enabled,run.meta.plant_variant=v.plant_variant;end
end

function termination = determineLogicalTermination(logs, path, refCfg, ...
        requestedTEnd, runtimeInfo)
truthValues = logs.truth.values;
controllerValues = logs.controller.values;
plantInvalidTime = firstEventTime(logs.truth.t, truthValues(:, 31) <= 0.5);
controllerFaultTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 10) > 0.5);
referenceInvalidTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 11) > 0.5 & controllerValues(:, 5) <= 0.5);
pathEndTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 3) >= path.totalLength - refCfg.tolEdge);
sensorEnabled = any(controllerValues(:, 11) > 0.5);
simulationFinalTime = max([logs.truth.t(end), logs.controller.t(end), ...
    logs.sensor.t(end), logs.applied.t(end)]);
earlyStop = simulationFinalTime < requestedTEnd - ...
    1e-9 * max(1, requestedTEnd);
if sensorEnabled
    sensorNeverTime = inf;
else
    sensorNeverTime = simulationFinalTime;
end
if runtimeInfo.wall_clock_timeout_observed
    horizonReason = "WALL_CLOCK_TIMEOUT";
elseif earlyStop
    horizonReason = "SIMULATION_STOPPED_EARLY";
else
    horizonReason = "TIME_HORIZON_REACHED";
end
eventTimes = [plantInvalidTime, controllerFaultTime, ...
    referenceInvalidTime, pathEndTime, sensorNeverTime, simulationFinalTime];
eventReasons = ["PLANT_INVALID", "CONTROLLER_FAULT", ...
    "REFERENCE_INVALID", "PATH_END_REACHED", "SENSOR_NEVER_ENABLED", ...
    horizonReason];
[logicalTime, eventIndex] = min(eventTimes);
termination = struct('logical_reason', eventReasons(eventIndex), ...
    'logical_time_s', logicalTime, ...
    'requested_stop_time_s', requestedTEnd, ...
    'simulation_final_time_s', simulationFinalTime, ...
    'path_end_reached', isfinite(pathEndTime), ...
    'path_end_time_s', finiteOrNaN(pathEndTime), ...
    'plant_invalid_observed', isfinite(plantInvalidTime), ...
    'controller_fault_observed', isfinite(controllerFaultTime), ...
    'reference_invalid_observed', isfinite(referenceInvalidTime), ...
    'sensor_ever_enabled', sensorEnabled, 'detail', "");
end

function [watchdog, key] = startWallClockGuard(model, limitS)
watchdog = [];
key = "";
if ~isfinite(limitS)
    return;
end
[~, token] = fileparts(tempname);
key = "PFCS_RLTD3_WATCHDOG_" + string(token);
setappdata(0, char(key), false);
watchdog = timer('ExecutionMode', 'singleShot', ...
    'StartDelay', limitS, 'TimerFcn', ...
    @(~,~) requestWallClockStop(model, key));
start(watchdog);
end

function requestWallClockStop(model, key)
if strlength(key) > 0
    setappdata(0, char(key), true);
end
if bdIsLoaded(model)
    try
        status = string(get_param(model, 'SimulationStatus'));
        if status ~= "stopped"
            set_param(model, 'SimulationCommand', 'stop');
        end
    catch
        % The synchronous simulation reports any primary failure itself.
    end
end
end

function fired = wallClockGuardFired(key)
fired = false;
if strlength(key) > 0 && isappdata(0, char(key))
    fired = logical(getappdata(0, char(key)));
end
end

function closeWallClockGuard(watchdog, key)
if ~isempty(watchdog) && isvalid(watchdog)
    stop(watchdog);
    delete(watchdog);
end
if strlength(key) > 0 && isappdata(0, char(key))
    rmappdata(0, char(key));
end
end

function restoreExploration(agent, value)
if isa(agent, 'rl.agent.rlTD3Agent') && isvalid(agent)
    agent.UseExplorationPolicy = value;
end
end

function time = firstEventTime(t, mask)
index = find(mask, 1, 'first');
if isempty(index)
    time = inf;
else
    time = t(index);
end
end

function value = finiteOrNaN(value)
if ~isfinite(value)
    value = NaN;
end
end

function closeHarness(model)
if bdIsLoaded(model)
    set_param(model, 'Dirty', 'off');
    close_system(model, 0);
end
end
% END CURRENT POLICY RUNNER COPY

% BEGIN CURRENT POLICY CONTROLLER COPY
function localController(block)
%RL_TD3_PREVIEW_CONTROLLER_SFUN Independent TD3; no MPC or truth input.
% Outputs: physical command; unchanged Analysis diag30; trace [obs12;a;u].
block.NumDialogPrms = 4;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 4);
block.NumInputPorts = 1;
block.NumOutputPorts = 3;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
widths = [1, 30, 14];
for k = 1:3
    block.OutputPort(k).Dimensions = widths(k);
    block.OutputPort(k).SamplingMode = 'Sample';
end
block.SampleTimes = [block.DialogPrm(4).Data.Ts 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @postProp);
block.RegBlockMethod('InitializeConditions', @initialize);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function postProp(b)
b.NumDworks = 4;
names = {'committed_history','pending_history','last_tick','cached_outputs'};
widths = [7, 7, 1, 45];
for k = 1:4
    b.Dwork(k).Name = names{k};
    b.Dwork(k).Dimensions = widths(k);
    b.Dwork(k).DatatypeID = 0;
    b.Dwork(k).Complexity = 'Real';
    b.Dwork(k).UsedAsDiscState = k == 1;
end
end

function initialize(b)
b.Dwork(1).Data = zeros(7,1);
b.Dwork(2).Data = zeros(7,1);
b.Dwork(3).Data = -inf;
b.Dwork(4).Data = zeros(45,1);
end

function outputs(b)
if ~isfinite(b.Dwork(3).Data) || abs(b.CurrentTime-b.Dwork(3).Data) > 1e-10
    policy = b.DialogPrm(1).Data;
    path = b.DialogPrm(2).Data;
    refCfg = b.DialogPrm(3).Data;
    cfg = b.DialogPrm(4).Data;
    sensor = b.InputPort(1).Data;
    h = b.Dwork(1).Data;
    state = [];
    if h(1) > 0.5
        state = struct('initialized',true,'sPrev',h(2), ...
            'suspectCount',h(3),'latchedInvalid',h(4)>0.5);
    end
    [obs,ref,state,enabled] = rl_td3_preview_observation( ...
        sensor,path,state,refCfg,cfg,h(5),h(6),h(7)>0.5);
    a = 0;
    inference = 0;
    if enabled && ref.refValid > 0.5
        watch = tic;
        a = double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
        a = probeAction(policy,b.CurrentTime,obs,a);
        if policy.UseExplorationPolicy
            a = a + cfg.learn.exploration_noise*randn;
        end
        inference = toc(watch);
    end
    [u,a] = rl_td3_preview_action(a,h(5),cfg);
    diag = zeros(30,1);
    diag(1:5) = [ref.ey;ref.ePsi;ref.sStar;ref.kappaRef;ref.refValid];
    diag(7) = 1;
    diag(8) = inference;
    diag(11) = enabled;
    diag(13) = u;
    next = h;
    if ~isempty(state)
        next(1:4) = [state.initialized;state.sPrev;state.suspectCount;state.latchedInvalid];
    end
    next(5:7) = [u;sensor(8);enabled];
    b.Dwork(2).Data = next;
    b.Dwork(3).Data = b.CurrentTime;
    b.Dwork(4).Data = [u;diag;obs;a;u];
end
cached = b.Dwork(4).Data;
b.OutputPort(1).Data = cached(1);
b.OutputPort(2).Data = cached(2:31);
b.OutputPort(3).Data = cached(32:45);
end

function update(b)
b.Dwork(1).Data = b.Dwork(2).Data;
end
% END CURRENT POLICY CONTROLLER COPY
