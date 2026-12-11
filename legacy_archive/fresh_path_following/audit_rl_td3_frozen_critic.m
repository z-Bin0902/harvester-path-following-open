function report=audit_rl_td3_frozen_critic(action,varargin)
%AUDIT_RL_TD3_FROZEN_CRITIC Independent double arithmetic; no optimizer call.
switch string(action)
    case "step"
        report=checkStep(varargin{:});
    case "evaluate"
        report=evaluateExperiment(varargin{:});
    otherwise
        error('PFCS:FrozenCritic:AuditOperation','Unknown audit operation.');
end
end

function r=checkStep(before,after,record)
d=before.data; i=double(record.indices); j=double(record.anchor_indices);
a=forwardDouble(before.target_actor,double(d.next(:,i)),true);
xnext=inputs(d.next(:,i),a,d.next_remaining(i),before.use_distance);
q1=forwardDouble(before.target_critic1,xnext,false);
q2=forwardDouble(before.target_critic2,xnext,false);
y=double(d.reward(i))+before.cfg.learn.gamma*double(~d.done(i)).*min(q1,q2);
parts=zeros(2,3); targets=zeros(1,2);
for c=1:2
    name="critic"+c; targetName="target_critic"+c; net=before.(name);
    q=forwardDouble(net,inputs(d.obs(:,i),d.action(i),d.remaining(i),before.use_distance),false);
    qa=forwardDouble(net,inputs(d.obs(:,j),d.action(j),d.remaining(j),before.use_distance),false);
    b=d.pairs.base_index; alt=d.pairs.alt_index;
    qb=forwardDouble(net,inputs(d.obs(:,b),d.action(b),d.remaining(b),before.use_distance),false);
    qt=forwardDouble(net,inputs(d.obs(:,alt),d.action(alt),d.remaining(alt),before.use_distance),false);
    parts(c,:)=[mean(((q-y)/before.scales.return_scale).^2), ...
        mean(((qa-double(d.returns(j)))/before.scales.return_scale).^2), ...
        mean(((qt-qb-double(d.returns(alt)-d.returns(b)))/before.scales.difference_scale).^2)];
    for k=1:height(net.Learnables)
        expected=double(extractdata(before.(targetName).Learnables.Value{k}));
        if mod(after.step,2)==0
            tau=before.cfg.learn.tau;
            expected=(1-tau)*expected+tau*double(extractdata(after.(name).Learnables.Value{k}));
        end
        actual=double(extractdata(after.(targetName).Learnables.Value{k}));
        targets(c)=max(targets(c),relativeError(actual,expected));
    end
end
allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
r=struct('target_action_error',relativeError(record.target_actions,a), ...
    'td_target_error',relativeError(record.td_targets,y), ...
    'part_loss_error',relativeError(record.parts,parts), ...
    'total_loss_error',relativeError(record.losses,sum(parts,2).'), ...
    'target_blend_error',max(targets),'protected_state_unchanged', ...
    isequaln(rmfield(before,allowed),rmfield(after,allowed)), ...
    'step_increment_correct',after.step==before.step+1 && record.step==after.step);
r.pass=r.protected_state_unchanged && r.step_increment_correct && ...
    max([r.target_action_error,r.td_target_error,r.part_loss_error,r.total_loss_error])<1e-4 && ...
    r.target_blend_error<1e-6;
end

function report=evaluateExperiment(directory)
root=fileparts(mfilename('fullpath'));
z=load(fullfile(directory,'declaration.mat'),'identity'); identity=z.identity;
z=load(fullfile(directory,'validation_data.mat'),'data','both_final_checkpoints_saved');
v=z.data; assert(z.both_final_checkpoints_saved && string(v.role)=="VALIDATION");
t=load(fullfile(directory,'training_data.mat'),'data'); train=t.data;
assert(string(train.role)=="TRAIN" && isempty(intersect(unique(train.trajectory_id),unique(v.trajectory_id))));
initial=load(fullfile(directory,'arm_1_initial.mat'),'probe');
control=load(fullfile(directory,'arm_1_final.mat'));
candidate=load(fullfile(directory,'arm_2_final.mat'));
extended=load(fullfile(directory,'arm_2_initial.mat'),'probe');
assert(control.validation_not_read && candidate.validation_not_read && ...
    control.probe.step==3000 && candidate.probe.step==3000);
assert(isequaln(control.probe.data,train) && isequaln(candidate.probe.data,train));
assert(isequaln(control.probe.scales,candidate.probe.scales));
allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
assert(isequaln(rmfield(control.probe,allowed),rmfield(initial.probe,allowed)) && ...
    isequaln(rmfield(candidate.probe,allowed),rmfield(extended.probe,allowed)));
checks=struct([]);
arms={control,candidate}; samplingEqual=true;
for a=1:2
    for k=1:numel(identity.audit_steps)
        s=arms{a}.snapshots{k}; r=checkStep(s.before,s.after,s.record);
        assert(s.record.step==identity.audit_steps(k) && r.pass);
        checks=[checks;r]; %#ok<AGROW>
    end
end
for k=1:3000
    samplingEqual=samplingEqual && isequal(control.records(k).indices,candidate.records(k).indices) && ...
        isequal(control.records(k).anchor_indices,candidate.records(k).anchor_indices);
end
assert(samplingEqual);
initialError=0;
for name=["critic1","critic2"]
    x=inputs(train.obs,train.action,train.remaining,false);
    xaug=inputs(train.obs,train.action,train.remaining,true);
    before=forwardDouble(initial.probe.(name),x,false);
    after=forwardDouble(extended.probe.(name),xaug,false);
    initialError=max(initialError,relativeError(after,before));
end
assert(initialError<=identity.initial_output_tolerance);
[base,baseRows,baseTraj]=metrics(initial.probe,v,"校准来源");
[plain,plainRows,plainTraj]=metrics(control.probe,v,"原输入对照");
[aug,augRows,augTraj]=metrics(candidate.probe,v,"距离输入候选");
globalRatio=aug.rmse./max(plain.rmse,1e-12);
trajectoryRatio=aug.trajectory_rmse./max(plain.trajectory_rmse,1e-12);
nearEndRatio=aug.near_end_rmse./max(plain.near_end_rmse,1e-12);
noNewRankingError=~any((~aug.correct & plain.correct) | (~aug.correct & base.correct),'all');
acceptance=all(globalRatio<=identity.max_global_rmse_ratio) && ...
    all(trajectoryRatio<=identity.max_trajectory_rmse_ratio,'all') && ...
    all(nearEndRatio<=identity.max_near_end_rmse_ratio,'all') && noNewRankingError;
report=struct('independent_audit_completed',true,'acceptance_pass',acceptance, ...
    'actor_updates',0,'new_simulations',0,'critic_updates_per_network_per_arm',3000, ...
    'metrics',[baseRows;plainRows;augRows],'trajectory_metrics',[baseTraj;plainTraj;augTraj], ...
    'initial_output_error',initialError,'step_checks',checks,'sampling_identical',samplingEqual, ...
    'global_rmse_ratio',globalRatio,'trajectory_rmse_ratio',trajectoryRatio, ...
    'near_end_rmse_ratio',nearEndRatio,'no_new_ranking_error',noNewRankingError, ...
    'source',base,'control',plain,'candidate',aug,'conclusion_allowed',false, ...
    'limitations',"Frozen BC only; diagnostic validation already informed design; no new tracking result, no Actor update, no proof of joint-training repair.");
auditRoot=fullfile(root,'results','rl_td3_preview_result_audit');
[~,name]=fileparts(directory); auditDirectory=fullfile(auditRoot,name);
auditIdentity=struct('source_directory',string(directory),'status',"DIAGNOSTIC_ONLY",'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle('create',auditRoot,auditDirectory,auditIdentity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',auditRoot,auditDirectory,lease)); %#ok<NASGU>
report.audit_directory=string(auditDirectory);
target=fullfile(auditDirectory,'report.mat');
pfcs_result_lifecycle('assert_writable',auditRoot,auditDirectory,lease,target); save(target,'report','-v7.3');
target=fullfile(auditDirectory,'value_metrics.csv');
pfcs_result_lifecycle('assert_writable',auditRoot,auditDirectory,lease,target); writetable(report.metrics,target);
target=fullfile(auditDirectory,'trajectory_metrics.csv');
pfcs_result_lifecycle('assert_writable',auditRoot,auditDirectory,lease,target); writetable(report.trajectory_metrics,target);
target=fullfile(auditDirectory,'README.md');
pfcs_result_lifecycle('assert_writable',auditRoot,auditDirectory,lease,target);
f=fopen(target,'w','n','UTF-8'); assert(f>=0); closeFile=onCleanup(@()fclose(f));
fprintf(f,'# 冻结 BC 的 Critic 剩余路程对照\n\n');
fprintf(f,'两组各两个 Critic 各更新 3000 次；Actor 更新 0，新仿真 0。正式结论资格 false。\n\n');
fprintf(f,'独立数值核验通过；预声明候选接受结果：%d。全程回报 RMSE 比值：%.9g / %.9g。\n\n',acceptance,globalRatio);
fprintf(f,'原输入与距离输入组共用训练数据、批次、目标策略及损失尺度。目标 BC 固定，诊断分支目标动作噪声为零。距离仅从因果 Sensor 与公开路径核对后的控制日志进度得到。\n\n');
fprintf(f,'验证在两组最终检查点保存后读取；不进入梯度、归一化或检查点选择。既有验证已用于诊断，不是最终盲测。\n\n');
fprintf(f,'每组预选第 1、2、300、1500、3000 步独立重建 TD 目标、分项损失和目标 Critic 更新。两组全部 3000 步批次一致；Actor 与其余受保护字段保持不变。\n\n');
fprintf(f,'本结果仅检验冻结 BC 的价值估计；不证明新状态动作梯度、Actor 更新收益或联合训练退化已修复。原跟踪轨迹没有改变，不生成重复的控制效果曲线。\n');
clear closeFile;
pfcs_result_lifecycle('seal',auditRoot,auditDirectory,lease);
end

function [m,rows,trajRows]=metrics(p,d,label)
ids=unique(d.trajectory_id,'stable'); m=struct(); rows=table(); trajRows=table();
delta=double(d.returns(d.pairs.alt_index)-d.returns(d.pairs.base_index));
resolved=abs(delta)>1e-4;
assert(any(resolved),'PFCS:FrozenCritic:Ranking','No numerically resolved action pair.');
for c=1:2
    q=forwardDouble(p.("critic"+c),inputs(d.obs,d.action,d.remaining,p.use_distance),false);
    e=q-double(d.returns); m.rmse(c)=sqrt(mean(e.^2)); m.bias(c)=mean(e);
    prediction=q(d.pairs.alt_index)-q(d.pairs.base_index);
    m.correct(c,:)=~resolved | sign(prediction)==sign(delta);
    m.pair_difference_rmse(c)=sqrt(mean((prediction(resolved)-delta(resolved)).^2));
    for j=1:numel(ids)
        k=d.trajectory_id==ids(j); near=k & d.remaining<=10; assert(any(near));
        m.trajectory_rmse(c,j)=sqrt(mean(e(k).^2)); m.near_end_rmse(c,j)=sqrt(mean(e(near).^2));
        trajRows=[trajRows;table(label,c,ids(j),m.trajectory_rmse(c,j),mean(e(k)),m.near_end_rmse(c,j), ...
            'VariableNames',{'condition','critic','trajectory_id','return_rmse','bias','near_end_rmse'})]; %#ok<AGROW>
    end
    rows=[rows;table(label,c,m.rmse(c),m.bias(c),max(m.trajectory_rmse(c,:)), ...
        sqrt(mean(e(d.remaining<=10).^2)),sum(m.correct(c,resolved)),sum(resolved),m.pair_difference_rmse(c), ...
        'VariableNames',{'condition','critic','return_rmse','bias','max_trajectory_rmse', ...
        'near_end_pooled_rmse','correct_pairs','resolved_pairs','pair_difference_rmse'})]; %#ok<AGROW>
end
m.trajectory_ids=ids; m.resolved_pairs=resolved;
end

function x=inputs(obs,a,distance,augmented)
x=double([single(obs);single(a)]);
if augmented,x=[x;double(single(distance/50))];end
end

function y=forwardDouble(net,x,isActor)
weights=net.Learnables;
for name=["hidden1","hidden2","output"]
    w=weights.Layer==name & weights.Parameter=="Weights";
    b=weights.Layer==name & weights.Parameter=="Bias";
    x=double(extractdata(weights.Value{w}))*double(x)+double(extractdata(weights.Value{b}));
    if name~="output",x=max(x,0);end
end
if isActor,x=tanh(x);end
y=x;
end

function e=relativeError(actual,expected)
e=norm(double(actual(:))-double(expected(:)))/max(1,norm(double(expected(:))));
end
