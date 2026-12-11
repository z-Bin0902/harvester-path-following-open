function varargout=run_rl_td3_near_pair_continuation(action,varargin)
%RUN_RL_TD3_NEAR_PAIR_CONTINUATION One approved fixed-budget TRAIN continuation.
root=fileparts(mfilename('fullpath'));addpath(root,fullfile(root,'src'));
switch string(action)
    case "preflight"
        [proof,~,~,~,~,~]=prepare(root);varargout={proof};
    case "sampling_plan"
        varargout={extendPlan(varargin{:})};
    case "run"
        varargout={runContinuation(root)};
    otherwise
        error('PFCS:Continuation:Operation','Unknown continuation operation.');
end
end

function [proof,p,source,plan,benchmark,files]=prepare(root)
directory=fullfile(root,'results','rl_td3_preview_training','near_pair_fit_20260917_180900_666');
policyFile=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat');
names=["declaration.mat","initial.mat","final.mat","sampling_plan.mat","report.mat"];
verifySelected(directory,names);
files=[fullfile(string(directory),names),fullfile(string(directory),"run_lifecycle.mat"), ...
    string(policyFile),fullfile(string(root),["src/rl_td3_preview_learner.m", ...
    "run_rl_td3_near_pair_fit.m","run_rl_td3_near_pair_continuation.m", ...
    "tests/rlTd3NearPairFitTest.m","tests/rlTd3NearPairContinuationTest.m","src/pfcs_result_lifecycle.m"])];
hashes=fileHashes(files); h=hashes([hashes.path]==string(policyFile));
assert(h.sha256=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6", ...
    'PFCS:Continuation:Source','Adopted policy file changed.');
z=load(policyFile,'state'); adopted=z.state;
z=load(fullfile(directory,'declaration.mat'),'identity','proof'); declaration=z;
z=load(fullfile(directory,'initial.mat'),'probe'); initial=z.probe;
z=load(fullfile(directory,'final.mat'),'probe','validation_used','policy_replaced'); source=z.probe;
assert(~z.validation_used && ~z.policy_replaced,'PFCS:Continuation:Source','Source usage differs.');
z=load(fullfile(directory,'report.mat'),'report'); previous=z.report;
oldPlan=load(fullfile(directory,'sampling_plan.mat'),'indices','anchors');
allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
assert(initial.step==0 && source.step==3000 && source.max_steps==3000 && ...
    isequaln(rmfield(initial,allowed),rmfield(source,allowed)) && ...
    isequaln(adopted.actor,source.actor) && isequaln(source.actor,source.target_actor) && ...
    isequaln(adopted.cfg,source.cfg) && adopted.actor_step==30, ...
    'PFCS:Continuation:Source','Source state, data, scales or frozen policy differ.');
assert(previous.status=="COMPLETED_TRAIN_DIAGNOSTIC" && previous.critic_updates_each==3000 && ...
    previous.actor_updates==0 && previous.input_hashes_unchanged && ...
    ~previous.ready_for_actor_updates && ~previous.conclusion_allowed && ...
    declaration.identity.critic_updates_each==3000 && declaration.identity.actor_updates==0, ...
    'PFCS:Continuation:Source','Source declaration or completion report differs.');
assert(source.cfg.Ts==.2 && source.cfg.learn.batch_size==128 && ...
    source.cfg.learn.critic_rate==3e-4 && source.cfg.learn.gamma==.99 && source.cfg.learn.tau==.005 && ...
    source.target_noise==0 && source.target_delay==2 && source.actor_updates==0 && ...
    source.use_distance && source.distance_scale_m==50 && ...
    abs(source.scales.return_scale-67.12080786533916)<1e-10 && source.scales.difference_scale==1 && ...
    source.data.role=="TRAIN" && size(source.data.obs,2)==2080 && ...
    numel(source.data.pairs.base_index)==8 && size(source.pair_targets.obs,2)==16, ...
    'PFCS:Continuation:Config','Fixed settings or TRAIN pools differ.');
t=source.pair_targets;groups=unique([t.baseline_trajectory_id;t.time].','rows');
assert(isequal(groups,[1,0;1,16;6,0;6,16]),'PFCS:Continuation:Pairs','Probe locations differ.');
for k=1:4
    m=t.baseline_trajectory_id==groups(k,1) & abs(t.time-groups(k,2))<1e-10;
    offsets=t.alternative_action(m)-t.baseline_action(m);[offsets,ix]=sort(offsets);
    a=t.alternative_return(m)-t.baseline_return(m);a=a(ix);
    assert(numel(a)==4 && max(abs(offsets-[-.025,-.0125,.0125,.025]))<5e-6 && ...
        all(abs(a)>1e-4) && abs(a(4)-a(1))>1e-4 && abs(a(3)-a(2))>1e-4 && ...
        sign(a(4)-a(1))==sign(a(3)-a(2)), ...
        'PFCS:Continuation:Pairs','Original two-amplitude TRAIN labels must remain resolved.');
end
benchmark=previous.value_metrics(previous.value_metrics.condition=="PREVIOUS_3000",:);
assert(isequal(benchmark.critic,[1;2]) && ...
    max(abs(benchmark.return_rmse-[5.31159735334512;5.5101593132999]))<1e-10 && ...
    max(abs(benchmark.near_end_rmse-[7.52674569602388;7.93175666122731]))<1e-10, ...
    'PFCS:Continuation:Benchmark','Original eight-pair benchmark changed.');
plan=extendPlan(oldPlan);
p=rl_td3_preview_learner('frozen_critic_continuation_init',source);
restored=rmfield(p,'continuation');restored.max_steps=3000;
assert(isequaln(restored,source),'PFCS:Continuation:Preserve','Continuation reset source state.');
proof=struct('input_hashes',hashes,'source_directory',string(directory), ...
    'source_step',3000,'final_step',6000,'added_updates_each',3000,'actor_updates',0, ...
    'train_samples',2080,'pairs',16,'selected_sealed_inputs_verified',true, ...
    'source_state_preserved',true,'old_sampling_plan_exactly_reproduced',true, ...
    'sampling_seed',2026091699,'benchmark_condition',"ORIGINAL_EIGHT_PAIR_PREVIOUS_3000");
end

function plan=extendPlan(old)
originalRng=rng;cleanup=onCleanup(@()rng(originalRng)); %#ok<NASGU>
rng(2026091699,'twister');
indices=randi(2080,3000,128,'uint32');anchors=randi(2080,3000,128,'uint32');
assert(isequal(old.indices,indices) && isequal(old.anchors,anchors), ...
    'PFCS:Continuation:Sampling','Original sampling plan cannot be reproduced exactly.');
plan=struct('indices',randi(2080,3000,128,'uint32'), ...
    'anchors',randi(2080,3000,128,'uint32'));
end

function report=runContinuation(root)
[proof,p,source,plan,benchmark,files]=prepare(root);
stamp=string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
identity=struct('status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'purpose',"FIXED_BUDGET_ONLY_CONTINUATION",'actor_updates',0,'new_simulations',0, ...
    'source_step',3000,'critic_updates_each',3000,'final_step',6000, ...
    'audit_steps',[3001,3002,3300,4500,6000],'loss_weights',[1,1,1], ...
    'pair_tolerance',1e-4,'max_value_rmse_ratio',1.05,'validation_usage',"NONE", ...
    'candidate_rule',"FIXED_FINAL_STEP_6000",'stop_rule',"NO_RETRY_NO_EXTRA_BUDGET_NO_THRESHOLD_CHANGE");
resultRoot=fullfile(root,'results','rl_td3_preview_training');
directory=fullfile(resultRoot,char("near_pair_continuation_"+stamp));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
g=struct('root',resultRoot,'directory',directory,'lease',lease);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',g.root,g.directory,g.lease)); %#ok<NASGU>
initial=p;records=[];snapshots=cell(1,5);steps=0;
fprintf('CONTINUATION_DIRECTORY=%s\n',directory);
try
    put(g,'sampling_plan.mat',plan);
    proof.sampling_plan_hash=fileHashes(string(fullfile(directory,'sampling_plan.mat')));
    put(g,'declaration.mat',struct('identity',identity,'proof',proof,'benchmark',benchmark));
    put(g,'initial.mat',struct('probe',initial));
    for k=1:3000
        cumulative=3000+k;slot=find(identity.audit_steps==cumulative,1);
        if ~isempty(slot),before=p;end
        [p,record]=rl_td3_preview_learner('frozen_critic_continuation_step',p,plan.indices(k,:),plan.anchors(k,:));
        steps=k;
        if k==1,records=repmat(record,3000,1);end
        records(k)=record;
        if ~isempty(slot)
            check=run_rl_td3_near_pair_fit('step_check',before,p,record);
            assert(check.pass,'PFCS:Continuation:Step','Independent arithmetic failed.');
            snapshots{slot}=struct('before',before,'after',p,'record',record,'check',check);
        end
        if mod(k,300)==0,fprintf('CONTINUATION_CRITIC cumulative=%d/6000 added=%d/3000 Actor=0\n',p.step,k);end
    end
    allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
    assert(isequaln(rmfield(p,allowed),rmfield(initial,allowed)) && p.step==6000);
    assert(isequal([records.step],3001:6000) && ...
        isequal(vertcat(records.indices),plan.indices) && isequal(vertcat(records.anchor_indices),plan.anchors));
    assert(isequaln(proof.sampling_plan_hash,fileHashes(string(fullfile(directory,'sampling_plan.mat')))), ...
        'PFCS:Continuation:Sampling','Saved sampling plan changed.');
    put(g,'final.mat',struct('probe',p,'records',records,'snapshots',{snapshots}, ...
        'validation_used',false,'policy_replaced',false));
    report=evaluate(source,p,benchmark,g);
    report.directory=string(directory);report.proof=proof;
    report.step_checks=cellfun(@(x)x.check,snapshots);
    report.actor_updates=0;report.critic_updates_each=steps;report.cumulative_critic_updates_each=p.step;
    report.new_simulations=0;report.validation_used=false;
    report.policy_replaced=false;report.conclusion_allowed=false;report.ready_for_actor_updates=false;
    report.input_hashes_unchanged=isequaln(proof.input_hashes,fileHashes(files));
    assert(report.input_hashes_unchanged,'PFCS:Continuation:InputChange','Declared input changed.');
    put(g,'report.mat',struct('report',report));writeReport(g,report);
    info=pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    fprintf('CONTINUATION_FINISHED training_pass=%d directions=%d ranks=%d value=%d Actor=0\n', ...
        report.training_acceptance_pass,report.direction_pass,report.pair_pass,report.value_pass);
    fprintf('SEALED tree=%s files=%d\n',info.content_tree_sha256,info.manifest_file_count);
    disp(report.value_metrics);disp(report.direction_metrics);disp(report.value_rmse_ratio);
catch err
    stopped=struct('status',"STOPPED_WITH_EVIDENCE",'added_critic_steps_each',steps, ...
        'cumulative_step',p.step,'actor_updates',0,'conclusion_allowed',false, ...
        'training_acceptance_pass',false,'exception',string(getReport(err,'extended','hyperlinks','off')));
    if steps>0,records=records(1:steps);end
    put(g,'stopped.mat',struct('report',stopped,'probe',p,'records',records,'snapshots',{snapshots}));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    rethrow(err);
end
end

function report=evaluate(source,p,benchmark,g)
d=p.data; t=p.pair_targets; actual=t.alternative_return-t.baseline_return;
assert(all(abs(actual)>1e-4) && numel(actual)==16);
valueRows=table(); trajectoryRows=table(); pairRows=table(); directionRows=table(); sampleRows=table();
models={source,p}; labels=["SOURCE_3000","CONTINUED_6000"];
groups=unique([t.baseline_trajectory_id;t.time].','rows');
for arm=1:2
    v=models{arm}; label=labels(arm);
    for c=1:2
        net=v.("critic"+c); q=forwardDouble(net,inputs(d.obs,d.action,d.remaining),false);
        e=q-double(d.returns); near=d.remaining<=10;
        qb=forwardDouble(net,inputs(t.obs,t.baseline_action,t.remaining),false);
        qa=forwardDouble(net,inputs(t.obs,t.alternative_action,t.remaining),false);
        pred=qa-qb; correct=sign(pred)==sign(actual);
        valueRows=[valueRows;table(label,c,sqrt(mean(e.^2)),sqrt(mean(e(near).^2)), ...
            sqrt(mean((pred-actual).^2)),sum(correct),numel(actual), ...
            'VariableNames',{'condition','critic','return_rmse','near_end_rmse','pair_rmse','correct_pairs','total_pairs'})]; %#ok<AGROW>
        for id=unique(d.trajectory_id,'stable')
            m=d.trajectory_id==id; en=m & near;
            assert(any(en));
            trajectoryRows=[trajectoryRows;table(label,c,id,sqrt(mean(e(m).^2)),sqrt(mean(e(en).^2)), ...
                'VariableNames',{'condition','critic','trajectory_id','return_rmse','near_end_rmse'})]; %#ok<AGROW>
        end
        pairRows=[pairRows;table(repmat(label,16,1),repmat(c,16,1),t.baseline_trajectory_id.', ...
            t.alternative_trajectory_id.',t.time.',(t.alternative_action-t.baseline_action).', ...
            actual.',pred.',correct.','VariableNames',{'condition','critic','baseline_id','alternative_id', ...
            'probe_time_s','normalized_offset','actual_return_difference','predicted_difference','correct'})]; %#ok<AGROW>
        sampleRows=[sampleRows;table(repmat(label,numel(q),1),repmat(c,numel(q),1), ...
            d.trajectory_id.',d.time.',d.remaining.',d.returns.',q.', ...
            'VariableNames',{'condition','critic','trajectory_id','time_s','remaining_m','actual_return','q_estimate'})]; %#ok<AGROW>
        for k=1:size(groups,1)
            m=t.baseline_trajectory_id==groups(k,1) & abs(t.time-groups(k,2))<1e-10;
            offset=t.alternative_action(m)-t.baseline_action(m); [~,ix]=sort(offset); gg=actual(m);gg=gg(ix);
            large=gg(4)-gg(1); small=gg(3)-gg(2);
            at=find(m,1); xx=inputs(t.obs(:,at),t.baseline_action(at),t.remaining(at));
            [~,analytic]=forwardDouble(net,xx,false);
            slope=dlfeval(@actionDerivative,net,dlarray(single(xx),'CB'));
            assert(abs(slope-analytic)<1e-4*max(1,abs(analytic)), ...
                'PFCS:NearPair:Derivative','Independent derivative differs.');
            resolved=abs(large)>1e-4 && abs(small)>1e-4;
            aligned=resolved && sign(large)==sign(small) && sign(slope)==sign(small);
            directionRows=[directionRows;table(label,c,groups(k,1),groups(k,2),large,small,slope,aligned, ...
                'VariableNames',{'condition','critic','baseline_id','probe_time_s', ...
                'large_difference','near_difference','critic_slope','pass'})]; %#ok<AGROW>
        end
    end
end
a=benchmark;
b=valueRows(valueRows.condition=="CONTINUED_6000",:);
ratios=[b.return_rmse./a.return_rmse,b.near_end_rmse./a.near_end_rmse];
valuePass=all(ratios<=1.05,'all');
pairPass=all(b.correct_pairs==16);
directionPass=all(directionRows.pass(directionRows.condition=="CONTINUED_6000"));
report=struct('status',"COMPLETED_TRAIN_DIAGNOSTIC",'value_pass',valuePass,'pair_pass',pairPass, ...
    'direction_pass',directionPass,'training_acceptance_pass',valuePass && pairPass && directionPass, ...
    'value_metrics',valueRows,'trajectory_metrics',trajectoryRows,'pair_metrics',pairRows, ...
    'direction_metrics',directionRows,'value_rmse_ratio',ratios,'original_benchmark',benchmark);
sourceRows=valueRows(valueRows.condition=="SOURCE_3000",:);
report.source_relative_rmse_ratio=[b.return_rmse./sourceRows.return_rmse,b.near_end_rmse./sourceRows.near_end_rmse];
writeTable(g,'value_metrics.csv',valueRows);writeTable(g,'trajectory_metrics.csv',trajectoryRows);
writeTable(g,'pair_metrics.csv',pairRows);writeTable(g,'direction_metrics.csv',directionRows);
writeTable(g,'training_value_samples.csv',sampleRows);
end

function writeReport(g,r)
txt=sprintf(['# 固定预算 Critic 连续更新对照\n\n' ...
    '已批准并完成：从固定第3000步保留双Critic、目标Critic、Adam一阶/二阶矩与累计迭代数，每个Critic追加3000次，到累计6000步停止。Actor更新0，新仿真0，未读取验证学习数据。\n\n' ...
    '训练侧总准入=%d；价值保持=%d；16对排序=%d；四点双Critic方向=%d。\n\n' ...
    '全程价值RMSE相对原8对固定3000步基准的比值：%.9g、%.9g；末10m：%.9g、%.9g。原1.05上限保持，另列SOURCE_3000至CONTINUED_6000的变化，不移动验收基准。\n\n' ...
    '2080条TD/完整回报样本、16对标签、Actor、尺度、三项权重、网络、学习率、奖励和5Hz保持不变。旧采样计划按原种子逐项复现后延续随机流，新增计划在更新前保存并固定指纹。\n\n' ...
    '累计3001、3002、3300、4500、6000步独立算术核对通过；来源、采用策略和采样计划前后指纹一致。固定最终候选，不按中间表现选择，不追加预算。\n\n' ...
    '即使TRAIN通过也不证明跨初值、速度、路径泛化；ready_for_actor_updates=false，conclusion_allowed=false。未替换采用策略、未接入Actor平滑项，不能称为实际震荡改善。\n\n' ...
    '原冻结Actor的实际控制证据仍见[六项跟踪图](../../rl_td3_preview_result_audit/near_action_probe_20260917_171603_498/tracking_group_1_t16.png)。本轮没有新闭环轨迹。\n'], ...
    r.training_acceptance_pass,r.value_pass,r.pair_pass,r.direction_pass, ...
    r.value_rmse_ratio(:,1),r.value_rmse_ratio(:,2));
writeText(g,'README.md',txt);
end

function x=inputs(obs,a,distance)
x=double([single(obs);single(a);single(distance/50)]);
end
function [y,derivative]=forwardDouble(net,x,isActor)
w=net.Learnables;
derivative=zeros(size(x));
if ~isActor,derivative(13,:)=1;end
for name=["hidden1","hidden2","output"]
    wi=w.Layer==name & w.Parameter=="Weights"; bi=w.Layer==name & w.Parameter=="Bias";
    matrix=double(extractdata(w.Value{wi}));
    x=matrix*double(x)+double(extractdata(w.Value{bi})); derivative=matrix*derivative;
    if name~="output",derivative=derivative.*(x>0);x=max(x,0);end
end
if isActor,x=tanh(x);end
y=x;
end
function slope=actionDerivative(net,x)
q=forward(net,x); dx=dlgradient(sum(q,'all'),x);slope=double(extractdata(dx(13)));
end
function e=relativeError(a,b)
e=norm(double(a(:))-double(b(:)))/max(1,norm(double(b(:))));
end
function verifySelected(directory,names)
z=load(fullfile(directory,'run_lifecycle.mat'),'run_lifecycle'); life=z.run_lifecycle;
assert(life.state=="SEALED",'PFCS:NearPair:Seal','Expected sealed source.');
assert(~isfolder([directory '.writer.lock']),'PFCS:NearPair:Seal','Source writer lock exists.');
h=fileHashes(fullfile(string(directory),names));
for k=1:numel(names)
    j=find(string({life.manifest.relative_path})==names(k));
    assert(isscalar(j) && h(k).sha256==life.manifest(j).sha256, ...
        'PFCS:NearPair:Seal','Selected source differs from sealed manifest.');
end
end
function out=fileHashes(files)
out=struct('path',{},'sha256',{});
for k=1:numel(files)
    f=fopen(files(k),'rb');assert(f>=0);cleanup=onCleanup(@()fclose(f));
    bytes=fread(f,inf,'*uint8');h=java.security.MessageDigest.getInstance('SHA-256');h.update(bytes);
    out(k)=struct('path',files(k),'sha256',string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[]))));
    clear cleanup;
end
end
function writeTable(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
writetable(value,target);
end
function writeText(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
f=fopen(target,'w','n','UTF-8');assert(f>=0);cleanup=onCleanup(@()fclose(f)); %#ok<NASGU>
fprintf(f,'%s',value);
end
function put(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end
