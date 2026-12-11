function varargout=run_rl_td3_near_pair_fit(action,varargin)
%RUN_RL_TD3_NEAR_PAIR_FIT Fixed-budget TRAIN-only paired-target ablation.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
switch string(action)
    case "preflight"
        [proof,~,~,~,~,~]=prepare(root); varargout={proof};
    case "run"
        varargout={runFit(root)};
    case "step_check"
        varargout={checkStep(varargin{:})};
    otherwise
        error('PFCS:NearPair:Operation','Unknown near-pair operation.');
end
end

function [proof,p,old,plan,near,files]=prepare(root)
oldDir=fullfile(root,'results','rl_td3_preview_training','current_policy_direction_20260916_230545_505');
nearDir=fullfile(root,'results','rl_td3_preview_result_audit','near_action_probe_20260917_171603_498');
sourceFile=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat');
oldNames=["declaration.mat","training_data.mat","sampling_plan.mat","initial.mat","final.mat"];
nearNames=["paired_labels.mat","report.mat"];
verifySelected(oldDir,oldNames); verifySelected(nearDir,nearNames);
files=[string(sourceFile),fullfile(string(oldDir),oldNames),fullfile(string(nearDir),nearNames), ...
    fullfile(string(oldDir),"run_lifecycle.mat"),fullfile(string(nearDir),"run_lifecycle.mat"), ...
    fullfile(string(root),["src/rl_td3_preview_learner.m","run_rl_td3_near_pair_fit.m", ...
    "tests/rlTd3NearPairFitTest.m","src/pfcs_result_lifecycle.m"])];
hashes=fileHashes(files);
assert(hashes(1).sha256=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6", ...
    'PFCS:NearPair:Source','Adopted policy file changed.');
s=load(sourceFile,'state'); source=s.state;
z=load(fullfile(oldDir,'declaration.mat'),'identity','cfg','source');
d=load(fullfile(oldDir,'training_data.mat'),'data');
v=load(fullfile(oldDir,'initial.mat'),'probe'); p=v.probe;
v=load(fullfile(oldDir,'final.mat'),'probe'); old=v.probe;
plan=load(fullfile(oldDir,'sampling_plan.mat'),'indices','anchors');
v=load(fullfile(nearDir,'paired_labels.mat'),'pair_targets','directions'); near=v.pair_targets;
r=load(fullfile(nearDir,'report.mat'),'report');
assert(r.report.label_admission_pass && r.report.attempts==8 && r.report.completed==8 && ...
    all(v.directions.resolved) && all(v.directions.amplitude_consistent), ...
    'PFCS:NearPair:Labels','Previously declared real-label admission failed.');
assert(p.step==0 && old.step==3000 && p.actor_updates==0 && old.actor_updates==0 && ...
    isequaln(p.data,d.data) && isequaln(old.data,d.data) && ...
    isequaln(source.actor,p.actor) && isequaln(p.actor,p.target_actor) && ...
    isequaln(p.actor,old.actor) && isequaln(old.actor,old.target_actor) && ...
    isequaln(p.cfg,z.cfg) && isequaln(p.cfg,source.cfg) && isequaln(p.scales,old.scales), ...
    'PFCS:NearPair:Initial','Initial, previous final or frozen Actor identity differs.');
assert(source.actor_step==30 && p.cfg.Ts==.2 && p.cfg.learn.batch_size==128 && ...
    p.cfg.learn.critic_rate==3e-4 && p.cfg.learn.gamma==.99 && p.cfg.learn.tau==.005 && ...
    p.target_noise==0 && p.target_delay==2 && p.max_steps==3000 && p.use_distance && ...
    abs(p.scales.return_scale-67.12080786533916)<1e-10 && p.scales.difference_scale==1 && ...
    isempty(p.optimizer.critic1_m) && isempty(p.optimizer.critic2_m), ...
    'PFCS:NearPair:Config','Fixed numerical settings differ.');
assert(d.data.role=="TRAIN" && size(d.data.obs,2)==2080 && numel(d.data.pairs.base_index)==8 && ...
    size(near.obs,2)==8 && isequal(size(plan.indices),[3000,128]) && ...
    isequal(size(plan.anchors),[3000,128]) && ...
    all(plan.indices>=1 & plan.indices<=2080,'all') && ...
    all(plan.anchors>=1 & plan.anchors<=2080,'all'), ...
    'PFCS:NearPair:Plan','Fixed TRAIN pools or sampling plan differ.');
base=p; p=rl_td3_preview_learner('frozen_critic_near_pairs',p,near);
assert(isequaln(rmfield(p,'pair_targets'),base) && size(p.pair_targets.obs,2)==16);
t=p.pair_targets; groups=unique([t.baseline_trajectory_id;t.time].','rows');
assert(size(groups,1)==4);
for k=1:4
    m=t.baseline_trajectory_id==groups(k,1) & abs(t.time-groups(k,2))<1e-10;
    offsets=t.alternative_action(m)-t.baseline_action(m);
    assert(numel(offsets)==4 && max(abs(sort(offsets)-[-.025,-.0125,.0125,.025]))<5e-6);
    g=t.alternative_return(m)-t.baseline_return(m); [~,ix]=sort(offsets); g=g(ix);
    large=g(4)-g(1); small=g(3)-g(2);
    assert(abs(large)>1e-4 && abs(small)>1e-4 && sign(large)==sign(small) && all(abs(g)>1e-4));
end
proof=struct('input_hashes',hashes,'old_directory',string(oldDir),'near_directory',string(nearDir), ...
    'source_file',string(sourceFile),'source_actor_step',30,'train_samples',2080, ...
    'original_pairs',8,'new_pairs',8,'total_pairs',16,'actor_updates',0, ...
    'selected_sealed_inputs_verified',true,'td_mc_pool_unchanged',true, ...
    'initial_networks_optimizer_and_scales_unchanged',true,'sampling_plan_reused',true);
end

function report=runFit(root)
[proof,p,old,plan,near,files]=prepare(root);
stamp=string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
identity=struct('status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'purpose',"NEAR_PAIR_LABEL_DENSITY_ONLY",'actor_updates',0,'new_simulations',0, ...
    'critic_updates_each',3000,'audit_steps',[1,2,300,1500,3000], ...
    'loss_weights',[1,1,1],'pair_tolerance',1e-4,'max_value_rmse_ratio',1.05, ...
    'validation_usage',"NONE",'candidate_rule',"FIXED_FINAL_STEP_3000", ...
    'stop_rule',"NO_RETRY_NO_EXTRA_BUDGET_NO_THRESHOLD_CHANGE");
resultRoot=fullfile(root,'results','rl_td3_preview_training');
directory=fullfile(resultRoot,char("near_pair_fit_"+stamp));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
g=struct('root',resultRoot,'directory',directory,'lease',lease);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',g.root,g.directory,g.lease)); %#ok<NASGU>
initial=p; steps=0;
fprintf('NEAR_PAIR_DIRECTORY=%s\n',directory);
try
    put(g,'declaration.mat',struct('identity',identity,'proof',proof));
    put(g,'initial.mat',struct('probe',initial));
    put(g,'sampling_plan.mat',plan);
    put(g,'paired_targets.mat',struct('pair_targets',p.pair_targets,'new_labels',near));
    snapshots=cell(1,5); records=[];
    for k=1:3000
        slot=find(identity.audit_steps==k,1);
        if ~isempty(slot),before=p;end
        [p,record]=rl_td3_preview_learner('frozen_critic_step',p,plan.indices(k,:),plan.anchors(k,:));
        steps=k;
        if k==1,records=repmat(record,3000,1);end
        records(k)=record;
        if ~isempty(slot)
            check=checkStep(before,p,record);
            assert(check.pass,'PFCS:NearPair:Step','Independent step arithmetic failed.');
            snapshots{slot}=struct('before',before,'after',p,'record',record,'check',check);
        end
        if mod(k,300)==0,fprintf('NEAR_PAIR_CRITIC %d/3000 Actor=0\n',k);end
    end
    allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
    assert(isequaln(rmfield(p,allowed),rmfield(initial,allowed)) && p.step==3000);
    put(g,'final.mat',struct('probe',p,'records',records,'snapshots',{snapshots}, ...
        'validation_used',false,'policy_replaced',false));
    report=evaluate(initial,old,p,g);
    report.directory=string(directory); report.proof=proof;
    report.step_checks=cellfun(@(x)x.check,snapshots);
    report.actor_updates=0; report.critic_updates_each=3000; report.new_simulations=0;
    report.policy_replaced=false; report.conclusion_allowed=false; report.ready_for_actor_updates=false;
    report.input_hashes_unchanged=isequaln(proof.input_hashes,fileHashes(files));
    assert(report.input_hashes_unchanged,'PFCS:NearPair:InputChange','Input files changed during fit.');
    put(g,'report.mat',struct('report',report));
    writeReport(g,report);
    info=pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    fprintf('NEAR_PAIR_FINISHED training_pass=%d directions=%d ranks=%d value=%d Actor=0\n', ...
        report.training_acceptance_pass,report.direction_pass,report.pair_pass,report.value_pass);
    fprintf('SEALED tree=%s files=%d\n',info.content_tree_sha256,info.manifest_file_count);
    disp(report.value_metrics); disp(report.direction_metrics);
catch err
    stopped=struct('status',"STOPPED_WITH_EVIDENCE",'critic_steps_each',steps, ...
        'actor_updates',0,'conclusion_allowed',false,'training_acceptance_pass',false, ...
        'exception',string(getReport(err,'extended','hyperlinks','off')));
    put(g,'stopped.mat',struct('report',stopped));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    rethrow(err);
end
end

function r=checkStep(before,after,record)
d=before.data; t=before.pair_targets;
i=double(record.indices); j=double(record.anchor_indices);
a=forwardDouble(before.target_actor,double(d.next(:,i)),true);
xn=inputs(d.next(:,i),a,d.next_remaining(i));
q1=forwardDouble(before.target_critic1,xn,false); q2=forwardDouble(before.target_critic2,xn,false);
y=double(d.reward(i))+before.cfg.learn.gamma*double(~d.done(i)).*min(q1,q2);
parts=zeros(2,3); blends=zeros(1,2);
for c=1:2
    name="critic"+c; tn="target_critic"+c; net=before.(name);
    q=forwardDouble(net,inputs(d.obs(:,i),d.action(i),d.remaining(i)),false);
    qa=forwardDouble(net,inputs(d.obs(:,j),d.action(j),d.remaining(j)),false);
    qb=forwardDouble(net,inputs(t.obs,t.baseline_action,t.remaining),false);
    qt=forwardDouble(net,inputs(t.obs,t.alternative_action,t.remaining),false);
    parts(c,:)=[mean(((q-y)/before.scales.return_scale).^2), ...
        mean(((qa-double(d.returns(j)))/before.scales.return_scale).^2), ...
        mean(((qt-qb-double(t.alternative_return-t.baseline_return))/before.scales.difference_scale).^2)];
    for k=1:height(net.Learnables)
        expected=double(extractdata(before.(tn).Learnables.Value{k}));
        if mod(after.step,2)==0
            expected=(1-before.cfg.learn.tau)*expected+ ...
                before.cfg.learn.tau*double(extractdata(after.(name).Learnables.Value{k}));
        end
        blends(c)=max(blends(c),relativeError(extractdata(after.(tn).Learnables.Value{k}),expected));
    end
end
allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
r=struct('target_action_error',relativeError(record.target_actions,a), ...
    'td_target_error',relativeError(record.td_targets,y),'part_loss_error',relativeError(record.parts,parts), ...
    'total_loss_error',relativeError(record.losses,sum(parts,2).'),'target_blend_error',max(blends), ...
    'protected_state_unchanged',isequaln(rmfield(before,allowed),rmfield(after,allowed)), ...
    'step_increment_correct',after.step==before.step+1 && record.step==after.step);
r.pass=r.protected_state_unchanged && r.step_increment_correct && ...
    max([r.target_action_error,r.td_target_error,r.part_loss_error,r.total_loss_error])<1e-4 && ...
    r.target_blend_error<1e-6;
end

function report=evaluate(initial,old,p,g)
d=p.data; t=p.pair_targets; actual=t.alternative_return-t.baseline_return;
assert(all(abs(actual)>1e-4) && numel(actual)==16);
valueRows=table(); trajectoryRows=table(); pairRows=table(); directionRows=table(); sampleRows=table();
models={initial,old,p}; labels=["INITIAL","PREVIOUS_3000","NEAR_PAIRS_3000"];
groups=unique([t.baseline_trajectory_id;t.time].','rows');
for arm=1:3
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
a=valueRows(valueRows.condition=="PREVIOUS_3000",:);
b=valueRows(valueRows.condition=="NEAR_PAIRS_3000",:);
ratios=[b.return_rmse./a.return_rmse,b.near_end_rmse./a.near_end_rmse];
valuePass=all(ratios<=1.05,'all');
pairPass=all(b.correct_pairs==16);
directionPass=all(directionRows.pass(directionRows.condition=="NEAR_PAIRS_3000"));
report=struct('status',"COMPLETED_TRAIN_DIAGNOSTIC",'value_pass',valuePass,'pair_pass',pairPass, ...
    'direction_pass',directionPass,'training_acceptance_pass',valuePass && pairPass && directionPass, ...
    'value_metrics',valueRows,'trajectory_metrics',trajectoryRows,'pair_metrics',pairRows, ...
    'direction_metrics',directionRows,'value_rmse_ratio',ratios);
writeTable(g,'value_metrics.csv',valueRows);writeTable(g,'trajectory_metrics.csv',trajectoryRows);
writeTable(g,'pair_metrics.csv',pairRows);writeTable(g,'direction_metrics.csv',directionRows);
writeTable(g,'training_value_samples.csv',sampleRows);
end

function writeReport(g,r)
txt=sprintf(['# 近动作标签的同预算 Critic 拟合\n\n' ...
    '两个Critic各更新3000次，Actor更新0次，新仿真0次。只读取TRAIN标签；没有读取验证轨迹或选择中间检查点。\n\n' ...
    '训练侧总准入=%d；价值保持=%d；16对排序=%d；四点双Critic方向=%d。\n\n' ...
    '全程价值RMSE相对上一3000步候选的比值：%.9g、%.9g；末10m：%.9g、%.9g。\n\n' ...
    '唯一拟合因素是成对动作差监督由8对增加至16对；原2080条TD/完整回报池、初始网络及优化器、采样序列、尺度、学习率和三项权重保持不变。新增后缀没有进入TD/完整回报池。\n\n' ...
    '第1、2、300、1500、3000步核对目标动作、TD目标、三项损失、目标网络更新与保护状态。输入文件前后指纹一致。\n\n' ...
    '训练端通过也不代表新初值/速度/路径的泛化通过，ready_for_actor_updates=false；conclusion_allowed=false。没有修改采用的控制策略，不能称为跟踪改善或平滑项已生效。\n\n' ...
    '实际跟踪图仍为既有冻结Actor证据：[六项跟踪图](../../rl_td3_preview_result_audit/near_action_probe_20260917_171603_498/tracking_group_1_t16.png)。本包没有生成新的闭环轨迹，不以损失曲线替代控制效果。\n\n' ...
    '预算到期停止，不因未通过而追加训练、改变权重或放宽阈值；下一工作须另行批准。\n'], ...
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
