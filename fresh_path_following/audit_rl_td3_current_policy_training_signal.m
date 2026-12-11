function report=audit_rl_td3_current_policy_training_signal(action)
%AUDIT_RL_TD3_CURRENT_POLICY_TRAINING_SIGNAL Fixed TRAIN evidence only.
% Computes diagnostic derivatives; never calls a learner or an optimizer.
if nargin==0,action="static";end
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'src'));
if string(action)=="static"
    report=checkcode(mfilename('fullpath'),'-id'); return;
end
assert(string(action)=="run",'PFCS:TrainingSignal:Operation','Expected static or run.');
sourceDir=fullfile(root,'results','rl_td3_preview_training','current_policy_direction_20260916_230545_505');
sourceFiles=["training_data.mat","initial.mat","final.mat","declaration.mat"];
sourceHashes=fingerprints(sourceDir,sourceFiles);
codeFiles=["src/rl_td3_preview_learner.m","audit_rl_td3_current_policy_direction.m", ...
    "audit_rl_td3_current_policy_training_signal.m"];
codeHashes=fingerprints(root,codeFiles);
z=load(fullfile(sourceDir,'training_data.mat'),'data'); d=z.data;
first=load(fullfile(sourceDir,'initial.mat'),'probe');
last=load(fullfile(sourceDir,'final.mat'),'probe','snapshots','records','validation_not_collected');
dec=load(fullfile(sourceDir,'declaration.mat'),'identity','plan','cfg');
expected={'role','obs','action','returns','time','intervened','trajectory_id','pairs', ...
    'next','reward','done','remaining','next_remaining'};
assert(isequal(sort(fieldnames(d)),sort(expected(:))) && string(d.role)=="TRAIN");
trainPlan=dec.plan(dec.plan.role=="TRAIN",:); clear dec;
assert(isequal(unique(d.trajectory_id,'stable').',trainPlan.trajectory_id) && ...
    numel(d.pairs.base_index)==8 && isequaln(first.probe.data,d) && isequaln(last.probe.data,d));
assert(first.probe.step==0 && last.probe.step==3000 && ...
    first.probe.actor_updates==0 && last.probe.actor_updates==0 && last.validation_not_collected);
protected={'cfg','actor','target_actor','data','scales','use_distance','distance_scale_m', ...
    'target_noise','target_delay','actor_updates','max_steps'};
for k=1:numel(protected)
    name=protected{k}; assert(isequaln(first.probe.(name),last.probe.(name)));
end
for id=unique(d.trajectory_id,'stable')
    ix=find(d.trajectory_id==id);
    assert(sum(d.done(ix))==1 && d.done(ix(end)));
    assert(~any(d.intervened(ix)) || (d.intervened(ix(1)) && sum(d.intervened(ix))==1));
end
identity=struct('status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'source_directory',string(sourceDir),'source_files',sourceFiles,'source_hashes',sourceHashes, ...
    'runtime_hashes',codeHashes,'role',"TRAIN_ONLY",'simulations',0,'optimizer_updates',0, ...
    'actor_updates',0,'gradient_evaluations',30,'saved_steps',[1,2,300,1500,3000], ...
    'loss_relative_tolerance',1e-4,'curve_action_offsets',linspace(-.025,.025,81), ...
    'real_action_labels',"EXISTING_TRAIN_BASELINE_AND_PLUS_MINUS_0P025_ONLY", ...
    'candidate_selection',false,'validation_raw_loaded',false,'policy_replaced',false);
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("current_policy_training_signal_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
g=struct('root',resultRoot,'directory',directory,'lease',lease);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',g.root,g.directory,g.lease));
put(g,'declaration.mat',struct('identity',identity,'train_plan',trainPlan));
fprintf('TRAINING_SIGNAL_DIRECTORY=%s\n',directory);
try
    [metrics,pairs,points,curves]=pairEvidence(first.probe,last.probe,d,trainPlan,identity);
    [stepRows,cosineRows,proof,gradientEvidence]=stepEvidence(last.snapshots,d,identity);
    [history,historySummary]=savedHistory(last.records);
    assert(proof.gradient_evaluations==30 && proof.maximum_loss_relative_error<1e-4 && ...
        proof.maximum_td_target_relative_error<1e-4 && proof.maximum_action_relative_error<1e-4);
    assert(isequaln(sourceHashes,fingerprints(sourceDir,sourceFiles)) && ...
        isequaln(codeHashes,fingerprints(root,codeFiles)));
    report=struct('status',"COMPLETED_TRAIN_ONLY_DIAGNOSIS",'conclusion_allowed',false, ...
        'directory',string(directory),'simulations',0,'optimizer_updates',0,'actor_updates',0, ...
        'policy_replaced',false,'source_and_code_unchanged',true,'validation_raw_loaded',false, ...
        'metrics',metrics,'pairs',pairs,'points',points,'steps',stepRows,'cosines',cosineRows, ...
        'proof',proof,'history_summary',historySummary);
    writeTable(g,'training_metrics.csv',metrics);writeTable(g,'training_pair_details.csv',pairs);
    writeTable(g,'training_probe_details.csv',points);writeTable(g,'prediction_curves.csv',curves);
    writeTable(g,'component_gradients_and_actual_steps.csv',stepRows);
    writeTable(g,'gradient_cosines.csv',cosineRows);
    writeTable(g,'saved_loss_history.csv',history);writeTable(g,'saved_loss_summary.csv',historySummary);
    put(g,'analysis.mat',struct('report',report,'gradient_evidence',{gradientEvidence}));
    plotCurves(g,curves,pairs,trainPlan,first.probe.cfg);
    note=sprintf(['# 训练动作差与三项损失的只读定位\n\n' ...
        '仅加载来源中的training_data.mat、initial.mat、final.mat、declaration.mat；学习数据角色TRAIN。\n' ...
        '新仿真0、优化器更新0、Actor更新0；未读取验证原始数据，未选择或替换检查点。\n\n' ...
        '训练动作对8个，探测位置4个。初始与固定第3000次Critic全部报告。\n' ...
        '仅在已存第1、2、300、1500、3000步计算三项归一化损失梯度，共30次。\n' ...
        '损失重建最大相对误差%.9g；TD目标误差%.9g；目标动作误差%.9g，阈值1e-4。\n\n' ...
        'component_gradients_and_actual_steps.csv含梯度范数、梯度与实际历史参数位移的内积、\n' ...
        '冻结该步TD目标后前后损失的真实差。内积是局部一阶解释，不声称拆出了Adam动量的独立因果贡献。\n' ...
        'gradient_cosines.csv只描述梯度几何关系，不把反向夹角当成必然失败。\n' ...
        'saved_loss_summary.csv为事先固定的前300步、末300步、末30步及第3000步汇总，不据此挑检查点。\n\n' ...
        '两张action_difference预测曲线使用同一训练状态；只有0及±0.025三个动作有真实回报标签。\n' ...
        '曲线中间点均为网络预测，不是额外仿真或回报插值。它们不是控制效果图。\n' ...
        '本次没有新Actor控制轨迹，实际跟踪仍见上一包冻结RL的八张六项响应图。\n\n' ...
        '本包只能定位已保存训练证据中的现象；单一修正设计写入RL_FROZEN_POLICY_DIRECTION_DESIGN.md，未实施。\n' ...
        'conclusion_allowed=false，旧封存结果不变。\n'], ...
        proof.maximum_loss_relative_error,proof.maximum_td_target_relative_error,proof.maximum_action_relative_error);
    writeText(g,'README.md',note);
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    fprintf('TRAINING_SIGNAL_COMPLETED gradients=30 optimizer_updates=0 simulations=0\n');
    disp(metrics);disp(points);disp(stepRows);disp(cosineRows);disp(historySummary);disp(proof);
catch err
    put(g,'stopped.mat',struct('exception',string(getReport(err,'extended','hyperlinks','off')), ...
        'optimizer_updates',0,'actor_updates',0,'conclusion_allowed',false));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);rethrow(err);
end
clear cleanup;
end

function [metrics,rows,points,curves]=pairEvidence(initial,final,d,plan,identity)
metrics=table();rows=table();points=table();curves=table();
i=d.pairs.base_index;j=d.pairs.alt_index;actual=double(d.returns(j)-d.returns(i));
assert(all(~d.intervened(i)) && all(d.intervened(j)) && ...
    max(abs(d.time(i)-d.time(j)))<1e-10 && ...
    max(abs(double(d.obs(:,i))-double(d.obs(:,j))),[],'all')<1e-7);
uniqueBase=unique(i,'stable');assert(numel(uniqueBase)==4);
for arm=1:2
    p=initial;label="INITIAL";if arm==2,p=final;label="FINAL_3000";end
    x=inputs(d.obs,d.action,d.remaining);
    for critic=1:2
        net=p.("critic"+critic);[q,slope]=forwardDouble(net,x);
        predicted=q(j)-q(i);resolved=abs(actual)>1e-4;correct=resolved & sign(predicted)==sign(actual);
        metrics=[metrics;table(label,critic,sqrt(mean((q-double(d.returns)).^2)), ...
            sqrt(mean((predicted-actual).^2)),sum(correct),sum(resolved), ...
            'VariableNames',{'checkpoint','critic','return_rmse','difference_rmse','correct_pairs','resolved_pairs'})]; %#ok<AGROW>
        row=table(repmat(label,8,1),repmat(critic,8,1),d.trajectory_id(i).', ...
            d.trajectory_id(j).',d.time(i).',double(d.action(j)-d.action(i)).', ...
            actual.',predicted.',(predicted-actual).',resolved.',correct.', ...
            'VariableNames',{'checkpoint','critic','baseline_id','alternate_id','time_s', ...
            'action_offset','actual_difference','predicted_difference','difference_error','resolved','correct'});
        rows=[rows;row]; %#ok<AGROW>
        for base=uniqueBase
            pair=find(i==base);neg=pair(d.action(j(pair))<d.action(base));pos=pair(d.action(j(pair))>d.action(base));
            assert(isscalar(neg) && isscalar(pos));
            aDelta=double(d.action(j(pos))-d.action(j(neg)));
            actualCentral=actual(pos)-actual(neg);predCentral=predicted(pos)-predicted(neg);
            item=plan(plan.trajectory_id==d.trajectory_id(base),:);
            points=[points;table(label,critic,item.group,d.trajectory_id(base),d.time(base), ...
                actualCentral,actualCentral/aDelta,predCentral/aDelta,slope(base), ...
                abs(actualCentral)>1e-4 && sign(slope(base))==sign(actualCentral), ...
                'VariableNames',{'checkpoint','critic','group','baseline_id','time_s', ...
                'actual_central_difference','actual_secant_slope','predicted_secant_slope','local_slope','local_sign_correct'})]; %#ok<AGROW>
            offsets=identity.curve_action_offsets;
            xx=repmat(x(:,base),1,numel(offsets));xx(13,:)=double(single(double(d.action(base))+offsets));
            [qq,ss]=forwardDouble(net,xx);
            curves=[curves;table(repmat(label,numel(offsets),1),repmat(critic,numel(offsets),1), ...
                repmat(item.group,numel(offsets),1),repmat(d.trajectory_id(base),numel(offsets),1), ...
                repmat(d.time(base),numel(offsets),1),offsets.',(qq-q(base)).',ss.', ...
                'VariableNames',{'checkpoint','critic','group','baseline_id','time_s','action_offset','predicted_difference','local_slope'})]; %#ok<AGROW>
        end
    end
end
end

function [rows,cosines,proof,evidence]=stepEvidence(snapshots,d,identity)
rows=table();cosines=table();evidence=cell(5,2);
proof=struct('gradient_evaluations',0,'maximum_loss_relative_error',0, ...
    'maximum_td_target_relative_error',0,'maximum_action_relative_error',0, ...
    'all_gradients_finite',true,'only_training_used',true);
names=["TD","COMPLETE_RETURN","ACTION_DIFFERENCE"];
for slot=1:5
    snap=snapshots{slot};b=snap.before;a=snap.after;r=snap.record;
    assert(r.step==identity.saved_steps(slot) && isequaln(b.data,d) && isequaln(a.data,d) && ...
        isequaln(b.actor,a.actor) && isequaln(b.target_actor,a.target_actor) && ...
        isequaln(b.actor,b.target_actor) && b.target_noise==0);
    id=double(r.indices);anchors=double(r.anchor_indices);
    ta=actorDouble(b.target_actor,double(d.next(:,id)));
    nextX=inputs(d.next(:,id),single(ta),d.next_remaining(id));
    q1=forwardDouble(b.target_critic1,nextX);q2=forwardDouble(b.target_critic2,nextX);
    y=double(d.reward(id))+b.cfg.learn.gamma*double(~d.done(id)).*min(q1,q2);
    proof.maximum_action_relative_error=max(proof.maximum_action_relative_error,relativeError(ta,r.target_actions));
    proof.maximum_td_target_relative_error=max(proof.maximum_td_target_relative_error,relativeError(y,r.td_targets));
    batch=struct('x',dlarray(single(inputs(d.obs(:,id),d.action(id),d.remaining(id))),'CB'), ...
        'xa',dlarray(single(inputs(d.obs(:,anchors),d.action(anchors),d.remaining(anchors))),'CB'), ...
        'x0',dlarray(single(inputs(d.obs(:,d.pairs.base_index),d.action(d.pairs.base_index),d.remaining(d.pairs.base_index))),'CB'), ...
        'x1',dlarray(single(inputs(d.obs(:,d.pairs.alt_index),d.action(d.pairs.alt_index),d.remaining(d.pairs.alt_index))),'CB'), ...
        'y',dlarray(single(r.td_targets),'CB'),'ya',dlarray(single(d.returns(anchors)),'CB'), ...
        'delta',dlarray(single(d.returns(d.pairs.alt_index)-d.returns(d.pairs.base_index)),'CB'), ...
        'return_scale',b.scales.return_scale,'difference_scale',b.scales.difference_scale);
    for critic=1:2
        before=b.("critic"+critic);after=a.("critic"+critic);
        step=parameters(after)-parameters(before);gradients=zeros(numel(step),3);
        oldLoss=zeros(1,3);newLoss=oldLoss;
        for part=1:3
            [loss,gradient]=dlfeval(@lossGradient,before,batch,part);
            proof.gradient_evaluations=proof.gradient_evaluations+1;
            oldLoss(part)=double(extractdata(loss));gradients(:,part)=gradientVector(gradient);
            newLoss(part)=componentDouble(after,batch,part);
            independent=componentDouble(before,batch,part);
            error=max(relativeError(oldLoss(part),r.parts(critic,part)),relativeError(independent,r.parts(critic,part)));
            proof.maximum_loss_relative_error=max(proof.maximum_loss_relative_error,error);
            assert(all(isfinite(gradients(:,part))) && isfinite(newLoss(part)) && error<1e-4, ...
                'PFCS:TrainingSignal:Reconstruction','Saved component loss was not reproduced.');
            directional=gradients(:,part).'*step;
            rows=[rows;table(r.step,critic,names(part),oldLoss(part),newLoss(part), ...
                newLoss(part)-independent,norm(gradients(:,part)),norm(step),directional, ...
                cosine(gradients(:,part),step),error, ...
                'VariableNames',{'step','critic','component','loss_before','loss_after_fixed_target', ...
                'actual_loss_change','gradient_norm','parameter_step_norm','gradient_dot_actual_step', ...
                'gradient_step_cosine','reconstruction_error'})]; %#ok<AGROW>
        end
        cosines=[cosines;table(r.step,critic,cosine(gradients(:,1),gradients(:,2)), ...
            cosine(gradients(:,1),gradients(:,3)),cosine(gradients(:,2),gradients(:,3)), ...
            cosine(sum(gradients,2),step),norm(gradients(:,3))/max(norm(gradients(:,1)+gradients(:,2)),1e-12), ...
            'VariableNames',{'step','critic','td_return_cosine','td_difference_cosine', ...
            'return_difference_cosine','total_gradient_step_cosine','difference_to_other_gradient_ratio'})]; %#ok<AGROW>
        evidence{slot,critic}=struct('step',r.step,'critic',critic,'indices',r.indices, ...
            'anchor_indices',r.anchor_indices,'gradients',gradients,'actual_parameter_step',step, ...
            'component_losses_before',oldLoss,'component_losses_after_fixed_target',newLoss);
    end
end
assert(all(isfinite(table2array(cosines(:,3:end))),'all'));
end

function [loss,gradient]=lossGradient(net,b,part)
if part==1
    residual=(forward(net,b.x)-b.y)/b.return_scale;
elseif part==2
    residual=(forward(net,b.xa)-b.ya)/b.return_scale;
else
    residual=(forward(net,b.x1)-forward(net,b.x0)-b.delta)/b.difference_scale;
end
loss=mean(residual.^2,'all');gradient=dlgradient(loss,net.Learnables);
end

function loss=componentDouble(net,b,part)
if part==1
    residual=(forwardDouble(net,double(extractdata(b.x)))-double(extractdata(b.y)))/b.return_scale;
elseif part==2
    residual=(forwardDouble(net,double(extractdata(b.xa)))-double(extractdata(b.ya)))/b.return_scale;
else
    residual=(forwardDouble(net,double(extractdata(b.x1)))-forwardDouble(net,double(extractdata(b.x0)))- ...
        double(extractdata(b.delta)))/b.difference_scale;
end
loss=mean(residual.^2);
end

function [history,summary]=savedHistory(records)
assert(numel(records)==3000 && isequal([records.step],1:3000) && all([records.actor_updates]==0));
history=table();summary=table();names=["TD","COMPLETE_RETURN","ACTION_DIFFERENCE"];
windows=[1,300;2701,3000;2971,3000;3000,3000];
for critic=1:2
    for part=1:3
        loss=arrayfun(@(r)r.parts(critic,part),records);
        assert(all(isfinite(loss)));
        history=[history;table((1:3000).',repmat(critic,3000,1),repmat(names(part),3000,1),loss(:), ...
            'VariableNames',{'step','critic','component','loss_before_update'})]; %#ok<AGROW>
        for w=1:4
            v=loss(windows(w,1):windows(w,2));
            summary=[summary;table(critic,names(part),windows(w,1),windows(w,2),mean(v),median(v),min(v),max(v), ...
                'VariableNames',{'critic','component','first_step','last_step','mean_loss','median_loss','minimum_loss','maximum_loss'})]; %#ok<AGROW>
        end
    end
end
end

function plotCurves(g,curves,pairs,plan,cfg)
for group=1:2
    f=figure('Visible','off','Position',[30,30,1420,950],'Color','w');
    closer=onCleanup(@()close(f));tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
    base=plan.trajectory_id(find(plan.group==group,1));
    for time=[0,16]
        for critic=1:2
            ax=nexttile;hold(ax,'on');grid(ax,'on');
            for label=["INITIAL","FINAL_3000"]
                c=curves(curves.group==group & curves.time_s==time & curves.critic==critic & curves.checkpoint==label,:);
                name='初始 Critic 预测';style='--';color=[.15,.35,.8];
                if label=="FINAL_3000",name='固定3000步 Critic 预测';style='-';color=[.8,.25,.15];end
                plot(ax,c.action_offset*rad2deg(cfg.action_step_rad),c.predicted_difference, ...
                    'LineStyle',style,'Color',color,'LineWidth',1.5,'DisplayName',name);
            end
            p=pairs(pairs.baseline_id==base & pairs.time_s==time & pairs.critic==critic & pairs.checkpoint=="FINAL_3000",:);
            scatter(ax,[p.action_offset;0]*rad2deg(cfg.action_step_rad),[p.actual_difference;0],55,'k','filled', ...
                'DisplayName','已有真实回报差（仅三点）');
            yline(ax,0,'k:','HandleVisibility','off');xline(ax,0,'k:','HandleVisibility','off');
            xlabel(ax,'当拍命令偏移 / °');ylabel(ax,'相对原动作的回报差');
            title(ax,sprintf('Critic %d | 训练探测时刻 %.0f s',critic,time));
            legend(ax,'Location','best');
        end
    end
    item=plan(plan.trajectory_id==base,:);
    sgtitle(sprintf('训练动作差诊断 | 初始横向 %+.2f m | 1.25 m/s直线\n曲线为固定网络预测；黑点为已有真实对照；没有新仿真或Actor更新',item.ey_m));
    target=fullfile(g.directory,sprintf('action_difference_group_%d.png',group));
    pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
    exportgraphics(f,target,'Resolution',160);clear closer;
end
end

function x=inputs(obs,action,remaining)
x=double([single(obs);single(action);single(remaining/50)]);
end
function [x,derivative]=forwardDouble(net,x)
weights=net.Learnables;derivative=zeros(size(x));derivative(13,:)=1;
for name=["hidden1","hidden2","output"]
    w=weights.Layer==name & weights.Parameter=="Weights";b=weights.Layer==name & weights.Parameter=="Bias";
    matrix=double(extractdata(weights.Value{w}));x=matrix*x+double(extractdata(weights.Value{b}));
    derivative=matrix*derivative;
    if name~="output",derivative=derivative.*(x>0);x=max(x,0);end
end
end
function x=actorDouble(net,x)
weights=net.Learnables;
for name=["hidden1","hidden2","output"]
    w=weights.Layer==name & weights.Parameter=="Weights";b=weights.Layer==name & weights.Parameter=="Bias";
    x=double(extractdata(weights.Value{w}))*x+double(extractdata(weights.Value{b}));
    if name~="output",x=max(x,0);end
end
x=tanh(x);
end
function v=parameters(net)
v=gradientVector(net.Learnables);
end
function v=gradientVector(t)
parts=cellfun(@(x)reshape(double(extractdata(x)),[],1),t.Value,'UniformOutput',false);
v=vertcat(parts{:});
end
function x=cosine(a,b)
x=dot(a,b)/max(norm(a)*norm(b),realmin);
end
function e=relativeError(a,b)
e=norm(double(a(:))-double(b(:)))/max(1,norm(double(b(:))));
end
function out=fingerprints(directory,names)
out=struct('name',{},'sha256',{});
for k=1:numel(names)
    f=fopen(fullfile(directory,names(k)),'rb');assert(f>=0);
    closer=onCleanup(@()fclose(f));bytes=fread(f,inf,'*uint8');
    h=java.security.MessageDigest.getInstance('SHA-256');h.update(bytes);
    out(k)=struct('name',names(k),'sha256',string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[]))));
    clear closer;
end
end
function put(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end
function writeTable(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);writetable(value,target);
end
function writeText(g,name,value)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
f=fopen(target,'w','n','UTF-8');assert(f>=0);closer=onCleanup(@()fclose(f));fprintf(f,'%s',value);clear closer;
end
