function report=audit_rl_td3_near_pair_signal(action)
%AUDIT_RL_TD3_NEAR_PAIR_SIGNAL Read-only local loss and actual-step diagnosis.
if nargin==0,action="static";end
root=fileparts(mfilename('fullpath'));addpath(root,fullfile(root,'src'));
if string(action)=="static",report=checkcode(mfilename('fullpath'),'-id');return;end
assert(string(action)=="run",'PFCS:NearSignal:Operation','Expected static or run.');
sourceDir=fullfile(root,'results','rl_td3_preview_training','near_pair_fit_20260917_180900_666');
sourceFiles=["initial.mat","final.mat","declaration.mat","report.mat"];
verifySelected(sourceDir,sourceFiles);
sourceHashes=fingerprints(sourceDir,[sourceFiles,"run_lifecycle.mat"]);
codeFiles=["audit_rl_td3_near_pair_signal.m","src/rl_td3_preview_learner.m","run_rl_td3_near_pair_fit.m"];
codeHashes=fingerprints(root,codeFiles);
first=load(fullfile(sourceDir,'initial.mat'),'probe');
last=load(fullfile(sourceDir,'final.mat'),'probe','snapshots','validation_used','policy_replaced');
z=load(fullfile(sourceDir,'report.mat'),'report');
assert(~z.report.training_acceptance_pass && z.report.input_hashes_unchanged && ...
    ~last.validation_used && ~last.policy_replaced && numel(last.snapshots)==5);
p=last.probe;d=p.data;t=p.pair_targets;
assert(d.role=="TRAIN" && t.role=="TRAIN" && size(d.obs,2)==2080 && size(t.obs,2)==16 && ...
    p.step==3000 && first.probe.step==0 && p.actor_updates==0 && ...
    isequaln(p.actor,first.probe.actor) && isequaln(p.data,first.probe.data) && ...
    isequaln(p.pair_targets,first.probe.pair_targets));
local=find(t.baseline_trajectory_id==1 & abs(t.time-16)<1e-10);
[~,order]=sort(t.alternative_action(local)-t.baseline_action(local));local=local(order);
assert(numel(local)==4 && all(abs(t.alternative_return(local)-t.baseline_return(local))>1e-4));
identity=struct('status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'role',"TRAIN_ONLY",'source_directory',string(sourceDir),'source_hashes',sourceHashes, ...
    'runtime_hashes',codeHashes,'critic_for_gradients',1,'baseline_trajectory_id',1, ...
    'probe_time_s',16,'saved_steps',[1,2,300,1500,3000],'gradient_evaluations',35, ...
    'simulations',0,'optimizer_updates',0,'actor_updates',0,'candidate_selection',false, ...
    'loss_relative_tolerance',1e-4,'scope',"THREE_COMPONENTS_AND_FOUR_LOCAL_PAIRS");
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("near_pair_signal_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
g=struct('root',resultRoot,'directory',directory,'lease',lease);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',g.root,g.directory,g.lease)); %#ok<NASGU>
put(g,'declaration.mat',struct('identity',identity));
fprintf('NEAR_SIGNAL_DIRECTORY=%s\n',directory);
try
    rows=table();pairRows=table();geometry=table();evidence=cell(1,5);
    proof=struct('gradient_evaluations',0,'maximum_loss_relative_error',0, ...
        'maximum_action_relative_error',0,'maximum_td_relative_error',0);
    for slot=1:5
        snap=last.snapshots{slot};before=snap.before;after=snap.after;rec=snap.record;
        assert(rec.step==identity.saved_steps(slot) && snap.check.pass && ...
            isequaln(before.data,d) && isequaln(after.data,d) && ...
            isequaln(before.pair_targets,t) && isequaln(after.pair_targets,t) && ...
            isequaln(before.actor,after.actor) && before.target_noise==0);
        id=double(rec.indices);anchors=double(rec.anchor_indices);
        a=actorDouble(before.target_actor,double(d.next(:,id)));
        xn=inputs(d.next(:,id),single(a),d.next_remaining(id));
        q1=forwardDouble(before.target_critic1,xn);q2=forwardDouble(before.target_critic2,xn);
        target=double(d.reward(id))+before.cfg.learn.gamma*double(~d.done(id)).*min(q1,q2);
        proof.maximum_action_relative_error=max(proof.maximum_action_relative_error,relativeError(a,rec.target_actions));
        proof.maximum_td_relative_error=max(proof.maximum_td_relative_error,relativeError(target,rec.td_targets));
        batch=struct('x',dlarray(single(inputs(d.obs(:,id),d.action(id),d.remaining(id))),'CB'), ...
            'xa',dlarray(single(inputs(d.obs(:,anchors),d.action(anchors),d.remaining(anchors))),'CB'), ...
            'x0',dlarray(single(inputs(t.obs,t.baseline_action,t.remaining)),'CB'), ...
            'x1',dlarray(single(inputs(t.obs,t.alternative_action,t.remaining)),'CB'), ...
            'y',dlarray(single(rec.td_targets),'CB'),'ya',dlarray(single(d.returns(anchors)),'CB'), ...
            'delta',dlarray(single(t.alternative_return-t.baseline_return),'CB'), ...
            'return_scale',before.scales.return_scale,'difference_scale',before.scales.difference_scale);
        bn=before.critic1;an=after.critic1;step=parameters(an)-parameters(bn);
        gradients=zeros(numel(step),7);losses=zeros(1,7);later=losses;
        for part=1:7
            index=[];if part>3,index=local(part-3);end
            [loss,grad]=dlfeval(@componentGradient,bn,batch,part,index);
            proof.gradient_evaluations=proof.gradient_evaluations+1;
            gradients(:,part)=gradientVector(grad);
            independent=componentValue(bn,batch,part,index);
            losses(part)=independent;later(part)=componentValue(an,batch,part,index);
            err=relativeError(double(extractdata(loss)),independent);
            if part<=3,err=max(err,relativeError(independent,rec.parts(1,part)));end
            proof.maximum_loss_relative_error=max(proof.maximum_loss_relative_error,err);
            assert(all(isfinite(gradients(:,part))) && all(isfinite([independent,later(part)])) && err<1e-4);
        end
        glocal=sum(gradients(:,4:7),2);gother=gradients(:,3)-glocal;
        componentGrad=[gradients(:,1:3),glocal,gother];
        lossBefore=[losses(1:3),sum(losses(4:7)),losses(3)-sum(losses(4:7))];
        lossAfter=[later(1:3),sum(later(4:7)),later(3)-sum(later(4:7))];
        names=["TD","COMPLETE_RETURN","ALL_PAIRS","LOCAL_FOUR_PAIRS","OTHER_TWELVE_PAIRS"];
        for c=1:5
            rows=[rows;table(rec.step,names(c),lossBefore(c),lossAfter(c),lossAfter(c)-lossBefore(c), ...
                norm(componentGrad(:,c)),dot(componentGrad(:,c),step),cosine(componentGrad(:,c),step), ...
                -dot(glocal,componentGrad(:,c)),'VariableNames',{'step','component','loss_before', ...
                'loss_after_fixed_target','actual_loss_change','gradient_norm','gradient_dot_actual_step', ...
                'gradient_step_cosine','local_loss_derivative_along_negative_component_gradient'})]; %#ok<AGROW>
        end
        qb=forwardDouble(bn,inputs(t.obs,t.baseline_action,t.remaining));
        qa=forwardDouble(bn,inputs(t.obs,t.alternative_action,t.remaining));
        nb=forwardDouble(an,inputs(t.obs,t.baseline_action,t.remaining));
        na=forwardDouble(an,inputs(t.obs,t.alternative_action,t.remaining));
        predicted=qa-qb;newPred=na-nb;truth=t.alternative_return-t.baseline_return;
        for k=1:4
            j=local(k);
            pairRows=[pairRows;table(rec.step,t.alternative_trajectory_id(j), ...
                (t.alternative_action(j)-t.baseline_action(j))*rad2deg(p.cfg.action_step_rad), ...
                truth(j),predicted(j),newPred(j),newPred(j)-predicted(j),losses(k+3),later(k+3), ...
                later(k+3)-losses(k+3),norm(gradients(:,k+3)),dot(gradients(:,k+3),step), ...
                'VariableNames',{'step','alternative_id','command_offset_deg','actual_return_difference', ...
                'prediction_before','prediction_after','actual_prediction_change','weighted_loss_before', ...
                'weighted_loss_after','actual_weighted_loss_change','gradient_norm','gradient_dot_actual_step'})]; %#ok<AGROW>
        end
        j=local(1);xx=inputs(t.obs(:,j),t.baseline_action(j),t.remaining(j));
        [~,slopeBefore]=forwardDouble(bn,xx);[~,slopeAfter]=forwardDouble(an,xx);
        geometry=[geometry;table(rec.step,cosine(gradients(:,1),gradients(:,2)), ...
            cosine(glocal,gradients(:,1)),cosine(glocal,gradients(:,2)),cosine(glocal,gother), ...
            cosine(glocal,gradients(:,3)),cosine(glocal,sum(gradients(:,1:3),2)), ...
            norm(glocal)/max(norm(gother),realmin), ...
            sum(losses(4:7))/max(losses(3),realmin),slopeBefore,slopeAfter, ...
            dot(glocal,step),sum(later(4:7)-losses(4:7)), ...
            'VariableNames',{'step','td_return_cosine','local_td_cosine','local_return_cosine', ...
            'local_other_pairs_cosine','local_all_pairs_cosine','local_total_cosine', ...
            'local_to_other_pair_gradient_ratio','local_share_of_pair_loss', ...
            'local_slope_before','local_slope_after','local_gradient_dot_actual_step','local_actual_loss_change'})]; %#ok<AGROW>
        evidence{slot}=struct('step',rec.step,'gradients',gradients,'actual_parameter_step',step, ...
            'local_pair_indices',local,'component_losses_before',losses,'component_losses_after',later);
    end
    assert(proof.gradient_evaluations==35 && max([proof.maximum_loss_relative_error, ...
        proof.maximum_action_relative_error,proof.maximum_td_relative_error])<1e-4);
    [curves,realPoints]=localCurves(p,t,local);
    plotLocal(g,curves,realPoints);
    assert(isequaln(sourceHashes,fingerprints(sourceDir,[sourceFiles,"run_lifecycle.mat"])) && ...
        isequaln(codeHashes,fingerprints(root,codeFiles)));
    report=struct('status',"COMPLETED_READ_ONLY_TRAIN_DIAGNOSIS",'directory',string(directory), ...
        'optimizer_updates',0,'actor_updates',0,'new_simulations',0,'conclusion_allowed',false, ...
        'source_and_code_unchanged',true,'validation_used',false,'candidate_selected',false, ...
        'proof',proof,'components',rows,'local_pairs',pairRows,'geometry',geometry, ...
        'ready_for_actor_updates',false);
    writeTable(g,'component_gradients_and_actual_steps.csv',rows);
    writeTable(g,'local_pair_gradients_and_actual_steps.csv',pairRows);
    writeTable(g,'local_gradient_geometry.csv',geometry);
    writeTable(g,'local_prediction_curves.csv',curves);writeTable(g,'local_actual_return_points.csv',realPoints);
    put(g,'analysis.mat',struct('report',report,'gradient_evidence',{evidence}));
    note=sprintf(['# Critic1残留局部错误的只读更新信号分析\n\n' ...
        '只分析既有训练ey=-0.35m、t=16s位置；所用保存步骤为1、2、300、1500、3000。\n' ...
        '每步重建三项损失梯度及该位置四个动作对各自对总配对损失的梯度，共35次；没有调用优化器、更新网络、采集轨迹或选择候选。\n\n' ...
        '四个局部项均保留原总计16对的分母，因此局部和其他12对的损失/梯度之和等于原配对项，不改变权重。\n' ...
        '正的gradient_dot_actual_step表示一阶倾向于增加该项损失；实际前后损失由保存的真实网络参数计算，冻结该步TD目标。\n' ...
        'local_loss_derivative_along_negative_component_gradient只是普通负梯度方向的一阶量，不是Adam各项的独立因果贡献；实际Adam含动量和预条件。\n\n' ...
        '损失重建最大误差%.9g，目标动作%.9g，TD目标%.9g，均低于1e-4。\n' ...
        'local_action_value.png展示两个固定最终Critic的预测；只有五个散点为真实回报差，曲线不是新控制轨迹或回报插值。\n' ...
        '本包没有新的路径跟踪改善；既有冻结Actor轨迹仍在near_action_probe_20260917_171603_498。\n\n' ...
        '输入文件前后指纹一致；验证未读取或用于设计权重，conclusion_allowed=false。\n'], ...
        proof.maximum_loss_relative_error,proof.maximum_action_relative_error,proof.maximum_td_relative_error);
    writeText(g,'README.md',note);
    info=pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    fprintf('NEAR_SIGNAL_FINISHED gradients=35 optimizer_updates=0 tree=%s\n',info.content_tree_sha256);
    disp(geometry);disp(rows);disp(proof);
catch err
    put(g,'stopped.mat',struct('exception',string(getReport(err,'extended','hyperlinks','off')), ...
        'optimizer_updates',0,'actor_updates',0,'conclusion_allowed',false));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);rethrow(err);
end
end

function [loss,grad]=componentGradient(net,b,part,index)
if part==1
    r=(forward(net,b.x)-b.y)/b.return_scale;loss=mean(r.^2,'all');
elseif part==2
    r=(forward(net,b.xa)-b.ya)/b.return_scale;loss=mean(r.^2,'all');
else
    r=(forward(net,b.x1)-forward(net,b.x0)-b.delta)/b.difference_scale;
    if part==3,loss=mean(r.^2,'all');else,loss=sum(r(index).^2,'all')/numel(b.delta);end
end
grad=dlgradient(loss,net.Learnables);
end
function loss=componentValue(net,b,part,index)
if part==1
    r=(forwardDouble(net,double(extractdata(b.x)))-double(extractdata(b.y)))/b.return_scale;
elseif part==2
    r=(forwardDouble(net,double(extractdata(b.xa)))-double(extractdata(b.ya)))/b.return_scale;
else
    r=(forwardDouble(net,double(extractdata(b.x1)))-forwardDouble(net,double(extractdata(b.x0)))- ...
        double(extractdata(b.delta)))/b.difference_scale;
end
if part<=3,loss=mean(r.^2);else,loss=sum(r(index).^2)/numel(r);end
end
function [curves,points]=localCurves(p,t,local)
j=local(1);offsets=linspace(-.025,.025,81);curves=table();
xx=repmat(inputs(t.obs(:,j),t.baseline_action(j),t.remaining(j)),1,numel(offsets));
xx(13,:)=double(single(t.baseline_action(j)+offsets));
for c=1:2
    net=p.("critic"+c);[q,slope]=forwardDouble(net,xx);
    base=forwardDouble(net,inputs(t.obs(:,j),t.baseline_action(j),t.remaining(j)));
    curves=[curves;table(repmat(c,numel(offsets),1),offsets.'*rad2deg(p.cfg.action_step_rad), ...
        (q-base).',slope.','VariableNames',{'critic','command_offset_deg','predicted_return_difference','local_slope'})]; %#ok<AGROW>
end
points=table([0;(t.alternative_action(local)-t.baseline_action(local)).'*rad2deg(p.cfg.action_step_rad)], ...
    [0;(t.alternative_return(local)-t.baseline_return(local)).'], ...
    'VariableNames',{'command_offset_deg','actual_return_difference'});
points=sortrows(points,'command_offset_deg');
end
function plotLocal(g,curves,points)
f=figure('Visible','off','Position',[50,50,1080,620],'Color','w');
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
ax=axes(f);hold(ax,'on');grid(ax,'on');
colors=[.85,.25,.1;.1,.35,.8];
for c=1:2
    t=curves(curves.critic==c,:);
    plot(ax,t.command_offset_deg,t.predicted_return_difference,'Color',colors(c,:), ...
        'LineWidth',1.8,'DisplayName',sprintf('Critic%d 预测',c));
end
scatter(ax,points.command_offset_deg,points.actual_return_difference,65,'k','filled', ...
    'DisplayName','真实单拍对照回报差（五点）');
xline(ax,0,'k:','HandleVisibility','off');yline(ax,0,'k:','HandleVisibility','off');
xlabel(ax,'单拍命令偏移 / °');ylabel(ax,'相对原动作的累计回报差');
title(ax,{'训练初始横向 -0.35 m，探测时刻 16 s，1.25 m/s', ...
    '同预算近动作拟合的固定最终 Critic；曲线是预测，不是控制轨迹'});
legend(ax,'Location','best');
target=fullfile(g.directory,'local_action_value.png');
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
exportgraphics(f,target,'Resolution',160);
end
function verifySelected(directory,names)
z=load(fullfile(directory,'run_lifecycle.mat'),'run_lifecycle');life=z.run_lifecycle;
assert(life.state=="SEALED" && ~isfolder([directory '.writer.lock']));
h=fingerprints(directory,names);
for k=1:numel(names)
    j=find(string({life.manifest.relative_path})==names(k));
    assert(isscalar(j) && h(k).sha256==life.manifest(j).sha256);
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

