function report=run_fusion_td3_critic_diagnosis()
%RUN_FUSION_TD3_CRITIC_DIAGNOSIS Read-only inference on the declared TRAIN.
% No simulation, optimizer, new network, or checkpoint selection is invoked.
root=fileparts(mfilename('fullpath')); previousPath=path;
restore=onCleanup(@() path(previousPath)); addpath(fullfile(root,'src'));
source=fullfile(root,'results','fusion_td3_frozen_critic_training','train_20260928_084108_227');
names=["configuration.mat";"training_data.mat";"sampling_plan.mat";"initial.mat"; ...
    "final.mat";"value_initial.csv";"value_final.csv";"action_pairs.csv"];
code=[string(mfilename)+".m";"run_fusion_td3_frozen_critic_training.m"; ...
    "src/fusion_td3_losses.m";"src/fusion_td3_networks.m"; ...
    "src/fusion_td3_projection.m";"src/pfcs_result_lifecycle.m"];
files=[fullfile(source,names);fullfile(root,code)]; before=fingerprints(files);
resultRoot=fullfile(root,'results','fusion_td3_critic_diagnosis');
if ~isfolder(resultRoot), mkdir(resultRoot); end
outDir=fullfile(resultRoot,['review_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
identity=struct('purpose',"OFFLINE_FROZEN_CRITIC_TRAIN_DIAGNOSIS", ...
    'source',string(source),'max_transitions',2400,'contexts',4,'action_points_per_context',21, ...
    'simulations',0,'optimizer_updates',0,'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,outDir,identity);
release=onCleanup(@() pfcs_result_lifecycle("release",resultRoot,outDir,lease));
report=struct('directory',string(outDir),'passed',false,'simulations',0, ...
    'optimizer_updates',0,'actor_updates',0,'ready_for_actor_updates',false, ...
    'conclusion_allowed',false,'exception_identifier',"",'exception_report',"");
failure=[];
try
    issues=checkcode(fullfile(root,[mfilename '.m']),'-id');
    save(checked('static_analysis.mat'),'issues');
    assert(isempty(issues),'PFCS:FusionDiagnosis:Static','New diagnostic entry has static issues.');
    loaded=load(fullfile(source,'configuration.mat'),'cfg','c','declaration');
    cfg=loaded.cfg; declaration=loaded.declaration; pathLength=loaded.c.path.totalLength;
    initial=load(fullfile(source,'initial.mat'),'state','cfg');
    final=load(fullfile(source,'final.mat'),'state','cfg');
    data=load(fullfile(source,'training_data.mat'),'fullBatch'); b=data.fullBatch;
    plan=load(fullfile(source,'sampling_plan.mat'),'samplePlan'); plan=double(plan.samplePlan);
    savedValues={readtable(fullfile(source,'value_initial.csv')),readtable(fullfile(source,'value_final.csv'))};
    pairs=readtable(fullfile(source,'action_pairs.csv'));
    assert(isequaln(cfg,initial.cfg) && isequaln(cfg,final.cfg) && cfg.target_noise_std==0);
    assert(size(b.context,2)==2400 && isequal(size(plan),[128,2000]) && ...
        all(plan>=1 & plan<=2400 & plan==fix(plan),'all'));
    starts=find(abs(b.time_s)<1e-12); assert(numel(starts)==10);
    counts=diff([starts,2401]); assert(all(counts==240));
    episode=repelem(1:10,counts); remaining=b.context(cfg.index.remaining,:)*pathLength;
    assert(isequaln(initial.state.actor.Learnables,final.state.actor.Learnables) && ...
        isequaln(initial.state.target_actor.Learnables,final.state.target_actor.Learnables));
    drawCount=accumarray(plan(:),1,[2400,1]); nonzero=abs(b.action(:))>1e-12;
    assert(nnz(nonzero)==8 && height(pairs)==8);
    states={initial.state,final.state}; snapshots=["initial","final"];
    records=cell(2,1); summaries=cell(2,1); predictions=cell(2,1);
    inferenceError=0; decompositionError=0;
    for k=1:2
        predictions{k}=infer(states{k},b,cfg);
        [records{k},summaries{k},check]=baselineValues(predictions{k},b,episode,remaining, ...
            savedValues{k},cfg,snapshots(k));
        inferenceError=max(inferenceError,check.saved_error);
        decompositionError=max(decompositionError,check.decomposition_error);
    end
    % Vertical concatenation preserves the two 480-row checkpoints.
    baseline=[records{1};records{2}]; bins=[summaries{1};summaries{2}];
    [curves,actionSummary,actionError]=actionCurves(states,b,episode,pairs,cfg,snapshots);
    inferenceError=max(inferenceError,actionError);
    assert(inferenceError<1e-10 && decompositionError<1e-10, ...
        'PFCS:FusionDiagnosis:Reproduction','Saved predictions or decomposition disagree.');
    [coverage,nonzeroExposure]=samplingCoverage(b,episode,remaining,drawCount,plan,predictions{2},pairs);
    transition=table((1:2400).',episode.',b.time_s.',remaining.',b.action.',b.terminal.',drawCount, ...
        predictions{2}.q1.',predictions{2}.q2.',predictions{2}.y.', ...
        'VariableNames',{'transition_index','case_id','time_s','remaining_m','action_normalized', ...
        'terminal','sampling_count','final_q1','final_q2','final_td_target'});
    transition.final_td_error1=transition.final_q1-transition.final_td_target;
    transition.final_td_error2=transition.final_q2-transition.final_td_target;
    tables={baseline,bins,curves,actionSummary,coverage,nonzeroExposure,transition};
    tableNames={'baseline_values','remaining_distance_summary','action_curves', ...
        'action_shape_summary','sampling_coverage','nonzero_exposure','transition_diagnostics'};
    for k=1:numel(tables)
        writetable(tables{k},checked([tableNames{k} '.csv']),'Encoding','UTF-8');
    end
    terminal=baseline(baseline.terminal,:);
    writetable(terminal,checked('terminal_values.csv'),'Encoding','UTF-8');
    f=valueFigure(baseline); exportFigure(f,'value_diagnosis');
    f=actionFigure(curves,pairs,cfg); exportFigure(f,'action_diagnosis');
    f=coverageFigure(nonzeroExposure,coverage); exportFigure(f,'sampling_diagnosis');
    report.transitions=2400; report.baseline_transitions=480;
    report.nonzero_transitions=nnz(nonzero); report.total_draws=numel(plan);
    report.nonzero_draws=sum(drawCount(nonzero));
    report.batches_with_nonzero=nnz(any(nonzero(plan),1));
    report.saved_prediction_max_error=inferenceError;
    report.value_decomposition_max_error=decompositionError;
    report.inference_chunk_size=240; report.action_pair_batch_size=2;
    report.static_issues=numel(issues); report.passed=true;
    save(checked('diagnostics.mat'),'baseline','bins','curves','actionSummary','coverage', ...
        'nonzeroExposure','transition','terminal','cfg','declaration','identity');
catch exception
    failure=exception; report.exception_identifier=string(exception.identifier);
    report.exception_report=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception_report);
end
after=fingerprints(files); report.source_unchanged=isequal(before,after);
report.passed=report.passed && report.source_unchanged;
writetable(before,checked('source_fingerprints.csv'),'Encoding','UTF-8');
copyfile(fullfile(root,[mfilename '.m']),checked([mfilename '.m']));
save(checked('report.mat'),'report','identity');
description=sprintf(['# 冻结Actor的末端价值与动作分辨诊断\n\n' ...
    '工程完成=%d；新增仿真0；所有优化器/Actor更新0；正式结论资格false。\n\n' ...
    '只读取声明的八份TRAIN产物和五份现有源码，并保存本诊断入口。' ...
    '未打开旧原始仿真、验证数据、旧策略或历史归档；旧结果不修改。\n\n' ...
    'baseline_values和remaining_distance_summary仅用两条完整零策略基线，' ...
    '价值按原记录的240列批量推理，动作差按原记录的2列配对推理，核对阈值保持1e-10。' ...
    '比较初始化与固定末步的在线Q、目标Q、TD目标及同策略完整回报。' ...
    '分解Q-G=(Q-y)+(y-G)；均值目标仅作同一检查点的代数诊断，未改变训练目标。' ...
    'terminal_values取已有最后一个实际转移，未构造终止状态的虚拟转移。\n\n' ...
    'action_curves为四个既有上下文各21点的网络推理，经原可行投影；' ...
    '真实回报只有0和正负0.25三个点，中间网络曲线不是真实控制效果。' ...
    '对称部分=(DeltaQ(+)+DeltaQ(-))/2，方向部分=(DeltaQ(+)-DeltaQ(-))/2；' ...
    '两者只是三个有限动作点的描述，不冒充无穷小梯度或因果证明。\n\n' ...
    'sampling_coverage的误差/损失占比用固定末步网络重算，再按原采样次数加权；' ...
    '它不是历史训练逐步损失或梯度贡献。零/非零动作是互斥组，终止/距离组与其重叠，不能相加。' ...
    '采样次数为经验入批次数，两个Critic共同使用同一批，不重复计数。\n\n' ...
    'source_unchanged=%d。详细数值见CSV与diagnostics.mat，图表仅是价值/覆盖诊断，' ...
    '没有新路径跟踪效果或训练后Actor。ready_for_actor_updates=false、conclusion_allowed=false。' ...
    '\n\n失败标识：%s\n\n%s\n'],report.passed,report.source_unchanged, ...
    report.exception_identifier,report.exception_report);
fid=fopen(checked('README.md'),'w','n','UTF-8'); assert(fid>=0);
closeFile=onCleanup(@() fclose(fid)); fprintf(fid,'%s',description); clear closeFile;
sealed=pfcs_result_lifecycle("seal",resultRoot,outDir,lease); clear release;
inspection=pfcs_result_lifecycle("inspect",resultRoot,outDir);
assert(sealed.state=="SEALED" && inspection.integrity_status=="MATCH" && ~inspection.writer_lock_present);
fprintf('DIAGNOSIS_DIRECTORY=%s\n',outDir); disp(report);
if report.passed
    disp(bins); disp(coverage); disp(nonzeroExposure); disp(actionSummary);
    disp(terminal(:,{'snapshot','baseline_id','remaining_m','actual_return','q1','q2','td_target'}));
end
if ~isempty(failure), rethrow(failure); end
assert(report.passed,'PFCS:FusionDiagnosis:Failed','Offline verification failed.'); clear restore;
    function target=checked(name)
        target=fullfile(outDir,name); pfcs_result_lifecycle("assert_writable",resultRoot,outDir,lease,target);
    end
    function exportFigure(fig,name)
        closeFigure=onCleanup(@() close(fig));
        exportgraphics(fig,checked([name '.png']),'Resolution',170);
        exportgraphics(fig,checked([name '.pdf']),'ContentType','vector'); clear closeFigure;
    end
end

function p=infer(state,b,cfg)
current=dlarray([b.context;b.action],'CB');
p.q1=evaluate(state.critic1,current); p.q2=evaluate(state.critic2,current);
p.t1=evaluate(state.target_critic1,current); p.t2=evaluate(state.target_critic2,current);
request=evaluate(state.target_actor,dlarray(b.next_context(1:10,:),'CB'));
assert(all(request==0),'PFCS:FusionDiagnosis:Policy','The target Actor is not zero.');
action=fusion_td3_projection(request,b.next_context,cfg);
next=dlarray([b.next_context;action],'CB');
p.next1=evaluate(state.target_critic1,next); p.next2=evaluate(state.target_critic2,next);
discount=cfg.gamma*double(~b.terminal);
p.y=b.reward+discount.*min(p.next1,p.next2);
p.y_mean=b.reward+discount.*(p.next1+p.next2)/2;
end

function x=evaluate(net,input)
% Preserve the recorded inference batch shape for strict reproduction.
count=size(input,2); x=zeros(1,count);
for first=1:240:count
    selected=first:min(first+239,count);
    x(selected)=double(extractdata(predict(net,input(:,selected))));
end
assert(all(isfinite(x),'all'));
end

function [t,summary,check]=baselineValues(p,b,episode,remaining,saved,cfg,snapshot)
index=find(episode<=2); g=zeros(1,numel(index));
for base=1:2
    selected=find(episode==base); value=0;
    for j=numel(selected):-1:1
        value=b.reward(selected(j))+cfg.gamma*value; g(selected(j))=value;
    end
end
t=table(repmat(snapshot,numel(index),1),episode(index).',b.time_s(index).', ...
    remaining(index).',g.',b.reward(index).',b.terminal(index).', ...
    p.q1(index).',p.q2(index).',p.t1(index).',p.t2(index).',p.y(index).',p.y_mean(index).', ...
    'VariableNames',{'snapshot','baseline_id','time_s','remaining_m','actual_return','reward', ...
    'terminal','q1','q2','target_q1','target_q2','td_target','mean_target_counterfactual'});
check.saved_error=max(abs([t.time_s-saved.time_s;t.remaining_m-saved.remaining_m; ...
    t.actual_return-saved.actual_return;t.q1-saved.critic1;t.q2-saved.critic2]));
assert(isequal(t.baseline_id,saved.baseline_id));
t.q1_error=t.q1-g.'; t.q2_error=t.q2-g.';
t.td_error1=t.q1-t.td_target; t.td_error2=t.q2-t.td_target;
t.td_target_error=t.td_target-g.';
check.decomposition_error=max(abs([t.q1_error-t.td_error1-t.td_target_error; ...
    t.q2_error-t.td_error2-t.td_target_error]));
edges=[0,2,5,10,inf]; labels=["0-2m","2-5m","5-10m",">10m"];
rows=cell(4,1);
for j=1:4
    mask=t.remaining_m>edges(j) & t.remaining_m<=edges(j+1);
    if j==1, mask=mask | t.remaining_m==0; end
    d=t(mask,:); assert(~isempty(d));
    rows{j}=struct('snapshot',snapshot,'remaining_bin',labels(j),'count',height(d), ...
        'return_mean',mean(d.actual_return),'return_abs_mean',mean(abs(d.actual_return)), ...
        'q1_bias',mean(d.q1_error),'q2_bias',mean(d.q2_error), ...
        'q1_rmse',rms(d.q1_error),'q2_rmse',rms(d.q2_error), ...
        'target1_bias',mean(d.target_q1-d.actual_return), ...
        'target2_bias',mean(d.target_q2-d.actual_return), ...
        'td1_rmse',rms(d.td_error1),'td2_rmse',rms(d.td_error2), ...
        'td_target_bias',mean(d.td_target_error),'td_target_rmse',rms(d.td_target_error), ...
        'mean_target_bias',mean(d.mean_target_counterfactual-d.actual_return), ...
        'min_vs_mean_target',mean(d.td_target-d.mean_target_counterfactual), ...
        'online_target1_gap',mean(d.q1-d.target_q1), ...
        'online_target2_gap',mean(d.q2-d.target_q2));
end
summary=struct2table([rows{:}]);
end

function [curves,summary,maxError]=actionCurves(states,b,episode,pairs,cfg,snapshots)
grid=linspace(-.25,.25,21); tables=cell(8,1); rows=cell(8,1); maxError=0; n=0;
for k=1:2
    for j=1:4
        plus=2*j-1; minus=2*j; base=pairs.baseline_id(plus); time=pairs.probe_time_s(plus);
        index=find(episode==base & abs(b.time_s-time)<1e-10); assert(isscalar(index));
        context=repmat(b.context(:,index),1,21); a=fusion_td3_projection(grid,context,cfg);
        assert(abs(a(1)-pairs.executed_normalized(minus))<1e-10 && ...
            abs(a(end)-pairs.executed_normalized(plus))<1e-10 && a(11)==0);
        d1=zeros(1,21); d2=d1;
        for point=1:21
            input=dlarray([context(:,[point,point]);0,a(point)],'CB');
            q1=evaluate(states{k}.critic1,input); q2=evaluate(states{k}.critic2,input);
            d1(point)=q1(2)-q1(1); d2(point)=q2(2)-q2(1);
        end
        n=n+1;
        names1=["critic1_initial","critic1_final"]; names2=["critic2_initial","critic2_final"];
        expected=[pairs.(names1(k))([minus,plus]),pairs.(names2(k))([minus,plus])];
        actual=[d1([1,end]).',d2([1,end]).']; maxError=max(maxError,max(abs(actual-expected),[],'all'));
        tables{n}=table(repmat(snapshots(k),21,1),repmat(base,21,1),repmat(time,21,1), ...
            grid.',a.',rad2deg(a.'*cfg.fusion.residual_max_rad),d1.',d2.', ...
            'VariableNames',{'snapshot','baseline_id','probe_time_s','requested_normalized', ...
            'executed_normalized','residual_before_trust_deg','critic1_difference','critic2_difference'});
        truth=pairs.return_difference([minus,plus]);
        rows{n}=struct('snapshot',snapshots(k),'baseline_id',base,'probe_time_s',time, ...
            'actual_even',mean(truth),'actual_odd',(truth(2)-truth(1))/2, ...
            'q1_even',(d1(end)+d1(1))/2,'q1_odd',(d1(end)-d1(1))/2, ...
            'q2_even',(d2(end)+d2(1))/2,'q2_odd',(d2(end)-d2(1))/2, ...
            'q1_near_zero_secant',(d1(12)-d1(10))/(grid(12)-grid(10)), ...
            'q2_near_zero_secant',(d2(12)-d2(10))/(grid(12)-grid(10)), ...
            'actual_best_action',bestAction(truth(1),truth(2)), ...
            'q1_best_three_actions',bestAction(d1(1),d1(end)), ...
            'q2_best_three_actions',bestAction(d2(1),d2(end)));
    end
end
curves=vertcat(tables{:}); summary=struct2table([rows{:}]);
end

function action=bestAction(minus,plus)
[~,index]=max([minus,0,plus]); choices=[-.25,0,.25]; action=choices(index);
end

function [coverage,exposure]=samplingCoverage(b,episode,remaining,draws,plan,p,pairs)
nonzero=abs(b.action(:))>1e-12; terminal=logical(b.terminal(:)); r=remaining(:);
masks={~nonzero,nonzero,terminal,r<=2,r>2 & r<=5,r>5 & r<=10,r>10};
labels=["zero_action","nonzero_action","terminal","0-2m","2-5m","5-10m",">10m"];
loss1=(p.q1(:)-p.y(:)).^2; loss2=(p.q2(:)-p.y(:)).^2;
totalLoss1=sum(draws.*loss1); totalLoss2=sum(draws.*loss2); rows=cell(7,1);
for j=1:7
    m=masks{j}; weights=draws(m); count=sum(weights);
    rows{j}=struct('group',labels(j),'transitions',nnz(m),'draws',count, ...
        'draw_share',count/numel(plan),'min_draws_each',min(weights),'max_draws_each',max(weights), ...
        'mean_draws_each',mean(weights),'final_td_mse1',mean(loss1(m)), ...
        'final_td_mse2',mean(loss2(m)), ...
        'final_reweighted_loss_share1',sum(weights.*loss1(m))/totalLoss1, ...
        'final_reweighted_loss_share2',sum(weights.*loss2(m))/totalLoss2);
end
coverage=struct2table([rows{:}]); ids=find(nonzero); caseId=episode(ids).';
exposure=table(ids,caseId,b.time_s(ids).',b.action(ids).',draws(ids),loss1(ids),loss2(ids), ...
    'VariableNames',{'transition_index','case_id','time_s','action_normalized','draws','final_td_squared_error1','final_td_squared_error2'});
assert(isequal(caseId,pairs.case_id) && max(abs(exposure.time_s-pairs.probe_time_s))<1e-10);
exposure.actual_return_difference=pairs.return_difference;
end

function f=valueFigure(t)
f=figure('Visible','off','Color','w','Position',[40,40,1300,780]);
layout=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
for base=1:2
    for region=1:2
        d=t(t.snapshot=="final" & t.baseline_id==base,:);
        if region==2, d=d(d.remaining_m<=10,:); end
        ax=nexttile(layout); hold(ax,'on');
        plot(ax,d.remaining_m,d.actual_return,'k-','LineWidth',1.7);
        plot(ax,d.remaining_m,d.q1,'-','LineWidth',1.2);
        plot(ax,d.remaining_m,d.q2,'--','LineWidth',1.2);
        plot(ax,d.remaining_m,d.target_q1,':','LineWidth',1.1);
        plot(ax,d.remaining_m,d.target_q2,'-.','LineWidth',1.1);
        plot(ax,d.remaining_m,d.td_target,'--','Color',[.45 .45 .45],'LineWidth',1);
        set(ax,'XDir','reverse'); style(ax); xlabel(ax,'剩余路程 / m'); ylabel(ax,'折扣回报');
        signValue=.35*(3-2*base); regionNames={'全路径','末10 m'};
        title(ax,sprintf('初始横向 %+.2f m | %s',signValue,regionNames{region}));
        if base==1 && region==1
            legend(ax,{'真实完整回报','在线Critic1','在线Critic2','目标Critic1','目标Critic2','TD目标'},'Location','best');
        end
    end
end
title(layout,{'固定末步检查点：价值与TD目标的离线诊断','仅TRAIN；不是新的路径跟踪效果'},'FontName','Microsoft YaHei');
end

function f=actionFigure(curves,pairs,cfg)
f=figure('Visible','off','Color','w','Position',[40,40,1300,800]);
layout=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
for j=1:4
    k=2*j-1; base=pairs.baseline_id(k); time=pairs.probe_time_s(k);
    d=curves(curves.snapshot=="final" & curves.baseline_id==base & curves.probe_time_s==time,:);
    ax=nexttile(layout); hold(ax,'on');
    plot(ax,d.residual_before_trust_deg,d.critic1_difference,'-','LineWidth',1.5);
    plot(ax,d.residual_before_trust_deg,d.critic2_difference,'--','LineWidth',1.5);
    x=rad2deg([pairs.executed_normalized(k+1),0,pairs.executed_normalized(k)]*cfg.fusion.residual_max_rad);
    scatter(ax,x,[pairs.return_difference(k+1),0,pairs.return_difference(k)],55,'k','filled');
    yline(ax,0,':','HandleVisibility','off'); style(ax);
    xlabel(ax,'信任加权前残差 / °'); ylabel(ax,'相对零动作的回报差');
    title(ax,sprintf('初始横向 %+.2f m | %.0f s探测点',.35*(3-2*base),time));
    if j==1, legend(ax,{'Critic1预测','Critic2预测','已有真实回报点'},'Location','best'); end
end
title(layout,{'四个既有上下文的动作估值曲线：固定末步检查点', ...
    '黑点才有真实仿真回报；中间曲线仅为网络预测，Actor未更新'},'FontName','Microsoft YaHei');
end

function f=coverageFigure(e,c)
f=figure('Visible','off','Color','w','Position',[40,40,1200,520]);
layout=tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(layout); bar(ax,e.case_id,e.draws); style(ax);
xlabel(ax,'已有单拍探测轨迹'); ylabel(ax,'实际入批次数'); title(ax,'八条非零动作经验的采样次数');
ax=nexttile(layout); groups=c(1:3,:);
bar(ax,1:3,[groups.final_td_mse1,groups.final_td_mse2]); style(ax);
set(ax,'XTick',1:3,'XTickLabel',{'零动作','非零动作','终止转移'},'YScale','log');
ylabel(ax,'末步检查点TD均方误差'); legend(ax,{'Critic1','Critic2'},'Location','best');
title(ax,'末步误差；终止组与动作组重叠');
title(layout,{'既有采样计划的离线覆盖诊断','误差由固定末步网络重算，不是训练全过程损失或梯度贡献'},'FontName','Microsoft YaHei');
end

function style(ax)
grid(ax,'on'); set(ax,'FontName','Microsoft YaHei','FontSize',11);
end

function records=fingerprints(files)
hash=strings(numel(files),1);
for k=1:numel(files)
    fid=fopen(char(files(k)),'rb'); assert(fid>=0); closeFile=onCleanup(@() fclose(fid));
    bytes=fread(fid,inf,'*uint8'); clear closeFile;
    digest=java.security.MessageDigest.getInstance('SHA-256'); digest.update(bytes);
    hash(k)=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end
records=table(files(:),hash,'VariableNames',{'file','sha256'});
end
