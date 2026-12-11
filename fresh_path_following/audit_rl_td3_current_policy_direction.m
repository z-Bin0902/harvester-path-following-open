function report=audit_rl_td3_current_policy_direction(action,varargin)
%AUDIT_RL_TD3_CURRENT_POLICY_DIRECTION Analysis only; never selects an Actor.
switch string(action)
    case "initial"
        report=initialProof(varargin{:});
    case "direction"
        report=directionDecision(varargin{:});
    case "evaluate"
        report=evaluate(varargin{:});
    otherwise
        error('PFCS:CurrentPolicy:AuditOperation','Unknown audit operation.');
end
end

function r=initialProof(source,p,d)
errors=zeros(1,2);
for c=1:2
    old=forwardDouble(source.("critic"+c),inputs(d,false));
    extended=forwardDouble(p.("critic"+c),inputs(d,true));
    errors(c)=norm(extended-old)/max(1,norm(old));
end
r=struct('relative_output_error',errors,'actor_unchanged',isequaln(source.actor,p.actor), ...
    'target_actor_frozen',isequaln(source.actor,p.target_actor),'pass',false);
r.pass=all(errors<=1e-6) && r.actor_unchanged && r.target_actor_frozen;
end

function r=directionDecision(large,small,slope)
resolved=all(isfinite([large,small])) && abs(large)>1e-4 && abs(small)>1e-4;
consistent=resolved && sign(large)==sign(small);
r=struct('large_return_difference',large,'small_return_difference',small, ...
    'resolved',resolved,'amplitude_consistent',consistent,'critic_slope',slope, ...
    'pass',consistent && isfinite(slope) && sign(slope)==sign(large));
end

function report=evaluate(directory,stamp)
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'src'));
z=load(fullfile(directory,'declaration.mat')); source=z.source; identity=z.identity; plan=z.plan;
z=load(fullfile(directory,'training_data.mat')); train=z.data;
z=load(fullfile(directory,'validation_data.mat')); d=z.data;
assert(z.final_fixed_before_collection && train.role=="TRAIN" && d.role=="VALIDATION");
assert(isempty(intersect(train.trajectory_id,d.trajectory_id)));
final=load(fullfile(directory,'final.mat')); p=final.probe;
assert(final.validation_not_collected && p.step==3000 && p.actor_updates==0 && ...
    isequaln(p.actor,source.actor) && isequaln(p.target_actor,source.actor) && isequaln(p.data,train));
assert(isequal([final.records.step],1:3000) && all([final.records.actor_updates]==0) && ...
    all(cellfun(@(x)x.check.pass,final.snapshots)));
assert(isequal([final.snapshots{1}.record.step,final.snapshots{2}.record.step, ...
    final.snapshots{3}.record.step,final.snapshots{4}.record.step, ...
    final.snapshots{5}.record.step],identity.audit_steps));
ids=unique(d.trajectory_id,'stable');
assert(numel(ids)==18 && numel(d.pairs.base_index)==16);
returnError=0;
for id=ids
    k=find(d.trajectory_id==id); assert(sum(d.done(k))==1 && d.done(k(end)));
    item=plan(plan.trajectory_id==id,:);
    start=0; if item.action_offset~=0,start=item.probe_time_s;end
    assert(abs(d.time(k(1))-start)<1e-10 && ...
        sum(d.intervened(k))==double(item.action_offset~=0));
    assert(item.action_offset==0 || d.intervened(k(1)));
    expected=double(extractdata(predict(source.actor,dlarray(d.obs(:,k),'CB'))));
    expected(1)=expected(1)+item.action_offset;
    assert(max(abs(expected-double(d.action(k))))<5e-6);
    acc=0;
    for index=fliplr(k)
        acc=double(d.reward(index))+source.cfg.learn.gamma*acc;
        returnError=max(returnError,abs(acc-d.returns(index)));
    end
end
assert(returnError<1e-8);
i=d.pairs.base_index; j=d.pairs.alt_index; delta=d.returns(j)-d.returns(i);
assert(max(abs(d.time(i)-d.time(j)))<1e-10 && ...
    max(abs(d.remaining(i)-d.remaining(j)))<1e-8 && ...
    max(abs(double(d.obs(:,i))-double(d.obs(:,j))),[],'all')<1e-7);
valueRows=table(); trajectoryRows=table(); pairRows=table(); sampleRows=table(); directionRows=table();
rmse=zeros(2,2); pairRmse=zeros(2,2); tr=zeros(2,2,18); ne=tr; rank=false(2,2);
for arm=1:2
    label="SOURCE"; networks=source; augmented=false;
    if arm==2,label="FITTED";networks=p;augmented=true;end
    for c=1:2
        q=forwardDouble(networks.("critic"+c),inputs(d,augmented));
        e=q-double(d.returns); prediction=q(j)-q(i); resolved=abs(delta)>1e-4;
        correct=resolved & sign(prediction)==sign(delta);
        rmse(arm,c)=sqrt(mean(e.^2)); pairRmse(arm,c)=sqrt(mean((prediction-delta).^2));
        rank(arm,c)=any(resolved) && all(correct(resolved));
        for zz=1:numel(ids)
            mask=d.trajectory_id==ids(zz); near=mask & d.remaining<=10; assert(any(near));
            tr(arm,c,zz)=sqrt(mean(e(mask).^2)); ne(arm,c,zz)=sqrt(mean(e(near).^2));
            row=table(label,c,ids(zz),tr(arm,c,zz),ne(arm,c,zz), ...
                'VariableNames',{'condition','critic','trajectory_id','return_rmse','near_end_rmse'});
            trajectoryRows=[trajectoryRows;row]; %#ok<AGROW>
        end
        row=table(label,c,rmse(arm,c),mean(e),pairRmse(arm,c),sum(correct),sum(resolved), ...
            'VariableNames',{'condition','critic','return_rmse','bias','pair_difference_rmse', ...
            'correct_resolved_pairs','resolved_pairs'});
        valueRows=[valueRows;row]; %#ok<AGROW>
        rows=table(repmat(label,numel(i),1),repmat(c,numel(i),1),d.trajectory_id(i).', ...
            d.trajectory_id(j).',d.time(i).',double(d.action(j)-d.action(i)).', ...
            delta.',prediction.',resolved.',correct.', ...
            'VariableNames',{'condition','critic','baseline_id','alternate_id','probe_time_s', ...
            'action_offset','actual_return_difference','predicted_difference','resolved','correct'});
        pairRows=[pairRows;rows]; %#ok<AGROW>
        sampleRows=[sampleRows;table(repmat(label,numel(q),1),repmat(c,numel(q),1), ...
            d.trajectory_id.',d.time.',d.remaining.',d.returns.',q.', ...
            'VariableNames',{'condition','critic','trajectory_id','absolute_time_s', ...
            'remaining_m','actual_return','q_estimate'})]; %#ok<AGROW>
        for group=3:4
            gp=plan(plan.group==group,:); base=gp.baseline_id(1);
            for time=[0,18]
                probe=gp(abs(gp.probe_time_s-time)<1e-10,:);
                lookup=@(offset)find(d.trajectory_id==probe.trajectory_id(abs(probe.action_offset-offset)<1e-10) & d.intervened);
                minus=lookup(-.025); plus=lookup(.025); halfMinus=lookup(-.0125); halfPlus=lookup(.0125);
                large=d.returns(plus)-d.returns(minus);
                small=d.returns(halfPlus)-d.returns(halfMinus);
                at=find(d.trajectory_id==base & abs(d.time-time)<1e-10);
                x=inputs(d,augmented); x=x(:,at);
                [~,analytic]=forwardDouble(networks.("critic"+c),x);
                slope=dlfeval(@actionDerivative,networks.("critic"+c),dlarray(single(x),'CB'));
                assert(abs(slope-analytic)<1e-4*max(1,abs(analytic)), ...
                    'PFCS:CurrentPolicy:Slope','Independent derivative check differs.');
                result=directionDecision(large,small,slope);
                directionRows=[directionRows;table(label,c,group,time,large,small,slope, ...
                    result.resolved,result.amplitude_consistent,result.pass, ...
                    'VariableNames',{'condition','critic','group','probe_time_s','large_difference', ...
                    'small_difference','critic_slope','resolved','amplitude_consistent','pass'})]; %#ok<AGROW>
            end
        end
    end
end
valuePass=all(rmse(2,:)<=.95*rmse(1,:)) && all(tr(2,:,:)<=1.05*tr(1,:,:),'all') && ...
    all(ne(2,:,:)<=1.05*ne(1,:,:),'all') && all(pairRmse(2,:)<=pairRmse(1,:)) && all(rank(2,:));
directionPass=all(directionRows.pass(directionRows.condition=="FITTED"));
attempt=load(fullfile(directory,'attempts.mat'));
assert(height(attempt.attempts)==28 && all(attempt.attempts.status=="ADMITTED"));
auditRoot=fullfile(root,'results','rl_td3_preview_result_audit');
auditDir=fullfile(auditRoot,char("current_policy_direction_"+stamp));
[~,lease]=pfcs_result_lifecycle('create',auditRoot,auditDir,identity);
g=struct('root',auditRoot,'directory',auditDir,'lease',lease);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',g.root,g.directory,g.lease)); %#ok<NASGU>
report=struct('status',"COMPLETED_DIAGNOSTIC_ONLY",'conclusion_allowed',false, ...
    'directory',string(directory),'audit_directory',string(auditDir),'new_simulations',28, ...
    'actor_updates',0,'critic_updates_each',3000,'policy_replaced',false, ...
    'value_pass',valuePass,'direction_pass',directionPass, ...
    'acceptance_pass',valuePass && directionPass,'return_reconstruction_error',returnError, ...
    'value_metrics',valueRows,'trajectory_metrics',trajectoryRows,'pair_metrics',pairRows, ...
    'direction_metrics',directionRows,'all_attempts_admitted',true, ...
    'rmse_ratio',rmse(2,:)./max(rmse(1,:),1e-12), ...
    'maximum_trajectory_ratio',reshape(max(tr(2,:,:)./max(tr(1,:,:),1e-12),[],3),1,2), ...
    'maximum_near_end_ratio',reshape(max(ne(2,:,:)./max(ne(1,:,:),1e-12),[],3),1,2), ...
    'validation_usage',identity.validation_usage);
try
    writeTable(g,'value_metrics.csv',valueRows);
    writeTable(g,'trajectory_metrics.csv',trajectoryRows);
    writeTable(g,'pair_metrics.csv',pairRows);
    writeTable(g,'direction_metrics.csv',directionRows);
    writeTable(g,'all_validation_values.csv',sampleRows);
    plotTracking(g,directory,plan);
    put(g,'report.mat',struct('report',report,'identity',identity));
    readme=sprintf(['# 当前冻结 RL 的价值与方向诊断\n\n' ...
        '28条单拍对照已完成；Actor更新0次，原采用策略未替换。两个Critic各固定3000次更新。\n\n' ...
        '价值准入：%d；局部方向准入：%d；联合准入：%d。conclusion_allowed=false。\n\n' ...
        '全程回报RMSE候选/来源：%.6f、%.6f。最差后缀比：%.6f、%.6f；最差末段10m比：%.6f、%.6f。\n\n' ...
        '图tracking_group_1至4各含两个干预时刻，实际轨迹、横向/航向误差、命令、实际角及速率均保留。\n' ...
        '图中是同一冻结策略的一次动作对照，不是Actor训练前后性能改善。\n\n' ...
        '训练10条；最终Critic及训练指纹固定后才采集诊断验证18条。验证未进入梯度、尺度或检查点选择。\n' ...
        '全部数据仅限1.25m/s空载直线；不是最终盲测，不构成时变失配或全部状态的更新资格。\n' ...
        '1e-4仅为固定数值设置的分辨下限，不是置信界。本包不追加预算，不启动平滑训练。\n'], ...
        valuePass,directionPass,report.acceptance_pass,report.rmse_ratio, ...
        report.maximum_trajectory_ratio,report.maximum_near_end_ratio);
    writeText(g,'README.md',readme);
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
catch err
    put(g,'stopped.mat',struct('exception',string(getReport(err,'extended','hyperlinks','off')), ...
        'conclusion_allowed',false));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease); rethrow(err);
end
end

function plotTracking(g,directory,plan)
for group=1:4
    gp=plan(plan.group==group,:); times=[0,16]; if group>=3,times=[0,18];end
    for time=times
        chosen=gp(gp.action_offset==0 | abs(gp.probe_time_s-time)<1e-10,:);
        f=figure('Visible','off','Position',[30,30,1550,1120],'Color','w');
        closer=onCleanup(@()close(f));
        tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
        ax=gobjects(1,6);
        labels={'实际轨迹','横向误差 / m','航向误差 / °','转角命令 / °','实际转角 / °','实际转角速率 / (°/s)'};
        for k=1:6,ax(k)=nexttile;hold(ax(k),'on');grid(ax(k),'on');ylabel(ax(k),labels{k});xlabel(ax(k),'时间 / s');end
        xlabel(ax(1),'X / m');ylabel(ax(1),'Y / m');
        plot(ax(1),[0,60],[0,0],'k:','DisplayName','参考路径','LineWidth',1);
        colors=lines(height(chosen)); legends=strings(1,height(chosen));
        for z=1:height(chosen)
            item=chosen(z,:); raw=load(fullfile(directory,sprintf('raw_%03d.mat',item.trajectory_id)),'run');
            metrics=load(fullfile(directory,sprintf('clean_%03d.mat',item.trajectory_id)),'metrics');
            s=pfcs_performance_series(raw.run,metrics.metrics,'METRICS_POLICY');
            legends(z)=sprintf('单拍偏移 %+.3f°',rad2deg(item.action_offset*raw.run.meta.controller_summary.sample_period_s*deg2rad(16)));
            if item.action_offset==0,legends(z)="原冻结 RL";end
            args={'Color',colors(z,:),'LineWidth',1.15,'DisplayName',char(legends(z))};
            plot(ax(1),s.truth.control_point_x_m,s.truth.control_point_y_m,args{:});
            plot(ax(2),s.controller.t_s,s.controller.ey_truth_m,args{:});
            plot(ax(3),s.controller.t_s,rad2deg(s.controller.epsi_truth_rad),args{:});
            plot(ax(4),s.controller.t_s,rad2deg(s.controller.delta_cmd_rad),args{:});
            plot(ax(5),s.truth.t_s,rad2deg(s.truth.delta_rad),args{:});
            plot(ax(6),s.truth.t_s,rad2deg(s.truth.delta_dot_rad_s),args{:});
        end
        for k=2:6,xline(ax(k),time,'k:','单拍干预','HandleVisibility','off');end
        legend(ax(1),'Location','best');
        role="训练采集"; if group>=3,role="诊断验证（非盲测）";end
        sgtitle(sprintf('冻结 RL 单拍对照 | 1.25 m/s | 初始横向 %+.2f m，航向 %+.1f° | 干预 %.0f s\n%s；Actor 未更新', ...
            gp.ey_m(1),rad2deg(gp.epsi_rad(1)),time,role));
        name=sprintf('tracking_group_%d_t%02d',group,time);
        png=fullfile(g.directory,[name '.png']); pdf=fullfile(g.directory,[name '.pdf']);
        pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,png);
        exportgraphics(f,png,'Resolution',160);
        pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,pdf);
        exportgraphics(f,pdf,'ContentType','vector');
        clear closer;
    end
end
end

function slope=actionDerivative(net,x)
q=forward(net,x); dx=dlgradient(sum(q,'all'),x); slope=double(extractdata(dx(13)));
end

function x=inputs(d,augmented)
x=double([single(d.obs);single(d.action)]);
if augmented,x=[x;double(single(d.remaining/50))];end
end

function [x,derivative]=forwardDouble(net,x)
weights=net.Learnables; derivative=zeros(size(x)); derivative(13,:)=1;
for name=["hidden1","hidden2","output"]
    w=weights.Layer==name & weights.Parameter=="Weights";
    b=weights.Layer==name & weights.Parameter=="Bias";
    matrix=double(extractdata(weights.Value{w}));
    x=matrix*x+double(extractdata(weights.Value{b})); derivative=matrix*derivative;
    if name~="output",derivative=derivative.*(x>0);x=max(x,0);end
end
end

function writeTable(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target); writetable(value,target);
end
function writeText(g,name,value)
target=fullfile(g.directory,name); pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
f=fopen(target,'w','n','UTF-8'); assert(f>=0); closeFile=onCleanup(@()fclose(f)); %#ok<NASGU>
fprintf(f,'%s',value);
end
function put(g,name,value)
target=fullfile(g.directory,name); pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end
