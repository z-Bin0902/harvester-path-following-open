function report = audit_rl_td3_control_design()
%AUDIT_RL_TD3_CONTROL_DESIGN Frozen-data control-design review. No training.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
names=["micro_tune_20260914_125529_897","pair_calibration_20260914_170227_415", ...
    "bounded_actor_20260914_192145_079","small_joint_20260914_212745_527"];
dirs=fullfile(root,'results','rl_td3_preview_training',names);
before=cell(1,4); states=cell(1,4); sourceReports=cell(1,4);
for p=1:4
    before{p}=pfcs_result_lifecycle('inspect',fileparts(dirs(p)),dirs(p));
    assert(string(before{p}.state)=="SEALED" && string(before{p}.integrity_status)=="MATCH");
    z=load(fullfile(dirs(p),'report.mat'),'report'); sourceReports{p}=z.report;
end
files={{'warmup.mat','round_1.mat','round_2.mat'}, {'calibrated_state.mat'}, ...
    {'initial_state.mat','candidate_state.mat'}, ...
    {'initialized_state.mat','round_1.mat','round_2.mat','round_3.mat'}};
for p=1:4
    for k=1:numel(files{p})
        z=load(fullfile(dirs(p),files{p}{k}),'state'); states{p}{k}=z.state;
    end
end
cfg=states{4}{1}.cfg;
for p=1:4
    assert(isequaln(states{p}{1}.cfg.reward,cfg.reward));
    assert(isequaln(states{p}{1}.cfg.scale,cfg.scale));
    assert(states{p}{1}.cfg.learn.gamma==cfg.learn.gamma);
end
identity=struct('scope',"EXPLORATORY_OFFLINE_CONTROL_DESIGN_REVIEW", ...
    'source_directories',dirs,'source_hashes',string(cellfun(@(x)x.content_tree_sha256,before,'UniformOutput',false)), ...
    'network_updates',0,'new_simulations',0,'conclusion_allowed',false, ...
    'reward_absolute_tolerance',1e-5,'return_absolute_tolerance',1e-8, ...
    'component_return_tolerance',1e-4,'policy_trace_tolerance',5e-6, ...
    'gradient_relative_tolerance',1e-4,'late_segment_start_s',40, ...
    'alias_min_time_s',20,'alias_min_progress_separation_m',15, ...
    'critic_gradient_steps',[1,20,21,40,41,60], ...
    'comparison_return_resolution',1e-4,'comparison_rmse_resolution_m',1e-6, ...
    'max_plots',4,'no_synthetic_counterfactuals',true);
outRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(outRoot,char("control_design_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',outRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',outRoot,directory,lease)); %#ok<NASGU>
g=struct('root',outRoot,'directory',directory,'lease',lease);
runtimeNames=["rl_td3_preview_config.m","rl_td3_config.m","rl_td3_preview_observation.m", ...
    "rl_td3_observation.m","rl_td3_preview_action.m","rl_td3_preview_reward.m", ...
    "rl_td3_preview_learner.m","rl_td3_preview_transitions.m","rl_td3_preview_controller_sfun.m"];
runtimeText=strings(size(runtimeNames));
for k=1:numel(runtimeNames),runtimeText(k)=string(fileread(fullfile(root,'src',runtimeNames(k))));end
saveGuarded(g,'declaration.mat',struct('identity',identity,'cfg',cfg, ...
    'runtime_names',runtimeNames,'runtime_text',runtimeText, ...
    'analysis_source',string(fileread(mfilename('fullpath')+".m"))));
fprintf('CONTROL_DESIGN_DIRECTORY=%s\n',directory);
trajectory=table(); segments=table(); aliases=table(); cache=cell(4,30);
checks=struct('reward',0,'return',0,'component_return',0,'policy',0, ...
    'observation_timing',0,'metric',0,'matched_initial_state',0);
for p=1:4
    rows=sourceReports{p}.rows;
    for k=1:height(rows)
        row=rows(k,:); id=row.trajectory_id;
        if p==4 && string(row.role)=="TRAIN",continue;end
        raw=load(fullfile(dirs(p),sprintf('raw_%03d.mat',id)));
        saved=load(fullfile(dirs(p),sprintf('trajectory_%03d.mat',id)));
        [b,d]=reconstruct(raw.run,cfg); assert(isequaln(b,saved.batch));
        assert(sum(b.done)==1 && b.done(end),'Complete terminal trajectories only; no invented return tail.');
        n=numel(b.action); G=zeros(1,n); tail=0;
        for j=n:-1:1,tail=double(b.reward(j))+cfg.learn.gamma*tail;G(j)=tail;end
        independent=zeros(1,n);
        for j=1:n,independent(j)=sum(cfg.learn.gamma.^(0:n-j).*double(b.reward(j:end)));end
        checks.return=max(checks.return,max(abs(G-independent)));
        if isfield(saved,'returns') && ~isempty(saved.returns)
            checks.return=max(checks.return,max(abs(G-double(saved.returns))));
        end
        signed=d.components.*[1;-1;-1;-1;-1;1;-1]; discount=cfg.learn.gamma.^(0:n-1);
        contribution=signed*discount.';
        checks.reward=max(checks.reward,d.reward_error);
        checks.component_return=max(checks.component_return,abs(sum(contribution)-G(1)));
        checks.observation_timing=max(checks.observation_timing,d.timing_error);
        exploratory=false; intervention=false;
        switch p
            case 1
                label=string(row.policy_label); exploratory=string(row.phase)=="TRAIN";
                v=1+double(label=="round_1")+2*double(label=="round_2");
            case 2
                v=1; label="Calibrated BC continuation";
                intervention=abs(raw.declaration.action_offset)>0;
            case 3
                v=1+double(string(row.policy)~="BC"); label=string(row.policy);
            case 4
                v=row.round+1; label="Joint round "+row.round;
        end
        st=states{p}{v}; q1=values(st.critic1,[b.obs;b.action]); q2=values(st.critic2,[b.obs;b.action]);
        policyError=NaN;
        if ~exploratory
            mask=true(1,n); if intervention,mask(1)=false;end
            aa=values(st.actor,b.obs);
            policyError=max(abs(aa(mask)-double(b.action(mask))));
            checks.policy=max(checks.policy,policyError);
            assert(~raw.run.meta.training_exploration);
        else
            % No Q^deterministic-policy claim for exploratory continuation.
            q1(:)=NaN; q2(:)=NaN;
        end
        m=pfcs_metrics(raw.run,struct('controllerTsS',cfg.Ts));
        series=pfcs_performance_series(raw.run,m,"METRICS_POLICY");
        rmse=sqrt(mean(series.controller.ey_truth_m.^2));
        checks.metric=max(checks.metric,abs(rmse-row.ey_rmse_m));
        seed=double(raw.run.config.random_seed);
        trajectory=[trajectory;table(p,id,label,exploratory,intervention,seed,row.initial_ey_m, ...
            row.completed,string(row.reason),n,rmse,G(1),sum(double(b.reward)),q1(1),q2(1), ...
            sqrt(mean((q1-G).^2)),sqrt(mean((q2-G).^2)),policyError, ...
            'VariableNames',{'package','trajectory_id','policy','exploration','first_action_intervention', ...
            'seed','initial_ey_m','completed','reason','samples','ey_rmse_m','return_start', ...
            'undiscounted_return','q1_start','q2_start','q1_return_rmse','q2_return_rmse','policy_trace_error'})]; %#ok<AGROW>
        phaseMasks={true(1,n),d.time.'<40,d.time.'>=40,d.remaining_m<=10};
        phaseNames=["complete","time_lt_40s","time_ge_40s","remaining_le_10m"];
        for j=1:4
            mask=phaseMasks{j}; if ~any(mask),continue;end
            c=signed(:,mask)*discount(mask).'; meanC=mean(d.components(:,mask),2);
            segments=[segments;table(p,id,label,phaseNames(j),nnz(mask), ...
                c(1),c(2),c(3),c(4),c(5),c(6),c(7), ...
                meanC(1),meanC(2),meanC(3),meanC(4),meanC(5), ...
                mean(q1(mask)-G(mask)),sqrt(mean((q1(mask)-G(mask)).^2)), ...
                mean(G(mask)),mean(q1(mask)), ...
                'VariableNames',{'package','trajectory_id','policy','segment','samples', ...
                'discounted_progress','discounted_lateral','discounted_course','discounted_command', ...
                'discounted_increment','discounted_goal','discounted_failure', ...
                'mean_progress','mean_lateral_cost','mean_course_cost','mean_command_cost','mean_increment_cost', ...
                'q1_bias','q1_rmse','mean_observed_return','mean_q1'})]; %#ok<AGROW>
        end
        if ~exploratory
            aliases=[aliases;nearestRecurrence(p,id,b,d,G,q1,identity)]; %#ok<AGROW>
        end
        cache{p,id}=struct('b',b,'d',d,'G',G,'components',signed,'series',series, ...
            'seed',seed,'initial',double(raw.run.logs.sensor.values(1,:)), ...
            'initial_truth',double(raw.run.logs.truth.values(1,:)), ...
            'path',raw.run.path,'refCfg',raw.run.refCfg,'config',raw.run.config, ...
            'plant',raw.run.meta.plant_summary,'sensor',raw.run.meta.sensor_summary, ...
            'solver',raw.run.meta.plant_solver_settings);
    end
    fprintf('TRAJECTORY_REVIEW_COMPLETE package=%d rows=%d\n',p,height(trajectory));
end
assert(checks.reward<identity.reward_absolute_tolerance && checks.return<identity.return_absolute_tolerance);
assert(checks.component_return<identity.component_return_tolerance && checks.policy<identity.policy_trace_tolerance);
assert(checks.observation_timing<5e-6 && checks.metric<1e-10);
% Only like-for-like original experiments; never pool different initial sets.
pairs=[ones(12,1),[1:4,1:4,23:26].',[7:10,13:16,27:30].'; ...
    3*ones(4,1),(1:2:7).',(2:2:8).'; ...
    4*ones(12,1),repmat((13:16).',3,1),(17:28).'];
comparisons=table();
for k=1:size(pairs,1)
    p=pairs(k,1); bi=pairs(k,2); ci=pairs(k,3); a=cache{p,bi}; b=cache{p,ci};
    initialError=max(abs([a.initial-b.initial,a.initial_truth-b.initial_truth]));
    checks.matched_initial_state=max(checks.matched_initial_state,initialError);
    assert(initialError<1e-10 && a.seed==b.seed && isequaln(a.path,b.path) && isequaln(a.refCfg,b.refCfg));
    assert(isequaln(a.config,b.config) && isequaln(a.plant,b.plant) && ...
        isequaln(a.sensor,b.sensor) && isequaln(a.solver,b.solver));
    x=trajectory(trajectory.package==p & trajectory.trajectory_id==bi,:);
    y=trajectory(trajectory.package==p & trajectory.trajectory_id==ci,:);
    n=min(numel(a.G),numel(b.G)); assert(max(abs(a.d.time(1:n)-b.d.time(1:n)))<1e-8);
    delta=(b.components(:,1:n)-a.components(:,1:n))*(cfg.learn.gamma.^(0:n-1)).';
    erra=double(a.b.next(1,1:n))*cfg.scale.ey_m; errb=double(b.b.next(1,1:n))*cfg.scale.ey_m;
    dG=y.return_start-x.return_start; de=y.ey_rmse_m-x.ey_rmse_m;
    both=x.completed && y.completed;
    resolvable=abs(dG)>identity.comparison_return_resolution && abs(de)>identity.comparison_rmse_resolution_m;
    comparisons=[comparisons;table(p,bi,ci,x.initial_ey_m,x.completed,y.completed, ...
        x.ey_rmse_m,y.ey_rmse_m,de,x.return_start,y.return_start,dG,both,resolvable, ...
        (dG*de<0),n*cfg.Ts,sqrt(mean(erra.^2)),sqrt(mean(errb.^2)), ...
        delta(1),delta(2),delta(3),delta(4),delta(5),delta(6),delta(7), ...
        'VariableNames',{'package','baseline_id','candidate_id','initial_ey_m','baseline_complete','candidate_complete', ...
        'baseline_rmse_m','candidate_rmse_m','delta_rmse_m','baseline_return','candidate_return','delta_return', ...
        'both_complete','above_numeric_resolution','reward_rmse_direction_agrees','common_duration_s', ...
        'common_next_feedback_rmse_baseline_m','common_next_feedback_rmse_candidate_m', ...
        'common_delta_progress','common_delta_lateral','common_delta_course','common_delta_command', ...
        'common_delta_increment','common_delta_goal','common_delta_failure'})]; %#ok<AGROW>
end
[actorGradients,criticGradients,gradientChecks]=reviewGradients(dirs(4),identity);
report=struct('directory',string(directory),'identity',identity,'checks',checks, ...
    'gradient_checks',gradientChecks,'trajectory',trajectory,'reward_segments',segments, ...
    'comparisons',comparisons,'observation_recurrence',aliases, ...
    'actor_gradients',actorGradients,'critic_gradients',criticGradients, ...
    'independent_audit_completed',true,'conclusion_allowed',false,'policy_replaced',false);
report.limitations=["Only stored real trajectories, mostly 0.8 m/s straight; no new intervention or ablation."; ...
    "Trajectory returns are realized samples, not exact stochastic expected Q; no exploratory continuation treated as deterministic-policy Q."; ...
    "First-action calibration alternatives continue with frozen BC; they do not represent a new persistent policy."; ...
    "Unequal terminal horizons are flagged; common-window sums retain actual terminal terms and do not invent continuation."; ...
    "Nearest observation recurrence is approximate, not an exact state-equivalence or proof of the cause of degradation."; ...
    "Fixed BC returns and action-pair anchors evaluate BC continuation, unlike current target-policy TD."; ...
    "Gradient norms/cosines use actual saved batches; actual Adam displacement is observed, never recomputed by an optimizer."; ...
    "No network-capacity ablation, new-state counterfactual action ranking, or actor-clamp ablation is available."];
saveGuarded(g,'report.mat',struct('report',report));
entries={"trajectory_review.csv",trajectory;"reward_segments.csv",segments; ...
    "matched_comparisons.csv",comparisons;"observation_recurrence.csv",aliases; ...
    "actor_gradient_decomposition.csv",actorGradients;"critic_gradient_decomposition.csv",criticGradients};
for k=1:size(entries,1),target=writable(g,entries{k,1});writetable(entries{k,2},target);end
controlPlot(g,cache,1,[1,7,13],["Pretrained BC","Earlier TD3 round 1","Earlier TD3 round 2"],"old_negative_070");
controlPlot(g,cache,1,[4,10,16],["Pretrained BC","Earlier TD3 round 1","Earlier TD3 round 2"],"old_positive_070");
controlPlot(g,cache,4,[15,19,23,27],["Pretrained BC","Joint round 1","Joint round 2","Joint round 3"],"current_negative_075");
controlPlot(g,cache,4,[16,20,24,28],["Pretrained BC","Joint round 1","Joint round 2","Joint round 3"],"current_positive_075");
writeReadme(writable(g,'README.md'),report);
for k=1:numel(runtimeNames),assert(runtimeText(k)==string(fileread(fullfile(root,'src',runtimeNames(k)))));end
for p=1:4
    after=pfcs_result_lifecycle('inspect',fileparts(dirs(p)),dirs(p));
    assert(string(after.integrity_status)=="MATCH" && after.content_tree_sha256==before{p}.content_tree_sha256);
end
pfcs_result_lifecycle('seal',outRoot,directory,lease);
disp(checks);disp(gradientChecks);disp(comparisons);disp(actorGradients);disp(criticGradients);
fprintf('CONTROL_DESIGN_COMPLETED=%s\n',directory);
end

function [batch,d]=reconstruct(run,cfg)
clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
    'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
    'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
[batch,audit]=rl_td3_preview_transitions(clean,cfg,false);
[t,ix]=unique(double(clean.logs.controller.t(:)),'last'); c=double(clean.logs.controller.values(ix,:));
trace=aligned(clean.logs.policy_trace,t); sensor=aligned(clean.logs.sensor,t); applied=aligned(clean.logs.applied,t);
valid=c(:,11)>.5 & c(:,5)>.5 & c(:,10)<.5;
i=find(valid(1:end-1) & t(2:end)<=run.termination.logical_time_s+1e-8 & abs(diff(t)-cfg.Ts)<1e-8).';j=i+1;
next=trace(j,1:12).'; goal=c(j,3).'>=run.path.totalLength-run.refCfg.tolEdge; failure=~valid(j).';
if any(string(run.termination.logical_reason)==["PLANT_INVALID","CONTROLLER_FAULT","REFERENCE_INVALID"]),failure(end)=true;end
vx=next(3,:)*cfg.scale.vx_m_s;
course=next(2,:)*cfg.scale.epsi_rad+atan2(next(4,:)*cfg.scale.vy_m_s+ ...
    cfg.velocity_to_control_point_m*next(5,:)*cfg.scale.yaw_rate_rad_s,max(vx,.1));
course=atan2(sin(course),cos(course));
components=[cfg.reward.progress*min(max((c(j,3)-c(i,3)).'./max(vx*cfg.Ts,.05),-1),1.5); ...
    cfg.reward.ey*(next(1,:)*cfg.scale.ey_m/cfg.reward.ey_scale_m).^2; ...
    cfg.reward.course*(course/cfg.reward.course_scale_rad).^2; ...
    cfg.reward.command*(trace(i,14).'/cfg.action_upper_rad).^2; ...
    cfg.reward.increment*trace(i,13).'.^2;cfg.reward.completion_bonus*goal;cfg.reward.failure_penalty*failure];
reward=components(1,:)-sum(components(2:5,:),1)+components(6,:)-components(7,:);
err=max(abs(double(single(reward))-double(batch.reward))); assert(isequal(batch.done,logical(goal|failure)));
% Direct causal alignment check; no Truth is used to rebuild RL information.
expected=sensor(i,5:8)./[cfg.scale.vx_m_s,cfg.scale.vy_m_s,cfg.scale.yaw_rate_rad_s,cfg.scale.delta_rad];
timing=max(abs(expected-trace(i,3:6)),[],'all'); h=i(i>1); h=h(valid(h-1));
timing=max(timing,max(abs(trace(h,8)-applied(h-1,1)/cfg.action_upper_rad)));
timing=max(timing,max(abs(trace(h,9)-(sensor(h,8)-sensor(h-1,8))/cfg.Ts/cfg.action_rate_limit_rad_s)));
assert(max(abs(trace(i,[7,10:12])),[],'all')<1e-12,'This review is restricted to saved straight-path evidence.');
d=struct('time',t(i),'components',components,'reward_error',err, ...
    'timing_error',max(timing,audit.observation_feedback_error),'remaining_m',run.path.totalLength-c(i,3).');
end

function x=aligned(log,t)
[tt,it]=unique(double(log.t(:)),'last'); x=interp1(tt,double(log.values(it,:)),t,'previous','extrap');
end

function row=nearestRecurrence(p,id,b,d,G,q,identity)
x=double([b.obs;b.action]); n=size(x,2); norm2=sum(x.^2,1);
distance2=max(0,norm2.'+norm2-2*(x.'*x));
eligible=triu(true(n),1) & abs(d.remaining_m.'-d.remaining_m)>=identity.alias_min_progress_separation_m & ...
    d.time>=identity.alias_min_time_s & d.time.'>=identity.alias_min_time_s;
distance2(~eligible)=Inf;[best,k]=min(distance2(:)); row=table();if ~isfinite(best),return;end
[i,j]=ind2sub([n,n],k);
row=table(p,id,i,j,d.time(i),d.time(j),d.remaining_m(i),d.remaining_m(j),sqrt(best), ...
    max(abs(x(:,i)-x(:,j))),G(i),G(j),q(i),q(j), ...
    'VariableNames',{'package','trajectory_id','sample_a','sample_b','time_a_s','time_b_s', ...
    'remaining_a_m','remaining_b_m','normalized_obs_action_distance','max_feature_difference', ...
    'observed_return_a','observed_return_b','q1_a','q1_b'});
end

function [actors,critics,checks]=reviewGradients(directory,identity)
actors=table();critics=table();checks=struct('actor_sum_relative',0,'actor_record_relative',0,'loss_absolute',0);
previous=[];
for k=1:60
    z=load(fullfile(directory,sprintf('update_%03d.mat',k))); next=z.state; rec=z.record;
    if mod(k-1,20)==0,z0=load(fullfile(directory,sprintf('round_%d_before_updates.mat',z.round)),'state');previous=z0.state;end
    o=next.joint_training;d=o.calibration_data;scale=o.scales; id=rec.replay_indices;aid=rec.calibration_indices;
    x=dlarray(previous.replay.obs(:,id),'CB');
    if any(identity.critic_gradient_steps==k)
        for q=1:2
            net=previous.("critic"+q);i=d.pairs.base_index;j=d.pairs.alt_index;
            [parts,gt,ga,gp,gs]=dlfeval(@criticParts,net, ...
                dlarray([previous.replay.obs(:,id);previous.replay.action(id)],'CB'),dlarray(rec.td_targets,'CB'), ...
                dlarray(single([d.obs(:,aid);d.action(aid)]),'CB'),dlarray(single(d.returns(aid)),'CB'), ...
                dlarray(single([d.obs(:,i);d.action(i)]),'CB'),dlarray(single([d.obs(:,j);d.action(j)]),'CB'), ...
                dlarray(single(d.returns(j)-d.returns(i)),'CB'),scale);
            v1=vector(gt);v2=vector(ga);v3=vector(gp);total=vector(gs);
            sumError=norm(total-v1-v2-v3)/max(norm(total),eps);assert(sumError<identity.gradient_relative_tolerance);
            lossError=max(abs(double(extractdata(parts))-rec.critic_parts(q,:)));
            checks.loss_absolute=max(checks.loss_absolute,lossError);
            critics=[critics;table(k,q,norm(v1),norm(v2),norm(v3),cosine(v1,v2),cosine(v1,v3), ...
                cosine(v1,v2+v3),sumError,lossError, ...
                'VariableNames',{'step','critic','td_gradient_norm','bc_return_gradient_norm','bc_pair_gradient_norm', ...
                'td_return_cosine','td_pair_cosine','td_combined_anchor_cosine','sum_relative_error','loss_error'})]; %#ok<AGROW>
        end
    end
    if rec.actor_attempted
        pool=dlarray(single([d.obs,previous.replay.obs]),'CB');
        anchor=dlarray(extractdata(predict(o.base_actor,pool)),'CB');
        [parts,gq,gp,gt]=dlfeval(@actorParts,previous.actor,next.critic1,x,pool,anchor,scale.return_scale,o.normalized_limit);
        vq=vector(gq);vp=vector(gp);vt=vector(gt);actual=vector(rec.actor_gradient);
        displacement=vector(next.actor.Learnables)-vector(previous.actor.Learnables);
        e1=norm(vt-vq-vp)/max(norm(vt),eps);e2=norm(vt-actual)/max(norm(actual),eps);
        lossError=max(abs(double(extractdata(parts))-rec.actor_parts));
        checks.actor_sum_relative=max(checks.actor_sum_relative,e1);
        checks.actor_record_relative=max(checks.actor_record_relative,e2);checks.loss_absolute=max(checks.loss_absolute,lossError);
        actors=[actors;table(k,next.actor_step,norm(vq),norm(vp),norm(vp)/max(norm(vq),eps), ...
            cosine(vq,vp),norm(vt),norm(displacement),dot(vq,displacement),dot(vp,displacement), ...
            cosine(displacement,-vq),rec.command_drift_deg,e1,e2, ...
            'VariableNames',{'critic_step','actor_step','q_gradient_norm','proximity_gradient_norm', ...
            'proximity_to_q_norm_ratio','q_proximity_cosine','total_gradient_norm','actual_weight_step_norm', ...
            'q_loss_first_order_actual_change','proximity_loss_first_order_actual_change', ...
            'actual_step_cosine_minus_q','command_drift_deg','sum_relative_error','saved_gradient_relative_error'})]; %#ok<AGROW>
    end
    previous=next;
end
assert(checks.actor_sum_relative<identity.gradient_relative_tolerance && checks.actor_record_relative<identity.gradient_relative_tolerance);
assert(checks.loss_absolute<1e-4);
end

function [parts,gq,gp,gt]=actorParts(actor,critic,x,pool,anchor,scale,limit)
q=-mean(forward(critic,[x;forward(actor,x)]),'all')/scale;
p=mean(((forward(actor,pool)-anchor)/limit).^2,'all');total=q+p;
gq=dlgradient(q,actor.Learnables,'RetainData',true);
gp=dlgradient(p,actor.Learnables,'RetainData',true);
gt=dlgradient(total,actor.Learnables);parts=[q,p];
end

function [parts,gt,ga,gp,gs]=criticParts(net,x,y,xa,ya,x0,x1,delta,scale)
t=mean(((forward(net,x)-y)/scale.return_scale).^2,'all');
a=mean(((forward(net,xa)-ya)/scale.return_scale).^2,'all');
p=mean(((forward(net,x1)-forward(net,x0)-delta)/scale.difference_scale).^2,'all');total=t+a+p;
gt=dlgradient(t,net.Learnables,'RetainData',true);ga=dlgradient(a,net.Learnables,'RetainData',true);
gp=dlgradient(p,net.Learnables,'RetainData',true);gs=dlgradient(total,net.Learnables);parts=[t,a,p];
end

function y=values(net,x)
y=double(extractdata(predict(net,dlarray(single(x),'CB'))));
end

function v=vector(t)
v=[];for k=1:height(t),a=double(extractdata(t.Value{k}));v=[v;a(:)];end %#ok<AGROW>
end

function c=cosine(a,b)
c=NaN;if norm(a)>0 && norm(b)>0,c=dot(a,b)/(norm(a)*norm(b));end
end

function target=writable(g,name)
target=fullfile(g.directory,name);pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
end

function saveGuarded(g,name,s)
target=writable(g,name);save(target,'-struct','s','-v7.3');
end

function controlPlot(g,cache,p,ids,labels,tag)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,19,17]);cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
colors=[0,.35,.7;.85,.33,.1;.55,.4,.7;.3,.65,.4];styles={'-','--','-.',':'};
for panel=1:6
    nexttile;hold on;
    for j=1:numel(ids)
        s=cache{p,ids(j)}.series;t=s.controller.time_from_score_start_s;
        switch panel
            case 1,x=s.truth.control_point_x_m;y=s.truth.control_point_y_m;xl='X (m)';yl='Y (m)';
            case 2,x=t;y=s.controller.ey_truth_m;xl='Time (s)';yl='Lateral error (m)';
            case 3,x=t;y=rad2deg(s.controller.epsi_truth_rad);xl='Time (s)';yl='Heading error (deg)';
            case 4,x=t;y=rad2deg(s.controller.delta_cmd_rad);xl='Time (s)';yl='Steering command (deg)';
            case 5,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_rad);xl='Time (s)';yl='Actual steering (deg)';
            case 6,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_dot_rad_s);xl='Time (s)';yl='Steering rate (deg/s)';
        end
        plot(x,y,styles{j},'Color',colors(j,:),'LineWidth',1.15,'DisplayName',labels(j));
        if string(s.summary.outcome_status)~="SUCCESS",plot(x(end),y(end),'x','Color',colors(j,:), ...
                'MarkerSize',8,'LineWidth',1.4,'HandleVisibility','off');end
    end
    yline(0,'k:','HandleVisibility','off');grid on;xlabel(xl);ylabel(yl);
    if panel==1,legend('Location','best','FontSize',7);end
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',.6);
sgtitle(sprintf('Straight-path tracking | 0.8 m/s | initial lateral error %+.2f m', ...
    cache{p,ids(1)}.series.controller.ey_truth_m(1)),'FontSize',11);
exportgraphics(f,writable(g,tag+".png"),'Resolution',600);
end

function writeReadme(path,r)
fid=fopen(path,'w','n','UTF-8');assert(fid>=0);cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'# RL 控制设计一致性复核\n\n只读旧轨迹和已保存网络；训练更新与新仿真均为零。正式结论资格 false。\n\n');
fprintf(fid,'## 证据口径\n\n共复算 %d 条真实轨迹，%d 个同条件策略对照。\n',height(r.trajectory),height(r.comparisons));
fprintf(fid,'奖励按进度、横向误差、航迹方向误差、命令、增量、完成和失败分解。未改变奖励。\n\n');
fprintf(fid,'策略为十二维观测到单个归一化转角命令增量的两层 64 单元 ReLU 网络，输出 tanh。\n');
fprintf(fid,'Critic 的 TD 目标采用目标策略；固定完整回报和成对差值对应旧 BC 后续策略，二者不是同一个策略的价值标签。\n');
fprintf(fid,'输入无显式路径剩余距离；直线曲率预瞄均为零。终止和完成奖励却依赖路径进度。近似观测重现见 observation_recurrence.csv，不能解释为完全相同隐状态。\n\n');
fprintf(fid,'## 实际更新的梯度复核\n\n复核 %d 个真实 Actor 更新和 %d 个 Critic 分解项记录；没有调用优化器。\n',height(r.actor_gradients),height(r.critic_gradients));
fprintf(fid,'Actor 接近项与价值项梯度范数之比：最小 %.9g，中位 %.9g，最大 %.9g。\n', ...
    min(r.actor_gradients.proximity_to_q_norm_ratio),median(r.actor_gradients.proximity_to_q_norm_ratio),max(r.actor_gradients.proximity_to_q_norm_ratio));
fprintf(fid,'接近项原始平方误差系数为 1/0.025^2=1600；这不等于其实际梯度一定占优。硬偏移上限 0.08 度，实际最大 %.9g 度。\n\n',max(r.actor_gradients.command_drift_deg));
fprintf(fid,'## 核验结果\n\n奖励最大误差 %.9g；完整回报 %.9g；分项回报 %.9g；策略 %.9g；观测时序 %.9g；跟踪指标 %.9g；配对初始状态 %.9g。\n', ...
    r.checks.reward,r.checks.return,r.checks.component_return,r.checks.policy,r.checks.observation_timing,r.checks.metric,r.checks.matched_initial_state);
fprintf(fid,'Actor 分项梯度和相对误差 %.9g；保存梯度重建相对误差 %.9g；分项损失误差 %.9g。\n\n', ...
    r.gradient_checks.actor_sum_relative,r.gradient_checks.actor_record_relative,r.gradient_checks.loss_absolute);
fprintf(fid,'## 限制\n\n');for line=r.limitations.',fprintf(fid,'- %s\n',line);end
fprintf(fid,'\n四张图仅使用原始保存轨迹，无滤波、无补齐失败后的轨迹。XY 轴未采用等比例，时间为评分开始后的秒数。\n');
end
