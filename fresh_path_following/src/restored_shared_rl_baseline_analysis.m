function varargout=restored_shared_rl_baseline_analysis(op,varargin)
% Analysis only: shared metric definitions, replay and paired preservation.
switch string(op)
    case "metrics"
        [varargout{1:3}]=metrics(varargin{:});
    case "pair"
        varargout={pair(varargin{:})};
    case "replay"
        varargout={replay(varargin{:})};
    case "bridge"
        varargout={bridge(varargin{:})};
    case "plots"
        varargout={plots(varargin{:})};
    otherwise
        error('PFCS:RestoredRL:AnalysisOperation','Unknown analysis operation.');
end
end

function [row,m,s]=metrics(r,d,label,elapsed)
m=pfcs_metrics(r,struct('controllerTsS',.2));
s=pfcs_performance_series(r,m,'METRICS_POLICY');
a=d.row; c=s.controller;
first=c.time_from_score_start_s<=10+1e-9; tail=c.sstar_truth_m>=15;
row=table(a.scenario_order,string(a.path_id),a.speed_mps,string(label), ...
    string(m.outcome_status),string(r.termination.logical_reason),m.tracking_path_completion_percent, ...
    m.tracking_true_ey_rmse_m,sqrt(mean(c.ey_truth_m(first).^2)),sqrt(mean(c.ey_truth_m(tail).^2)), ...
    m.tracking_true_ey_peak_abs_m,rad2deg(m.tracking_true_epsi_rmse_rad), ...
    m.solver_controller_fault_count,m.solver_fallback_total_count, ...
    m.constraint_command_angle_sample_count,m.constraint_command_rate_sample_count, ...
    m.constraint_physical_angle_sample_count,m.constraint_physical_rate_sample_count, ...
    r.termination.path_end_time_s,r.termination.simulation_final_time_s,elapsed, ...
    rad2deg(m.control_command_delta_peak_abs_rad),rad2deg(m.control_actual_delta_peak_abs_rad), ...
    rad2deg(m.control_actual_delta_dot_peak_abs_rad_s), ...
    'VariableNames',{'scenario_order','path_id','speed_mps','controller','outcome','termination', ...
    'completion_percent','full_rmse_m','first10_rmse_m','after15_rmse_m','peak_m','heading_rmse_deg', ...
    'fault_count','fallback_count','command_angle_violations','command_rate_violations', ...
    'physical_angle_violations','physical_rate_violations','completion_time_s','simulation_seconds','wall_seconds', ...
    'command_peak_deg','actual_angle_peak_deg','actual_rate_peak_deg_s'});
row.command_tv_deg_s=sum(abs(diff(rad2deg(c.delta_cmd_rad))))/max(eps,max(c.t_s)-min(c.t_s));
row.actual_rate_rms_deg_s=sqrt(mean(rad2deg(s.truth.delta_dot_rad_s).^2));
row.operational_pass=row.outcome=="SUCCESS" && row.termination=="PATH_END_REACHED" && ...
    all(row{1,{'fault_count','fallback_count','command_angle_violations','command_rate_violations', ...
    'physical_angle_violations','physical_rate_violations'}}==0);
row.alpha_nonzero_fraction=NaN; row.alpha_mean=NaN; row.alpha_max=NaN;
row.correction_rms_deg=NaN; row.correction_max_deg=NaN;
row.rl_participation_verified=false;
if isfield(r.logs,'trace')
    sc=fusion_shared_rl_output_schema(); x=r.logs.trace.values; t=r.logs.trace.t;
    mask=t>=m.scoring_start_time_s-1e-9 & t<=m.scoring_end_time_s+1e-9;
    alpha=x(mask,sc.index.alpha_used); correction=x(mask,sc.index.weighted_correction_rad);
    row.alpha_nonzero_fraction=mean(alpha>0); row.alpha_mean=mean(alpha); row.alpha_max=max(alpha);
    row.correction_rms_deg=sqrt(mean(rad2deg(correction).^2));
    row.correction_max_deg=max(abs(rad2deg(correction)));
    row.rl_participation_verified=any(alpha>0 & abs(correction)>1e-12);
    s.fusion=struct('t_s',t(mask),'alpha',alpha,'correction_deg',rad2deg(correction));
end
end

function result=pair(rows,r1,r2,p)
assert(height(rows)==2);
fields={'full_rmse_m','first10_rmse_m','after15_rmse_m','peak_m'};
v=rows{:,fields};
limits=max(p.metric_absolute_tolerance_m,p.metric_relative_tolerance*abs(v(1,:)));
differences=abs(v(2,:)-v(1,:));
endTime=min(rows.completion_time_s); if ~isfinite(endTime),endTime=min(r1.logs.controller.t(end),r2.logs.controller.t(end));end
t1=r1.logs.controller.t; t2=r2.logs.controller.t;
[common,i1,i2]=intersect(round(t1,9),round(t2,9));
mask=common<=endTime+1e-9;
assert(any(mask),'PFCS:RestoredRL:Grid','No common control grid.');
errorDeg=max(abs(rad2deg(r1.logs.controller.values(i1(mask),13)-r2.logs.controller.values(i2(mask),13))));
completionDifference=abs(diff(rows.completion_time_s));
result=table(rows.scenario_order(1),rows.path_id(1),rows.speed_mps(1), ...
    rows.full_rmse_m(1),rows.full_rmse_m(2),rows.first10_rmse_m(1),rows.first10_rmse_m(2), ...
    rows.after15_rmse_m(1),rows.after15_rmse_m(2),rows.peak_m(1),rows.peak_m(2), ...
    differences(1),differences(2),differences(3),differences(4), ...
    limits(1),limits(2),limits(3),limits(4),errorDeg,completionDifference, ...
    all(rows.operational_pass) && all(differences<=limits) && ...
    errorDeg<=p.command_curve_tolerance_deg && completionDifference<=p.completion_time_tolerance_s+1e-9, ...
    'VariableNames',{'scenario_order','path_id','speed_mps','original_rmse_m','shared_rmse_m', ...
    'original_first10_m','shared_first10_m','original_after15_m','shared_after15_m', ...
    'original_peak_m','shared_peak_m','full_difference_m','first10_difference_m', ...
    'after15_difference_m','peak_difference_m','full_limit_m','first10_limit_m','after15_limit_m', ...
    'peak_limit_m','command_difference_deg','completion_difference_s','preservation_pass'});
end

function proof=replay(r,policy,p)
h=zeros(7,1); obsError=0; actorError=0; decodeError=0; historyError=0; mixError=0;
fusion=isfield(r.logs,'trace'); sc=fusion_shared_rl_output_schema();
ticks=numel(r.logs.controller.t);
assert(numel(r.logs.sensor.t)==ticks && max(abs(r.logs.sensor.t-r.logs.controller.t))<1e-9);
for k=1:ticks
    sensor=r.logs.sensor.values(k,:).';
    q=fusion_shared_rl_policy("evaluate",policy,sensor,r.path,r.refCfg,h);
    % Independently replay the original observation/predict/decoder chain.
    rs=[]; if h(1)>.5,rs=struct('initialized',true,'sPrev',h(2),'suspectCount',h(3),'latchedInvalid',h(4)>.5);end
    [obs,ref,~,enabled]=rl_td3_preview_observation(sensor,r.path,rs,r.refCfg,policy.cfg,h(5),h(6),h(7)>.5);
    a=0; if enabled && ref.refValid>.5,a=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));end
    [command,a]=rl_td3_preview_action(a,h(5),policy.cfg);
    obsError=max(obsError,max(abs(q.observation-obs)));
    actorError=max(actorError,abs(q.normalized_action-a));
    decodeError=max(decodeError,abs(q.command_rad-command));
    if fusion
        x=r.logs.trace.values(k,:); loggedObs=x(sc.observation).'; loggedA=x(sc.index.actor_normalized);
        decodeError=max(decodeError,abs(command-x(sc.index.rl_command_rad)));
        actual=x(sc.index.command_rad);
        historyError=max([historyError,abs(x(sc.index.previous_applied_rad)-h(5)), ...
            abs(x(sc.index.mpc_lastU_next_rad)-actual),abs(x(sc.index.rl_lastU_next_rad)-actual)]);
        if x(sc.index.reason_code)==sc.reason_codes.DISABLED_ZERO_EXCEPTION
            expected=0;
        else
            mixed=fusion_command_mix(x(sc.index.mpc_command_rad),command,h(5),x(sc.index.alpha_used),r.fusion_configuration.fusion);
            expected=mixed.command_rad;
        end
        mixError=max(mixError,abs(actual-expected));
        historyError=max(historyError,abs(actual-r.logs.controller.values(k,13)));
    else
        x=r.logs.policy_trace.values(k,:); loggedObs=x(1:12).'; loggedA=x(13); actual=x(14);
        decodeError=max(decodeError,abs(command-actual));
        historyError=max(historyError,abs(actual-r.logs.controller.values(k,13)));
    end
    obsError=max(obsError,max(abs(loggedObs-obs)));
    actorError=max(actorError,abs(loggedA-a));
    h=q.provisional_history; h(5)=actual;
end
proof=struct('ticks',ticks,'observation_max_error',obsError,'actor_max_error',actorError, ...
    'decode_max_error_rad',decodeError,'history_max_error_rad',historyError,'mix_max_error_rad',mixError, ...
    'passed',obsError<=p.observation_tolerance && actorError<=p.actor_tolerance && ...
    max([decodeError,historyError,mixError])<=p.command_mapping_tolerance_rad);
assert(proof.passed,'PFCS:RestoredRL:Replay','Observation/action/history contract failed.');
end

function r=bridge(raw,original)
% Reuse only same-case schema/limits from the original run. All measurements,
% dynamics, termination and controller parameters come from the fusion run.
r=original; r.logs=raw.logs; r.path=raw.configuration.path; r.refCfg=raw.configuration.reference;
r.fusion_configuration=raw.configuration; r.fusion_scenario=raw.scenario; r.wiring=raw.wiring;
r.meta.controller_interface=raw.control_variant;
r.meta.controller_summary.controller_classification="MHE_MPC_SHARED_FROZEN_ACTOR";
r.meta.controller_summary.solver_semantics="MPC_QP";
r.meta.controller_summary.controller_runtime_dependency="FROZEN_FUSION_MPC_MHE_SHARED_ACTOR";
r.meta.wall_clock_s=raw.wall_clock_s; r.meta.wall_clock_limit_s=raw.wall_clock_limit_s;
r.meta.wall_clock_timeout_observed=raw.wall_timeout;
r.meta.truth_isolation_wiring_verified=all(raw.wiring.verified);
if isfield(r.meta,'model_file'),r.meta=rmfield(r.meta,'model_file');end
r.meta.build_and_simulation_wall_s=raw.build_and_simulation_wall_s;
c=r.logs.controller; truth=r.logs.truth;
times=[first(truth.t,truth.values(:,31)<=.5),first(c.t,c.values(:,10)>.5), ...
    first(c.t,c.values(:,11)>.5 & c.values(:,5)<=.5), ...
    first(c.t,c.values(:,3)>=r.path.totalLength-r.refCfg.tolEdge),max(truth.t(end),c.t(end))];
reasons=["PLANT_INVALID","CONTROLLER_FAULT","REFERENCE_INVALID","PATH_END_REACHED","TIME_HORIZON_REACHED"];
if raw.wall_timeout,reasons(end)="WALL_CLOCK_TIMEOUT";end
[when,j]=min(times);
r.termination=struct('logical_reason',reasons(j),'logical_time_s',when, ...
    'requested_stop_time_s',raw.scenario.tEnd,'simulation_final_time_s',times(end), ...
    'path_end_reached',isfinite(times(4)),'path_end_time_s',times(4), ...
    'plant_invalid_observed',isfinite(times(1)),'controller_fault_observed',isfinite(times(2)), ...
    'reference_invalid_observed',isfinite(times(3)),'sensor_ever_enabled',any(c.values(:,11)>.5),'detail',"");
if ~isfinite(times(4)),r.termination.path_end_time_s=NaN;end
r.meta.logical_termination_reason=reasons(j); r.analysis_meta.logical_end_time=when;
r.analysis_meta.uMax=raw.configuration.mpc.uMax;
r.analysis_meta.rateMax=raw.scenario.plant.deltaRateMax;
r.analysis_meta.deltaPhysicalMax=raw.scenario.plant.deltaMax;
r.analysis_meta.physicalRateMax=raw.scenario.plant.deltaRateMax;
assert(max(abs(r.logs.truth.values(1,:)-original.logs.truth.values(1,:)))<=1e-10, ...
    'PFCS:RestoredRL:InitialTruth','Fusion and original initial states differ.');
assert(max(abs(r.logs.sensor.values(1,:)-original.logs.sensor.values(1,:)))<=1e-10);
end
function x=first(t,mask)
j=find(mask,1);x=inf;if ~isempty(j),x=t(j);end
end

function files=plots(g,curves,labels,scenarios)
files=strings(4,1); colors=[.15,.35,.8;.9,.3,.1;.1,.55,.25;.6,.2,.65];
styles={'-','--','-.',':'};
names=["Straight","Left bend","Right bend","Double Omega"];
axisNames=["Y / m","Lateral error / m","Heading error / deg","Command / deg","Actual angle / deg","Actual rate / (deg/s)"];
for pathIndex=1:4
    fig=figure('Visible','off','Color','w','Position',[10,10,1500,1600]);
    cleanup=onCleanup(@()close(fig));
    layout=tiledlayout(fig,6,3,'TileSpacing','compact','Padding','compact');
    title(layout,names(pathIndex)+" | Frozen original Actor restoration",'Color',[.1,.1,.1]);
    subtitle(layout,'Same original weights, observation and action mapping; no training; exploratory regression','Color',[.1,.1,.1]);
    if pathIndex==4 && isempty(curves{12,4})
        subtitle(layout,'No training; 2.0 m/s alpha-zero control was not run: fixed attempt cap reached','Color',[.1,.1,.1]);
    end
    for panel=1:6
        for speedIndex=1:3
            n=(pathIndex-1)*3+speedIndex; ax=nexttile(layout); hold(ax,'on'); grid(ax,'on');
            for arm=1:4
                s=curves{n,arm}; if isempty(s),continue;end
                if panel==1 && arm==1
                    plot(ax,s.reference.x_m,s.reference.y_m,'k:','DisplayName','Reference');
                end
                c=s.controller; truth=s.truth;
                switch panel
                    case 1,x=truth.control_point_x_m;y=truth.control_point_y_m;
                    case 2,x=c.time_from_score_start_s;y=c.ey_truth_m;
                    case 3,x=c.time_from_score_start_s;y=rad2deg(c.epsi_truth_rad);
                    case 4,x=c.time_from_score_start_s;y=rad2deg(c.delta_cmd_rad);
                    case 5,x=truth.time_from_score_start_s;y=rad2deg(truth.delta_rad);
                    case 6,x=truth.time_from_score_start_s;y=rad2deg(truth.delta_dot_rad_s);
                end
                plot(ax,x,y,styles{arm},'Color',colors(arm,:),'LineWidth',1.15,'DisplayName',labels(arm));
                if s.summary.outcome_status~="SUCCESS",plot(ax,x(end),y(end),'x','Color',colors(arm,:),'HandleVisibility','off');end
            end
            ylabel(ax,axisNames(panel));
            if panel==1
                xlabel(ax,'X / m');title(ax,string(scenarios{n}.row.speed_mps)+" m/s");
                if pathIndex>1,axis(ax,'equal');end
                if speedIndex==1,legend(ax,'Location','best','Interpreter','none','FontSize',8);end
            else,xlabel(ax,'Time from scoring start / s');end
        end
    end
    lightFigure(fig);
    files(pathIndex)=string(shared_rl.save_run('path',g,sprintf('tracking_%d.png',pathIndex)));
    exportgraphics(fig,files(pathIndex),'Resolution',140);
    clear cleanup;
end
if any(~cellfun(@isempty,curves(:,3)))
    fig=figure('Visible','off','Color','w','Position',[10,10,1500,1600]);
    cleanup=onCleanup(@()close(fig));
    layout=tiledlayout(fig,4,3,'TileSpacing','compact','Padding','compact');
    title(layout,'Frozen fusion: actual RL weight and applied correction','Color',[.1,.1,.1]);
    for n=1:12
        ax=nexttile(layout);s=curves{n,3};if isempty(s),continue;end
        yyaxis(ax,'left');plot(ax,s.fusion.t_s,s.fusion.alpha,'Color',colors(3,:),'LineWidth',1.2);ylabel(ax,'alpha');ylim(ax,[-.02,.82]);
        yyaxis(ax,'right');plot(ax,s.fusion.t_s,s.fusion.correction_deg,'Color',colors(4,:),'LineWidth',1.2);ylabel(ax,'Correction / deg');
        title(ax,names(ceil(n/3))+" | "+string(scenarios{n}.row.speed_mps)+" m/s");
        xlabel(ax,'Time / s');grid(ax,'on');
    end
    lightFigure(fig);
    axesList=findall(fig,'Type','axes');
    for j=1:numel(axesList)
        axesList(j).YAxis(1).Color=colors(3,:);
        axesList(j).YAxis(2).Color=colors(4,:);
    end
    target=shared_rl.save_run('path',g,'fusion_participation.png');
    exportgraphics(fig,target,'Resolution',140);files(end+1)=string(target);
end
end

function lightFigure(fig)
% Explicit export colours are independent of the user's desktop theme.
set(fig,'Color','w');
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1,.1,.1], ...
    'YColor',[.1,.1,.1],'GridColor',[.65,.65,.65],'GridAlpha',.35);
set(findall(fig,'Type','text'),'Color',[.1,.1,.1]);
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1,.1,.1],'EdgeColor',[.5,.5,.5]);
end
