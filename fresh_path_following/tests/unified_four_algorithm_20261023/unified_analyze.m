function summary=unified_analyze(r,d,arm,elapsed,conditionIndex,caseDir,mheCfg)
%UNIFIED_ANALYZE Shared Analysis for every arm (Truth enters Analysis only).
% Metrics come from restored_shared_rl_baseline_analysis('metrics'), the
% definition already used for the frozen-fusion matrix. Extra read-only
% metrics: |ey| P95, straight/curve split by true-station curvature, the
% nominal 45-55 m post-disturbance window, and MHE diagnostics. Writes CSV
% exports for the independent Python audit and plotting into caseDir.
arm=string(arm);
[row,metrics,series]=restored_shared_rl_baseline_analysis('metrics',r,d,arm,elapsed);
a=d.row; c=series.controller;
n=numel(c.t_s); kappa=zeros(n,1); refX=kappa; refY=kappa; refPsi=kappa;
for k=1:n
    q=reference_path_eval(r.path,c.sstar_truth_m(k));
    kappa(k)=q.kappa; refX(k)=q.X; refY(k)=q.Y; refPsi(k)=q.psi;
end
ey=c.ey_truth_m(:); ep=c.epsi_truth_rad(:);
extra=struct();
extra.ey_p95_abs_m=percentile(abs(ey),95);
extra.straight=stats(ey,ep,abs(kappa)<1e-12);
extra.curve=stats(ey,ep,abs(kappa)>=1e-12);
extra.post_disturbance_rmse_m=NaN;
if conditionIndex==3
    travel=c.t_s(:)*a.speed_mps; mask=travel>=45 & travel<=55;
    if any(mask), extra.post_disturbance_rmse_m=sqrt(mean(ey(mask).^2)); end
end
mhe=struct('enabled',false);
if arm=="D"
    mhe=mheStats(r.logs.mhe.diagnostic,r.logs.mhe.estimate,r.meta.mhe_joint_config,r.termination.logical_time_s);
elseif ismember(arm,["FUSION","ZERO_WEIGHT"])
    mhe=mheStats(r.logs.mhe_diagnostic,r.logs.mhe_estimate,mheCfg,r.termination.logical_time_s);
end
summary=table2struct(row);
summary.arm=arm; summary.condition_index=conditionIndex;
summary.extra=extra; summary.mhe=mhe;
summary.control_point_x_m=r.refCfg.controlPointX;
summary.metrics_outcome=string(metrics.outcome_status);
summary.path_completed=logical(metrics.path_completed);
summary.scoring=series.scoring;
summary.truth_isolation_verified=logical(r.meta.truth_isolation_wiring_verified);

trace=table(c.t_s(:),c.time_from_score_start_s(:),ey,ep,c.sstar_truth_m(:),kappa, ...
    c.delta_cmd_rad(:),refX,refY,refPsi,'VariableNames',{'t_s','time_from_score_start_s', ...
    'ey_truth_m','epsi_truth_rad','s_truth_m','kappa_per_m','delta_cmd_rad', ...
    'ref_x_m','ref_y_m','ref_psi_rad'});
writetable(trace,fullfile(caseDir,'series.csv'));
tv=r.logs.truth.values;
writetable(table(r.logs.truth.t(:),tv(:,1),tv(:,2),tv(:,3),tv(:,40),tv(:,7), ...
    'VariableNames',{'t_s','x_m','y_m','psi_rad','lr_m','delta_rad'}),fullfile(caseDir,'truth.csv'));
if mhe.enabled
    if arm=="D", e=r.logs.mhe.estimate; else, e=r.logs.mhe_estimate; end
    writetable(table(e.t(:),e.values(:,2),e.values(:,7),e.values(:,8),e.values(:,9),e.values(:,10), ...
        'VariableNames',{'t_s','valid','theta1','theta2','theta3','theta4'}),fullfile(caseDir,'mhe_theta.csv'));
end
if isfield(series,'fusion')
    f=series.fusion;
    writetable(table(f.t_s(:),f.alpha(:),f.correction_deg(:),'VariableNames', ...
        {'t_s','alpha','correction_deg'}),fullfile(caseDir,'fusion.csv'));
end
save(fullfile(caseDir,'analysis.mat'),'row','metrics','series','extra','mhe','summary','-v7');
end

function s=stats(ey,ep,mask)
ey=ey(mask); ep=ep(mask);
s=struct('sample_count',numel(ey),'ey_rmse_m',NaN,'ey_p95_abs_m',NaN, ...
    'ey_peak_abs_m',NaN,'epsi_rmse_rad',NaN);
if ~isempty(ey)
    s.ey_rmse_m=sqrt(mean(ey.^2)); s.ey_p95_abs_m=percentile(abs(ey),95);
    s.ey_peak_abs_m=max(abs(ey)); s.epsi_rmse_rad=sqrt(mean(ep.^2));
end
end

function s=mheStats(diagnostic,estimate,cfg,logicalEnd)
% Same definitions as the 2026-10-23 MHE packages (mhe_joint_output_schema).
d=diagnostic.values; t=diagnostic.t(:); e=estimate.values;
assert(isequal(t,estimate.t(:)),'PFCS:Unified:MheGrid','MHE logs are not aligned.');
attempt=d(:,4)>=1 & d(:,5)>=8 & d(:,22)>.5 & t<=logicalEnd+1e-9;
valid=attempt & d(:,2)>.5;
s=struct('enabled',true,'attempt_count',sum(attempt),'usable_count',sum(valid), ...
    'nonpositive_exit_count',sum(attempt & (~isfinite(d(:,6)) | d(:,6)<=0)), ...
    'optimality_above_tolerance_count',sum(attempt & (~isfinite(d(:,13)) | d(:,13)>cfg.optimalityTolerance)), ...
    'deadline_exceeded_count',sum(attempt & d(:,8)>.5), ...
    'bound_hit_tick_count',NaN,'solve_time_p95_ms',NaN,'solve_time_max_ms',NaN, ...
    'input_reconstruction',"zoh",'curvature_reconstruction',"left_held");
if isfield(cfg,'inputReconstruction'), s.input_reconstruction=string(cfg.inputReconstruction); end
if isfield(cfg,'curvatureReconstruction'), s.curvature_reconstruction=string(cfg.curvatureReconstruction); end
if isfield(cfg,'runtime') && isfield(cfg.runtime,'parameterLower')
    rho=(e(:,7:10)-cfg.theta0(:)')./abs(cfg.theta0(:)');
    hits=abs(rho-cfg.runtime.parameterLower(:)')<=1e-6 | abs(rho-cfg.runtime.parameterUpper(:)')<=1e-6;
    s.bound_hit_tick_count=sum(valid & any(hits,2));
end
v=d(attempt,7);
if ~isempty(v) && all(isfinite(v))
    s.solve_time_p95_ms=percentile(v,95); s.solve_time_max_ms=max(v);
end
end

function v=percentile(a,p)
a=sort(a(:)); position=1+(numel(a)-1)*p/100;
lo=floor(position); hi=ceil(position); w=position-lo;
v=(1-w)*a(lo)+w*a(hi);
end
