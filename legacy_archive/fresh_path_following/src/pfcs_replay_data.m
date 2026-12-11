function data = pfcs_replay_data(root,condition,pathIndex,speedIndex)
%PFCS_REPLAY_DATA Read immutable results for Analysis-only animation.
% Geometry is a schematic outline using the dimensions in init_pfcs18_params.
% Body pose comes from raw Truth, not the tangent of the tracking trajectory.
validateattributes(condition,{'numeric'},{'scalar','integer','>=',1,'<=',4});
validateattributes(pathIndex,{'numeric'},{'scalar','integer','>=',1,'<=',4});
validateattributes(speedIndex,{'numeric'},{'scalar','integer','>=',1,'<=',3});
folders = { ...
 'rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526', ...
 'plant_mismatch/fixed_parameter_mismatch/payload_1200kg_20260915_181617_848', ...
 'plant_mismatch/time_varying_mismatch/payload_ramp_1200_to_2300_20260915_201604_868', ...
 'plant_mismatch/time_varying_disturbed_mismatch/payload_ramp_force_1000N_20260917_205346_358'};
conditions = {'空载基准','固定参数失配','时变参数失配','时变失配 + 侧向扰动'};
paths = {'直线','左弯','右弯','双 Ω'};
speeds = [.8 1.25 2];
folder = fullfile(root,'results',folders{condition});
source = fullfile(folder,'comparison_data.mat');
persistent cachedSource cachedCurves
if isempty(cachedSource) || ~strcmp(cachedSource,source)
    loaded = load(source,'curves');
    cachedCurves = loaded.curves;
    cachedSource = source;
end
scenario = (pathIndex-1)*3 + speedIndex;
data.condition = conditions{condition}; data.path = paths{pathIndex};
data.speed = speeds(speedIndex); data.index = [condition pathIndex speedIndex];
data.names = {'Fixed-MPC','MHE-MPC','冻结 RL'};
data.colors = [0 .40 .78; .05 .60 .34; .91 .27 .10];
data.source_files = {source};
data.conclusion_allowed = false;
data.geometry = struct('L',2.95,'tf',2.28,'tr',2.08, ...
    'bodyLength',5.4,'bodyWidth',2.5,'frontRadius',.60,'rearRadius',.35);
for k = 1:3
    if condition == 1 && k < 3
        file = fullfile(root,'results','mhe_joint_validation', ...
            'tracking_matrix_20260912_183857_680','scenarios', ...
            sprintf('case_%d_%d.mat',scenario,k));
        z = load(file,'record'); run = z.record.run;
    elseif condition == 1
        file = fullfile(folder,sprintf('raw_rl_%02d.mat',scenario));
        z = load(file,'run'); run = z.run;
    else
        file = fullfile(folder,sprintf('raw_%02d_%d.mat',scenario,k));
        z = load(file,'run'); run = z.run;
    end
    series = cachedCurves{scenario,k};
    t = series.truth.t_s(:);
    rawt = run.logs.truth.t(:); raw = run.logs.truth.values;
    assert(all(diff(t)>0) && all(diff(rawt)>0), ...
        'PFCS:Replay:TimeOrder','Truth time must increase strictly.');
    [found,loc] = ismember(t,rawt);
    assert(all(found),'PFCS:Replay:MissingSample', ...
        'Saved series must retain native Truth samples.');
    values = raw(loc,:);
    cpX = values(:,1)+(run.refCfg.controlPointX-values(:,40)).*cos(values(:,3)) ...
        -run.refCfg.controlPointY.*sin(values(:,3));
    cpY = values(:,2)+(run.refCfg.controlPointX-values(:,40)).*sin(values(:,3)) ...
        +run.refCfg.controlPointY.*cos(values(:,3));
    discrepancy = max(abs([cpX-series.truth.control_point_x_m(:); ...
        cpY-series.truth.control_point_y_m(:)]));
    assert(discrepancy<1e-9,'PFCS:Replay:PoseMismatch', ...
        'Raw body pose and saved control-point trajectory disagree.');
    samplePeriod = run.meta.controller_summary.sample_period_s;
    assert(abs(samplePeriod-.2)<1e-10,'PFCS:Replay:SamplePeriod', ...
        'This catalog expects the recorded 5 Hz controllers.');
    trace = struct;
    trace.series = series; trace.t = t;
    trace.pose = [values(:,1:2),unwrap(values(:,3)),values(:,40)];
    trace.payload = values(:,43);
    trace.force = zeros(size(t));
    if isfield(run.logs,'environment')
        environment = run.logs.environment;
        if ~isempty(environment.t)
            trace.force = interp1(environment.t,environment.values(:,3),t,'linear');
        end
    end
    assert(all(isfinite(trace.force)),'PFCS:Replay:EnvironmentCoverage', ...
        'Environment log must cover replay times.');
    trace.controlPoint = [run.refCfg.controlPointX run.refCfg.controlPointY];
    trace.pose_error_m = discrepancy;
    trace.sample_period_s = samplePeriod;
    trace.source = file;
    data.traces(k) = trace;
    data.source_files{end+1} = file;
end
data.start = min(arrayfun(@(x)x.t(1),data.traces));
data.finish = max(arrayfun(@(x)x.t(end),data.traces));
end
