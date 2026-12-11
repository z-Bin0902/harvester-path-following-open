function [obs, ref, state, enabled] = dense_runtime_observation( ...
        sensor, path, state, refCfg, cfg, previousU, previousDelta, historyValid)
%RL_TD3_PREVIEW_OBSERVATION Sensor/1, command history and public path only.
[base, ref, state, enabled] = rl_td3_observation( ...
    sensor, path, state, refCfg, cfg);
obs = zeros(cfg.observation_dimension, 1);
if ~enabled
    return;
end
rate = 0;
if historyValid
    rate = (sensor(8) - previousDelta) / cfg.Ts;
end
preview = zeros(numel(cfg.preview_times_s), 1);
for k = 1:numel(cfg.preview_times_s)
    q = reference_path_eval(path, min(path.totalLength, ...
        max(0, ref.sStar + max(sensor(5), 0) * cfg.preview_times_s(k))));
    preview(k) = q.kappa / cfg.scale.kappa_m_inv;
end
obs = [base(1:7); previousU / cfg.action_upper_rad; ...
    rate / cfg.action_rate_limit_rad_s; preview];
assert(all(isfinite(obs)), 'PFCS:RLPreview:Observation', ...
    'A policy observation must be finite.');
end
