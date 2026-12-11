function varargout = mhe_actuator_identify(action, cfg, varargin)
%MHE_ACTUATOR_IDENTIFY Causal sliding-window steering-actuator identification.
% Opt-in companion of the joint MHE (2026-10-23 design). From the command
% applied on each prior tick and the measured steering angle it fits the
% ANMPC second-order actuator structure
%   deltaDDot = wn^2*(u + offset - delta) - 2*zeta*wn*deltaDot,
% with the declared slew and angle limits, by bounded nonlinear least
% squares over the last cfg.windowTicks ticks. Updates run every
% cfg.updateEvery ticks and only when the command range in the window is at
% least cfg.minCommandRange; otherwise the last accepted estimate is held.
% The structure intentionally omits the Plant play state: the identified
% values are the effective parameters of the model the MPC actually uses.
% Opt-in gateMetric "rate_rms" (stage 3, 2026-10-24): a full fit needs a
% window command-rate RMS >= cfg.minCommandRateRms; below it, a window with
% command range >= cfg.minCommandRange fits only the offset with wn/zeta
% held, since slow commands identify the offset but not the dynamics.
% Opt-in gateMetric "rate_rms_static" (stage 4, 2026-10-25): below the rate
% threshold the offset is estimated without the dynamics, as the median of
% (angle - command) over steady samples (command and angle each change by at
% most cfg.steadyStep per tick), needing cfg.minSteadySamples of them; this
% avoids offsets invented by fitting with untrusted wn/zeta.
% Opt-in gateMetric "burst_info" (stage 5, 2026-10-26): a full fit is tried
% when any cfg.burstTicks sub-window of the window has a command-rate RMS of
% at least cfg.burstRateRms, and accepted only if (i) the existing fit checks
% pass, (ii) its residual RMS is at least cfg.minImprovement lower than an
% offset-only fit with the current wn/zeta, and (iii) the Jacobian standard
% errors of wn and zeta are within cfg.maxStdWn and cfg.maxStdZeta; otherwise
% the rate_rms_static offset estimate is used.
% Opt-in gateMetric "burst_robust" (stage 5 revision, 2026-10-26): candidates
% as burst_info, tested against the published parameters; a candidate within
% cfg.boundaryMargin of a bound (fraction of the range) is discarded; one at
% least cfg.poolSpacingTicks after the previous pool entry enters a pool of
% the last 3, and with 3 pooled the component-wise median is published. No
% publication on an attempt -> the rate_rms_static offset estimate.
% Opt-in gateMetric "burst_hybrid" (stage 5H, 2026-10-26): a window with
% command-rate RMS >= cfg.minCommandRateRms runs the rate_rms_static full fit
% (applied directly when accepted, which also empties the candidate pool);
% below it the attempt follows burst_robust.
% Opt-in nominal.maxFullFitRms (F1, 2026-11-04, burst_hybrid only): the full
% fit is accepted only if its residual RMS is at most this value [rad]; a
% worse fit keeps the previous parameters, as a rejected fit always did.
%   cfg = mhe_actuator_identify("config", nominal)
%   s   = mhe_actuator_identify("init", cfg)
%   v   = mhe_actuator_identify("pack", cfg, s)
%   s   = mhe_actuator_identify("unpack", cfg, v)
%   [s, estimate, info] = mhe_actuator_identify("step", cfg, s, uPrev, deltaMeas)
%       (info: burst_info decision record, for offline analysis only)
%   estimate = mhe_actuator_identify("estimate", cfg, s)
%   r   = mhe_actuator_identify("simulate", cfg, p, u, delta0, deltaDot0)
%   [s, out] = mhe_actuator_identify("robust_pool", cfg, s, p, fitRms)   (burst_robust test entry)
switch string(action)
    case "config"
        varargout = {configure(cfg)};
    case "init"
        varargout = {initState(cfg)};
    case "pack"
        s = varargin{1};
        v = [s.count; s.ticksSinceUpdate; s.updates; double(s.valid); ...
            s.params; s.fitRms; s.excitation; s.u; s.delta];
        if hasPool(cfg), v = [v; s.pool(:); s.poolCount; s.lastPoolCount]; end
        varargout = {v};
    case "unpack"
        v = varargin{1}; n = cfg.windowTicks;
        s.count = v(1); s.ticksSinceUpdate = v(2); s.updates = v(3);
        s.valid = v(4) > .5; s.params = v(5:8); s.fitRms = v(9);
        s.excitation = v(10); s.u = v(11:10+n); s.delta = v(11+n:11+2*n);
        if hasPool(cfg)
            m = 11 + 2*n; s.pool = reshape(v(m+1:m+9), 3, 3);
            s.poolCount = v(m+10); s.lastPoolCount = v(m+11);
        end
        varargout = {s};
    case "step"
        [varargout{1:max(nargout,2)}] = step(cfg, varargin{:});
    case "estimate"
        s = varargin{1};
        varargout = {estimateVector(s, min(s.count - 1, cfg.windowTicks))};
    case "simulate"
        varargout = {simulate(cfg, varargin{:})};
    case "robust_pool"
        [varargout{1:2}] = robustPool(cfg, varargin{:});
    otherwise
        error('PFCS:MheActuator:Action', 'Unknown actuator-identification action.');
end
end

function cfg = configure(nominal)
cfg.schema = "PFCS_MHE_ACTUATOR_CONFIG_V1";
cfg.Ts = nominal.Ts;
cfg.windowTicks = 75;                 % 15 s at 5 Hz
cfg.minTicks = 25;                    % 5 s before the first attempt
cfg.updateEvery = 5;                  % one attempt per second
cfg.minCommandRange = deg2rad(2.0);   % excitation gate on the command
cfg.substeps = 20;
cfg.rate = nominal.rate;              % declared slew, not identified here
cfg.angleMax = nominal.angleMax;
offset0 = 0;
if isfield(nominal, 'offset'), offset0 = nominal.offset; end
cfg.nominal = [nominal.wn; nominal.zeta; offset0];
cfg.lower = [1.0; 0.2; -deg2rad(3)];
cfg.upper = [4.0; 1.0; deg2rad(3)];
cfg.maxFitRms = deg2rad(1.0);         % reject fits worse than 1 deg RMS
cfg.maxIterations = 40;
if isfield(nominal, 'gateMetric') && any(string(nominal.gateMetric) == ["rate_rms","rate_rms_static"])
    cfg.gateMetric = string(nominal.gateMetric);
    cfg.minCommandRateRms = deg2rad(6.0);   % [rad/s] full-fit threshold
    if cfg.gateMetric == "rate_rms_static"
        cfg.steadyStep = deg2rad(0.1);      % [rad] per tick, command and angle
        cfg.minSteadySamples = 10;          % 2 s of steady samples per update
    end
elseif isfield(nominal, 'gateMetric') && any(string(nominal.gateMetric) == ["burst_info","burst_robust","burst_hybrid"])
    cfg.gateMetric = string(nominal.gateMetric);
    cfg.steadyStep = deg2rad(0.1);          % static offset path as rate_rms_static
    cfg.minSteadySamples = 10;
    cfg.burstTicks = 15;                    % 3 s sub-window
    cfg.burstRateRms = deg2rad(4.0);        % [rad/s] try a full fit at or above
    cfg.minImprovement = 0.2;               % residual RMS vs offset-only fit
    cfg.maxStdWn = 0.25;                    % [rad/s]
    cfg.maxStdZeta = 0.08;
    if any(cfg.gateMetric == ["burst_robust","burst_hybrid"])
        cfg.boundaryMargin = 0.03;          % fraction of each parameter range
        cfg.poolSpacingTicks = 15;          % 3 s between pool entries
    end
    if cfg.gateMetric == "burst_hybrid"
        cfg.minCommandRateRms = deg2rad(6.0);   % [rad/s] rate_rms_static full-fit branch
        if isfield(nominal, 'maxFullFitRms')
            cfg.maxFullFitRms = nominal.maxFullFitRms;  % [rad] F1 full-fit acceptance limit
        end
    end
end
end

function s = initState(cfg)
s.count = 0; s.ticksSinceUpdate = 0; s.updates = 0; s.valid = false;
s.params = [cfg.nominal; cfg.rate];
s.fitRms = NaN; s.excitation = 0;
s.u = zeros(cfg.windowTicks, 1); s.delta = zeros(cfg.windowTicks + 1, 1);
if hasPool(cfg), s.pool = zeros(3, 3); s.poolCount = 0; s.lastPoolCount = -1e9; end
end

function tf = isRobust(cfg)
tf = isfield(cfg, 'gateMetric') && cfg.gateMetric == "burst_robust";
end

function tf = hasPool(cfg)
tf = isfield(cfg, 'gateMetric') && any(cfg.gateMetric == ["burst_robust","burst_hybrid"]);
end

function [s, estimate, info] = step(cfg, s, uPrev, deltaMeas)
% uPrev was applied over the interval that ended at this tick's deltaMeas.
n = cfg.windowTicks; info = struct('attempt', false);
if s.count == 0
    s.delta(end) = deltaMeas;
else
    s.u = [s.u(2:end); uPrev];
    s.delta = [s.delta(2:end); deltaMeas];
end
s.count = s.count + 1;                % ticks consumed (unbounded)
s.ticksSinceUpdate = s.ticksSinceUpdate + 1;
available = min(s.count - 1, n);      % recorded intervals in the window
if available >= cfg.minTicks && mod(s.count - 1, cfg.updateEvery) == 0
    u = s.u(end-available+1:end); delta = s.delta(end-available:end);
    s.excitation = max(u) - min(u);
    mode = "none";
    if isfield(cfg, 'gateMetric') && cfg.gateMetric == "burst_hybrid"
        [s, info] = hybridUpdate(cfg, s, u, delta);
    elseif isRobust(cfg)
        [s, info] = robustUpdate(cfg, s, u, delta);
    elseif isfield(cfg, 'gateMetric') && cfg.gateMetric == "burst_info"
        [s, info] = burstUpdate(cfg, s, u, delta);
    elseif isfield(cfg, 'gateMetric') && any(cfg.gateMetric == ["rate_rms","rate_rms_static"])
        if sqrt(mean((diff(u) / cfg.Ts).^2)) >= cfg.minCommandRateRms
            mode = "full";
        elseif cfg.gateMetric == "rate_rms_static"
            mode = "static";
        elseif s.excitation >= cfg.minCommandRange
            mode = "offset";
        end
    elseif s.excitation >= cfg.minCommandRange
        mode = "full";
    end
    if mode == "static"
        [offset, spread, count] = staticOffset(cfg, u, delta);
        if count >= cfg.minSteadySamples
            s.params(3) = min(max(offset, cfg.lower(3)), cfg.upper(3)); s.fitRms = spread;
            s.valid = true; s.updates = s.updates + 1; s.ticksSinceUpdate = 0;
        end
    elseif mode ~= "none"
        [p, fitRms, ok] = fit(cfg, u, delta, s.params(1:3), mode == "offset");
        s.fitRms = fitRms;
        if ok
            s.params(1:3) = p(1:3); s.valid = true;
            s.updates = s.updates + 1; s.ticksSinceUpdate = 0;
        end
    end
end
estimate = estimateVector(s, available);
end

function estimate = estimateVector(s, available)
schema = mhe_actuator_output_schema();
estimate = zeros(schema.estimateWidth, 1);
estimate(1) = schema.schema_code; estimate(2) = double(s.valid);
estimate(3:6) = [s.params(1); s.params(2); s.params(4); s.params(3)];
estimate(7) = rad2deg(s.fitRms); estimate(8) = rad2deg(s.excitation);
estimate(9) = s.ticksSinceUpdate; estimate(10) = s.updates;
estimate(11) = max(available, 0);
end

function [p, fitRms, ok] = fit(cfg, u, delta, start, offsetOnly)
deltaDot0 = (delta(2) - delta(1)) / cfg.Ts;
x0 = [min(max(start, cfg.lower), cfg.upper); deltaDot0];
lb = [cfg.lower; -cfg.rate]; ub = [cfg.upper; cfg.rate];
options = optimoptions('lsqnonlin', 'Display', 'off', ...
    'Algorithm', 'trust-region-reflective', 'MaxIterations', cfg.maxIterations, ...
    'FunctionTolerance', 1e-12, 'StepTolerance', 1e-10);
if offsetOnly
    held = x0(1:2);
    residual = @(q) simulate(cfg, [held; q(1)], u, delta(1), q(2)) - delta(2:end);
    [q, ~, r, exitflag] = lsqnonlin(residual, x0(3:4), lb(3:4), ub(3:4), options);
    p = [held; q];
else
    residual = @(q) simulate(cfg, q(1:3), u, delta(1), q(4)) - delta(2:end);
    [p, ~, r, exitflag] = lsqnonlin(residual, x0, lb, ub, options);
end
fitRms = sqrt(mean(r.^2));
ok = exitflag > 0 && all(isfinite(p)) && fitRms <= cfg.maxFitRms;
end

function [s, info] = burstUpdate(cfg, s, u, delta)
% Stage-5 burst_info gate; see the header. Static offset when not accepted.
rates = diff(u) / cfg.Ts; w = cfg.burstTicks; burst = 0;
for i = 1:numel(rates) - w + 1
    burst = max(burst, sqrt(mean(rates(i:i+w-1).^2)));
end
info = struct('attempt', true, 'burst', burst, 'tried', false, 'fitRms', NaN, 'heldRms', NaN, ...
    'improvement', NaN, 'stdWn', NaN, 'stdZeta', NaN, 'params', NaN(3, 1), 'accepted', false, ...
    'static', false);
if burst >= cfg.burstRateRms
    info.tried = true;
    [p, fitRms, ok, J, r] = fitWithJacobian(cfg, u, delta, s.params(1:3));
    [~, heldRms] = fit(cfg, u, delta, s.params(1:3), true);
    sigma2 = sum(r.^2) / max(numel(r) - 4, 1); JJ = full(J' * J);
    if rcond(JJ) > 1e-14, C = sigma2 * inv(JJ); else, C = inf(4); end %#ok<MINV>
    info.fitRms = fitRms; info.heldRms = heldRms; info.improvement = 1 - fitRms / heldRms;
    info.stdWn = sqrt(abs(C(1,1))); info.stdZeta = sqrt(abs(C(2,2))); info.params = p(1:3);
    info.accepted = ok && info.improvement >= cfg.minImprovement && ...
        info.stdWn <= cfg.maxStdWn && info.stdZeta <= cfg.maxStdZeta;
    if info.accepted
        s.params(1:3) = p(1:3); s.fitRms = fitRms; s.valid = true;
        s.updates = s.updates + 1; s.ticksSinceUpdate = 0;
        return
    end
end
[offset, spread, count] = staticOffset(cfg, u, delta);
if count >= cfg.minSteadySamples
    s.params(3) = min(max(offset, cfg.lower(3)), cfg.upper(3)); s.fitRms = spread;
    s.valid = true; s.updates = s.updates + 1; s.ticksSinceUpdate = 0; info.static = true;
end
end

function [s, info] = hybridUpdate(cfg, s, u, delta)
% Stage-5H burst_hybrid gate: rate_rms_static full fit at high excitation, burst_robust below.
if sqrt(mean((diff(u) / cfg.Ts).^2)) >= cfg.minCommandRateRms
    [p, fitRms, ok] = fit(cfg, u, delta, s.params(1:3), false);
    s.fitRms = fitRms;
    if isfield(cfg, 'maxFullFitRms')
        ok = ok && fitRms <= cfg.maxFullFitRms;
    end
    if ok
        s.params(1:3) = p(1:3); s.valid = true;
        s.updates = s.updates + 1; s.ticksSinceUpdate = 0;
        s.pool = zeros(3, 3); s.poolCount = 0; s.lastPoolCount = -1e9;
    end
    info = struct('attempt', true, 'branch', "full", 'tried', true, 'accepted', ok, ...
        'published', ok, 'params', p(1:3), 'fitRms', fitRms, 'static', false, 'nearBound', false, 'pooled', false);
else
    [s, info] = robustUpdate(cfg, s, u, delta); info.branch = "robust";
end
end

function [s, info] = robustUpdate(cfg, s, u, delta)
% Stage-5 revision burst_robust gate; see the header.
info = burstCandidate(cfg, s, u, delta);
info.nearBound = false; info.pooled = false; info.published = false; info.static = false;
if info.accepted
    [s, pool] = robustPool(cfg, s, info.params, info.fitRms);
    info.nearBound = pool.nearBound; info.pooled = pool.pooled; info.published = pool.published;
    if info.published, return; end
end
[offset, spread, count] = staticOffset(cfg, u, delta);
if count >= cfg.minSteadySamples
    s.params(3) = min(max(offset, cfg.lower(3)), cfg.upper(3)); s.fitRms = spread;
    s.valid = true; s.updates = s.updates + 1; s.ticksSinceUpdate = 0; info.static = true;
end
end

function info = burstCandidate(cfg, s, u, delta)
% burst_info candidate test against the current (published) parameters; s is not changed.
rates = diff(u) / cfg.Ts; w = cfg.burstTicks; burst = 0;
for i = 1:numel(rates) - w + 1
    burst = max(burst, sqrt(mean(rates(i:i+w-1).^2)));
end
info = struct('attempt', true, 'burst', burst, 'tried', false, 'fitRms', NaN, 'heldRms', NaN, ...
    'improvement', NaN, 'stdWn', NaN, 'stdZeta', NaN, 'params', NaN(3, 1), 'accepted', false, ...
    'static', false);
if burst >= cfg.burstRateRms
    info.tried = true;
    [p, fitRms, ok, J, r] = fitWithJacobian(cfg, u, delta, s.params(1:3));
    [~, heldRms] = fit(cfg, u, delta, s.params(1:3), true);
    sigma2 = sum(r.^2) / max(numel(r) - 4, 1); JJ = full(J' * J);
    if rcond(JJ) > 1e-14, C = sigma2 * inv(JJ); else, C = inf(4); end %#ok<MINV>
    info.fitRms = fitRms; info.heldRms = heldRms; info.improvement = 1 - fitRms / heldRms;
    info.stdWn = sqrt(abs(C(1,1))); info.stdZeta = sqrt(abs(C(2,2))); info.params = p(1:3);
    info.accepted = ok && info.improvement >= cfg.minImprovement && ...
        info.stdWn <= cfg.maxStdWn && info.stdZeta <= cfg.maxStdZeta;
end
end

function [s, out] = robustPool(cfg, s, p, fitRms)
% Boundary rejection, 3 s pool spacing, median-of-3 publication.
out = struct('nearBound', false, 'pooled', false, 'published', false);
margin = cfg.boundaryMargin * (cfg.upper - cfg.lower);
if any(p(:) <= cfg.lower + margin | p(:) >= cfg.upper - margin)
    out.nearBound = true; return
end
if s.count - s.lastPoolCount < cfg.poolSpacingTicks, return; end
s.pool = [s.pool(:, 2:3), p(:)]; s.poolCount = min(s.poolCount + 1, 3); s.lastPoolCount = s.count;
out.pooled = true;
if s.poolCount >= 3
    s.params(1:3) = median(s.pool, 2); s.fitRms = fitRms; s.valid = true;
    s.updates = s.updates + 1; s.ticksSinceUpdate = 0; out.published = true;
end
end

function [p, fitRms, ok, J, r] = fitWithJacobian(cfg, u, delta, start)
% Full fit as in fit(...,false), also returning the Jacobian at the solution.
deltaDot0 = (delta(2) - delta(1)) / cfg.Ts;
x0 = [min(max(start, cfg.lower), cfg.upper); deltaDot0];
lb = [cfg.lower; -cfg.rate]; ub = [cfg.upper; cfg.rate];
options = optimoptions('lsqnonlin', 'Display', 'off', ...
    'Algorithm', 'trust-region-reflective', 'MaxIterations', cfg.maxIterations, ...
    'FunctionTolerance', 1e-12, 'StepTolerance', 1e-10);
residual = @(q) simulate(cfg, q(1:3), u, delta(1), q(4)) - delta(2:end);
[p, ~, r, exitflag, ~, ~, J] = lsqnonlin(residual, x0, lb, ub, options);
fitRms = sqrt(mean(r.^2));
ok = exitflag > 0 && all(isfinite(p)) && fitRms <= cfg.maxFitRms;
end

function [offset, spread, count] = staticOffset(cfg, u, delta)
% delta(k+1) ends the interval in which u(k) was applied.
steady = [false; abs(diff(u)) <= cfg.steadyStep & abs(diff(delta(2:end))) <= cfg.steadyStep];
residual = delta(2:end) - u;
residual = residual(steady); count = numel(residual);
offset = NaN; spread = NaN;
if count > 0
    offset = median(residual); spread = median(abs(residual - offset));
end
end

function out = simulate(cfg, p, u, delta0, deltaDot0)
% Semi-implicit Euler on a Ts/substeps grid; angle at every tick end.
wn = p(1); zeta = p(2); offset = p(3);
h = cfg.Ts / cfg.substeps; d = delta0; w = deltaDot0;
out = zeros(numel(u), 1);
for k = 1:numel(u)
    for j = 1:cfg.substeps
        acc = wn^2 * (u(k) + offset - d) - 2 * zeta * wn * w;
        if (w >= cfg.rate && acc > 0) || (w <= -cfg.rate && acc < 0), acc = 0; end
        w = min(max(w + h * acc, -cfg.rate), cfg.rate);
        d = d + h * w;
        if d > cfg.angleMax, d = cfg.angleMax; w = min(w, 0); end
        if d < -cfg.angleMax, d = -cfg.angleMax; w = max(w, 0); end
    end
    out(k) = d;
end
end
