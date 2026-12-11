function [zPred, meta, rollout] = mhe_window_measurements(z, win, nom, scfg)
%MHE_WINDOW_MEASUREMENTS Predicted raw sensor stream over one MHE window.
%
% z = [x0(8); rho(4); d(nd)] with rho the NORMALIZED parameter deviation
%     rho = D^-1 (theta - theta0), D = diag(|theta0|), and nd = 2 or 3.
%
% win fields:
%   tStart, dtIntegrate
%   events(k).name       channel name
%   events(k).t          tSample of the event (state is predicted HERE)
%   events(k).tAvail     availability time (causality only)
%   events(k).sampleId   provenance id from the G07 history interface
%   events(k).components indices of the channel vector actually used
%   steerHistory         .t, .u, .sourceId -- a NUMERIC ZOH command record
%   totalComponents      declared residual row count
%
% RAW asynchronous residuals are used deliberately. Under the G07
% declaration the raw channels are independent, so R_raw is block diagonal
% and the rotation plus lever arm live in h(x) and its Jacobian. The
% synchronized derived quantities carry R_derived = G R_raw G', a function
% of the SAME raw noise, so using both residual sets would count the same
% information twice.
%
% Baseline measurement set: gnss(5) + gyro r(1) + steer(1) = 7 components
% per synchronized decade. Accelerometers are excluded from the baseline
% and enter only through the declared marginal-information ablation; the
% motor channel is not used at all. Component selection is explicit, so an
% imu event contributes r ONLY and never silently drags ax, ay in.
%
% Every event is predicted at the state corresponding to its OWN tSample.
% tAvail decides whether the sample is causally usable in the window; it
% never shifts the state at which the sample is predicted.

nd = numel(z) - 12;
if nd < 2
    error('PFCS:G09AWindow:NuisanceSize', ...
        'z must carry at least [x0(8); rho(4); d(2)].');
end
x = z(1:8);
rho = z(9:12);
d = z(13:end);
theta = nom.theta0 + diag(abs(nom.theta0)) * rho;

validateSteerHistory(win.steerHistory);
validateWindowCausality(win);

nEvent = numel(win.events);
zPred = zeros(win.totalComponents, 1);
meta.channel = strings(nEvent, 1);
meta.rowStart = zeros(nEvent, 1);
meta.rowCount = zeros(nEvent, 1);
meta.components = cell(nEvent, 1);
meta.sampleId = zeros(nEvent, 1);
rollout.eventStates = zeros(8, nEvent);
rollout.eventTimes = zeros(nEvent, 1);

t = win.tStart;
row = 0;
for k = 1:nEvent
    tEvent = win.events(k).t;
    x = advanceState(x, t, tEvent, win, theta, d, nom);
    t = tEvent;
    rollout.eventStates(:, k) = x;
    rollout.eventTimes(k) = tEvent;

    truth = stateToObservableStruct(x, t, win, theta, d, nom);
    full = sensor_measurement_model(truth, scfg, win.events(k).name);
    comp = win.events(k).components(:);
    value = full(comp);
    n = numel(value);

    zPred(row + 1:row + n) = value;
    meta.channel(k) = win.events(k).name;
    meta.rowStart(k) = row + 1;
    meta.rowCount(k) = n;
    meta.components{k} = comp;
    meta.sampleId(k) = win.events(k).sampleId;
    row = row + n;
end

% The estimator output belongs to the current controller tick, not the
% last sensor sample. Continue the same causal ZOH rollout to tTick.
x = advanceState(x, t, win.tTick, win, theta, d, nom);
rollout.xTick = x;
rollout.tTick = win.tTick;
rollout.theta = theta;
rollout.disturbance = d;

if row ~= win.totalComponents
    error('PFCS:G09AWindow:RowCount', ...
        'Predicted %d measurement rows but the window declares %d.', ...
        row, win.totalComponents);
end

function x = advanceState(x, tStart, tEnd, win, theta, d, nom)
% Repeated sensor events legitimately share a sample time. Floating-point
% integration may also finish a few ulps beyond the nominal event time.
% Treat those zero-duration transitions exactly as holds; a real ordering
% reversal remains an error.
tol = 1e-12 * max([1, abs(tStart), abs(tEnd)]);
if tEnd < tStart - tol
    error('PFCS:G09AWindow:EventOrder', ...
        'Measurement events are not in nondecreasing time order.');
end
if tEnd <= tStart + tol
    return;
end
x = mhe_state_propagate(x, tStart, tEnd, win.steerHistory, theta, d, ...
    nom, win.dtIntegrate);
end
end

function validateWindowCausality(win)
% Re-verify causality on the window actually handed in. mhe_window_build
% checks it at construction, but a window is a plain struct: it can be
% edited afterwards, and a tampered tAvail must not slip through simply
% because the builder was satisfied earlier.
if ~isfield(win, 'tTick') || ~isfield(win, 'events')
    error('PFCS:G09AWindow:Malformed', ...
        'win must carry tTick and events.');
end
tAvail = [win.events.tAvail];
tSample = [win.events.t];
if any(~isfinite(tAvail)) || any(~isfinite(tSample))
    error('PFCS:G09AWindow:NonFinite', ...
        'A window event carries a non-finite time stamp.');
end
if any(tAvail > win.tTick + 1e-12)
    error('PFCS:G09AWindow:Causality', ...
        ['A window event has tAvail beyond the tick: the sample had not ' ...
        'arrived and must not enter the prediction.']);
end
% A sample can never become available before it was taken. Checking only
% the tick bound would let a tampered tAvail through in the one direction
% the builder happens to catch and this function did not.
if any(tAvail < tSample - 1e-12)
    error('PFCS:G09AWindow:Availability', ...
        'A window event reports tAvail earlier than its tSample.');
end
if any(tSample < win.tStart - 1e-12) || any(tSample > win.tTick + 1e-12)
    error('PFCS:G09AWindow:Horizon', ...
        'A window event lies outside [tStart, tTick].');
end
end

function validateSteerHistory(history)
% The command driving the window must be a recorded numeric ZOH history with
% a declared provenance. An arbitrary function handle is rejected: a handle
% can close over Truth and would silently break the isolation the whole
% study depends on.
if ~isstruct(history) || ~isfield(history, 't') || ...
        ~isfield(history, 'u') || ~isfield(history, 'sourceId')
    error('PFCS:G09AWindow:SteerHistory', ...
        'win.steerHistory must be a struct with t, u and sourceId.');
end
if isa(history.u, 'function_handle') || isa(history.t, 'function_handle')
    error('PFCS:G09AWindow:SteerHandle', ...
        'The steer command must be numeric, not a function handle.');
end
if numel(history.t) ~= numel(history.u)
    error('PFCS:G09AWindow:SteerLength', ...
        'steerHistory.t and steerHistory.u must have equal length.');
end
if any(diff(history.t(:)) <= 0)
    error('PFCS:G09AWindow:SteerOrder', ...
        'steerHistory.t must be strictly increasing.');
end
allowed = ["COMMAND_LOG_APPLIED_ZOH", "DECLARED_SYNTHETIC_PROFILE", ...
    "STEER_MEASUREMENT_CAUSAL_ZOH"];
if ~any(string(history.sourceId) == allowed)
    error('PFCS:G09AWindow:SteerSource', ...
        'steerHistory.sourceId "%s" is not a declared non-Truth source.', ...
        string(history.sourceId));
end
end

function u = steerAt(history, t)
% Zero-order hold on the recorded command, matching how the command is
% actually applied to the Plant. A time before the first recorded command is
% an error, not an occasion to reach forward: back-filling from the first
% FUTURE command would let a command that had not been issued yet drive the
% past.
idx = find(history.t(:) <= t + 1e-12, 1, 'last');
if isempty(idx)
    error('PFCS:G09AWindow:SteerUnderrun', ...
        ['Requested command at t = %.9g s, before the first recorded ' ...
        'command at %.9g s.'], t, history.t(1));
end
u = history.u(idx);
end

function obs = stateToObservableStruct(x, t, win, theta, d, nom)
% sensor_measurement_model consumes a truth-shaped struct, but nothing here
% is Truth: every field is produced by the estimation model. cgFromRear is
% set to the STRUCTURAL reference station, so the antenna lever arm the
% measurement map computes is the constant 3.20 - 1.40 = 1.80 m.
obs.X = x(1);
obs.Y = x(2);
obs.psi = x(3);
obs.vx = x(4);
obs.vy = x(5);
obs.r = x(6);
obs.delta = x(7);
obs.cgFromRear = nom.xRef;
dx = mhe_model_rhs(x, steerAt(win.steerHistory, t), theta, d, nom);
obs.ax = dx(4) - x(5) * x(6);
obs.ay = dx(5) + x(4) * x(6);
obs.omegaMot = 0;   % motor channel is never used for identification
end
