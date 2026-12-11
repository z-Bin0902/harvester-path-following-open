function arrival = mhe_arrival_init(win, mcfg, scfg)
%MHE_ARRIVAL_INIT Measurement-only deterministic first-window seed.
%
% This function never accepts a Plant/Truth object.  The earliest GNSS,
% gyro and steering measurements in the causal window form an optimization
% seed at tStart.  initialized remains false, so that seed is NOT also
% inserted as an arrival residual and double-counted with the same window.

if ~isstruct(win) || ~isfield(win, 'events') || ...
        ~isfield(win, 'tStart') || isempty(win.events)
    error('PFCS:MHEArrivalInit:Window', ...
        'A nonempty causal MHE window is required.');
end
r = mcfg.runtime;
gnss = firstEvent(win.events, "gnss", 1:5);
imu = firstEvent(win.events, "imu", 1);
% The steering channel is only a measurement under the 8-state models;
% under the measured-input model it is the causal input and the seed has no
% steering states to fill.
inputSteeringModel = isfield(mcfg, 'runtime') && ...
    isfield(mcfg.runtime, 'steeringModelId') && ...
    string(mcfg.runtime.steeringModelId) == "STEER_MEASUREMENT_INPUT";

psi = gnss.value(3);
c = cos(psi); s = sin(psi);
leverX = scfg.antennaX - mcfg.xRef;
leverY = scfg.antennaY;
XrefAtGnss = gnss.value(1) - leverX*c + leverY*s;
YrefAtGnss = gnss.value(2) - leverX*s - leverY*c;
vxA = c*gnss.value(4) + s*gnss.value(5);
vyA = -s*gnss.value(4) + c*gnss.value(5);
yawRate = imu.value(1);
vx = vxA + yawRate*leverY;
vy = vyA - yawRate*leverX;

% Back-project the measured structural velocity only to initialize the
% window-start pose.  This is a numerical seed, not a measurement update.
dt = gnss.t - win.tStart;
Xref = XrefAtGnss - dt*(vx*c - vy*s);
Yref = YrefAtGnss - dt*(vx*s + vy*c);
psiStart = psi - dt*yawRate;
% Under the measured-input steering model there are no steering states:
% the seed is the six body states only.  The 8-state models seed delta from
% the first causal steering measurement.
if inputSteeringModel
    x = [Xref; Yref; psiStart; vx; vy; yawRate];
else
    steer = firstEvent(win.events, "steer", 1);
    delta = steer.value(1) / scfg.steerGainApplied;
    x = [Xref; Yref; psiStart; vx; vy; yawRate; delta; 0];
end
x = max(r.xLower(:), min(r.xUpper(:), x));

arrival.initialized = false;
arrival.t = win.tStart;
arrival.x = x;
arrival.xVariance = max(r.arrivalSigmaX(:).^2, r.covarianceFloor);
arrival.rho = zeros(4, 1);
arrival.rhoVariance = max(r.arrivalSigmaParameter(:).^2, ...
    r.covarianceFloor);
arrival.d = zeros(mcfg.nuisanceCount, 1);
arrival.dVariance = max(r.arrivalSigmaDisturbance(:).^2, ...
    r.covarianceFloor);
arrival.parameterGateStreak = 0;
arrival.source = "CAUSAL_WINDOW_MEASUREMENT_SEED_NOT_ARRIVAL_RESIDUAL";
end

function event = firstEvent(events, name, requiredComponents)
mask = string({events.name}) == name;
candidate = events(mask);
if isempty(candidate)
    error('PFCS:MHEArrivalInit:MissingChannel', ...
        'Cannot initialize without a causal "%s" measurement.', name);
end
[~, order] = sort([candidate.t]);
candidate = candidate(order);
event = [];
for i = 1:numel(candidate)
    [found, location] = ismember(requiredComponents, ...
        candidate(i).components(:).');
    if all(found)
        event = candidate(i);
        event.value = candidate(i).value(location);
        break;
    end
end
if isempty(event) || any(~isfinite(event.value(:)))
    error('PFCS:MHEArrivalInit:MissingComponents', ...
        'Channel "%s" lacks finite initialization components.', name);
end
end
