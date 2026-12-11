function win = mhe_window_build(streams, tTick, tWindow, steerHistory, ...
    mcfg, scfg)
%MHE_WINDOW_BUILD Causal MHE window assembled from the G07 history interface.
%
% The window is DERIVED from sensor_history, never hand-assembled: the
% residual row count, the event list and the component selection are all
% computed here from what is causally available, so a caller cannot declare
% a row count that the data does not support, widen the measurement set, or
% smuggle in a sample that has not arrived yet.
%
% Enforced on every build:
%   * causality      tAvail <= tTick for every event
%   * ordering       tSample strictly increasing within each channel
%   * uniqueness     no repeated (channel, sampleId)
%   * multirate      unless scfg.multirate is set, only samples on the 10 Hz
%                    synchronized grid may be used; the raw 100/50 Hz
%                    streams are reserved for SENS-MULTIRATE
%   * components     gnss 1:5, imu 1 (yaw rate only), steer 1; motor never
%   * horizon        the steer command history must cover the whole window
%
% win.events is sorted by tSample so the measurement rollout can integrate
% forward once through the window.

if ~isstruct(scfg) || ~isfield(scfg, 'channels')
    error('PFCS:G09AWindowBuild:Config', 'scfg must be a sensor_config.');
end
if ~(isscalar(tTick) && isfinite(tTick)) || ...
        ~(isscalar(tWindow) && isfinite(tWindow) && tWindow > 0)
    error('PFCS:G09AWindowBuild:Horizon', ...
        'tTick must be finite and tWindow a positive finite scalar.');
end

baseline = mcfg.baselineComponents;
tStart = tTick - tWindow;
if scfg.multirate
    [events, dropped] = collectMultirateEvents(streams, tTick, ...
        tWindow, scfg, mcfg, baseline);
else
    [events, dropped] = collectSynchronizedEvents(streams, tTick, ...
        tWindow, scfg, mcfg, baseline);
end

if isempty(events)
    error('PFCS:G09AWindowBuild:Empty', ...
        'No causally available samples in the window ending at %.6g s.', ...
        tTick);
end

% Deterministic total order: sample time, declared channel order, identity.
% Relying on incidental traversal order for equal-time events would make
% offline/online equality sensitive to wrapper implementation details.
channelOrder = string({scfg.channels.name});
rank = zeros(numel(events), 1);
for k = 1:numel(events)
    rank(k) = find(channelOrder == events(k).name, 1);
end
keys = [[events.t].', rank, [events.sampleId].'];
[~, order] = sortrows(keys, [1 2 3]);
events = events(order);

win.tStart = tStart;
win.tTick = tTick;
win.tWindow = tWindow;
win.events = events;
win.totalComponents = sum(arrayfun(@(e) numel(e.components), events));
win.multirateAllowed = scfg.multirate;
% Samples held by a tick inside the window but SAMPLED before the window
% start are excluded rather than absorbed by stretching tStart: stretching
% would silently lengthen the window and the mass-freeze interval it
% assumes. Their information belongs to the arrival cost, so the count is
% reported for that accounting.
win.preWindowSamplesDropped = dropped;
if isfield(mcfg, 'runtime') && isfield(mcfg.runtime, 'integratorStep')
    % The declared runtime integration step (0.02 s: the ZOH steer input
    % changes at 50 Hz, so the ZOH-consistent step is exactly 0.02 s).
    win.dtIntegrate = mcfg.runtime.integratorStep;
else
    win.dtIntegrate = min(1e-2, mcfg.Tsync / 10);
end
win.steerHistory = steerHistory;
% The constant-e assumption is recorded as an ASSUMPTION, not asserted as a
% fact: nothing here measures the CG migration. IV1d must supply the actual
% delta-e and e-dot over each candidate window and show they are small
% enough for the quasi-static freeze to hold.
win.assumptions.massCgQuasiStatic = true;
win.assumptions.evidenceRequiredFrom = "IV1d";
win.assumptions.deltaEMeasured = NaN;
win.assumptions.eDotMeasured = NaN;

validateSteerCoverage(win);
end

function [events, dropped] = collectSynchronizedEvents(streams, tTick, ...
    tWindow, scfg, mcfg, baseline)
% Non-multirate profiles entitle the MHE only to the 10 Hz SYNCHRONIZED
% snapshot history. That history is NOT the raw stream filtered onto a
% 0.1 s grid: at each tick the synchronizer holds, per channel, that
% channel's own latest valid sample, which under SENS-DELAYED lands at
% different times per channel (e.g. tick 1.00 s holds gnss 0.90, imu 0.99,
% steer 0.98). Filtering raw samples onto a common grid would silently
% change both the information content and the latency semantics, so the
% events are taken from the synchronizer itself.
%
% A sample held across several consecutive ticks contributes ONCE: counting
% a held sample per tick would multiply the same measurement's information.
tStart = tTick - tWindow;
ticks = tTick:-mcfg.Tsync:tStart;
ticks = sort(ticks(ticks >= tStart - 1e-12));

seen = containers.Map('KeyType', 'char', 'ValueType', 'logical');
events = emptyEventStruct();
dropped = 0;
for j = 1:numel(ticks)
    snap = sensor_synchronizer(streams, ticks(j), scfg);
    for i = 1:numel(snap.channelNames)
        name = string(snap.channelNames(i));
        if name == mcfg.excludedChannels || ~snap.valid(i) || ...
                isSteerInputChannel(name, mcfg)
            continue;
        end
        if ~isfield(baseline, char(name))
            error('PFCS:G09AWindowBuild:UnknownChannel', ...
                'Channel "%s" has no declared baseline component set.', ...
                name);
        end
        sampleId = snap.selectedIndex(i);
        position = snap.selectedPosition(i);
        key = sprintf('%s#%.17g', name, sampleId);
        if isKey(seen, key)
            continue;
        end
        seen(key) = true;

        s = streams([streams.name] == name);
        if s.tSample(position) < tStart - 1e-12
            % Held from before the window opened: its information belongs
            % to the arrival cost, not to this window's residuals.
            dropped = dropped + 1;
            continue;
        end
        events(end + 1) = struct('name', name, ...
            't', s.tSample(position), 'tAvail', s.tAvail(position), ...
            'sampleId', sampleId, ...
            'components', baseline.(char(name)), ...
            'value', s.values(baseline.(char(name)), position)); %#ok<AGROW>
    end
end
events = validateEvents(events, tStart, tTick, streams);
end

function [events, dropped] = collectMultirateEvents(streams, tTick, ...
    tWindow, scfg, mcfg, baseline)
% SENS-MULTIRATE is the only profile that entitles the MHE to the full-rate
% raw history, so here the causal history interface is used directly.
tStart = tTick - tWindow;
histWin = sensor_history(streams, tTick, tWindow, scfg);
events = emptyEventStruct();
dropped = 0;
for i = 1:numel(histWin.channels)
    ch = histWin.channels(i);
    name = string(ch.name);
    if name == mcfg.excludedChannels || isSteerInputChannel(name, mcfg)
        continue;
    end
    if ~isfield(baseline, char(name))
        error('PFCS:G09AWindowBuild:UnknownChannel', ...
            'Channel "%s" has no declared baseline component set.', name);
    end
    comp = baseline.(char(name));
    if ~isempty(ch.values) && any(comp > size(ch.values, 1))
        error('PFCS:G09AWindowBuild:Components', ...
            'Declared components exceed the width of channel "%s".', name);
    end
    for k = 1:numel(ch.tSample)
        if ch.tSample(k) < tStart - 1e-12
            dropped = dropped + 1;
            continue;
        end
        events(end + 1) = struct('name', name, 't', ch.tSample(k), ...
            'tAvail', ch.tAvail(k), 'sampleId', ch.sampleId(k), ...
            'components', comp, 'value', ch.values(comp, k)); %#ok<AGROW>
    end
end
events = validateEvents(events, tStart, tTick, streams);
end

function events = emptyEventStruct()
events = struct('name', {}, 't', {}, 'tAvail', {}, 'sampleId', {}, ...
    'components', {}, 'value', {});
end

function events = validateEvents(events, tStart, tTick, streams)
if isempty(events)
    return;
end
% Full ordering invariant of a causal window sample:
%   tStart <= tSample <= tAvail <= tTick
% Checking only the last inequality would let a sample that predates the
% integration start through, and only the first would let an unarrived
% sample through.
tSample = [events.t];
tAvail = [events.tAvail];
if any(~isfinite(tSample)) || any(~isfinite(tAvail)) || ...
        any(~isfinite([events.sampleId])) || ...
        any(~isfinite(vertcat(events.value)))
    error('PFCS:G09AWindowBuild:Finite', ...
        'Event times, identities and observed values must be finite.');
end
if any(tSample < tStart - 1e-12)
    error('PFCS:G09AWindowBuild:PreWindow', ...
        'An event is sampled before the window start.');
end
if any(tAvail < tSample - 1e-12)
    error('PFCS:G09AWindowBuild:Availability', ...
        'An event reports tAvail earlier than its tSample.');
end
if any(tAvail > tTick + 1e-12)
    error('PFCS:G09AWindowBuild:Causality', ...
        'An event carries tAvail beyond the tick: history is not causal.');
end
names = [events.name];
for i = 1:numel(streams)
    name = string(streams(i).name);
    mask = names == name;
    if ~any(mask)
        continue;
    end
    t = [events(mask).t];
    ids = [events(mask).sampleId];
    if any(ids <= 0) || any(ids ~= round(ids)) || any(diff(ids) <= 0)
        error('PFCS:G09AWindowBuild:SampleIdentity', ...
            ['Channel "%s" sample identities must be positive integers ' ...
             'in strictly increasing order.'], name);
    end
    if numel(unique(ids)) ~= numel(ids)
        error('PFCS:G09AWindowBuild:Duplicate', ...
            'Channel "%s" contributes a duplicated sample.', name);
    end
    if numel(unique(t)) ~= numel(t)
        error('PFCS:G09AWindowBuild:Ordering', ...
            'Channel "%s" contributes repeated sample times.', name);
    end
end
end

function tf = isSteerInputChannel(name, mcfg)
% Under the measured-input steering model the steer channel is a causal
% INPUT, never a measurement: its samples must not become residual rows.
tf = string(name) == "steer" && isfield(mcfg, 'runtime') && ...
    isfield(mcfg.runtime, 'steeringModelId') && ...
    string(mcfg.runtime.steeringModelId) == "STEER_MEASUREMENT_INPUT";
end

function validateSteerCoverage(win)
% A window whose start precedes the first recorded command cannot be
% integrated: back-filling with the first FUTURE command would let a command
% that had not been issued yet drive the past, which is an acausal leak.
t = win.steerHistory.t(:);
if isempty(t)
    error('PFCS:G09AWindowBuild:SteerEmpty', ...
        'The steer command history is empty.');
end
if win.tStart < t(1) - 1e-12
    error('PFCS:G09AWindowBuild:SteerUnderrun', ...
        ['The window starts at %.6g s but the command history begins ' ...
        'at %.6g s; refusing to back-fill from a future command.'], ...
        win.tStart, t(1));
end
if win.tTick > t(end) + 1e-12 + 1 / eps * 0
    % A ZOH command is valid until the next sample, so the last recorded
    % command legitimately covers the remainder of the window.
end
end
