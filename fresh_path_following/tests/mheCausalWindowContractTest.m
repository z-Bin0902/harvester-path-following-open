classdef mheCausalWindowContractTest < matlab.unittest.TestCase
    %MHECAUSALWINDOWCONTRACTTEST Independent causal-window contract tests.

    methods (TestClassSetup)
        function addSourceDirectory(testCase)
            projectRoot = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, 'src')));
        end
    end

    methods (Test)
        function unarrivedLegalEventsAreNeverUsable(testCase)
            scfg = sensor_config("SENS-MULTIRATE");
            streams = multirateFixture(scfg);
            [mcfg, steerHistory] = windowFixture();

            win = mhe_window_build(streams, 1.0, 0.5, steerHistory, ...
                mcfg, scfg);
            oracle = manualCausalOracle(streams, 1.0, 0.5, mcfg);

            testCase.verifyEqual(eventSignature(win.events), oracle);
            testCase.verifyFalse(any([win.events.tAvail] > 1.0));
            % These are valid events (tSample <= tAvail) but have not
            % arrived at tTick=1.0, so none may enter the window.
            testCase.verifyFalse(any(ismember([win.events.sampleId], ...
                [109, 309])));
        end

        function futureTailCannotChangeCurrentWindow(testCase)
            scfg = sensor_config("SENS-MULTIRATE");
            streams = multirateFixture(scfg);
            [mcfg, steerHistory] = windowFixture();
            original = mhe_window_build(streams, 1.0, 0.5, ...
                steerHistory, mcfg, scfg);

            tailed = appendFutureTail(streams);
            withTail = mhe_window_build(tailed, 1.0, 0.5, ...
                steerHistory, mcfg, scfg);

            testCase.verifyEqual(eventSignature(withTail.events), ...
                eventSignature(original.events));
            testCase.verifyEqual(eventSignature(withTail.events), ...
                manualCausalOracle(tailed, 1.0, 0.5, mcfg));
        end

        function noncontiguousSourceIdentityIsPreserved(testCase)
            scfg = sensor_config("SENS-MULTIRATE");
            streams = multirateFixture(scfg);
            [mcfg, steerHistory] = windowFixture();

            win = mhe_window_build(streams, 1.0, 0.5, steerHistory, ...
                mcfg, scfg);
            gnssEvents = win.events([win.events.name] == "gnss");

            testCase.verifyEqual([gnssEvents.sampleId], [101, 105]);
            testCase.verifyNotEqual([gnssEvents.sampleId], 1:2, ...
                'The window must retain source identities, not positions.');
        end

        function heldSamplesAreDeduplicatedBySourceIdentity(testCase)
            scfg = sensor_config("SENS-DELAYED");
            [streams, expectedIds] = heldSampleFixture(scfg);
            [mcfg, steerHistory] = windowFixture(0.2);

            snap = sensor_synchronizer(streams, 0.5, scfg);
            win = mhe_window_build(streams, 0.5, 0.3, steerHistory, ...
                mcfg, scfg);

            testCase.verifyEqual(snap.selectedIndex, expectedIds);
            testCase.verifyEqual(snap.selectedPosition, ones(1, 4));
            testCase.verifyEqual(sort([win.events.sampleId]), ...
                sort(expectedIds(1:3)));
            testCase.verifyEqual(numel(win.events), 3, ...
                ['The same held GNSS/IMU/steer samples appear at several ' ...
                 'sync ticks but each physical measurement counts once.']);
        end

        function nonMultirateProfileRejectsRawHistory(testCase)
            scfg = sensor_config("SENS-DELAYED");
            streams = heldSampleFixture(scfg);

            testCase.verifyError( ...
                @() sensor_history(streams, 0.5, 0.3, scfg), ...
                'PFCS:G07SensorHistory:InformationSet');
        end
    end
end

function [mcfg, steerHistory] = windowFixture(tStart)
if nargin < 1
    tStart = 0.5;
end
mcfg.Tsync = 0.1;
mcfg.baselineComponents = struct( ...
    'gnss', 1:5, 'imu', 1, 'steer', 1);
mcfg.excludedChannels = "motor";
steerHistory = struct('t', [tStart; 1.2], 'u', [0; 0], ...
    'source', "synthetic-applied-command");
end

function streams = multirateFixture(scfg)
times = { ...
    [0.50, 0.70, 0.99], ...
    [0.55, 0.75, 0.95], ...
    [0.60, 0.80, 0.99], ...
    [0.60, 0.80, 0.99]};
ids = { ...
    [101, 105, 109], ...
    [201, 207, 211], ...
    [301, 305, 309], ...
    [401, 405, 409]};
streams = emptyStreams(scfg);
for channelIndex = 1:4
    sampleTimes = times{channelIndex};
    streams(channelIndex).tSample = sampleTimes;
    streams(channelIndex).tAvail = sampleTimes + ...
        scfg.channels(channelIndex).delay;
    streams(channelIndex).sampleId = ids{channelIndex};
    streams(channelIndex).values = deterministicValues( ...
        scfg.channels(channelIndex).dim, ids{channelIndex});
end
% Force two explicitly legal-but-unarrived records. Their availability is
% later than the current tick, while still later than their sample time.
streams(1).tAvail(end) = 1.07;
streams(3).tAvail(end) = 1.03;
end

function [streams, ids] = heldSampleFixture(scfg)
ids = [401, 701, 901, 1101];
streams = emptyStreams(scfg);
for channelIndex = 1:4
    streams(channelIndex).tSample = 0.2;
    streams(channelIndex).tAvail = 0.2;
    streams(channelIndex).sampleId = ids(channelIndex);
    streams(channelIndex).values = deterministicValues( ...
        scfg.channels(channelIndex).dim, ids(channelIndex));
    streams(channelIndex).ageMax = 10;
end
end

function streams = emptyStreams(scfg)
streams = repmat(struct('name', "", 'tSample', [], 'tAvail', [], ...
    'sampleId', [], 'values', [], 'rate', 0, 'delay', 0, ...
    'ageMax', 0), 4, 1);
for channelIndex = 1:4
    channel = scfg.channels(channelIndex);
    streams(channelIndex).name = string(channel.name);
    streams(channelIndex).rate = channel.rate;
    streams(channelIndex).delay = channel.delay;
    streams(channelIndex).ageMax = channel.ageMax;
end
end

function values = deterministicValues(dimension, sampleIds)
values = zeros(dimension, numel(sampleIds));
for sampleIndex = 1:numel(sampleIds)
    values(:, sampleIndex) = sampleIds(sampleIndex) + (1:dimension).' / 100;
end
end

function tailed = appendFutureTail(streams)
tailed = streams;
for channelIndex = 1:numel(streams)
    futureId = streams(channelIndex).sampleId(end) + 1000;
    futureTime = 1.1 + 0.01 * channelIndex;
    tailed(channelIndex).sampleId(end + 1) = futureId;
    tailed(channelIndex).tSample(end + 1) = futureTime;
    tailed(channelIndex).tAvail(end + 1) = futureTime + ...
        streams(channelIndex).delay;
    tailed(channelIndex).values(:, end + 1) = deterministicValues( ...
        size(streams(channelIndex).values, 1), futureId);
end
end

function signature = manualCausalOracle(streams, tTick, tWindow, mcfg)
% This oracle deliberately does not call sensor_history, sensor_synchronizer
% or any MHE window helper. It applies the published inequalities directly.
tStart = tTick - tWindow;
records = struct('name', {}, 't', {}, 'tAvail', {}, 'sampleId', {}, ...
    'value', {});
for channelIndex = 1:numel(streams)
    stream = streams(channelIndex);
    name = string(stream.name);
    if name == mcfg.excludedChannels
        continue;
    end
    components = mcfg.baselineComponents.(char(name));
    for sampleIndex = 1:numel(stream.tSample)
        if stream.tSample(sampleIndex) >= tStart - 1e-12 && ...
                stream.tSample(sampleIndex) <= ...
                    stream.tAvail(sampleIndex) + 1e-12 && ...
                stream.tAvail(sampleIndex) <= tTick + 1e-12
            records(end + 1) = struct( ...
                'name', name, ...
                't', stream.tSample(sampleIndex), ...
                'tAvail', stream.tAvail(sampleIndex), ...
                'sampleId', stream.sampleId(sampleIndex), ...
                'value', stream.values(components, sampleIndex)); %#ok<AGROW>
        end
    end
end
if isempty(records)
    signature = strings(0, 1);
    return;
end
[~, order] = sort([records.t]);
records = records(order);
signature = strings(numel(records), 1);
for recordIndex = 1:numel(records)
    record = records(recordIndex);
    signature(recordIndex) = sprintf('%s|%.17g|%.17g|%.17g|%s', ...
        record.name, record.t, record.tAvail, record.sampleId, ...
        mat2str(record.value(:).', 17));
end
end

function signature = eventSignature(events)
signature = strings(numel(events), 1);
for eventIndex = 1:numel(events)
    event = events(eventIndex);
    signature(eventIndex) = sprintf('%s|%.17g|%.17g|%.17g|%s', ...
        event.name, event.t, event.tAvail, event.sampleId, ...
        mat2str(event.value(:).', 17));
end
end
