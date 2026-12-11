function [value, statsOut] = controller_qp_snapshot_log(action, payload)
%CONTROLLER_QP_SNAPSHOT_LOG Two-phase audit-only QP snapshot recorder.
%
% This persistent store is enabled only by run_g08_controller_audit. Every
% Level-2 S-Function Outputs evaluation stages either a qualified snapshot
% or a tombstone. Update commits only the final staged evaluation at a
% physical controller tick. This mirrors the controller's pending-DWork
% semantics and prevents a provisional failed Outputs evaluation from
% surviving when Simulink evaluates the same tick again successfully.
%
%   controller_qp_snapshot_log("reset", context)
%   controller_qp_snapshot_log("stage", stagedRecord)
%   controller_qp_snapshot_log("commit")
%   controller_qp_snapshot_log("flush")
%   [snapshots, stats] = controller_qp_snapshot_log("get")
%
% The recorder only copies data after the controller timing has stopped. It
% never changes QP inputs, controller memory, solver options or commands.

persistent snapshots pending context stats
if isempty(snapshots)
    snapshots = cell(0, 1);
end
if isempty(context)
    context = struct();
end
if isempty(stats)
    stats = emptyStats();
end

if nargin < 1 || ~(ischar(action) || ...
        (isstring(action) && isscalar(action)))
    error('PFCS:G08Snapshot:Action', ...
        'Snapshot action must be a character vector or string scalar.');
end

switch lower(string(action))
    case "reset"
        snapshots = cell(0, 1);
        pending = [];
        stats = emptyStats();
        if nargin >= 2 && ~isempty(payload)
            if ~isstruct(payload) || ~isscalar(payload)
                error('PFCS:G08Snapshot:Context', ...
                    'Snapshot reset context must be a scalar struct.');
            end
            context = payload;
        else
            context = struct();
        end
        value = snapshots;

    case "stage"
        if nargin < 2 || ~isstruct(payload) || ...
                ~isfield(payload, 'time') || ...
                ~isscalar(payload.time) || ~isfinite(payload.time) || ...
                ~isfield(payload, 'tick') || ...
                ~isscalar(payload.tick) || ~isfinite(payload.tick) || ...
                ~isfield(payload, 'qualified') || ...
                ~isscalar(payload.qualified)
            error('PFCS:G08Snapshot:Payload', ...
                ['A staged record must contain finite scalar time/tick ' ...
                'and a scalar qualified flag.']);
        end
        stats.outputCallCount = stats.outputCallCount + 1;
        if ~isempty(pending)
            if pending.tick == payload.tick
                stats.overwriteCount = stats.overwriteCount + 1;
            else
                % Defensive rollover: a normal discrete hit invokes Update
                % before the next tick. If a solver configuration omits that
                % callback, preserve the previous final staged evaluation.
                [snapshots, stats] = commitPending( ...
                    snapshots, pending, context, stats, "rollover");
            end
        end
        payload.qualified = logical(payload.qualified);
        pending = payload;
        value = pending;

    case "commit"
        stats.commitCallCount = stats.commitCallCount + 1;
        [snapshots, stats] = commitPending( ...
            snapshots, pending, context, stats, "update");
        pending = [];
        value = snapshots;

    case "flush"
        stats.flushCallCount = stats.flushCallCount + 1;
        [snapshots, stats] = commitPending( ...
            snapshots, pending, context, stats, "terminate");
        pending = [];
        value = snapshots;

    case "get"
        value = snapshots;

    otherwise
        error('PFCS:G08Snapshot:UnknownAction', ...
            'Unknown snapshot action "%s".', string(action));
end
statsOut = stats;
end

function stats = emptyStats()
stats.outputCallCount = 0;
stats.overwriteCount = 0;
stats.commitCallCount = 0;
stats.flushCallCount = 0;
stats.committedCount = 0;
stats.tombstoneCount = 0;
stats.rolloverCount = 0;
end

function [snapshots, stats] = commitPending( ...
        snapshots, pending, context, stats, source)
if isempty(pending)
    return;
end
if source == "rollover"
    stats.rolloverCount = stats.rolloverCount + 1;
end
if ~pending.qualified
    stats.tombstoneCount = stats.tombstoneCount + 1;
    return;
end

record = pending.snapshot;
record.schemaVersion = 1;
record.time = pending.time;
record.tick = pending.tick;
record.commitSource = source;
contextFields = fieldnames(context);
for i = 1:numel(contextFields)
    record.(contextFields{i}) = context.(contextFields{i});
end

if ~isempty(snapshots) && snapshots{end}.tick == record.tick
    snapshots{end} = record;
else
    snapshots{end + 1, 1} = record;
    stats.committedCount = stats.committedCount + 1;
end
end
