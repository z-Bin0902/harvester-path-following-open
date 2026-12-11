function syncValues = sensor_synchronizer_rebuild(streams, tSync, scfg)
%SENSOR_SYNCHRONIZER_REBUILD Rebuild the controller-visible sync log.
%
%   syncValues = SENSOR_SYNCHRONIZER_REBUILD(streams, tSync, scfg)
%
% streams must be the per-channel raw-sample streams reconstructed by
% sensor_provenance_reconstruct (or the equivalent sensor_history /
% sensor_stream_generate streams). tSync is the runtime Sensor output-1 log
% time vector (every base-rate tick).
%
% The runtime hold12 value is recomputed only on the 10 Hz sync ticks and
% held in between. A tick is a sync tick when
% mod(round(t/baseTs), round(Tsync/baseTs)) == 0, exactly as in
% sensor_sfun. This rebuild evaluates the SAME verified
% sensor_synchronizer at each logged sync tick time (the same double value
% the block sees) and applies the EXACT sensor_sfun hold12 mapping:
%
%   hold12 = [enable; Xc; Yc; psi; vx; vy; r; deltaCal; gnssVX; gnssVY;
%             omegaMot; gnssAge(gnss)]
%   hold12(~isfinite(hold12)) = 0
%   hold12(1) = enable && all(isfinite([Xc, Yc, psi, vx, vy, r, deltaCal]))
%
% The returned n-by-12 matrix must reproduce the runtime 12-dimensional
% synchronized sensor log at the same tick times bit for bit (the
% Analysis-side causality acceptance criterion).

schema = sensor_provenance_schema(scfg);
if ~isstruct(streams) || numel(streams) ~= 4
    error('PFCS:SensorProvenanceRebuild:Streams', ...
        'streams must contain exactly the four runtime channels.');
end
if ~isnumeric(tSync) || isempty(tSync) || any(~isfinite(tSync(:)))
    error('PFCS:SensorProvenanceRebuild:Ticks', ...
        'tSync must be a nonempty finite nondecreasing time vector.');
end
tSync = tSync(:);

baseTs = 1 / max([scfg.channels.rate]);
syncDecim = round(scfg.Tsync / baseTs);
tol = 1e-9 * max(1, max(abs(tSync)));
if syncDecim < 1 || abs(syncDecim * baseTs - scfg.Tsync) > tol
    error('PFCS:SensorProvenanceRebuild:SyncGrid', ...
        'scfg.Tsync must be a positive integer multiple of the base rate.');
end
if abs(tSync(1)) > tol || any(abs(diff(tSync) - baseTs) > tol) || ...
        any(abs(tSync / baseTs - round(tSync / baseTs)) > tol / baseTs)
    error('PFCS:SensorProvenanceRebuild:Ticks', ...
        ['tSync must start at zero and contain exactly one strictly ' ...
         'consecutive row on the declared base-rate grid.']);
end

iG = find(schema.channelOrder == "gnss", 1);
if isempty(iG)
    error('PFCS:SensorProvenanceRebuild:ChannelOrder', ...
        'The runtime channel order must include gnss.');
end

n = numel(tSync);
syncValues = zeros(n, 12);
held = zeros(1, 12);
for i = 1:n
    baseIdx = round(tSync(i) / baseTs);
    if mod(baseIdx, syncDecim) == 0
        snap = sensor_synchronizer(streams, tSync(i), scfg);
        hold12 = [double(snap.enable); snap.Xc; snap.Yc; snap.psi; ...
            snap.vx; snap.vy; snap.r; snap.deltaCal; snap.gnssVX; ...
            snap.gnssVY; snap.omegaMot; snap.age(iG)];
        hold12(~isfinite(hold12)) = 0;
        hold12(1) = double(snap.enable && all(isfinite([snap.Xc, snap.Yc, ...
            snap.psi, snap.vx, snap.vy, snap.r, snap.deltaCal])));
        held = hold12(:).';
    end
    syncValues(i, :) = held;
end
end
