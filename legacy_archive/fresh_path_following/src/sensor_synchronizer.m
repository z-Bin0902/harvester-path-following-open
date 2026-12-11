function snap = sensor_synchronizer(streams, tTick, scfg)
%SENSOR_SYNCHRONIZER 10 Hz synchronized snapshot for Fixed-MPC (G07).
%
% At each controller tick, every channel contributes its latest sample
% whose availability time tAvail <= tTick and whose age
% (tTick - tSample) <= the declared ageMax (ZOH of the latest valid
% sample, no extrapolation). The Fixed-MPC-visible synchronized vector is
%
%   [Xc_m, Yc_m, psi_m, vx_m, vy_m, r_m, delta_m_cal]
%
% with the derivations declared in G07:
%   * body velocity from the GNSS inertial ground velocity rotated by the
%     measured heading (dual antenna), then moved from the cab-centre
%     output point to the structural reference station xRef = 1.40 m with
%     the measured yaw rate (lever arm: vy_ref = vy_a + r*(xRef - x_a));
%   * control-point pose from the GNSS pose shifted 0.8 m forward along
%     the measured heading (x_c - x_a, both structural, CG-free);
%   * steering angle divided by the identified calibration gain (baseline
%     profiles; the uncalibrated case is a G11 mismatch scenario).
%
% snap.enable is 1 only when every critical channel holds a valid sample;
% the controller must stay disabled (delta_cmd = 0) otherwise, and the
% scoring window must exclude the startup fill (G11).

nChan = numel(streams);
snap.tTick = tTick;
snap.channelNames = strings(1, nChan);
snap.valid = false(1, nChan);
snap.age = inf(1, nChan);
% Provenance of the held sample. A consumer that needs the information
% content of a snapshot (the MHE history under the non-multirate profiles)
% must know WHICH raw sample was held, because each channel holds its own
% latest valid sample at its own rate and delay -- they do not share a
% common 10 Hz grid.
snap.selectedIndex = nan(1, nChan);
snap.selectedPosition = nan(1, nChan);
snap.selectedTime = nan(1, nChan);
raw = cell(1, nChan);

for i = 1:nChan
    s = streams(i);
    snap.channelNames(i) = s.name;
    k = find(s.tAvail <= tTick + 1e-12, 1, 'last');
    if ~isempty(k)
        age = tTick - s.tSample(k);
        if age <= s.ageMax + 1e-12
            snap.valid(i) = true;
            snap.age(i) = age;
            snap.selectedPosition(i) = k;
            if isfield(s, 'sampleId') && numel(s.sampleId) == numel(s.tSample)
                snap.selectedIndex(i) = s.sampleId(k);
            else
                snap.selectedIndex(i) = k;
            end
            snap.selectedTime(i) = s.tSample(k);
            raw{i} = s.values(:, k);
        end
    end
end

idxGnss = findChannel(snap.channelNames, "gnss");
idxImu = findChannel(snap.channelNames, "imu");
idxSteer = findChannel(snap.channelNames, "steer");
idxMotor = findChannel(snap.channelNames, "motor");

critical = [scfg.channels.critical];
snap.enable = all(snap.valid(critical));

snap.Xc = NaN; snap.Yc = NaN; snap.psi = NaN;
snap.vx = NaN; snap.vy = NaN; snap.r = NaN;
snap.deltaCal = NaN; snap.deltaRaw = NaN;
snap.omegaMot = NaN;
snap.gnssVX = NaN; snap.gnssVY = NaN;

if snap.valid(idxImu)
    imuVal = raw{idxImu};
    snap.r = imuVal(1);
    snap.ax = imuVal(2);
    snap.ay = imuVal(3);
else
    snap.ax = NaN;
    snap.ay = NaN;
end

if snap.valid(idxGnss)
    g = raw{idxGnss};
    psiM = g(3);
    cpsi = cos(psiM);
    spsi = sin(psiM);
    snap.psi = psiM;
    snap.gnssVX = g(4);
    snap.gnssVY = g(5);
    % Control point sits a fixed structural 0.8 m ahead of the GNSS
    % output point, on the centreline (G06 x_c minus USER antenna x).
    snap.Xc = g(1) + scfg.controlPointOffset * cpsi;
    snap.Yc = g(2) + scfg.controlPointOffset * spsi;
    if snap.valid(idxImu)
        % Inertial ground velocity -> body axes at the antenna point,
        % then lever-arm to the declared structural reference station.
        vxA = g(4) * cpsi + g(5) * spsi;
        vyA = -g(4) * spsi + g(5) * cpsi;
        snap.vx = vxA + snap.r * scfg.antennaY;
        snap.vy = vyA + snap.r * (scfg.xRef - scfg.antennaX);
    end
end

if snap.valid(idxSteer)
    snap.deltaRaw = raw{idxSteer}(1);
    snap.deltaCal = snap.deltaRaw / scfg.steerCalibApplied;
end

if snap.valid(idxMotor)
    snap.omegaMot = raw{idxMotor}(1);
end

snap.fixedVector = [snap.Xc; snap.Yc; snap.psi; snap.vx; snap.vy; ...
    snap.r; snap.deltaCal];
end

function idx = findChannel(names, name)
idx = find(names == name, 1, 'first');
if isempty(idx)
    error('PFCS:G07SensorSync:MissingChannel', ...
        'Channel "%s" is missing from the stream set.', name);
end
end
