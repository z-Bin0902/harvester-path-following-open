function report = verify_plant_known_equations()
%VERIFY_PLANT_KNOWN_EQUATIONS Read-only G02 audit for the 18-state Plant-Known.
%
% Expectations were declared in G02 BEFORE this program was written. It only
% measures the existing plant_known_18state_sfun through an in-memory
% Simulink harness and compares against those declarations. It modifies no
% existing model, source file or result. Scope: Plant-Known only.
%
% Declared G02 checks:
%   MV1 assembly/geometry/vertical identities
%       lf+lr=L; sum(Fz)=m*g; the body-frame force sum reconstructed from
%       the per-wheel forces and the Ackermann angles reproduces ax and ay.
%   MV2 parallel-axis recompute vs node interpolation
%       the Plant Iz(t) equals the parallel-axis law at the interpolated
%       payload, and differs from naive linear interpolation of the node Iz
%       between schedule nodes (the previously hidden inconsistency).
%   MV3 variable-mass signs
%       loading forward of the chassis CG moves CG forward (lr up, lf down),
%       raises total mass, CG height and yaw inertia.
%   MV4 loaded axle loads
%       with the maintained drive torque the front/rear axle loads follow
%       (m*g*lr - m*ax*hG)/L and (m*g*lf + m*ax*hG)/L, i.e. the static split
%       plus the pitch load transfer (Fd is zero in this check).
%
% Status: UNVALIDATED_SMOKE_TEST_ONLY. Passing confirms only that the
% implementation obeys the declared G02 equations and the parallel-axis
% consistency requirement; it does not validate parameters or fidelity.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

if exist('plant_known_18state_sfun', 'file') ~= 2 || ...
        exist('pfcs_mass_properties', 'file') ~= 2
    error('PFCS:G02EquationAudit:MissingSource', ...
        'src/plant_known_18state_sfun.m and pfcs_mass_properties.m are required.');
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g02_equation_audit', ...
    ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

PFCS = init_pfcs18_params();
[schedulePlant, fixture] = makeScheduledPlant(PFCS);
loadedPlant = freezeMassModel(schedulePlant, ...
    numel(PFCS.plant.massModel.time));
model = buildHarness(schedulePlant, fixture);
modelCleanup = onCleanup(@() closeHarness(model));

idx = outputIndices();
meta = auditMeta(schedulePlant, fixture);

% Runs shared by the four checks.
mv1Input = constantInput((0:0.005:2).', fixture.v0 + 0.20, ...
    fixture.muX, fixture.muY);
mv1Input.u(:, 1) = -deg2rad(2.0);
mv1Run = simulateHarness(model, schedulePlant, mv1Input);

scheduleInput = constantInput((0:0.01:9).', fixture.v0, ...
    fixture.muX, fixture.muY);
scheduleRun = simulateHarness(model, schedulePlant, scheduleInput);

loadedInput = constantInput((0:0.005:1).', fixture.v0, ...
    fixture.muX, fixture.muY);
loadedRun = simulateHarness(model, loadedPlant, loadedInput);

checks.MV1 = assessAssembly(mv1Run, schedulePlant, idx);
checks.MV2 = assessParallelAxis(scheduleRun, schedulePlant, idx);
checks.MV3 = assessVariableMassSigns(scheduleRun, idx);
checks.MV4 = assessLoadedStaticLoads(loadedRun, loadedPlant, idx);
checks.overall_pass = checks.MV1.pass && checks.MV2.pass && ...
    checks.MV3.pass && checks.MV4.pass;

plotAudit(mv1Run, scheduleRun, checks, idx, meta, ...
    fullfile(resultDir, 'G02_equation_audit.png'));

summaryPath = fullfile(resultDir, 'g02_equation_audit_summary.txt');
writeSummary(summaryPath, meta, checks);

matPath = fullfile(resultDir, 'g02_equation_audit_results.mat');
save(matPath, 'meta', 'checks', 'schedulePlant', 'loadedPlant', ...
    'fixture', 'mv1Run', 'scheduleRun', 'loadedRun');

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = checks.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.checks = checks;

fprintf('\nG02 equation audit: pass=%d\n', checks.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

function [p, fixture] = makeScheduledPlant(PFCS)
% Compress the payload schedule so a short run spans empty to fully loaded.
p = PFCS.plant;
p.massModel.time = [0.0; 2.0; 8.0];

fixture.v0 = PFCS.mission.vx_ref;
fixture.muX = PFCS.environment.mu_x;
fixture.muY = PFCS.environment.mu_y;
fixture.note = "FRESH_SYNTHETIC_AUDIT_FIXTURE";

p.x0(:) = 0;
p.x0(4) = fixture.v0;
p.x0(7:10) = fixture.v0 ./ p.wheelRadius;
end

function p = freezeMassModel(p, index)
p.massModel.time = 0;
p.massModel.payload = p.massModel.payload(index);
end

function meta = auditMeta(plant, fixture)
meta.status = "UNVALIDATED_SMOKE_TEST_ONLY";
meta.conclusion_allowed = false;
meta.gate = "G02";
meta.scope = "Plant-Known only";
meta.parameter_source = "FRESH_SYNTHETIC_AUDIT_FIXTURE";
meta.plant_function = "plant_known_18state_sfun";
meta.mass_law = "pfcs_mass_properties (single source of truth)";
meta.predictions_declared_before_run = true;
meta.wheelbase = plant.massModel.L;
meta.payload_max = max(plant.massModel.payload);
meta.reference_speed = fixture.v0;
meta.created = string(datetime('now', 'TimeZone', 'local'));
end

function idx = outputIndices()
idx.vx = 4;
idx.vy = 5;
idx.r = 6;
idx.delta = 7;
idx.Fz = 17:20;
idx.Fx = 21:24;
idx.Fy = 25:28;
idx.ax = 29;
idx.ay = 30;
idx.valid = 31;
idx.m = 38;
idx.lf = 39;
idx.lr = 40;
idx.hG = 41;
idx.Iz = 42;
idx.mg = 43;
idx.front = [1 2];
idx.rear = [3 4];
end

function metrics = assessAssembly(run, p, idx)
% Reconstruct the body-frame force sum from the per-wheel forces and the
% Ackermann angles, then confirm it reproduces the reported accelerations.
L = p.massModel.L;
tr = p.tr;
n = numel(run.t);

lfPlusLr = run.y(:, idx.lf) + run.y(:, idx.lr);
metrics.max_wheelbase_error = max(abs(lfPlusLr - L));

weight = run.y(:, idx.m) * p.g;
metrics.max_vertical_balance_error = ...
    max(abs(sum(run.y(:, idx.Fz), 2) - weight) ./ weight);

axError = zeros(n, 1);
ayError = zeros(n, 1);
for k = 1:n
    delta = run.y(k, idx.delta);
    deltaRL = atan2(L*sin(delta), L*cos(delta) + 0.5*tr*sin(delta));
    deltaRR = atan2(L*sin(delta), L*cos(delta) - 0.5*tr*sin(delta));
    wheelAngle = [0; 0; deltaRL; deltaRR];
    Fx = run.y(k, idx.Fx).';
    Fy = run.y(k, idx.Fy).';
    FXBody = Fx.*cos(wheelAngle) - Fy.*sin(wheelAngle);
    FYBody = Fx.*sin(wheelAngle) + Fy.*cos(wheelAngle);
    mass = run.y(k, idx.m);
    axExpected = (sum(FXBody) + run.u(k, 3)) / mass;
    ayExpected = (sum(FYBody) + run.u(k, 4)) / mass;
    axError(k) = abs(axExpected - run.y(k, idx.ax));
    ayError(k) = abs(ayExpected - run.y(k, idx.ay));
end
metrics.max_ax_reconstruction_error = max(axError);
metrics.max_ay_reconstruction_error = max(ayError);
metrics.max_lateral_force = max(max(abs(run.y(:, idx.Fy))));
metrics.max_front_longitudinal_force = max(max(run.y(:, idx.Fx(idx.front))));
metrics.valid_fraction = mean(run.y(:, idx.valid));

metrics.pass = metrics.max_wheelbase_error <= 1e-9 && ...
    metrics.max_vertical_balance_error <= 1e-9 && ...
    metrics.max_ax_reconstruction_error <= 1e-6 && ...
    metrics.max_ay_reconstruction_error <= 1e-6 && ...
    metrics.max_lateral_force > 1.0 && ...
    metrics.valid_fraction == 1;
end

function metrics = assessParallelAxis(run, p, idx)
% The Plant Iz(t) must equal the parallel-axis law at the interpolated
% payload and differ from naive node interpolation between schedule nodes.
t = run.t;
trueProps = pfcs_mass_properties(p.massModel, t);
nodeProps = pfcs_mass_properties(p.massModel, p.massModel.time);
nodeInterpIz = interp1(p.massModel.time, nodeProps.Iz, ...
    min(max(t, p.massModel.time(1)), p.massModel.time(end)), 'linear');

plantIz = run.y(:, idx.Iz);
metrics.max_plant_vs_law_rel_error = ...
    max(abs(plantIz - trueProps.Iz) ./ max(abs(trueProps.Iz), 1));

nodeGap = trueProps.Iz - nodeInterpIz;
metrics.max_node_interp_gap_kgm2 = max(abs(nodeGap));
metrics.max_node_interp_gap_rel = ...
    max(abs(nodeGap) ./ max(abs(trueProps.Iz), 1));

% The gap must vanish at the schedule nodes and be nonzero between them.
atNodes = interp1(t, abs(nodeGap), p.massModel.time, 'linear', 0);
metrics.max_gap_at_nodes = max(atNodes);
metrics.valid_fraction = mean(run.y(:, idx.valid));

metrics.pass = metrics.max_plant_vs_law_rel_error <= 1e-10 && ...
    metrics.max_node_interp_gap_kgm2 > 1.0 && ...
    metrics.max_gap_at_nodes <= 1.0 && ...
    metrics.valid_fraction == 1;
end

function metrics = assessVariableMassSigns(run, idx)
% Compare the empty and fully loaded ends of the payload ramp.
empty = run.y(1, :);
loaded = run.y(end, :);

metrics.mass_change = loaded(idx.m) - empty(idx.m);
metrics.payload_change = loaded(idx.mg) - empty(idx.mg);
metrics.lr_change = loaded(idx.lr) - empty(idx.lr);
metrics.lf_change = loaded(idx.lf) - empty(idx.lf);
metrics.hG_change = loaded(idx.hG) - empty(idx.hG);
metrics.Iz_change = loaded(idx.Iz) - empty(idx.Iz);
metrics.valid_fraction = mean(run.y(:, idx.valid));

% Load added forward of the chassis CG moves the combined CG forward, so lr
% (rear-axle to CG) grows and lf shrinks, and mass, height and Iz all rise.
metrics.pass = metrics.mass_change > 0 && ...
    metrics.payload_change > 0 && ...
    metrics.lr_change > 0 && ...
    metrics.lf_change < 0 && ...
    metrics.hG_change > 0 && ...
    metrics.Iz_change > 0 && ...
    metrics.valid_fraction == 1;
end

function metrics = assessLoadedStaticLoads(run, p, idx)
% Loaded straight-running axle loads. The maintained drive torque produces a
% small ax against rolling resistance, so the expected axle loads are the
% static split plus the corresponding pitch transfer (Fd is zero here).
L = p.massModel.L;
final = run.y(end, :);
mass = final(idx.m);
weight = mass * p.g;
ax = final(idx.ax);
hG = final(idx.hG);

frontAxle = sum(final(idx.Fz(idx.front)));
rearAxle = sum(final(idx.Fz(idx.rear)));
pitchTransfer = mass * ax * hG;
frontExpected = (weight * final(idx.lr) - pitchTransfer) / L;
rearExpected = (weight * final(idx.lf) + pitchTransfer) / L;

metrics.payload = final(idx.mg);
metrics.longitudinal_acceleration = ax;
metrics.front_axle_load = frontAxle;
metrics.rear_axle_load = rearAxle;
metrics.front_axle_relative_error = ...
    abs(frontAxle - frontExpected) / frontExpected;
metrics.rear_axle_relative_error = ...
    abs(rearAxle - rearExpected) / rearExpected;
metrics.static_front_axle_load = weight * final(idx.lr) / L;
metrics.vertical_balance_error = abs(frontAxle + rearAxle - weight) / weight;
metrics.max_lateral_force = max(abs(final(idx.Fy)));
metrics.valid_fraction = mean(run.y(:, idx.valid));

metrics.pass = metrics.front_axle_relative_error <= 1e-7 && ...
    metrics.rear_axle_relative_error <= 1e-7 && ...
    metrics.vertical_balance_error <= 1e-9 && ...
    metrics.max_lateral_force <= 1e-6 && ...
    metrics.valid_fraction == 1;
end

function model = buildHarness(plant, fixture)
suffix = char(datetime('now', 'Format', 'HHmmssSSS'));
model = ['PFCS_G02EquationAudit_' suffix];
if bdIsLoaded(model)
    close_system(model, 0);
end

new_system(model);
modelWorkspace = get_param(model, 'ModelWorkspace');
dummyInput = constantInput([0; 0.01], fixture.v0, ...
    fixture.muX, fixture.muY);
assignin(modelWorkspace, 'plant18_p', plant);
assignin(modelWorkspace, 'plant18_input', ...
    timeseries(dummyInput.u, dummyInput.t));
set_param(model, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode23t', ...
    'MaxStep', '0.005', ...
    'RelTol', '1e-6', ...
    'AbsTol', '1e-8', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'SignalLogging', 'off');

add_block('simulink/Sources/From Workspace', ...
    [model '/Audit Input'], ...
    'VariableName', 'plant18_input', ...
    'Interpolate', 'on', ...
    'Position', [80 105 220 145]);
add_block('simulink/Signal Routing/Demux', ...
    [model '/Plant Input Split'], ...
    'Outputs', '[1 8]', ...
    'Position', [255 95 260 155]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Plant-Known 18-State'], ...
    'FunctionName', 'plant_known_18state_sfun', ...
    'Parameters', 'plant18_p', ...
    'Position', [335 85 535 165]);
add_block('simulink/Sinks/To Workspace', ...
    [model '/Audit Output'], ...
    'VariableName', 'plant18_y', ...
    'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', ...
    'Position', [585 105 735 145]);

add_line(model, 'Audit Input/1', ...
    'Plant Input Split/1', 'autorouting', 'on');
add_line(model, 'Plant Input Split/1', ...
    'Plant-Known 18-State/1', 'autorouting', 'on');
add_line(model, 'Plant Input Split/2', ...
    'Plant-Known 18-State/2', 'autorouting', 'on');
add_line(model, 'Plant-Known 18-State/1', ...
    'Audit Output/1', 'autorouting', 'on');
end

function closeHarness(model)
if bdIsLoaded(model)
    bdclose(model);
end
end

function run = simulateHarness(model, plant, input)
modelWorkspace = get_param(model, 'ModelWorkspace');
assignin(modelWorkspace, 'plant18_p', plant);
assignin(modelWorkspace, 'plant18_input', ...
    timeseries(input.u, input.t));

simIn = Simulink.SimulationInput(model);
simIn = simIn.setModelParameter('StopTime', ...
    num2str(input.t(end), '%.15g'));
simOut = sim(simIn);

raw = simOut.get('plant18_y');
t = raw.time(:);
y = squeeze(raw.signals.values);
if size(y, 1) ~= numel(t)
    y = y.';
end
if size(y, 2) ~= 43
    error('PFCS:G02EquationAudit:OutputWidth', ...
        'Expected 43 Plant outputs but observed %d.', size(y, 2));
end

run.t = t;
run.u = interp1(input.t, input.u, t, 'linear', 'extrap');
run.y = y;
end

function input = constantInput(time, vxReference, muX, muY)
t = time(:);
u = zeros(numel(t), 9);
u(:, 2) = vxReference;
u(:, 8) = muX;
u(:, 9) = muY;
input.t = t;
input.u = u;
end

function plotAudit(mv1, scheduleRun, checks, idx, meta, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 720]);

subplot(2, 3, 1);
plot(mv1.t, mv1.y(:, idx.Fy), 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('F_y [N]');
title('MV1 per-wheel lateral force');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

subplot(2, 3, 2);
plot(scheduleRun.t, scheduleRun.y(:, idx.m), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('m [kg]');
title('MV3 total mass over payload ramp');

subplot(2, 3, 3);
plot(scheduleRun.t, scheduleRun.y(:, idx.Iz), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('I_z [kg m^2]');
title(sprintf('MV2 I_z (node gap max %.1f)', ...
    checks.MV2.max_node_interp_gap_kgm2));

subplot(2, 3, 4);
plot(scheduleRun.t, scheduleRun.y(:, idx.lr), 'LineWidth', 1.2); hold on;
plot(scheduleRun.t, scheduleRun.y(:, idx.lf), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('[m]');
title('MV3 axle distances');
legend({'l_r', 'l_f'}, 'Location', 'best');

subplot(2, 3, 5);
plot(scheduleRun.t, scheduleRun.y(:, idx.hG), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('h_G [m]');
title('MV3 CG height');

subplot(2, 3, 6);
plot(mv1.t, mv1.y(:, idx.Fz), 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('F_z [N]');
title('MV1 wheel loads');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

sgtitle(sprintf('G02 equation audit (%s, conclusion_allowed=false)', ...
    meta.status), 'Interpreter', 'none');
exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, meta, checks)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G02EquationAudit:SummaryOpen', ...
        'Cannot open the audit summary path.');
end
cleaner = onCleanup(@() fclose(fid));

fprintf(fid, 'Gate: %s\n', meta.gate);
fprintf(fid, 'Scope: %s\n', meta.scope);
fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Mass law: %s\n', meta.mass_law);
fprintf(fid, 'Predictions declared before run: %d\n', ...
    meta.predictions_declared_before_run);
fprintf(fid, 'Wheelbase L [m]: %.6f\n', meta.wheelbase);
fprintf(fid, 'Payload max [kg]: %.6f\n', meta.payload_max);
fprintf(fid, 'Overall pass: %d\n\n', checks.overall_pass);

writeBlock(fid, 'MV1 assembly/geometry/vertical identities', checks.MV1);
writeBlock(fid, 'MV2 parallel-axis vs node interpolation', checks.MV2);
writeBlock(fid, 'MV3 variable-mass signs', checks.MV3);
writeBlock(fid, 'MV4 loaded static axle loads', checks.MV4);

fprintf(fid, ['\nInterpretation: this audit confirms only that the ' ...
    'implementation obeys the G02 equations and the parallel-axis ' ...
    'consistency requirement declared before the run. It does not ' ...
    'validate parameters, fidelity or control performance.\n']);
end

function writeBlock(fid, name, metrics)
fprintf(fid, '%s pass: %d\n', name, metrics.pass);
fields = fieldnames(metrics);
for i = 1:numel(fields)
    field = fields{i};
    if strcmp(field, 'pass')
        continue;
    end
    value = metrics.(field);
    if isscalar(value) && isnumeric(value)
        fprintf(fid, '  %s: %.9g\n', field, value);
    elseif islogical(value)
        fprintf(fid, '  %s: %d\n', field, value);
    end
end
fprintf(fid, '\n');
end
