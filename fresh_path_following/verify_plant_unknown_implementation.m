function report = verify_plant_unknown_implementation()
%VERIFY_PLANT_UNKNOWN_IMPLEMENTATION Implementation-read-only base audit.
%
% It does not modify implementation or existing evidence, but it writes a
% new immutable timestamped audit directory. Gate: G05 (D1-D12 confirmed
% 2026-07-31; D3 implementation interpretation confirmed 2026-08-01).
% Status label: EXPLORATORY_NOT_OFFICIAL, conclusion_allowed = false.
%
% Scope of THIS audit: the independent parameter namespace and the rear
% steer kinematic map. It runs no simulation. It does instantiate the VDB
% library blocks in a scratch model, but only to READ their shipped default
% values so that PUV-07 can prove no passenger-car default survives into a
% quantity that must be harvester-specific. Comparing
% Plant-Unknown against Plant-Known is performed here and only here, in the
% Analysis layer, which is where the contract permits it.
%
% EXPECTED CHECKS DECLARED BEFORE EXECUTION
%   PUV-01  the static dependency closure of the Plant-Unknown source files
%           contains no Plant-Known implementation file;
%           break: hand the validator a contaminated closure.
%   PUV-02  every shared physical fact is re-declared with the same value as
%           the Plant-Known record, so the re-declaration cannot drift;
%           break: perturb one re-declared value by 1e-6.
%   PUV-03  the declared 14 mechanical DOF and the 28-state accounting are
%           internally consistent and exclude the rear-steer actuator from
%           the DOF count;
%           break: change one state-count entry.
%   PUV-04  the rear steer map obeys the G01 sign convention, puts the inner
%           wheel on the correct side, is exactly antisymmetric, and fails
%           loud outside its geometric domain;
%           break: swap the inner and outer wheel angles.
%   PUV-05  the derived parameters are self-consistent: the inertia box
%           reproduces the Plant-Known radius of gyration exactly, the Magic
%           Formula stiffness at the reference load equals the declared
%           normalized value, and every declared mode is resolvable at the
%           declared maximum step;
%           break: perturb the inertia box length.
%   PUV-06  every parameter group carries a class label and no physics-
%           derived quantity is labelled as measured;
%           break: relabel one derived group as measured.
%   PUV-07  no shipped passenger-car default survives into a quantity that
%           must be harvester-specific, and the coefficients that ARE kept
%           at their defaults are declared as inherited rather than silently
%           retained;
%           break: set one override back to the passenger-car default.
%
% Each check is paired with a deliberate mutation that it must reject.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

status = "EXPLORATORY_NOT_OFFICIAL";
studyPurpose = "PLANT_UNKNOWN_BASE_AUDIT";
conclusionAllowed = false;

outputDir = uniqueRunDirectory(fullfile(rootDir, 'results', ...
    'plant_unknown_base_audit'));

PU = plant_unknown_params();

checks = struct();
[checks.PUV01, anti.PUV01] = checkDependencyIsolation(srcDir);
[checks.PUV02, anti.PUV02] = checkSharedPhysicalFacts(PU);
[checks.PUV03, anti.PUV03] = checkDofAccounting(PU);
[checks.PUV04, anti.PUV04] = checkRearSteerMap(PU);
[checks.PUV05, anti.PUV05] = checkDerivedConsistency(PU);
[checks.PUV06, anti.PUV06] = checkParameterLabels(PU);
[checks.PUV07, anti.PUV07] = checkNoPassengerCarDefaults(PU);

ids = ["PUV-01"; "PUV-02"; "PUV-03"; "PUV-04"; "PUV-05"; "PUV-06"; ...
    "PUV-07"];
descriptions = [ ...
    "Plant-Known implementation isolation"; ...
    "shared physical facts re-declared without drift"; ...
    "14 DOF and 28-state accounting"; ...
    "rear steer sign, Ackermann side and domain guard"; ...
    "derived parameter self-consistency and mode resolution"; ...
    "parameter class labelling"; ...
    "no surviving passenger-car tyre default"];
passed = [checks.PUV01.pass; checks.PUV02.pass; checks.PUV03.pass; ...
    checks.PUV04.pass; checks.PUV05.pass; checks.PUV06.pass; ...
    checks.PUV07.pass];
rejected = [anti.PUV01; anti.PUV02; anti.PUV03; anti.PUV04; ...
    anti.PUV05; anti.PUV06; anti.PUV07];
overallPass = all(passed) && all(rejected);

checkTable = table(ids, descriptions, passed, rejected, ...
    'VariableNames', {'check_id', 'description', 'passed', ...
    'rejected_deliberate_break'});
writetable(checkTable, fullfile(outputDir, 'plant_unknown_checks.csv'));

lines = buildSummary(PU, checks, checkTable, status, studyPurpose, ...
    overallPass, outputDir);
writeText(fullfile(outputDir, 'plant_unknown_base_audit_summary.txt'), ...
    lines);

meta = struct('gate', "G05", 'status', status, ...
    'study_purpose', studyPurpose, ...
    'conclusion_allowed', conclusionAllowed, ...
    'output_directory', string(outputDir), ...
    'created_at', string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX')));
save(fullfile(outputDir, 'plant_unknown_base_audit.mat'), 'meta', 'PU', ...
    'checks', 'checkTable', '-v7.3');

report = struct('status', status, 'overall_pass', overallPass, ...
    'result_dir', string(outputDir), ...
    'checks_passed', sum(passed), ...
    'anti_checks_rejected', sum(rejected));

fprintf('%s\n', lines);
fprintf('\nPlant-Unknown base audit: pass=%d\n', overallPass);
fprintf('Results: %s\n', outputDir);
if ~overallPass
    error('PFCS:PlantUnknownAudit:Failed', ...
        'At least one PUV check or deliberate-break anti-check failed.');
end
end

% ======================================================== PUV-01 =========
function [result, antiRejected] = checkDependencyIsolation(srcDir)
files = {fullfile(srcDir, 'plant_unknown_params.m'), ...
    fullfile(srcDir, 'plant_unknown_rear_steer_map.m')};
forbidden = ["plant_known_", "init_pfcs18_params", "pfcs_mass_properties", ...
    "plant_known_18state_sfun", "speed_pi_sfun"];
closure = strings(0, 1);
for i = 1:numel(files)
    required = matlab.codetools.requiredFilesAndProducts(files{i});
    closure = [closure; string(required(:))]; %#ok<AGROW>
end
closure = unique(closure);
result = struct();
result.closure_file_count = numel(closure);
result.closure = closure;
result.forbidden_patterns = forbidden;
result.pass = validateClosure(closure, forbidden);
contaminated = [closure; ...
    "C:\fake\path\src\init_pfcs18_params.m"];
antiRejected = ~validateClosure(contaminated, forbidden);
end

function ok = validateClosure(closure, forbidden)
ok = true;
for i = 1:numel(closure)
    [~, name] = fileparts(closure(i));
    if any(arrayfun(@(k) contains(name, forbidden(k)), 1:numel(forbidden)))
        ok = false;
        return;
    end
end
end

% ======================================================== PUV-02 =========
function [result, antiRejected] = checkSharedPhysicalFacts(PU)
% Values typed independently from the G04 record so that a typo in either
% file is caught rather than propagated.
expected = struct( ...
    'wheelbase_m', 2.95, 'track_front_m', 2.28, 'track_rear_m', 2.08, ...
    'body_width_m', 2.50, 'wheel_radius_front_m', 0.60, ...
    'wheel_radius_rear_m', 0.35, 'chassis_kg', 7800.0, ...
    'grain_capacity_kg', 2300.0, ...
    'chassis_cg_from_rear_axle_m', 1.40, 'chassis_cg_height_m', 1.70, ...
    'payload_cg_from_rear_axle_m', 2.10, 'loading_rate_kg_per_m', 7.0, ...
    'steer_limit_deg', 33.0, 'steer_rate_limit_deg_s', 16.0, ...
    'actuator_wn_rad_s', 2.671, 'actuator_zeta', 0.503);
actual = flattenSharedFacts(PU);
result = struct();
result.expected = expected;
result.actual = actual;
result.pass = validateSharedFacts(actual, expected, 1.0e-12);
bad = actual;
bad.wheelbase_m = bad.wheelbase_m + 1.0e-6;
antiRejected = ~validateSharedFacts(bad, expected, 1.0e-12);
end

function actual = flattenSharedFacts(PU)
actual = struct( ...
    'wheelbase_m', PU.geometry.wheelbase_m, ...
    'track_front_m', PU.geometry.track_front_m, ...
    'track_rear_m', PU.geometry.track_rear_m, ...
    'body_width_m', PU.geometry.body_width_m, ...
    'wheel_radius_front_m', PU.geometry.wheel_radius_front_m, ...
    'wheel_radius_rear_m', PU.geometry.wheel_radius_rear_m, ...
    'chassis_kg', PU.mass.chassis_kg, ...
    'grain_capacity_kg', PU.mass.grain_capacity_kg, ...
    'chassis_cg_from_rear_axle_m', PU.mass.chassis_cg_from_rear_axle_m, ...
    'chassis_cg_height_m', PU.mass.chassis_cg_height_m, ...
    'payload_cg_from_rear_axle_m', PU.mass.payload_cg_from_rear_axle_m, ...
    'loading_rate_kg_per_m', PU.mass.loading_rate_kg_per_m, ...
    'steer_limit_deg', rad2deg(PU.steering.virtual_wheel_limit_rad), ...
    'steer_rate_limit_deg_s', rad2deg(PU.steering.rate_limit_rad_s), ...
    'actuator_wn_rad_s', PU.steering.natural_frequency_rad_s, ...
    'actuator_zeta', PU.steering.damping_ratio);
end

function ok = validateSharedFacts(actual, expected, tolerance)
names = fieldnames(expected);
ok = true;
for i = 1:numel(names)
    if abs(actual.(names{i}) - expected.(names{i})) > tolerance
        ok = false;
        return;
    end
end
end

% ======================================================== PUV-03 =========
function [result, antiRejected] = checkDofAccounting(PU)
result = struct();
result.mechanical_dof = PU.meta.mechanical_dof;
result.accounting = PU.meta.state_accounting;
result.pass = validateDofAccounting(PU.meta);
bad = PU.meta;
bad.state_accounting.wheel_spin = 5;
antiRejected = ~validateDofAccounting(bad);
end

function ok = validateDofAccounting(meta)
a = meta.state_accounting;
dofFromStates = a.body_6dof / 2 + a.wheel_spin + ...
    a.front_tyre_vertical / 2 + a.rear_tyre_vertical / 2;
total = a.body_6dof + a.wheel_spin + a.front_tyre_vertical + ...
    a.rear_tyre_vertical + a.steering_actuator + a.speed_loop_integral;
% No suspension block may appear: Vehicle Dynamics Blockset carries wheel
% vertical dynamics inside the wheel block, so adding a suspension element
% would introduce further degrees of freedom and break the locked 14.
noSuspension = isfield(meta, 'vdb_blocks') && ...
    startsWith(string(meta.vdb_blocks.suspension), "NONE_BY_DESIGN");
ok = dofFromStates == meta.mechanical_dof && ...
    meta.mechanical_dof == 14 && ...
    total == a.total && ...
    meta.rear_steer_dof == 1 && ...
    ~meta.rear_steer_is_counted_in_mechanical_dof && ...
    noSuspension;
end

% ======================================================== PUV-04 =========
function [result, antiRejected] = checkRearSteerMap(PU)
result = struct();
probe = deg2rad([5, 15, 25, 31, 33]);
inner = zeros(size(probe));
outer = zeros(size(probe));
for i = 1:numel(probe)
    m = plant_unknown_rear_steer_map(probe(i), PU);
    inner(i) = m.delta_right_rad;   % positive angle turns right, right is inner
    outer(i) = m.delta_left_rad;
end
result.probe_deg = rad2deg(probe);
result.inner_deg = rad2deg(inner);
result.outer_deg = rad2deg(outer);

% Plausibility bound against the 2026-07-25 erratum: the logged left-rear
% angle reached 36.3 deg while the command saturated at 31 deg. A real
% linkage is not exact Ackermann, so this is a sanity bound, not a
% validation. Reported with an explicit 2 deg tolerance.
mAt31 = plant_unknown_rear_steer_map(deg2rad(31), PU);
result.inner_at_31deg_command_deg = rad2deg(abs(mAt31.delta_right_rad));
result.measured_inner_reference_deg = 36.3;
result.inner_plausibility_gap_deg = ...
    abs(result.inner_at_31deg_command_deg - 36.3);
result.inner_plausibility_tolerance_deg = 2.0;

result.pass = validateSteerMap(PU, false);
antiRejected = ~validateSteerMap(PU, true);
end

function ok = validateSteerMap(PU, swapInnerOuter)
ok = true;
straight = plant_unknown_rear_steer_map(0, PU);
if straight.delta_left_rad ~= 0 || straight.delta_right_rad ~= 0 || ...
        straight.ackermann_applied
    ok = false;
    return;
end
probe = deg2rad([1, 5, 15, 25, 31, 33]);
for i = 1:numel(probe)
    pos = plant_unknown_rear_steer_map(probe(i), PU);
    neg = plant_unknown_rear_steer_map(-probe(i), PU);
    if swapInnerOuter
        [pos.delta_left_rad, pos.delta_right_rad] = ...
            deal(pos.delta_right_rad, pos.delta_left_rad);
        [neg.delta_left_rad, neg.delta_right_rad] = ...
            deal(neg.delta_right_rad, neg.delta_left_rad);
    end
    % Positive virtual angle turns right: right wheel is inner, so it must
    % exceed the virtual angle, and the left wheel must fall short.
    if ~(abs(pos.delta_right_rad) > probe(i) && ...
            abs(pos.delta_left_rad) < probe(i))
        ok = false;
        return;
    end
    % Signs follow the virtual angle on both wheels.
    if sign(pos.delta_left_rad) ~= 1 || sign(pos.delta_right_rad) ~= 1
        ok = false;
        return;
    end
    % Exact mirror antisymmetry.
    if abs(neg.delta_left_rad + pos.delta_right_rad) > 1.0e-14 || ...
            abs(neg.delta_right_rad + pos.delta_left_rad) > 1.0e-14
        ok = false;
        return;
    end
end
% Fail-loud outside the geometric domain: an angle whose instantaneous
% centre falls inside the rear track must raise, not clamp.
singularAngle = atan(PU.geometry.wheelbase_m / ...
    (0.5 * PU.geometry.track_rear_m)) + 0.05;
threw = false;
try
    plant_unknown_rear_steer_map(singularAngle, PU);
catch
    threw = true;
end
ok = ok && threw;
end

% ======================================================== PUV-05 =========
function [result, antiRejected] = checkDerivedConsistency(PU)
result = struct();
result.radius_of_gyration_m = sqrt(PU.inertia.izz_kg_m2 / PU.mass.chassis_kg);
result.radius_of_gyration_reference_m = 1.72;
kFront = PU.tyre_lateral.pKy1_front * PU.reference_load.fz0_front_n * ...
    sin(2 * atan(1 / PU.tyre_lateral.pKy2));
kRear = PU.tyre_lateral.pKy1_rear * PU.reference_load.fz0_rear_n * ...
    sin(2 * atan(1 / PU.tyre_lateral.pKy2));
result.mf_normalized_front = kFront / PU.reference_load.fz0_front_n;
result.mf_normalized_rear = kRear / PU.reference_load.fz0_rear_n;
result.modes = PU.modes;
modeNames = fieldnames(PU.modes);
samples = zeros(numel(modeNames), 1);
for i = 1:numel(modeNames)
    samples(i) = 1 / (PU.modes.(modeNames{i}) * PU.numerics.max_step_s);
end
result.mode_names = string(modeNames);
result.samples_per_period = samples;
result.min_samples_per_period = min(samples);
result.samples_floor = PU.numerics.min_samples_per_mode_period;
result.pass = validateDerived(PU);
bad = PU;
bad.inertia.box_length_m = PU.inertia.box_length_m * 1.001;
bad.inertia.izz_kg_m2 = bad.mass.chassis_kg * ...
    (bad.inertia.box_length_m^2 + bad.inertia.box_width_m^2) / 12;
antiRejected = ~validateDerived(bad);
end

function ok = validateDerived(PU)
kz = sqrt(PU.inertia.izz_kg_m2 / PU.mass.chassis_kg);
shapeGain = sin(2 * atan(1 / PU.tyre_lateral.pKy2));
normFront = PU.tyre_lateral.pKy1_front * shapeGain;
normRear = PU.tyre_lateral.pKy1_rear * shapeGain;
band = PU.tyre_lateral.public_band_per_rad;
modeNames = fieldnames(PU.modes);
samplesOk = true;
for i = 1:numel(modeNames)
    samples = 1 / (PU.modes.(modeNames{i}) * PU.numerics.max_step_s);
    samplesOk = samplesOk && ...
        samples >= PU.numerics.min_samples_per_mode_period;
end
ok = abs(kz - 1.72) <= 1.0e-9 && ...
    abs(normFront - ...
    PU.tyre_lateral.normalized_cornering_stiffness_front_per_rad) <= 1e-12 && ...
    abs(normRear - ...
    PU.tyre_lateral.normalized_cornering_stiffness_rear_per_rad) <= 1e-12 && ...
    normFront >= band(1) && normFront <= band(2) && ...
    normRear >= band(1) && normRear <= band(2) && ...
    PU.inertia.iyy_kg_m2 > PU.inertia.ixx_kg_m2 && ...
    samplesOk;
end

% ======================================================== PUV-06 =========
function [result, antiRejected] = checkParameterLabels(PU)
groups = ["geometry", "mass", "drive", "steering", "reference_load", ...
    "tyre_vertical", "tyre_lateral", "tyre_longitudinal", "inertia", ...
    "axle", "speed_loop", "environment"];
derivedGroups = ["reference_load", "tyre_vertical", "tyre_lateral", ...
    "tyre_longitudinal", "inertia", "axle", "speed_loop"];
result = struct();
result.groups = groups;
labels = strings(numel(groups), 1);
for i = 1:numel(groups)
    labels(i) = string(PU.(groups(i)).source);
end
result.labels = labels;
result.pass = validateLabels(PU, groups, derivedGroups);
bad = PU;
bad.tyre_lateral.source = "MEASURED_2025_HARVEST_TRIAL";
antiRejected = ~validateLabels(bad, groups, derivedGroups);
end

function ok = validateLabels(PU, groups, derivedGroups)
allowed = ["MEASURED_2025_HARVEST_TRIAL", "IDENTIFIED_FROM_TEST_DATA", ...
    "PHYSICS_DERIVED_UNVALIDATED", "SCENARIO_INPUT"];
ok = true;
for i = 1:numel(groups)
    if ~isfield(PU, groups(i)) || ~isfield(PU.(groups(i)), 'source')
        ok = false;
        return;
    end
    label = string(PU.(groups(i)).source);
    if ~any(label == allowed)
        ok = false;
        return;
    end
    if any(derivedGroups == groups(i)) && ...
            label ~= "PHYSICS_DERIVED_UNVALIDATED" && ...
            label ~= "SCENARIO_INPUT"
        ok = false;
        return;
    end
end
end

% ======================================================== PUV-07 =========
function [result, antiRejected] = checkNoPassengerCarDefaults(PU)
defaults = readWheelBlockDefaults();
result = struct();
result.block = PU.meta.vdb_blocks.wheel;
result.default_count_read = numel(fieldnames(defaults));
result.inheritance_declared = ...
    PU.tyre_block.inherited_coefficients_are_passenger_car == true && ...
    strlength(string(PU.tyre_block.inherited_coefficient_class)) > 0 && ...
    string(PU.tyre_block.policy) == ...
        "EXPLICIT_OVERRIDE_PLUS_DECLARED_INHERITANCE";

[result.pass, result.detail] = validateOverrides(PU, defaults);

bad = PU;
bad.tyre_block.front.FNOMIN = defaults.FNOMIN;
antiRejected = ~validateOverrides(bad, defaults);
end

function defaults = readWheelBlockDefaults()
mdl = 'pfcs_pu_default_probe';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
cleaner = onCleanup(@() close_system(mdl, 0));
blk = [mdl '/Wheel'];
add_block('vehdynlibtire/Combined Slip Wheel 2DOF', blk);
names = ["FNOMIN", "UNLOADED_RADIUS", "WIDTH", "RIM_RADIUS", "MASS", ...
    "IYY", "VERTICAL_STIFFNESS", "VERTICAL_DAMPING", "NOMPRES", ...
    "FZMAX", "FZMIN", "LONGVL", "PKY1", "PKY2", "br"];
defaults = struct();
for i = 1:numel(names)
    defaults.(names(i)) = str2double(get_param(blk, char(names(i))));
end
clear cleaner;
end

function [ok, detail] = validateOverrides(PU, defaults)
% Every quantity in this list is dimensional or vehicle-specific. Leaving
% any of them at the shipped passenger-car value would make Plant-Unknown a
% passenger car wearing harvester labels.
mustOverride = ["FNOMIN", "UNLOADED_RADIUS", "WIDTH", "RIM_RADIUS", ...
    "MASS", "IYY", "VERTICAL_STIFFNESS", "VERTICAL_DAMPING", ...
    "NOMPRES", "FZMAX", "LONGVL", "br"];
% Numerical guards that are deliberately left at the shipped value. These
% are asserted to STILL equal the default, so the declaration cannot be a
% cover for a value that silently drifted.
sameAsDefault = string(PU.tyre_block.declared_same_as_default);
axles = ["front", "rear"];
ok = true;
detail = strings(0, 1);

% The two classifications must be disjoint and must together cover every
% dimensional quantity the audit knows about. This is what stops a future
% edit from quietly dropping an item out of both lists.
dimensionalSet = sort([mustOverride, sameAsDefault]);
expectedSet = sort(["FNOMIN", "UNLOADED_RADIUS", "WIDTH", "RIM_RADIUS", ...
    "MASS", "IYY", "VERTICAL_STIFFNESS", "VERTICAL_DAMPING", ...
    "NOMPRES", "FZMAX", "FZMIN", "LONGVL", "br"]);
if numel(intersect(mustOverride, sameAsDefault)) > 0
    ok = false;
    detail(end + 1, 1) = "override and same-as-default lists overlap";
end
if ~isequal(dimensionalSet, expectedSet)
    ok = false;
    detail(end + 1, 1) = ...
        "the two lists do not cover the dimensional quantity set";
end
for a = 1:numel(axles)
    set = PU.tyre_block.(axles(a));
    for i = 1:numel(mustOverride)
        name = mustOverride(i);
        if ~isfield(set, name)
            ok = false;
            detail(end + 1, 1) = axles(a) + "." + name + " missing"; %#ok<AGROW>
            continue;
        end
        value = double(set.(name));
        reference = defaults.(name);
        if ~isfinite(value)
            ok = false;
            detail(end + 1, 1) = axles(a) + "." + name + " nonfinite"; %#ok<AGROW>
        elseif abs(value - reference) <= 1.0e-9 * max(1, abs(reference))
            ok = false;
            detail(end + 1, 1) = axles(a) + "." + name + ...
                " still equals the passenger-car default"; %#ok<AGROW>
        end
    end
    % PKY1 is set by magnitude with the block's own sign preserved, so it is
    % compared on magnitude rather than on value.
    if abs(abs(set.PKY1_magnitude) - abs(defaults.PKY1)) <= 1.0e-9
        ok = false;
        detail(end + 1, 1) = axles(a) + ...
            ".PKY1 magnitude still equals the passenger-car default"; %#ok<AGROW>
    end
    % Positive assertion for the deliberately inherited numerical guards.
    for i = 1:numel(sameAsDefault)
        name = sameAsDefault(i);
        if ~isfield(set, name) || ...
                abs(double(set.(name)) - defaults.(name)) > ...
                1.0e-9 * max(1, abs(defaults.(name)))
            ok = false;
            detail(end + 1, 1) = axles(a) + "." + name + ...
                " is declared same-as-default but differs from it"; %#ok<AGROW>
        end
    end
end
if string(PU.tyre_block.pky1_sign_policy) ~= "PRESERVE_BLOCK_DEFAULT_SIGN"
    ok = false;
    detail(end + 1, 1) = "PKY1 sign policy is not declared";
end
if isempty(detail)
    detail = "all declared overrides differ from the shipped defaults";
end
end

% ======================================================== reporting ======
function lines = buildSummary(PU, checks, checkTable, status, purpose, ...
        overallPass, outputDir)
lines = [ ...
    "Gate: G05"; ...
    "Scope: Plant-Unknown parameter namespace and rear steer map"; ...
    "Status: " + status; ...
    "Study purpose: " + purpose; ...
    "Conclusion allowed: 0"; ...
    "Output: " + string(outputDir); ...
    "Overall pass: " + string(double(overallPass)); ...
    ""; ...
    "PUV-01 dependency closure files: " + ...
        string(checks.PUV01.closure_file_count) + ...
        " (no Plant-Known implementation present)"; ...
    ""; ...
    "PUV-03 mechanical DOF = " + string(PU.meta.mechanical_dof) + ...
        "; declared total states = " + ...
        string(PU.meta.state_accounting.total) + ...
        "; rear steer DOF = " + string(PU.meta.rear_steer_dof) + ...
        " (excluded from the 14)"; ...
    ""; ...
    "PUV-04 Ackermann probe (virtual / inner / outer, deg)"];
for i = 1:numel(checks.PUV04.probe_deg)
    lines(end + 1) = string(sprintf('   %6.2f  %7.3f  %7.3f', ...
        checks.PUV04.probe_deg(i), checks.PUV04.inner_deg(i), ...
        checks.PUV04.outer_deg(i))); %#ok<AGROW>
end
lines(end + 1) = string(sprintf( ...
    '   inner at 31 deg command = %.3f deg vs logged %.1f deg (gap %.3f, tol %.1f)', ...
    checks.PUV04.inner_at_31deg_command_deg, ...
    checks.PUV04.measured_inner_reference_deg, ...
    checks.PUV04.inner_plausibility_gap_deg, ...
    checks.PUV04.inner_plausibility_tolerance_deg));
lines(end + 1) = "";
lines(end + 1) = string(sprintf( ...
    'PUV-05 radius of gyration = %.9f m (reference 1.72)', ...
    checks.PUV05.radius_of_gyration_m));
lines(end + 1) = string(sprintf( ...
    '       Magic Formula normalized stiffness front/rear = %.6f / %.6f per rad', ...
    checks.PUV05.mf_normalized_front, checks.PUV05.mf_normalized_rear));
lines(end + 1) = string(sprintf( ...
    '       Ixx / Iyy / Izz = %.1f / %.1f / %.1f kg m^2', ...
    PU.inertia.ixx_kg_m2, PU.inertia.iyy_kg_m2, PU.inertia.izz_kg_m2));
lines(end + 1) = "       declared modes and samples per period at max step " + ...
    string(PU.numerics.max_step_s) + " s:";
for i = 1:numel(checks.PUV05.mode_names)
    lines(end + 1) = string(sprintf('         %-24s %7.3f Hz   %6.1f samples', ...
        checks.PUV05.mode_names(i), ...
        PU.modes.(char(checks.PUV05.mode_names(i))), ...
        checks.PUV05.samples_per_period(i))); %#ok<AGROW>
end
lines(end + 1) = "";
lines(end + 1) = "PUV-07 wheel block " + string(checks.PUV07.block);
lines(end + 1) = "       shipped defaults read: " + ...
    string(checks.PUV07.default_count_read) + ...
    "; inheritance declared: " + ...
    string(double(checks.PUV07.inheritance_declared));
for i = 1:numel(checks.PUV07.detail)
    lines(end + 1) = "       " + checks.PUV07.detail(i); %#ok<AGROW>
end
lines(end + 1) = "       NOTE: the 154 dimensionless Magic Formula shape " + ...
    "coefficients are DECLARED INHERITED from the passenger-car set. " + ...
    "Plant-Unknown's tyre is therefore MF structure with harvester-scaled " + ...
    "principal coefficients, not a validated agricultural tyre model.";
lines(end + 1) = "";
lines(end + 1) = "Checks";
for i = 1:height(checkTable)
    lines(end + 1) = string(sprintf('   %s %-52s pass=%d anti=%d', ...
        checkTable.check_id(i), checkTable.description(i), ...
        checkTable.passed(i), ...
        checkTable.rejected_deliberate_break(i))); %#ok<AGROW>
end
lines(end + 1) = "";
lines(end + 1) = "Interpretation: this audit confirms only that the " + ...
    "Plant-Unknown parameter namespace and rear steer kinematics obey " + ...
    "the G05 decisions declared before the run. It validates no vehicle " + ...
    "property, and the VDB model itself is not yet built or audited.";
end

function outputDir = uniqueRunDirectory(root)
if ~isfolder(root)
    mkdir(root);
end
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
outputDir = fullfile(root, ['run_' stamp]);
suffix = 0;
while isfolder(outputDir)
    suffix = suffix + 1;
    outputDir = fullfile(root, sprintf('run_%s_%02d', stamp, suffix));
end
mkdir(outputDir);
end

function writeText(path, lines)
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:PlantUnknownAudit:WriteText', ...
        'Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines(i));
end
clear cleanup;
end
