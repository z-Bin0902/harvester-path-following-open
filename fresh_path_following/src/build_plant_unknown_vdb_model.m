function report = build_plant_unknown_vdb_model()
%BUILD_PLANT_UNKNOWN_VDB_MODEL Build the harvester Plant-Unknown VDB 14DOF
%   model (no-suspension, four-wheel-block-internal vertical architecture,
%   rear-wheel Ackermann steering, front-wheel drive) and verify that it
%   compiles.
%
%   report = BUILD_PLANT_UNKNOWN_VDB_MODEL()
%
% Scope (approved work package, U3c-1): replace the passenger-car
% suspension of the official PassVeh14DOF base with the locked
% "no suspension, wheel-block internal vertical" architecture; wire the
% rear steering chain (second-order actuator + deadband/backlash + rate
% limit + Ackermann map); land the harvester parameters from
% plant_unknown_params / plant_unknown_block_parameter_map; compile and
% audit. NOT in scope: open-loop acceptance (U4), closed loop, controller
% connection, scenario friction scaling, official experiments.
%
% Wheel configuration: FOUR scalar Combined Slip Wheel 2DOF blocks in two
% axle adapter subsystems. The front adapter contains FR and FL with the
% front parameter set; the rear adapter contains RR and RL with the rear
% parameter set. Each adapter preserves the former 2-wide top-level port
% contract while splitting its signals into two scalar library blocks.
%
% Input/force semantics of the VDB blocks were pinned by direct
% experiment on the official reference model:
%   * Body FSusp and MSusp are 3-by-4 SAE arrays with columns
%     [FL, FR, RL, RR]; the body computes r x F using a, b, w and h.
%   * Combined Slip Wheel uses a Z-up tire frame.  The builder converts
%     force, moment, state and scenario vectors exactly once at the
%     Vehicle Body SAE boundary; public state ports use project G01.
%   * Axle adapter ports: BrkPrs/AxlTrq/Vx/Vy/Camber/YawRate/Prs/Gnd/
%     Fext are 2-wide and ScaleFctrs is 54-wide; each adapter splits these
%     into scalar/27-wide inputs for its two wheel blocks.
%   * The body hitch parameters must be zeroed (dh = hl = hh = 0) or a
%     spurious moment appears.
%
% Declared approximations (verify in U4): rear axle forces are routed as
% a centreline resultant split equally between the two rear FSusp slots;
% rear wheel overturning Mx is not transmitted and the front axle carries
% all lateral load transfer.  A delay-free quasi-static algebraic closure
% distributes positive normal loads without adding state.  ScaleFctrs is
% fed as ones(27*N,1) at build time; scenario mu expansion is U4 work.

srcDir = fileparts(mfilename('fullpath'));
rootDir = fileparts(srcDir);
modelsDir = fullfile(rootDir, 'models');
resultsRoot = fullfile(rootDir, 'results', 'plant_unknown_vdb_build_compile');
addpath(rootDir, srcDir);

PU = plant_unknown_params();
mapping = plant_unknown_block_parameter_map(PU);
if ~mapping.pass
    error('PFCS:PlantUnknownVdbBuild:ParameterMap', ...
        'plant_unknown_block_parameter_map fails closed; build aborted.');
end

mdl = 'PlantUnknownVDB14DOF';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
load_system('vehdynlibeom');
load_system('vehdynlibtire');
cleanupModel = onCleanup(@() safeClose(mdl));

% ------------------------------------------------------------------ %
% Derived geometry (documented, PHYSICS_DERIVED_UNVALIDATED context)  %
% ------------------------------------------------------------------ %
g = PU.environment.gravity_m_s2;
tf = PU.geometry.track_front_m;
tr = PU.geometry.track_rear_m;
loadState = plant_unknown_load_schedule(0, PU);
bodyProps = plant_unknown_body_mass_properties(loadState, PU);
bodyMass = bodyProps.mass_kg;
bodyLr = bodyProps.cg_from_rear_m;
bodyLf = bodyProps.lf_m;
bodyH = bodyProps.cg_height_m;
frameS = diag([1, -1, -1]);
bodyInertiaSae = frameS * bodyProps.inertia_g01_kg_m2 * frameS;
totalWeight = loadState.total_weight_n;
frontStaticLoad = loadState.front_axle_load_n;
minWheelLoad = PU.domain.min_wheel_load_n;
wn = PU.steering.natural_frequency_rad_s;
zeta = PU.steering.damping_ratio;
deltaMax = PU.steering.virtual_wheel_limit_rad;
rateMax = PU.steering.rate_limit_rad_s;
deadband = PU.steering.deadband_rad;
backlash = PU.steering.backlash_rad;
kp = PU.speed_loop.kp;
ki = PU.speed_loop.ki;
torqueMax = PU.drive.max_traction_torque_nm;
torqueMin = PU.drive.max_braking_torque_nm;
prsNomFront = mapping.must_override.wheel_front.NOMPRES;
prsNomRear = mapping.must_override.wheel_rear.NOMPRES;
wheelbase = PU.geometry.wheelbase_m;
defFront = PU.tyre_vertical.static_deflection_ratio * ...
    PU.geometry.wheel_radius_front_m;
defRear = PU.tyre_vertical.static_deflection_ratio * ...
    PU.geometry.wheel_radius_rear_m;

% Wheel lateral stations follow the body convention found by experiment:
% y negative = right side. Wheel order everywhere = [FR, FL, RR, RL].
stations = struct( ...
    'FR', [+bodyLf, -tf / 2], ...
    'FL', [+bodyLf, +tf / 2], ...
    'RR', [-bodyLr, -tr / 2], ...
    'RL', [-bodyLr, +tr / 2]);
wheelOrder = {'FR', 'FL', 'RR', 'RL'};

% ------------------------------------------------------------------ %
% Top-level inports                                                   %
% ------------------------------------------------------------------ %
add_block('simulink/Sources/In1', [mdl '/delta_cmd']);
add_block('simulink/Sources/In1', [mdl '/vx_ref']);
add_block('simulink/Sources/In1', [mdl '/ext_force_b']);
add_block('simulink/Sources/In1', [mdl '/ext_moment_b']);
add_block('simulink/Sources/In1', [mdl '/wind_xyz']);
set_param([mdl '/delta_cmd'], 'PortDimensions', '1');
set_param([mdl '/vx_ref'], 'PortDimensions', '1');
set_param([mdl '/ext_force_b'], 'PortDimensions', '[3 1]');
set_param([mdl '/ext_moment_b'], 'PortDimensions', '[3 1]');
set_param([mdl '/wind_xyz'], 'PortDimensions', '[3 1]');

% ------------------------------------------------------------------ %
% Steering actuator (rear): cmd -> deadband -> backlash -> 2nd order   %
% -> rate limit -> saturation -> delta_virtual                         %
% ------------------------------------------------------------------ %
act = [mdl '/Steering Actuator Rear'];
add_block('simulink/Ports & Subsystems/Subsystem', act);
delete_line(act, 'In1/1', 'Out1/1');
delete_block([act '/In1']);
delete_block([act '/Out1']);
add_block('simulink/Sources/In1', [act '/cmd']);
set_param([act '/cmd'], 'Name', 'cmd');
set_param([act '/cmd'], 'Port', '1');
add_block('simulink/Discontinuities/Dead Zone', [act '/Deadzone']);
set_param([act '/Deadzone'], 'LowerValue', num2str(-deadband));
set_param([act '/Deadzone'], 'UpperValue', num2str(deadband));
add_block('simulink/Discontinuities/Backlash', [act '/Backlash']);
set_param([act '/Backlash'], 'InitialOutput', '0');
set_param([act '/Backlash'], 'BacklashWidth', num2str(backlash));
add_block('simulink/Continuous/Transfer Fcn', [act '/Actuator2nd']);
set_param([act '/Actuator2nd'], 'Numerator', num2str(wn^2));
set_param([act '/Actuator2nd'], 'Denominator', ...
    sprintf('[1 %s %s]', num2str(2 * zeta * wn), num2str(wn^2)));
add_block('simulink/Discontinuities/Rate Limiter', [act '/RateLimit']);
set_param([act '/RateLimit'], 'RisingSlewLimit', num2str(rateMax));
set_param([act '/RateLimit'], 'FallingSlewLimit', num2str(-rateMax));
set_param([act '/RateLimit'], 'InitialCondition', '0');
add_block('simulink/Discontinuities/Saturation', [act '/AngleSaturation']);
set_param([act '/AngleSaturation'], 'UpperLimit', num2str(deltaMax));
set_param([act '/AngleSaturation'], 'LowerLimit', num2str(-deltaMax));
add_block('simulink/Sinks/Out1', [act '/deltaVirtual']);
set_param([act '/deltaVirtual'], 'Name', 'deltaVirtual');
set_param([act '/deltaVirtual'], 'Port', '1');
add_line(act, 'cmd/1', 'Deadzone/1', 'autorouting', 'on');
add_line(act, 'Deadzone/1', 'Backlash/1', 'autorouting', 'on');
add_line(act, 'Backlash/1', 'Actuator2nd/1', 'autorouting', 'on');
add_line(act, 'Actuator2nd/1', 'RateLimit/1', 'autorouting', 'on');
add_line(act, 'RateLimit/1', 'AngleSaturation/1', 'autorouting', 'on');
add_line(act, 'AngleSaturation/1', 'deltaVirtual/1', 'autorouting', 'on');

% ------------------------------------------------------------------ %
% Ackermann map (continuous form, U1 contract section 6)              %
% ------------------------------------------------------------------ %
ack = [mdl '/Ackermann Rear'];
add_block('simulink/Ports & Subsystems/Subsystem', ack);
delete_line(ack, 'In1/1', 'Out1/1');
delete_block([ack '/In1']);
delete_block([ack '/Out1']);
add_block('simulink/Sources/In1', [ack '/dv']);
set_param([ack '/dv'], 'Name', 'dv');
set_param([ack '/dv'], 'Port', '1');
add_block('simulink/Math Operations/Trigonometric Function', [ack '/Tan']);
set_param([ack '/Tan'], 'Operator', 'tan');
add_block('simulink/Math Operations/Gain', [ack '/GainL']);
set_param([ack '/GainL'], 'Gain', num2str(wheelbase));
add_block('simulink/Math Operations/Gain', [ack '/GainHalfTrack']);
set_param([ack '/GainHalfTrack'], 'Gain', num2str(tr / 2));
add_block('simulink/Sources/Constant', [ack '/Wheelbase']);
set_param([ack '/Wheelbase'], 'Value', num2str(wheelbase));
add_block('simulink/Math Operations/Sum', [ack '/SumL']);
set_param([ack '/SumL'], 'Inputs', '++');
add_block('simulink/Math Operations/Sum', [ack '/SumR']);
set_param([ack '/SumR'], 'Inputs', '+-');
add_block('simulink/Math Operations/Product', [ack '/DivL']);
set_param([ack '/DivL'], 'Inputs', '*/');
add_block('simulink/Math Operations/Product', [ack '/DivR']);
set_param([ack '/DivR'], 'Inputs', '*/');
add_block('simulink/Math Operations/Trigonometric Function', [ack '/AtanL']);
set_param([ack '/AtanL'], 'Operator', 'atan');
add_block('simulink/Math Operations/Trigonometric Function', [ack '/AtanR']);
set_param([ack '/AtanR'], 'Operator', 'atan');
add_block('simulink/Sinks/Out1', [ack '/dl']);
set_param([ack '/dl'], 'Name', 'dl');
set_param([ack '/dl'], 'Port', '1');
add_block('simulink/Sinks/Out1', [ack '/dr']);
set_param([ack '/dr'], 'Name', 'dr');
set_param([ack '/dr'], 'Port', '2');
add_line(ack, 'dv/1', 'Tan/1', 'autorouting', 'on');
add_line(ack, 'Tan/1', 'GainL/1', 'autorouting', 'on');
add_line(ack, 'Tan/1', 'GainHalfTrack/1', 'autorouting', 'on');
add_line(ack, 'Wheelbase/1', 'SumL/1', 'autorouting', 'on');
add_line(ack, 'GainHalfTrack/1', 'SumL/2', 'autorouting', 'on');
add_line(ack, 'Wheelbase/1', 'SumR/1', 'autorouting', 'on');
add_line(ack, 'GainHalfTrack/1', 'SumR/2', 'autorouting', 'on');
add_line(ack, 'GainL/1', 'DivL/1', 'autorouting', 'on');
add_line(ack, 'SumL/1', 'DivL/2', 'autorouting', 'on');
add_line(ack, 'GainL/1', 'DivR/1', 'autorouting', 'on');
add_line(ack, 'SumR/1', 'DivR/2', 'autorouting', 'on');
add_line(ack, 'DivL/1', 'AtanL/1', 'autorouting', 'on');
add_line(ack, 'DivR/1', 'AtanR/1', 'autorouting', 'on');
add_line(ack, 'AtanL/1', 'dl/1', 'autorouting', 'on');
add_line(ack, 'AtanR/1', 'dr/1', 'autorouting', 'on');

% ------------------------------------------------------------------ %
% Speed loop (front axle): PI + back-calculation anti-windup           %
% ------------------------------------------------------------------ %
sl = [mdl '/Speed Loop Front'];
add_block('simulink/Ports & Subsystems/Subsystem', sl);
delete_line(sl, 'In1/1', 'Out1/1');
delete_block([sl '/In1']);
delete_block([sl '/Out1']);
add_block('simulink/Sources/In1', [sl '/vrex']);
set_param([sl '/vrex'], 'Name', 'vrex');
set_param([sl '/vrex'], 'Port', '1');
add_block('simulink/Sources/In1', [sl '/vx']);
set_param([sl '/vx'], 'Name', 'vx');
set_param([sl '/vx'], 'Port', '2');
add_block('simulink/Math Operations/Sum', [sl '/Err']);
set_param([sl '/Err'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [sl '/Kp']);
set_param([sl '/Kp'], 'Gain', num2str(kp));
add_block('simulink/Math Operations/Gain', [sl '/Ki']);
set_param([sl '/Ki'], 'Gain', num2str(ki));
add_block('simulink/Continuous/Integrator', [sl '/Integrator']);
set_param([sl '/Integrator'], 'InitialCondition', '0');
add_block('simulink/Math Operations/Sum', [sl '/Tunsat']);
set_param([sl '/Tunsat'], 'Inputs', '++');
add_block('simulink/Discontinuities/Saturation', [sl '/Tsat']);
set_param([sl '/Tsat'], 'UpperLimit', num2str(torqueMax));
set_param([sl '/Tsat'], 'LowerLimit', num2str(torqueMin));
add_block('simulink/Math Operations/Sum', [sl '/AntiWindup']);
set_param([sl '/AntiWindup'], 'Inputs', '-+');
add_block('simulink/Math Operations/Gain', [sl '/Kb']);
set_param([sl '/Kb'], 'Gain', num2str(1 / kp));
add_block('simulink/Math Operations/Sum', [sl '/IntIn']);
set_param([sl '/IntIn'], 'Inputs', '++');
add_block('simulink/Sinks/Out1', [sl '/Tf']);
set_param([sl '/Tf'], 'Name', 'Tf');
set_param([sl '/Tf'], 'Port', '1');
add_line(sl, 'vrex/1', 'Err/1', 'autorouting', 'on');
add_line(sl, 'vx/1', 'Err/2', 'autorouting', 'on');
add_line(sl, 'Err/1', 'Kp/1', 'autorouting', 'on');
add_line(sl, 'Err/1', 'Ki/1', 'autorouting', 'on');
add_line(sl, 'Ki/1', 'IntIn/1', 'autorouting', 'on');
add_line(sl, 'IntIn/1', 'Integrator/1', 'autorouting', 'on');
add_line(sl, 'Kp/1', 'Tunsat/1', 'autorouting', 'on');
add_line(sl, 'Integrator/1', 'Tunsat/2', 'autorouting', 'on');
add_line(sl, 'Tunsat/1', 'Tsat/1', 'autorouting', 'on');
add_line(sl, 'Tsat/1', 'Tf/1', 'autorouting', 'on');
add_line(sl, 'Tunsat/1', 'AntiWindup/1', 'autorouting', 'on');
add_line(sl, 'Tsat/1', 'AntiWindup/2', 'autorouting', 'on');
add_line(sl, 'AntiWindup/1', 'Kb/1', 'autorouting', 'on');
add_line(sl, 'Kb/1', 'IntIn/2', 'autorouting', 'on');

% ------------------------------------------------------------------ %
% Vehicle Body 6DOF                                                    %
% ------------------------------------------------------------------ %
body = [mdl '/Vehicle Body 6DOF'];
add_block('vehdynlibeom/Vehicle Body 6DOF', body);
set_param(body, 'm', num2str(bodyMass));
set_param(body, 'a', num2str(bodyLf, 17));
set_param(body, 'b', num2str(bodyLr, 17));
set_param(body, 'h', num2str(bodyH, 17));
set_param(body, 'Iveh', mat2str(bodyInertiaSae, 17));
set_param(body, 'w', mat2str([tf tr]));
set_param(body, 'g', num2str(g));
set_param(body, 'dh', '0');
set_param(body, 'hl', '0');
set_param(body, 'hh', '0');
set_param(body, 'z1m', '0');
set_param(body, 'z2m', '0');
set_param(body, 'z3m', '0');
set_param(body, 'z4m', '0');
set_param(body, 'z5m', '0');
set_param(body, 'z6m', '0');
set_param(body, 'z7m', '0');
set_param(body, 'Xe_o', '[0,0,0]');
set_param(body, 'xbdot_o', '[0,0,0]');
set_param(body, 'eul_o', '[0,0,0]');
set_param(body, 'p_o', '[0,0,0]');

% ------------------------------------------------------------------ %
% Two axle adapters containing four scalar wheel blocks in total.      %
% The adapter top-level ports remain 2-wide for existing routing.      %
% ------------------------------------------------------------------ %
wheelF = [mdl '/Wheel Front 2DOF'];
wheelR = [mdl '/Wheel Rear 2DOF'];
wheelFrontPaths = addScalarWheelPair(wheelF, {'FR', 'FL'}, ...
    mapping.must_override.wheel_front, defFront, prsNomFront);
wheelRearPaths = addScalarWheelPair(wheelR, {'RR', 'RL'}, ...
    mapping.must_override.wheel_rear, defRear, prsNomRear);
wheelPaths = [wheelFrontPaths, wheelRearPaths];

% ------------------------------------------------------------------ %
% Body state distribution                                              %
% ------------------------------------------------------------------ %
bodyFrameOutputs = {'Vb', 2; 'Pqr', 3; 'Euler', 5; 'Xe', 6};
for k = 1:size(bodyFrameOutputs, 1)
    gainName = ['Body ' bodyFrameOutputs{k, 1} ' To G01'];
    add_block('simulink/Math Operations/Gain', [mdl '/' gainName]);
    set_param([mdl '/' gainName], 'Gain', mat2str(frameS), ...
        'Multiplication', 'Matrix(K*u)');
    add_line(mdl, sprintf('Vehicle Body 6DOF/%d', ...
        bodyFrameOutputs{k, 2}), [gainName '/1'], 'autorouting', 'on');
end
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxVb']);
set_param([mdl '/DemuxVb'], 'Outputs', '3');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxPqr']);
set_param([mdl '/DemuxPqr'], 'Outputs', '3');
add_line(mdl, 'Body Vb To G01/1', 'DemuxVb/1', 'autorouting', 'on');
add_line(mdl, 'Body Pqr To G01/1', 'DemuxPqr/1', 'autorouting', 'on');
% vx = DemuxVb/1, vy = DemuxVb/2, r = DemuxPqr/3.

% ------------------------------------------------------------------ %
% Wheel kinematics: per-wheel Vx, Vy, Camber, YawRate                  %
% ------------------------------------------------------------------ %
add_block('simulink/Continuous/Derivative', [mdl '/DeltaDotRL']);
add_block('simulink/Continuous/Derivative', [mdl '/DeltaDotRR']);
add_line(mdl, 'Ackermann Rear/1', 'DeltaDotRL/1', 'autorouting', 'on');
add_line(mdl, 'Ackermann Rear/2', 'DeltaDotRR/1', 'autorouting', 'on');

vxW = cell(1, 4);
vyW = cell(1, 4);
for i = 1:4
    tag = wheelOrder{i};
    st = stations.(tag);
    isFront = strncmp(tag, 'F', 1);
    add_block('simulink/Math Operations/Gain', [mdl '/GainY ' tag]);
    set_param([mdl '/GainY ' tag], 'Gain', num2str(st(2)));
    add_block('simulink/Math Operations/Gain', [mdl '/GainX ' tag]);
    set_param([mdl '/GainX ' tag], 'Gain', num2str(st(1), 17));
    add_block('simulink/Math Operations/Sum', [mdl '/VxHub ' tag]);
    set_param([mdl '/VxHub ' tag], 'Inputs', '+-');
    add_block('simulink/Math Operations/Sum', [mdl '/VyHub ' tag]);
    set_param([mdl '/VyHub ' tag], 'Inputs', '++');
    add_line(mdl, 'DemuxVb/1', ['VxHub ' tag '/1'], 'autorouting', 'on');
    add_line(mdl, 'DemuxVb/2', ['VyHub ' tag '/1'], 'autorouting', 'on');
    add_line(mdl, 'DemuxPqr/3', ['GainY ' tag '/1'], 'autorouting', 'on');
    add_line(mdl, 'DemuxPqr/3', ['GainX ' tag '/1'], 'autorouting', 'on');
    add_line(mdl, ['GainY ' tag '/1'], ['VxHub ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['GainX ' tag '/1'], ['VyHub ' tag '/2'], ...
        'autorouting', 'on');
    if isFront
        vxW{i} = ['VxHub ' tag '/1'];
        vyW{i} = ['VyHub ' tag '/1'];
    else
        if strcmp(tag, 'RL')
            steerSrc = 'Ackermann Rear/1';
            dotSrc = 'DeltaDotRL/1';
        else
            steerSrc = 'Ackermann Rear/2';
            dotSrc = 'DeltaDotRR/1';
        end
        add_block('simulink/Math Operations/Trigonometric Function', ...
            [mdl '/Cos ' tag]);
        set_param([mdl '/Cos ' tag], 'Operator', 'cos');
        add_block('simulink/Math Operations/Trigonometric Function', ...
            [mdl '/Sin ' tag]);
        set_param([mdl '/Sin ' tag], 'Operator', 'sin');
        add_block('simulink/Math Operations/Gain', [mdl '/NegSin ' tag]);
        set_param([mdl '/NegSin ' tag], 'Gain', '-1');
        add_block('simulink/Math Operations/Product', [mdl '/P1 ' tag]);
        set_param([mdl '/P1 ' tag], 'Inputs', '**');
        add_block('simulink/Math Operations/Product', [mdl '/P2 ' tag]);
        set_param([mdl '/P2 ' tag], 'Inputs', '**');
        add_block('simulink/Math Operations/Product', [mdl '/P3 ' tag]);
        set_param([mdl '/P3 ' tag], 'Inputs', '**');
        add_block('simulink/Math Operations/Product', [mdl '/P4 ' tag]);
        set_param([mdl '/P4 ' tag], 'Inputs', '**');
        add_block('simulink/Math Operations/Sum', [mdl '/VxW ' tag]);
        set_param([mdl '/VxW ' tag], 'Inputs', '++');
        add_block('simulink/Math Operations/Sum', [mdl '/VyW ' tag]);
        set_param([mdl '/VyW ' tag], 'Inputs', '++');
        add_block('simulink/Math Operations/Sum', [mdl '/YawRate ' tag]);
        set_param([mdl '/YawRate ' tag], 'Inputs', '++');
        add_line(mdl, steerSrc, ['Cos ' tag '/1'], 'autorouting', 'on');
        add_line(mdl, steerSrc, ['Sin ' tag '/1'], 'autorouting', 'on');
        add_line(mdl, ['Sin ' tag '/1'], ['NegSin ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, ['Cos ' tag '/1'], ['P1 ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, ['VxHub ' tag '/1'], ['P1 ' tag '/2'], ...
            'autorouting', 'on');
        add_line(mdl, ['Sin ' tag '/1'], ['P2 ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, ['VyHub ' tag '/1'], ['P2 ' tag '/2'], ...
            'autorouting', 'on');
        add_line(mdl, ['NegSin ' tag '/1'], ['P3 ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, ['VxHub ' tag '/1'], ['P3 ' tag '/2'], ...
            'autorouting', 'on');
        add_line(mdl, ['Cos ' tag '/1'], ['P4 ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, ['VyHub ' tag '/1'], ['P4 ' tag '/2'], ...
            'autorouting', 'on');
        add_line(mdl, ['P1 ' tag '/1'], ['VxW ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, ['P2 ' tag '/1'], ['VxW ' tag '/2'], ...
            'autorouting', 'on');
        add_line(mdl, ['P3 ' tag '/1'], ['VyW ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, ['P4 ' tag '/1'], ['VyW ' tag '/2'], ...
            'autorouting', 'on');
        add_line(mdl, 'DemuxPqr/3', ['YawRate ' tag '/1'], ...
            'autorouting', 'on');
        add_line(mdl, dotSrc, ['YawRate ' tag '/2'], 'autorouting', 'on');
        vxW{i} = ['VxW ' tag '/1'];
        vyW{i} = ['VyW ' tag '/1'];
        yawW.(tag) = ['YawRate ' tag '/1'];
    end
end

% Pack 2-wide vectors: front [FR; FL], rear [RR; RL].
add_block('simulink/Signal Routing/Mux', [mdl '/MuxVxW_F']);
set_param([mdl '/MuxVxW_F'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxVyW_F']);
set_param([mdl '/MuxVyW_F'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxYawW_F']);
set_param([mdl '/MuxYawW_F'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxVxW_R']);
set_param([mdl '/MuxVxW_R'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxVyW_R']);
set_param([mdl '/MuxVyW_R'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxYawW_R']);
set_param([mdl '/MuxYawW_R'], 'Inputs', '2');
for k = 1:4
    tag = wheelOrder{k};
    isFront = strncmp(tag, 'F', 1);
    if isFront
        sfix = '_F';
        pos = k;
    else
        sfix = '_R';
        pos = k - 2;
    end
    add_line(mdl, vxW{k}, sprintf('MuxVxW%s/%d', sfix, pos), ...
        'autorouting', 'on');
    add_line(mdl, vyW{k}, sprintf('MuxVyW%s/%d', sfix, pos), ...
        'autorouting', 'on');
    if isFront
        add_line(mdl, 'DemuxPqr/3', sprintf('MuxYawW%s/%d', sfix, pos), ...
            'autorouting', 'on');
    else
        add_line(mdl, yawW.(tag), sprintf('MuxYawW%s/%d', sfix, pos), ...
            'autorouting', 'on');
    end
end

% Wheel inputs per block: BrkPrs zeros(2,1), Vx, Vy, Camber 0, YawRate,
% Prs, Gnd 0, Fext zeros(2,1), ScaleFctrs ones(54,1); AxlTrq wired below.
add_block('simulink/Sources/Constant', [mdl '/BrkPrs2']);
set_param([mdl '/BrkPrs2'], 'Value', 'zeros(2,1)');
add_block('simulink/Sources/Constant', [mdl '/Camber2']);
set_param([mdl '/Camber2'], 'Value', 'zeros(2,1)');
add_block('simulink/Sources/Constant', [mdl '/PrsF2']);
set_param([mdl '/PrsF2'], 'Value', sprintf('%s*ones(2,1)', ...
    num2str(prsNomFront)));
add_block('simulink/Sources/Constant', [mdl '/PrsR2']);
set_param([mdl '/PrsR2'], 'Value', sprintf('%s*ones(2,1)', ...
    num2str(prsNomRear)));
add_block('simulink/Sources/Constant', [mdl '/Gnd2']);
set_param([mdl '/Gnd2'], 'Value', 'zeros(2,1)');
add_block('simulink/Sources/Constant', [mdl '/ScaleFctrs54']);
set_param([mdl '/ScaleFctrs54'], 'Value', 'ones(54,1)');
add_line(mdl, 'BrkPrs2/1', 'Wheel Front 2DOF/1', 'autorouting', 'on');
add_line(mdl, 'BrkPrs2/1', 'Wheel Rear 2DOF/1', 'autorouting', 'on');
add_line(mdl, 'MuxVxW_F/1', 'Wheel Front 2DOF/3', 'autorouting', 'on');
add_line(mdl, 'MuxVyW_F/1', 'Wheel Front 2DOF/4', 'autorouting', 'on');
add_line(mdl, 'Camber2/1', 'Wheel Front 2DOF/5', 'autorouting', 'on');
add_line(mdl, 'MuxYawW_F/1', 'Wheel Front 2DOF/6', 'autorouting', 'on');
add_line(mdl, 'PrsF2/1', 'Wheel Front 2DOF/7', 'autorouting', 'on');
add_line(mdl, 'Gnd2/1', 'Wheel Front 2DOF/8', 'autorouting', 'on');
add_line(mdl, 'ScaleFctrs54/1', 'Wheel Front 2DOF/10', ...
    'autorouting', 'on');
add_line(mdl, 'MuxVxW_R/1', 'Wheel Rear 2DOF/3', 'autorouting', 'on');
add_line(mdl, 'MuxVyW_R/1', 'Wheel Rear 2DOF/4', 'autorouting', 'on');
add_line(mdl, 'Camber2/1', 'Wheel Rear 2DOF/5', 'autorouting', 'on');
add_line(mdl, 'MuxYawW_R/1', 'Wheel Rear 2DOF/6', 'autorouting', 'on');
add_line(mdl, 'PrsR2/1', 'Wheel Rear 2DOF/7', 'autorouting', 'on');
add_line(mdl, 'Gnd2/1', 'Wheel Rear 2DOF/8', 'autorouting', 'on');
add_line(mdl, 'ScaleFctrs54/1', 'Wheel Rear 2DOF/10', ...
    'autorouting', 'on');

% ------------------------------------------------------------------ %
% Drive torque: front pair [T/2; T/2], rear pair [0; 0]                %
% ------------------------------------------------------------------ %
add_line(mdl, 'vx_ref/1', 'Speed Loop Front/1', 'autorouting', 'on');
add_line(mdl, 'DemuxVb/1', 'Speed Loop Front/2', 'autorouting', 'on');
add_block('simulink/Math Operations/Gain', [mdl '/HalfTorque']);
set_param([mdl '/HalfTorque'], 'Gain', '0.5');
add_line(mdl, 'Speed Loop Front/1', 'HalfTorque/1', 'autorouting', 'on');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxAxlTrqF']);
set_param([mdl '/MuxAxlTrqF'], 'Inputs', '2');
add_line(mdl, 'HalfTorque/1', 'MuxAxlTrqF/1', 'autorouting', 'on');
add_line(mdl, 'HalfTorque/1', 'MuxAxlTrqF/2', 'autorouting', 'on');
add_line(mdl, 'MuxAxlTrqF/1', 'Wheel Front 2DOF/2', 'autorouting', 'on');
add_block('simulink/Sources/Constant', [mdl '/RearTorque']);
set_param([mdl '/RearTorque'], 'Value', 'zeros(2,1)');
add_line(mdl, 'RearTorque/1', 'Wheel Rear 2DOF/2', 'autorouting', 'on');

% ------------------------------------------------------------------ %
% Force routing: per-wheel wheel forces -> body FSusp/MSusp with the   %
% D3 rear centre-pivot routing.                                        %
% Front block outputs (2-wide, order [FR; FL]): Omega/2 Fx/3 Fy/4      %
% Fz/5 Mx/6 My/7 Mz/8. Rear block (2-wide, [RR; RL]).                  %
% ------------------------------------------------------------------ %
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxFxF']);
set_param([mdl '/DemuxFxF'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxFyF']);
set_param([mdl '/DemuxFyF'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxFzF']);
set_param([mdl '/DemuxFzF'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxMxF']);
set_param([mdl '/DemuxMxF'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxMyF']);
set_param([mdl '/DemuxMyF'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxMzF']);
set_param([mdl '/DemuxMzF'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxFxR']);
set_param([mdl '/DemuxFxR'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxFyR']);
set_param([mdl '/DemuxFyR'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxFzR']);
set_param([mdl '/DemuxFzR'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxMxR']);
set_param([mdl '/DemuxMxR'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxMyR']);
set_param([mdl '/DemuxMyR'], 'Outputs', '2');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxMzR']);
set_param([mdl '/DemuxMzR'], 'Outputs', '2');
add_line(mdl, 'Wheel Front 2DOF/3', 'DemuxFxF/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/4', 'DemuxFyF/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/5', 'DemuxFzF/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/6', 'DemuxMxF/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/7', 'DemuxMyF/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/8', 'DemuxMzF/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/3', 'DemuxFxR/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/4', 'DemuxFyR/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/5', 'DemuxFzR/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/6', 'DemuxMxR/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/7', 'DemuxMyR/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/8', 'DemuxMzR/1', 'autorouting', 'on');

% Rear force rotation into body frame (per rear wheel).
forceFxR = cell(1, 2);
forceFyR = cell(1, 2);
momentMyR = cell(1, 2);
for j = 1:2
    tag = wheelOrder{j + 2};   % RR, RL
    add_block('simulink/Math Operations/Trigonometric Function', ...
        [mdl '/FCos ' tag]);
    set_param([mdl '/FCos ' tag], 'Operator', 'cos');
    add_block('simulink/Math Operations/Trigonometric Function', ...
        [mdl '/FSin ' tag]);
    set_param([mdl '/FSin ' tag], 'Operator', 'sin');
    add_block('simulink/Math Operations/Gain', [mdl '/FNegSin ' tag]);
    set_param([mdl '/FNegSin ' tag], 'Gain', '-1');
    add_block('simulink/Math Operations/Product', [mdl '/FP1 ' tag]);
    set_param([mdl '/FP1 ' tag], 'Inputs', '**');
    add_block('simulink/Math Operations/Product', [mdl '/FP2 ' tag]);
    set_param([mdl '/FP2 ' tag], 'Inputs', '**');
    add_block('simulink/Math Operations/Product', [mdl '/FP3 ' tag]);
    set_param([mdl '/FP3 ' tag], 'Inputs', '**');
    add_block('simulink/Math Operations/Product', [mdl '/FP4 ' tag]);
    set_param([mdl '/FP4 ' tag], 'Inputs', '**');
    add_block('simulink/Math Operations/Sum', [mdl '/FxB ' tag]);
    % FP2=(-sin(delta))*Fy, therefore '+' gives cos*Fx-sin*Fy.
    set_param([mdl '/FxB ' tag], 'Inputs', '++');
    add_block('simulink/Math Operations/Sum', [mdl '/FyB ' tag]);
    set_param([mdl '/FyB ' tag], 'Inputs', '++');
    add_block('simulink/Math Operations/Product', [mdl '/MyP1 ' tag]);
    set_param([mdl '/MyP1 ' tag], 'Inputs', '**');
    add_block('simulink/Math Operations/Product', [mdl '/MyP2 ' tag]);
    set_param([mdl '/MyP2 ' tag], 'Inputs', '**');
    add_block('simulink/Math Operations/Sum', [mdl '/MyB ' tag]);
    set_param([mdl '/MyB ' tag], 'Inputs', '++');
    if strcmp(tag, 'RL')
        steerSrc = 'Ackermann Rear/1';
    else
        steerSrc = 'Ackermann Rear/2';
    end
    add_line(mdl, steerSrc, ['FCos ' tag '/1'], 'autorouting', 'on');
    add_line(mdl, steerSrc, ['FSin ' tag '/1'], 'autorouting', 'on');
    add_line(mdl, ['FSin ' tag '/1'], ['FNegSin ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, ['FCos ' tag '/1'], ['FP1 ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, sprintf('DemuxFxR/%d', j), ['FP1 ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['FNegSin ' tag '/1'], ['FP2 ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, sprintf('DemuxFyR/%d', j), ['FP2 ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['FSin ' tag '/1'], ['FP3 ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, sprintf('DemuxFxR/%d', j), ['FP3 ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['FCos ' tag '/1'], ['FP4 ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, sprintf('DemuxFyR/%d', j), ['FP4 ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['FP1 ' tag '/1'], ['FxB ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, ['FP2 ' tag '/1'], ['FxB ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['FP3 ' tag '/1'], ['FyB ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, ['FP4 ' tag '/1'], ['FyB ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['FSin ' tag '/1'], ['MyP1 ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, sprintf('DemuxMxR/%d', j), ['MyP1 ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['FCos ' tag '/1'], ['MyP2 ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, sprintf('DemuxMyR/%d', j), ['MyP2 ' tag '/2'], ...
        'autorouting', 'on');
    add_line(mdl, ['MyP1 ' tag '/1'], ['MyB ' tag '/1'], ...
        'autorouting', 'on');
    add_line(mdl, ['MyP2 ' tag '/1'], ['MyB ' tag '/2'], ...
        'autorouting', 'on');
    forceFxR{j} = ['FxB ' tag '/1'];
    forceFyR{j} = ['FyB ' tag '/1'];
    momentMyR{j} = ['MyB ' tag '/1'];
end

% Tire/project G01 is x-forward/y-left/z-up; Vehicle Body is SAE
% x-forward/y-right/z-down.  Rotate rear vectors in G01 first, then apply
% S=diag(1,-1,-1) component signs at the Body boundary.  Public wheel
% forces remain the raw tire-frame values.
frontTags = {'FR', 'FL'};
for j = 1:2
    tag = frontTags{j};
    for component = {'Fy', 'My', 'Mz'}
        name = [component{1} 'ToBody ' tag];
        add_block('simulink/Math Operations/Gain', [mdl '/' name]);
        set_param([mdl '/' name], 'Gain', '-1');
        add_line(mdl, sprintf('Demux%sF/%d', component{1}, j), ...
            [name '/1'], 'autorouting', 'on');
    end
end
forceFyRBody = cell(1, 2);
momentMyRBody = cell(1, 2);
momentMzRBody = cell(1, 2);
for j = 1:2
    tag = wheelOrder{j + 2};
    names = {['RearFyToBody ' tag], ['RearMyToBody ' tag], ...
        ['RearMzToBody ' tag]};
    sources = {forceFyR{j}, momentMyR{j}, sprintf('DemuxMzR/%d', j)};
    for k = 1:3
        add_block('simulink/Math Operations/Gain', [mdl '/' names{k}]);
        set_param([mdl '/' names{k}], 'Gain', '-1');
        add_line(mdl, sources{k}, [names{k} '/1'], 'autorouting', 'on');
    end
    forceFyRBody{j} = [names{1} '/1'];
    momentMyRBody{j} = [names{2} '/1'];
    momentMzRBody{j} = [names{3} '/1'];
end

% Rear resultant: sum RR + RL, halve, feed both rear FSusp slots.
add_block('simulink/Math Operations/Sum', [mdl '/RearFxSum']);
set_param([mdl '/RearFxSum'], 'Inputs', '++');
add_block('simulink/Math Operations/Sum', [mdl '/RearFySum']);
set_param([mdl '/RearFySum'], 'Inputs', '++');
add_block('simulink/Math Operations/Sum', [mdl '/RearFzSum']);
set_param([mdl '/RearFzSum'], 'Inputs', '++');
add_block('simulink/Math Operations/Gain', [mdl '/RearFxHalf']);
set_param([mdl '/RearFxHalf'], 'Gain', '0.5');
add_block('simulink/Math Operations/Gain', [mdl '/RearFyHalf']);
set_param([mdl '/RearFyHalf'], 'Gain', '0.5');
add_block('simulink/Math Operations/Gain', [mdl '/RearFzHalf']);
set_param([mdl '/RearFzHalf'], 'Gain', '0.5');
add_line(mdl, forceFxR{1}, 'RearFxSum/1', 'autorouting', 'on');
add_line(mdl, forceFxR{2}, 'RearFxSum/2', 'autorouting', 'on');
add_line(mdl, forceFyRBody{1}, 'RearFySum/1', 'autorouting', 'on');
add_line(mdl, forceFyRBody{2}, 'RearFySum/2', 'autorouting', 'on');
add_line(mdl, 'DemuxFzR/1', 'RearFzSum/1', 'autorouting', 'on');
add_line(mdl, 'DemuxFzR/2', 'RearFzSum/2', 'autorouting', 'on');
add_line(mdl, 'RearFxSum/1', 'RearFxHalf/1', 'autorouting', 'on');
add_line(mdl, 'RearFySum/1', 'RearFyHalf/1', 'autorouting', 'on');
add_line(mdl, 'RearFzSum/1', 'RearFzHalf/1', 'autorouting', 'on');

% Convert tyre-ground vertical reactions to forces transmitted to the body
% by removing each wheel's unsprung weight.  Public Fz outputs below retain
% the original tyre-ground reactions.
add_block('simulink/Math Operations/Bias', [mdl '/FzBody FR']);
set_param([mdl '/FzBody FR'], 'Bias', ...
    num2str(-PU.axle.unsprung_mass_front_kg * g));
add_block('simulink/Math Operations/Bias', [mdl '/FzBody FL']);
set_param([mdl '/FzBody FL'], 'Bias', ...
    num2str(-PU.axle.unsprung_mass_front_kg * g));
add_block('simulink/Math Operations/Bias', [mdl '/FzBody Rear']);
set_param([mdl '/FzBody Rear'], 'Bias', ...
    num2str(-PU.axle.unsprung_mass_rear_kg * g));
add_line(mdl, 'DemuxFzF/1', 'FzBody FR/1', 'autorouting', 'on');
add_line(mdl, 'DemuxFzF/2', 'FzBody FL/1', 'autorouting', 'on');
add_line(mdl, 'RearFzHalf/1', 'FzBody Rear/1', 'autorouting', 'on');

% Combined Slip Wheel reports tyre-ground Fz in the tyre Z-up frame,
% whereas Vehicle Body 6DOF uses the SAE Z-down body frame.  Reverse only
% the vertical component at this boundary; public Fz outputs remain the
% positive tyre-ground reactions.
add_block('simulink/Math Operations/Gain', [mdl '/FzToBody FR']);
set_param([mdl '/FzToBody FR'], 'Gain', '-1');
add_block('simulink/Math Operations/Gain', [mdl '/FzToBody FL']);
set_param([mdl '/FzToBody FL'], 'Gain', '-1');
add_block('simulink/Math Operations/Gain', [mdl '/FzToBody Rear']);
set_param([mdl '/FzToBody Rear'], 'Gain', '-1');
add_line(mdl, 'FzBody FR/1', 'FzToBody FR/1', 'autorouting', 'on');
add_line(mdl, 'FzBody FL/1', 'FzToBody FL/1', 'autorouting', 'on');
add_line(mdl, 'FzBody Rear/1', 'FzToBody Rear/1', 'autorouting', 'on');

% FSusp is a 3-by-4 matrix with body-block columns [FL, FR, RL, RR].
add_block('simulink/Signal Routing/Mux', [mdl '/MuxFSusp']);
set_param([mdl '/MuxFSusp'], 'Inputs', '12');
fsuspSources = {'DemuxFxF/2', 'FyToBody FL/1', 'FzToBody FL/1', ...
    'DemuxFxF/1', 'FyToBody FR/1', 'FzToBody FR/1', ...
    'RearFxHalf/1', 'RearFyHalf/1', 'FzToBody Rear/1', ...
    'RearFxHalf/1', 'RearFyHalf/1', 'FzToBody Rear/1'};
for k = 1:12
    add_line(mdl, fsuspSources{k}, sprintf('MuxFSusp/%d', k), ...
        'autorouting', 'on');
end
add_block('simulink/Math Operations/Reshape', [mdl '/ReshapeFSusp']);
set_param([mdl '/ReshapeFSusp'], 'OutputDimensionality', 'Customize', ...
    'OutputDimensions', '[3 4]');
add_line(mdl, 'MuxFSusp/1', 'ReshapeFSusp/1', 'autorouting', 'on');
add_line(mdl, 'ReshapeFSusp/1', 'Vehicle Body 6DOF/1', ...
    'autorouting', 'on');

% MSusp uses the same [FL, FR, RL, RR] columns.  The rear centre pivot
% transmits no roll moment; rear My is rotated into the body frame and Mz
% is unchanged by the yaw-only wheel-frame rotation.
add_block('simulink/Signal Routing/Mux', [mdl '/MuxMSusp']);
set_param([mdl '/MuxMSusp'], 'Inputs', '12');
add_block('simulink/Sources/Constant', [mdl '/ZeroMoment']);
set_param([mdl '/ZeroMoment'], 'Value', '0');
% The scalar tyre block uses a local tire frame.  About the longitudinal
% axis, the left wheel is mirrored relative to the vehicle/body frame.
% Map both front Mx channels explicitly: direct summation of the two local
% Mx values creates a nonphysical roll couple in a symmetric zero-steer
% brake case, whereas the mirrored pair cancels that residual couple.
add_block('simulink/Math Operations/Gain', [mdl '/MxToBody FR']);
set_param([mdl '/MxToBody FR'], 'Gain', '1');
add_block('simulink/Math Operations/Gain', [mdl '/MxToBody FL']);
set_param([mdl '/MxToBody FL'], 'Gain', '-1');
add_line(mdl, 'DemuxMxF/1', 'MxToBody FR/1', 'autorouting', 'on');
add_line(mdl, 'DemuxMxF/2', 'MxToBody FL/1', 'autorouting', 'on');
msuspSources = {'MxToBody FL/1', 'MyToBody FL/1', 'MzToBody FL/1', ...
    'MxToBody FR/1', 'MyToBody FR/1', 'MzToBody FR/1', ...
    'ZeroMoment/1', momentMyRBody{2}, momentMzRBody{2}, ...
    'ZeroMoment/1', momentMyRBody{1}, momentMzRBody{1}};
for k = 1:12
    add_line(mdl, msuspSources{k}, sprintf('MuxMSusp/%d', k), ...
        'autorouting', 'on');
end
add_block('simulink/Math Operations/Reshape', [mdl '/ReshapeMSusp']);
set_param([mdl '/ReshapeMSusp'], 'OutputDimensionality', 'Customize', ...
    'OutputDimensions', '[3 4]');
add_line(mdl, 'MuxMSusp/1', 'ReshapeMSusp/1', 'autorouting', 'on');
add_line(mdl, 'ReshapeMSusp/1', 'Vehicle Body 6DOF/2', ...
    'autorouting', 'on');

% Scenario vectors use project G01; convert once at the SAE Body boundary.
externalNames = {'Ext Force To SAE', 'Ext Moment To SAE', 'Wind To SAE'};
externalSources = {'ext_force_b/1', 'ext_moment_b/1', 'wind_xyz/1'};
for k = 1:3
    add_block('simulink/Math Operations/Gain', [mdl '/' externalNames{k}]);
    set_param([mdl '/' externalNames{k}], 'Gain', mat2str(frameS), ...
        'Multiplication', 'Matrix(K*u)');
    add_line(mdl, externalSources{k}, [externalNames{k} '/1'], ...
        'autorouting', 'on');
end
add_line(mdl, 'Ext Force To SAE/1', 'Vehicle Body 6DOF/3', 'autorouting', 'on');
add_line(mdl, 'Ext Moment To SAE/1', 'Vehicle Body 6DOF/4', 'autorouting', 'on');
add_line(mdl, 'Wind To SAE/1', 'Vehicle Body 6DOF/5', 'autorouting', 'on');

% Delay-free quasi-static normal-load closure.  Inputs are the exact SAE
% forces/moments sent to Vehicle Body.  The rear centre pivot keeps RR/RL
% equal; the front axle carries all lateral load transfer.  Saturation only
% enforces the pre-existing minimum wheel load and preserves total weight.
sumFxSae = [mdl '/Sum Fx To Body'];
sumFySae = [mdl '/Sum Fy To Body'];
sumMxSae = [mdl '/Sum Mx To Body'];
sumMySae = [mdl '/Sum My To Body'];
for p = {sumFxSae, sumFySae, sumMySae}
    add_block('simulink/Math Operations/Sum', p{1});
    set_param(p{1}, 'Inputs', '++++');
end
add_block('simulink/Math Operations/Sum', sumMxSae);
set_param(sumMxSae, 'Inputs', '++');
fxSources = {'DemuxFxF/1', 'DemuxFxF/2', forceFxR{1}, forceFxR{2}};
fySources = {'FyToBody FR/1', 'FyToBody FL/1', ...
    forceFyRBody{1}, forceFyRBody{2}};
mySources = {'MyToBody FR/1', 'MyToBody FL/1', ...
    momentMyRBody{1}, momentMyRBody{2}};
mxSources = {'DemuxMxF/1', 'DemuxMxF/2'}; % rear pivot transmits no Mx
for k = 1:4
    add_line(mdl, fxSources{k}, sprintf('Sum Fx To Body/%d', k), ...
        'autorouting', 'on');
    add_line(mdl, fySources{k}, sprintf('Sum Fy To Body/%d', k), ...
        'autorouting', 'on');
    add_line(mdl, mySources{k}, sprintf('Sum My To Body/%d', k), ...
        'autorouting', 'on');
end
for k = 1:2
    add_line(mdl, mxSources{k}, sprintf('Sum Mx To Body/%d', k), ...
        'autorouting', 'on');
end
normalLoads = [mdl '/Dynamic Normal Loads'];
addDynamicNormalLoadClosure(normalLoads, totalWeight, frontStaticLoad, ...
    bodyH, wheelbase, tf, minWheelLoad);
add_line(mdl, 'Sum Fx To Body/1', 'Dynamic Normal Loads/1', 'autorouting', 'on');
add_line(mdl, 'Sum Fy To Body/1', 'Dynamic Normal Loads/2', 'autorouting', 'on');
add_line(mdl, 'Sum Mx To Body/1', 'Dynamic Normal Loads/3', 'autorouting', 'on');
add_line(mdl, 'Sum My To Body/1', 'Dynamic Normal Loads/4', 'autorouting', 'on');
add_line(mdl, 'Ext Moment To SAE/1', 'Dynamic Normal Loads/5', 'autorouting', 'on');
add_line(mdl, 'Dynamic Normal Loads/1', 'Wheel Front 2DOF/9', ...
    'autorouting', 'on');
add_line(mdl, 'Dynamic Normal Loads/2', 'Wheel Rear 2DOF/9', ...
    'autorouting', 'on');

% ------------------------------------------------------------------ %
% Top-level steering chain wiring                                      %
% ------------------------------------------------------------------ %
add_line(mdl, 'delta_cmd/1', 'Steering Actuator Rear/1', ...
    'autorouting', 'on');
add_line(mdl, 'Steering Actuator Rear/1', 'Ackermann Rear/1', ...
    'autorouting', 'on');

% ------------------------------------------------------------------ %
% Top-level outports (compile-phase interface)                        %
% ------------------------------------------------------------------ %
add_block('simulink/Sinks/Out1', [mdl '/xe']);
set_param([mdl '/xe'], 'PortDimensions', '[3 1]');
add_block('simulink/Sinks/Out1', [mdl '/euler']);
set_param([mdl '/euler'], 'PortDimensions', '[3 1]');
add_block('simulink/Sinks/Out1', [mdl '/vb']);
set_param([mdl '/vb'], 'PortDimensions', '[3 1]');
add_block('simulink/Sinks/Out1', [mdl '/pqr']);
set_param([mdl '/pqr'], 'PortDimensions', '[3 1]');
add_block('simulink/Sinks/Out1', [mdl '/delta_virtual']);
add_block('simulink/Sinks/Out1', [mdl '/delta_rl']);
add_block('simulink/Sinks/Out1', [mdl '/delta_rr']);
set_param([mdl '/delta_virtual'], 'PortDimensions', '1');
set_param([mdl '/delta_rl'], 'PortDimensions', '1');
set_param([mdl '/delta_rr'], 'PortDimensions', '1');
add_block('simulink/Sinks/Out1', [mdl '/omega_wheels']);
set_param([mdl '/omega_wheels'], 'PortDimensions', '[4 1]');
add_block('simulink/Sinks/Out1', [mdl '/fx_wheels']);
set_param([mdl '/fx_wheels'], 'PortDimensions', '[4 1]');
add_block('simulink/Sinks/Out1', [mdl '/fy_wheels']);
set_param([mdl '/fy_wheels'], 'PortDimensions', '[4 1]');
add_block('simulink/Sinks/Out1', [mdl '/fz_wheels']);
set_param([mdl '/fz_wheels'], 'PortDimensions', '[4 1]');
add_block('simulink/Sinks/Out1', [mdl '/axl_trq_front']);
set_param([mdl '/axl_trq_front'], 'PortDimensions', '1');
add_line(mdl, 'Body Xe To G01/1', 'xe/1', 'autorouting', 'on');
add_line(mdl, 'Body Euler To G01/1', 'euler/1', 'autorouting', 'on');
add_line(mdl, 'Body Vb To G01/1', 'vb/1', 'autorouting', 'on');
add_line(mdl, 'Body Pqr To G01/1', 'pqr/1', 'autorouting', 'on');
add_line(mdl, 'Steering Actuator Rear/1', 'delta_virtual/1', ...
    'autorouting', 'on');
add_line(mdl, 'Ackermann Rear/1', 'delta_rl/1', 'autorouting', 'on');
add_line(mdl, 'Ackermann Rear/2', 'delta_rr/1', 'autorouting', 'on');
add_line(mdl, 'HalfTorque/1', 'axl_trq_front/1', 'autorouting', 'on');
% Wheel state outputs: pack [FR;FL;RR;RL] from the two blocks.
add_block('simulink/Signal Routing/Mux', [mdl '/MuxOmega4']);
set_param([mdl '/MuxOmega4'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxFx4']);
set_param([mdl '/MuxFx4'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxFy4']);
set_param([mdl '/MuxFy4'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxFz4']);
set_param([mdl '/MuxFz4'], 'Inputs', '2');
add_line(mdl, 'Wheel Front 2DOF/2', 'MuxOmega4/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/2', 'MuxOmega4/2', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/3', 'MuxFx4/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/3', 'MuxFx4/2', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/4', 'MuxFy4/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/4', 'MuxFy4/2', 'autorouting', 'on');
add_line(mdl, 'Wheel Front 2DOF/5', 'MuxFz4/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/5', 'MuxFz4/2', 'autorouting', 'on');
add_line(mdl, 'MuxOmega4/1', 'omega_wheels/1', 'autorouting', 'on');
add_line(mdl, 'MuxFx4/1', 'fx_wheels/1', 'autorouting', 'on');
add_line(mdl, 'MuxFy4/1', 'fy_wheels/1', 'autorouting', 'on');
add_line(mdl, 'MuxFz4/1', 'fz_wheels/1', 'autorouting', 'on');
% Terminate the wheel Info outputs.
add_block('simulink/Sinks/Terminator', [mdl '/Term WF Info']);
add_block('simulink/Sinks/Terminator', [mdl '/Term WR Info']);
add_line(mdl, 'Wheel Front 2DOF/1', 'Term WF Info/1', 'autorouting', 'on');
add_line(mdl, 'Wheel Rear 2DOF/1', 'Term WR Info/1', 'autorouting', 'on');
% Terminate body outputs not exported (Info, DCM, Ve).
add_block('simulink/Sinks/Terminator', [mdl '/Term Body Info']);
add_block('simulink/Sinks/Terminator', [mdl '/Term Body DCM']);
add_block('simulink/Sinks/Terminator', [mdl '/Term Body Ve']);
add_line(mdl, 'Vehicle Body 6DOF/1', 'Term Body Info/1', ...
    'autorouting', 'on');
add_line(mdl, 'Vehicle Body 6DOF/4', 'Term Body DCM/1', ...
    'autorouting', 'on');
add_line(mdl, 'Vehicle Body 6DOF/7', 'Term Body Ve/1', 'autorouting', 'on');

% ------------------------------------------------------------------ %
% Model-wide settings                                                 %
% ------------------------------------------------------------------ %
set_param(mdl, 'SolverType', 'Variable-step');
set_param(mdl, 'Solver', 'ode23t');
set_param(mdl, 'MaxStep', num2str(PU.numerics.max_step_s));
set_param(mdl, 'RelTol', num2str(PU.numerics.relative_tolerance));
set_param(mdl, 'AbsTol', num2str(PU.numerics.absolute_tolerance));
set_param(mdl, 'StopTime', 'inf');
set_param(mdl, 'SaveTime', 'off');
set_param(mdl, 'SaveOutput', 'off');
set_param(mdl, 'SaveState', 'off');
set_param(mdl, 'SimulationMode', 'normal');

% Save to the models folder.
if ~isfolder(modelsDir)
    mkdir(modelsDir);
end
save_system(mdl, fullfile(modelsDir, [mdl '.slx']));

% ------------------------------------------------------------------ %
% Compile verification                                                %
% ------------------------------------------------------------------ %
compileOk = false;
compileMsg = '';
try
    set_param(mdl, 'SimulationCommand', 'update');
    compileOk = true;
catch e
    compileMsg = e.message;
end

% ------------------------------------------------------------------ %
% Architecture audits                                                 %
% ------------------------------------------------------------------ %
audit = struct();
suspHits = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
    'Regexp', 'on', 'ReferenceBlock', 'vehdynlibsuspension');
audit.no_suspension_blocks = isempty(suspHits);
bodyHits = find_system(mdl, 'BlockType', 'SubSystem', 'Name', ...
    'Vehicle Body 6DOF');
wheelHits = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
    'BlockType', 'SubSystem', 'ReferenceBlock', ...
    'vehdynlibtire/Combined Slip Wheel 2DOF');
audit.body_count = numel(bodyHits);
audit.wheel_count = numel(wheelHits);
audit.architecture_14dof = audit.body_count == 1 && audit.wheel_count == 4;
% MUST_OVERRIDE applied on all four blocks (excluding the declared
% same-as-default FZMIN and the sign-convention GRAVITY handled by the
% builder policy).
defaults = struct('FNOMIN', 4000, 'UNLOADED_RADIUS', 0.30938, ...
    'WIDTH', 0.20905, 'RIM_RADIUS', 0.1914, 'MASS', 9.4649, ...
    'IYY', 0.74063, 'VERTICAL_STIFFNESS', 207885.061134007, ...
    'VERTICAL_DAMPING', 500, 'NOMPRES', 220000, 'FZMAX', 10000, ...
    'LONGVL', 16.7, 'PKY1', -15.5714726518315, ...
    'PKY2', 1.73126522291751, 'br', 1e-3);
paramNames = fieldnames(defaults);
appliedParams = 0;
for b = wheelPaths
    for p = 1:numel(paramNames)
        pn = paramNames{p};
        val = str2double(get_param(b{1}, pn));
        if abs(val - defaults.(pn)) > 1e-9
            appliedParams = appliedParams + 1;
        end
    end
end
audit.must_override_changed_count = appliedParams;
audit.must_override_changed_all = appliedParams >= 4 * numel(paramNames);
pky1Signs = cellfun(@(wheel) ...
    sign(str2double(get_param(wheel, 'PKY1'))), wheelPaths);
audit.pky1_sign_negative = all(pky1Signs == -1);
audit.front_rear_params_differ = ...
    abs(str2double(get_param(wheelFrontPaths{1}, 'UNLOADED_RADIUS')) - ...
    str2double(get_param(wheelRearPaths{1}, 'UNLOADED_RADIUS'))) > 0.2;
bodyMassApplied = str2double(get_param(body, 'm'));
audit.body_mass_applied = abs(bodyMassApplied - bodyMass) < 1e-6;
audit.body_geometry_applied = ...
    abs(str2double(get_param(body, 'a')) - bodyLf) < 1e-9 && ...
    abs(str2double(get_param(body, 'b')) - bodyLr) < 1e-9 && ...
    abs(str2double(get_param(body, 'h')) - bodyH) < 1e-9;
bodyInertiaApplied = str2num(get_param(body, 'Iveh')); %#ok<ST2NM>
audit.body_inertia_applied = isequal(size(bodyInertiaApplied), [3, 3]) && ...
    max(abs(bodyInertiaApplied - bodyInertiaSae), [], 'all') < 1e-8;
audit.body_mass_reconstruction = bodyProps.reconstruction;
audit.body_mass_reconstruction_ok = ...
    abs(bodyProps.reconstruction.mass_residual_kg) < 1e-10 && ...
    abs(bodyProps.reconstruction.cg_x_first_moment_residual_kg_m) < 1e-9 && ...
    abs(bodyProps.reconstruction.cg_z_first_moment_residual_kg_m) < 1e-9 && ...
    bodyProps.reconstruction.inertia_max_abs_residual_kg_m2 < 1e-8;
audit.body_reference = struct('mass_kg', bodyMass, ...
    'lf_m', bodyLf, 'lr_m', bodyLr, 'cg_height_m', bodyH, ...
    'inertia_g01_kg_m2', bodyProps.inertia_g01_kg_m2, ...
    'inertia_sae_kg_m2', bodyInertiaSae, ...
    'body_to_total_cg_g01_m', bodyProps.body_to_total_cg_g01_m, ...
    'top_level_state_reference_point', "BODY_CG");
audit.body_hitch_zeroed = strcmp(get_param(body, 'dh'), '0') && ...
    strcmp(get_param(body, 'hl'), '0') && strcmp(get_param(body, 'hh'), '0');
audit.steering_chain = ...
    strcmp(get_param([mdl '/Steering Actuator Rear'], 'BlockType'), ...
    'SubSystem') && ...
    strcmp(get_param([mdl '/Ackermann Rear'], 'BlockType'), 'SubSystem');
frameGainPaths = {'Body Vb To G01', 'Body Pqr To G01', ...
    'Body Xe To G01', 'Body Euler To G01', 'Ext Force To SAE', ...
    'Ext Moment To SAE', 'Wind To SAE'};
frameGainsOk = true;
for k = 1:numel(frameGainPaths)
    gainValue = str2num(get_param([mdl '/' frameGainPaths{k}], ...
        'Gain')); %#ok<ST2NM>
    frameGainsOk = frameGainsOk && isequal(size(gainValue), [3, 3]) && ...
        max(abs(gainValue - frameS), [], 'all') < 1e-12;
end
signGainPaths = {'FyToBody FR', 'FyToBody FL', 'MyToBody FR', ...
    'MyToBody FL', 'MzToBody FR', 'MzToBody FL', ...
    'RearFyToBody RR', 'RearFyToBody RL', ...
    'RearMyToBody RR', 'RearMyToBody RL', ...
    'RearMzToBody RR', 'RearMzToBody RL'};
signGainsOk = true;
for k = 1:numel(signGainPaths)
    signGainsOk = signGainsOk && ...
        abs(str2double(get_param([mdl '/' signGainPaths{k}], ...
        'Gain')) + 1) < 1e-12;
end
mxMirrorOk = abs(str2double(get_param([mdl '/MxToBody FR'], 'Gain')) - 1) < 1e-12 && ...
    abs(str2double(get_param([mdl '/MxToBody FL'], 'Gain')) + 1) < 1e-12;
audit.coordinate_boundary_applied = frameGainsOk && signGainsOk && mxMirrorOk && ...
    strcmp(get_param([mdl '/FxB RR'], 'Inputs'), '++') && ...
    strcmp(get_param([mdl '/FxB RL'], 'Inputs'), '++');
audit.public_frame = "G01_X_FORWARD_Y_LEFT_Z_UP";
audit.vdb_body_internal_frame = "SAE_X_FORWARD_Y_RIGHT_Z_DOWN";
audit.top_level_state_reference_point = "BODY_CG";

normalLoadBlocks = find_system([mdl '/Dynamic Normal Loads'], ...
    'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block');
normalLoadTypes = string(cellfun(@(p) get_param(p, 'BlockType'), ...
    normalLoadBlocks, 'UniformOutput', false));
forbiddenDynamicTypes = ["Integrator", "DiscreteIntegrator", ...
    "UnitDelay", "Delay", "Memory", "TransportDelay", ...
    "TransferFcn", "StateSpace", "Derivative"];
audit.normal_load_stateful_blocks = ...
    normalLoadBlocks(ismember(normalLoadTypes, forbiddenDynamicTypes));
audit.normal_load_no_added_state = isempty(audit.normal_load_stateful_blocks);
audit.normal_load_equations = [ ...
    "Ffront=Ffront0-(h*sumFxSae+sumMySae+MextY)/L"; ...
    "deltaFront=(sumMxSae+MextX-h*sumFySae)/trackFront"; ...
    "FR=Ffront/2+deltaFront;FL=Ffront/2-deltaFront"; ...
    "RR=RL=(totalWeight-Ffront)/2"];
audit.normal_load_oracle = normalLoadClosureOracle(totalWeight, ...
    frontStaticLoad, bodyH, wheelbase, tf, minWheelLoad, bodyLf, ...
    bodyLr, g, PU.axle.unsprung_mass_front_kg, ...
    PU.axle.unsprung_mass_rear_kg);
audit.normal_load_unclamped_moment_closure = ...
    audit.normal_load_oracle.unclamped && ...
    abs(audit.normal_load_oracle.total_load_residual_n) < 1e-8 && ...
    abs(audit.normal_load_oracle.body_pitch_moment_residual_nm) < 1e-7 && ...
    abs(audit.normal_load_oracle.body_roll_moment_residual_nm) < 1e-7;
audit.normal_load_positive = ...
    min(audit.normal_load_oracle.loads_fr_fl_rr_rl_n) >= minWheelLoad;
depFiles = matlab.codetools.requiredFilesAndProducts(mfilename('fullpath'));
pkHits = depFiles(cellfun(@(f) contains(lower(f), 'plant_known') || ...
    contains(lower(f), 'pfcs_mass'), depFiles));
audit.no_plant_known_dependency = isempty(pkHits);

% ------------------------------------------------------------------ %
% Results lifecycle: predeclared + checks + report, then seal.        %
% ------------------------------------------------------------------ %
status = "EXPLORATORY_NOT_OFFICIAL";
studyPurpose = "PLANT_UNKNOWN_VDB_BUILD_COMPILE";
identity.schema_version = "PFCS_PLANT_UNKNOWN_VDB_BUILD_IDENTITY_V2";
identity.driver_id = "BUILD_PLANT_UNKNOWN_VDB_MODEL";
identity.status = status;
identity.study_purpose = studyPurpose;
identity.conclusion_allowed = false;
if ~isfolder(resultsRoot)
    mkdir(resultsRoot);
end
outputDir = uniqueRunDirectory(resultsRoot);
[~, lifecycleLease] = pfcs_result_lifecycle("create", resultsRoot, ...
    outputDir, identity);
lifecycleCleanup = onCleanup(@() safeReleaseLifecycle(resultsRoot, ...
    outputDir, lifecycleLease));
writeGuard.allowed_root = resultsRoot;
writeGuard.run_directory = outputDir;
writeGuard.lease = lifecycleLease;

predeclared = [ ...
    "Plant-Unknown VDB 14DOF harvester model build + compile (U3c-1)"; ...
    "schema_version=PFCS_PLANT_UNKNOWN_VDB_BUILD_V2"; ...
    "status=" + status; ...
    "study_purpose=" + studyPurpose; ...
    "conclusion_allowed=false"; ...
    "scope=14DOF + G01/SAE boundary + algebraic dynamic normal loads + compile"; ...
    "wheel_mode=four scalar 2DOF blocks (FR, FL, RR, RL)"; ...
    "not_in_scope=open-loop acceptance(U4), closed loop, controller, scenario friction"];
writeText(fullfile(outputDir, 'predeclared_build.txt'), predeclared, ...
    writeGuard);

checkIds = ["BUILD-01"; "BUILD-02"; "BUILD-03"; "BUILD-04"; ...
    "BUILD-05"; "BUILD-06"; "BUILD-07"; "BUILD-08"; "BUILD-09"; ...
    "BUILD-10"; "BUILD-11"];
checkDesc = [ ...
    "model compiles (update passes)"; ...
    "no VDB suspension blocks (14 DOF preserved)"; ...
    "one body 6DOF + four scalar Combined Slip Wheel 2DOF blocks"; ...
    "all MUST_OVERRIDE wheel parameters differ from passenger-car defaults"; ...
    "front/rear wheel parameter sets differ (per-axle landing)"; ...
    "PKY1 sign preserved negative in both blocks"; ...
    "body mass/full CG/full inertia reconstruction applied and hitch zeroed"; ...
    "rear steering chain (actuator + Ackermann) present"; ...
    "builder dependency closure excludes Plant-Known"; ...
    "explicit G01/tire to SAE Body coordinate boundary is complete"; ...
    "normal-load closure is stateless, positive, and closes unclamped moments"];
checkPass = [compileOk; audit.no_suspension_blocks; ...
    audit.architecture_14dof; audit.must_override_changed_all; ...
    audit.front_rear_params_differ; audit.pky1_sign_negative; ...
    audit.body_mass_applied && audit.body_geometry_applied && ...
        audit.body_inertia_applied && audit.body_mass_reconstruction_ok && ...
        audit.body_hitch_zeroed; ...
    audit.steering_chain; audit.no_plant_known_dependency; ...
    audit.coordinate_boundary_applied; ...
    audit.normal_load_no_added_state && audit.normal_load_positive && ...
        audit.normal_load_unclamped_moment_closure];
checkTable = table(checkIds, checkDesc, checkPass, ...
    'VariableNames', {'check_id', 'description', 'passed'});
guardedWriteTable(checkTable, fullfile(outputDir, 'build_checks.csv'), ...
    writeGuard);

dataStruct = struct('meta', buildMeta(status, studyPurpose, outputDir), ...
    'PU', PU, 'mapping', mapping, 'audit', audit, ...
    'compile_message', compileMsg, 'model_file', ...
    fullfile(modelsDir, [mdl '.slx']), 'wheel_order', {wheelOrder});
guardedSaveStruct(fullfile(outputDir, 'vdb_build_data.mat'), dataStruct, ...
    writeGuard);

lines = buildReportLines(checkTable, audit, compileOk, compileMsg, ...
    status, outputDir, modelsDir, mdl);
writeText(fullfile(outputDir, 'vdb_build_report.txt'), lines, writeGuard);

overallPass = all(checkPass);
report = struct('status', status, 'conclusion_allowed', false, ...
    'overall_pass', overallPass, 'result_dir', string(outputDir), ...
    'model_file', fullfile(modelsDir, [mdl '.slx']), ...
    'checks_passed', sum(checkPass), 'checks_total', numel(checkPass), ...
    'compile_ok', compileOk, 'compile_message', compileMsg);

if ~overallPass
    error('PFCS:PlantUnknownVdbBuild:CheckFailure', ...
        ['The build artifacts were written, but at least one build ' ...
         'check failed. See %s'], outputDir);
end
sealed = pfcs_result_lifecycle("seal", resultsRoot, outputDir, ...
    lifecycleLease);
clear lifecycleCleanup;
report.result_lifecycle_state = sealed.state;
report.result_tree_sha256 = sealed.content_tree_sha256;

fprintf('\nPlant-Unknown VDB model build complete.\n');
fprintf('Compile: %s. Checks %d/%d passed.\n', string(compileOk), ...
    sum(checkPass), numel(checkPass));
fprintf('Model: %s\n', report.model_file);
fprintf('Results: %s\n', outputDir);
end

% --------------------------------------------------------------------- %
function addDynamicNormalLoadClosure(path, totalWeight, frontStaticLoad, ...
        bodyH, wheelbase, frontTrack, minWheelLoad)
add_block('simulink/Ports & Subsystems/Subsystem', path);
delete_line(path, 'In1/1', 'Out1/1');
delete_block([path '/In1']);
delete_block([path '/Out1']);
inputNames = {'FxSae', 'FySae', 'MxSae', 'MySae', 'ExtMomentSae'};
for k = 1:numel(inputNames)
    add_block('simulink/Sources/In1', [path '/' inputNames{k}]);
    set_param([path '/' inputNames{k}], 'Port', num2str(k));
end
set_param([path '/ExtMomentSae'], 'PortDimensions', '[3 1]');
add_block('simulink/Signal Routing/Demux', [path '/Demux Ext Moment']);
set_param([path '/Demux Ext Moment'], 'Outputs', '3');
add_line(path, 'ExtMomentSae/1', 'Demux Ext Moment/1');
add_block('simulink/Sinks/Terminator', [path '/Term Ext Mz']);
add_line(path, 'Demux Ext Moment/3', 'Term Ext Mz/1');

constantNames = {'Total Weight', 'Front Static Load', 'Body CG Height', ...
    'Wheelbase', 'Front Track', 'Minimum Wheel Load'};
constantValues = [totalWeight, frontStaticLoad, bodyH, wheelbase, ...
    frontTrack, minWheelLoad];
for k = 1:numel(constantNames)
    add_block('simulink/Sources/Constant', [path '/' constantNames{k}]);
    set_param([path '/' constantNames{k}], 'Value', ...
        num2str(constantValues(k), 17));
end

add_block('simulink/Math Operations/Product', [path '/BodyH Fx']);
add_block('simulink/Math Operations/Product', [path '/BodyH Fy']);
add_block('simulink/Math Operations/Sum', [path '/Pitch Numerator']);
set_param([path '/Pitch Numerator'], 'Inputs', '+++');
add_block('simulink/Math Operations/Product', [path '/Pitch Transfer']);
set_param([path '/Pitch Transfer'], 'Inputs', '*/');
add_block('simulink/Math Operations/Sum', [path '/Front Unclamped']);
set_param([path '/Front Unclamped'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [path '/Two Minimum']);
set_param([path '/Two Minimum'], 'Gain', '2');
add_block('simulink/Math Operations/Sum', [path '/Front Upper']);
set_param([path '/Front Upper'], 'Inputs', '+-');
add_block('simulink/Discontinuities/Saturation Dynamic', ...
    [path '/Front Axle Limit']);
add_block('simulink/Math Operations/Sum', [path '/Rear Axle']);
set_param([path '/Rear Axle'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [path '/Front Half']);
set_param([path '/Front Half'], 'Gain', '0.5');
add_block('simulink/Math Operations/Gain', [path '/Rear Half']);
set_param([path '/Rear Half'], 'Gain', '0.5');

add_block('simulink/Math Operations/Sum', [path '/Roll Numerator']);
set_param([path '/Roll Numerator'], 'Inputs', '++-');
add_block('simulink/Math Operations/Product', [path '/Roll Transfer']);
set_param([path '/Roll Transfer'], 'Inputs', '*/');
add_block('simulink/Math Operations/Sum', [path '/Delta Upper']);
set_param([path '/Delta Upper'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [path '/Delta Lower']);
set_param([path '/Delta Lower'], 'Gain', '-1');
add_block('simulink/Discontinuities/Saturation Dynamic', ...
    [path '/Front Lateral Limit']);
add_block('simulink/Math Operations/Sum', [path '/Load FR']);
set_param([path '/Load FR'], 'Inputs', '++');
add_block('simulink/Math Operations/Sum', [path '/Load FL']);
set_param([path '/Load FL'], 'Inputs', '+-');
add_block('simulink/Signal Routing/Mux', [path '/Mux Front FR FL']);
set_param([path '/Mux Front FR FL'], 'Inputs', '2');
add_block('simulink/Signal Routing/Mux', [path '/Mux Rear RR RL']);
set_param([path '/Mux Rear RR RL'], 'Inputs', '2');
add_block('simulink/Sinks/Out1', [path '/Front FR FL']);
set_param([path '/Front FR FL'], 'Port', '1');
add_block('simulink/Sinks/Out1', [path '/Rear RR RL']);
set_param([path '/Rear RR RL'], 'Port', '2');

add_line(path, 'FxSae/1', 'BodyH Fx/1');
add_line(path, 'Body CG Height/1', 'BodyH Fx/2');
add_line(path, 'FySae/1', 'BodyH Fy/1');
add_line(path, 'Body CG Height/1', 'BodyH Fy/2');
add_line(path, 'BodyH Fx/1', 'Pitch Numerator/1');
add_line(path, 'MySae/1', 'Pitch Numerator/2');
add_line(path, 'Demux Ext Moment/2', 'Pitch Numerator/3');
add_line(path, 'Pitch Numerator/1', 'Pitch Transfer/1');
add_line(path, 'Wheelbase/1', 'Pitch Transfer/2');
add_line(path, 'Front Static Load/1', 'Front Unclamped/1');
add_line(path, 'Pitch Transfer/1', 'Front Unclamped/2');
add_line(path, 'Minimum Wheel Load/1', 'Two Minimum/1');
add_line(path, 'Total Weight/1', 'Front Upper/1');
add_line(path, 'Two Minimum/1', 'Front Upper/2');
% Dynamic Saturation port order is [upper, u, lower].
add_line(path, 'Front Upper/1', 'Front Axle Limit/1');
add_line(path, 'Front Unclamped/1', 'Front Axle Limit/2');
add_line(path, 'Two Minimum/1', 'Front Axle Limit/3');
add_line(path, 'Total Weight/1', 'Rear Axle/1');
add_line(path, 'Front Axle Limit/1', 'Rear Axle/2');
add_line(path, 'Front Axle Limit/1', 'Front Half/1');
add_line(path, 'Rear Axle/1', 'Rear Half/1');

add_line(path, 'MxSae/1', 'Roll Numerator/1');
add_line(path, 'Demux Ext Moment/1', 'Roll Numerator/2');
add_line(path, 'BodyH Fy/1', 'Roll Numerator/3');
add_line(path, 'Roll Numerator/1', 'Roll Transfer/1');
add_line(path, 'Front Track/1', 'Roll Transfer/2');
add_line(path, 'Front Half/1', 'Delta Upper/1');
add_line(path, 'Minimum Wheel Load/1', 'Delta Upper/2');
add_line(path, 'Delta Upper/1', 'Delta Lower/1');
add_line(path, 'Delta Upper/1', 'Front Lateral Limit/1');
add_line(path, 'Roll Transfer/1', 'Front Lateral Limit/2');
add_line(path, 'Delta Lower/1', 'Front Lateral Limit/3');
add_line(path, 'Front Half/1', 'Load FR/1');
add_line(path, 'Front Lateral Limit/1', 'Load FR/2');
add_line(path, 'Front Half/1', 'Load FL/1');
add_line(path, 'Front Lateral Limit/1', 'Load FL/2');
add_line(path, 'Load FR/1', 'Mux Front FR FL/1');
add_line(path, 'Load FL/1', 'Mux Front FR FL/2');
add_line(path, 'Rear Half/1', 'Mux Rear RR RL/1');
add_line(path, 'Rear Half/1', 'Mux Rear RR RL/2');
add_line(path, 'Mux Front FR FL/1', 'Front FR FL/1');
add_line(path, 'Mux Rear RR RL/1', 'Rear RR RL/1');
end

% --------------------------------------------------------------------- %
function oracle = normalLoadClosureOracle(totalWeight, frontStaticLoad, ...
        bodyH, wheelbase, frontTrack, minWheelLoad, bodyLf, bodyLr, ...
        g, frontWheelMass, rearWheelMass)
% Deliberately asymmetric but inside the unclipped physical domain.
fxSae = 0.02 * totalWeight;
fySae = -0.015 * totalWeight;
mxSae = 90;
mySae = -120;
extMxSae = 35;
extMySae = 55;
frontUnclamped = frontStaticLoad - ...
    (bodyH * fxSae + mySae + extMySae) / wheelbase;
frontLoad = min(max(frontUnclamped, 2 * minWheelLoad), ...
    totalWeight - 2 * minWheelLoad);
rearLoad = totalWeight - frontLoad;
deltaUnclamped = ...
    (mxSae + extMxSae - bodyH * fySae) / frontTrack;
deltaLimit = frontLoad / 2 - minWheelLoad;
deltaLoad = min(max(deltaUnclamped, -deltaLimit), deltaLimit);
loads = [frontLoad / 2 + deltaLoad; frontLoad / 2 - deltaLoad; ...
    rearLoad / 2; rearLoad / 2]; % [FR;FL;RR;RL]
bodyFront = sum(loads(1:2)) - 2 * frontWheelMass * g;
bodyRear = sum(loads(3:4)) - 2 * rearWheelMass * g;
bodyFr = loads(1) - frontWheelMass * g;
bodyFl = loads(2) - frontWheelMass * g;
oracle.loads_fr_fl_rr_rl_n = loads;
oracle.unclamped = abs(frontLoad - frontUnclamped) < 1e-10 && ...
    abs(deltaLoad - deltaUnclamped) < 1e-10;
oracle.total_load_residual_n = sum(loads) - totalWeight;
oracle.body_pitch_moment_residual_nm = bodyH * fxSae + ...
    bodyLf * bodyFront - bodyLr * bodyRear + mySae + extMySae;
oracle.body_roll_moment_residual_nm = ...
    (frontTrack / 2) * (bodyFl - bodyFr) - bodyH * fySae + ...
    mxSae + extMxSae;
oracle.minimum_load_n = min(loads);
end

% --------------------------------------------------------------------- %
function wheelPaths = addScalarWheelPair(pairPath, wheelTags, ...
        setParams, deflection, prsNom)
add_block('simulink/Ports & Subsystems/Subsystem', pairPath);
delete_line(pairPath, 'In1/1', 'Out1/1');
delete_block([pairPath '/In1']);
delete_block([pairPath '/Out1']);
inputNames = {'BrkPrs', 'AxlTrq', 'Vx', 'Vy', 'Camber', 'YawRate', ...
    'Prs', 'Gnd', 'Fext', 'ScaleFctrs'};
splitNames = cell(1, 10);
for p = 1:10
    add_block('simulink/Sources/In1', [pairPath '/' inputNames{p}]);
    set_param([pairPath '/' inputNames{p}], 'Port', num2str(p));
    splitNames{p} = ['Split ' inputNames{p}];
    add_block('simulink/Signal Routing/Demux', ...
        [pairPath '/' splitNames{p}]);
    if p == 10
        set_param([pairPath '/' splitNames{p}], 'Outputs', '[27 27]');
    else
        set_param([pairPath '/' splitNames{p}], 'Outputs', '2');
    end
    add_line(pairPath, [inputNames{p} '/1'], [splitNames{p} '/1']);
end
wheelPaths = cell(1, 2);
for w = 1:2
    childName = ['Wheel ' wheelTags{w}];
    wheelPaths{w} = [pairPath '/' childName];
    add_block('vehdynlibtire/Combined Slip Wheel 2DOF', wheelPaths{w});
    setWheelParams(wheelPaths{w}, setParams, deflection, prsNom);
    for p = 1:10
        add_line(pairPath, sprintf('%s/%d', splitNames{p}, w), ...
            sprintf('%s/%d', childName, p));
    end
end
outputNames = {'Info', 'Omega', 'Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz'};
for q = 1:8
    add_block('simulink/Sinks/Out1', [pairPath '/' outputNames{q}]);
    set_param([pairPath '/' outputNames{q}], 'Port', num2str(q));
    if q == 1
        add_block('simulink/Sources/Constant', [pairPath '/InfoUnused'], ...
            'Value', '0');
        add_line(pairPath, 'InfoUnused/1', 'Info/1');
        for w = 1:2
            termName = ['Term Info ' wheelTags{w}];
            add_block('simulink/Sinks/Terminator', [pairPath '/' termName]);
            add_line(pairPath, sprintf('Wheel %s/1', wheelTags{w}), ...
                [termName '/1']);
        end
    else
        muxName = ['Mux ' outputNames{q}];
        add_block('simulink/Signal Routing/Mux', [pairPath '/' muxName]);
        set_param([pairPath '/' muxName], 'Inputs', '2');
        for w = 1:2
            add_line(pairPath, sprintf('Wheel %s/%d', wheelTags{w}, q), ...
                sprintf('%s/%d', muxName, w));
        end
        add_line(pairPath, [muxName '/1'], [outputNames{q} '/1']);
    end
end
end

function setWheelParams(wheel, setParams, deflection, prsNom)
set_param(wheel, 'tireType', 'Light passenger car 205/60R15', ...
    'plySteer', 'off', 'turnslip', 'off');
set_param(wheel, 'FNOMIN', num2str(setParams.FNOMIN));
set_param(wheel, 'UNLOADED_RADIUS', num2str(setParams.UNLOADED_RADIUS));
set_param(wheel, 'WIDTH', num2str(setParams.WIDTH));
set_param(wheel, 'RIM_RADIUS', num2str(setParams.RIM_RADIUS));
set_param(wheel, 'MASS', num2str(setParams.MASS));
set_param(wheel, 'IYY', num2str(setParams.IYY));
set_param(wheel, 'VERTICAL_STIFFNESS', num2str(setParams.VERTICAL_STIFFNESS));
set_param(wheel, 'VERTICAL_DAMPING', num2str(setParams.VERTICAL_DAMPING));
set_param(wheel, 'NOMPRES', num2str(prsNom));
set_param(wheel, 'FZMAX', num2str(setParams.FZMAX));
set_param(wheel, 'FZMIN', num2str(setParams.FZMIN));
set_param(wheel, 'LONGVL', num2str(setParams.LONGVL));
defaultPky1 = str2double(get_param(wheel, 'PKY1'));
set_param(wheel, 'PKY1', num2str(sign(defaultPky1) * abs(setParams.PKY1)));
set_param(wheel, 'PKY2', num2str(setParams.PKY2));
set_param(wheel, 'br', num2str(setParams.br));
set_param(wheel, 'GRAVITY', num2str(-abs(setParams.GRAVITY)));
set_param(wheel, 'zo', num2str(deflection));
set_param(wheel, 'zdoto', '0');
end

function safeClose(mdl)
try
    close_system(mdl, 0);
catch
    try
        close_system(mdl, 1);
    catch
    end
end
end

function safeReleaseLifecycle(allowedRoot, runDirectory, lease)
try
    pfcs_result_lifecycle("release", allowedRoot, runDirectory, lease);
catch
end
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
end

function meta = buildMeta(status, studyPurpose, outputDir)
meta.schema_version = "PFCS_PLANT_UNKNOWN_VDB_BUILD_V2";
meta.status = status;
meta.study_purpose = studyPurpose;
meta.conclusion_allowed = false;
meta.output_directory = string(outputDir);
meta.created_at = string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
end

function lines = buildReportLines(checkTable, audit, compileOk, ...
    compileMsg, status, outputDir, modelsDir, mdl)
lines = [ ...
    "Plant-Unknown VDB 14DOF harvester model build report"; ...
    "status=" + status; ...
    "conclusion_allowed=false"; ...
    "output_directory=" + string(outputDir); ...
    "model_file=" + fullfile(modelsDir, [mdl '.slx']); ...
    "compile_ok=" + string(compileOk); ...
    "compile_message=" + string(compileMsg); ...
    ""; ...
    "Architecture: Vehicle Body 6DOF + four scalar Combined Slip"; ...
    "Wheel 2DOF blocks (FR, FL, RR, RL) in two axle adapters, no"; ...
    "suspension block (locked 14 mechanical DOF). Rear centre pivot"; ...
    "implemented as centreline force routing (D3): the rear resultant"; ...
    "is split equally between the two rear FSusp slots so the internal"; ...
    "roll moment from rear vertical/lateral forces cancels by"; ...
    "construction. Rear overturning moment Mx is not transmitted."; ...
    ""; ...
    "Checks:"];
for i = 1:height(checkTable)
    lines(end+1) = sprintf('  %s %s : %s', checkTable.check_id{i}, ...
        checkTable.description{i}, string(checkTable.passed(i))); %#ok<AGROW>
end
lines(end+1) = "";
lines(end+1) = "audit.body_count=" + string(audit.body_count);
lines(end+1) = "audit.wheel_count=" + string(audit.wheel_count);
lines(end+1) = "audit.must_override_changed_count=" + ...
    string(audit.must_override_changed_count);
lines(end+1) = "";
lines(end+1) = "Declared approximations and remaining U3c-2 items:";
lines(end+1) = "  - rear axle as centreline resultant (roll decoupling), beam not rigid";
lines(end+1) = "  - public state outputs are G01 at BODY_CG; the Truth adapter";
lines(end+1) = "    rigid-point-shifts them to TOTAL_VEHICLE_CG";
lines(end+1) = "  - normal loads use a delay-free quasi-static algebraic loop;";
lines(end+1) = "    clipping preserves positive loads and total weight but";
lines(end+1) = "    indicates a lift-boundary moment residual";
lines(end+1) = "  - wheel MASS is represented in each wheel vertical DOF, but";
lines(end+1) = "    prescribed hub Vx/Vy is not a separate horizontal wheel DOF";
lines(end+1) = "  - Vehicle Body horizontal mass excludes the four wheel masses;";
lines(end+1) = "    this scope-limited 14DOF approximation remains for U4";
lines(end+1) = "  - ScaleFctrs is one 54-wide vector per axle adapter, split";
lines(end+1) = "    into 27 factors per scalar wheel; scenario mu remains U3c-2 work";
lines(end+1) = "  - brakes unused (BrkPrs zeros(2,1)); braking via drive torque";
lines(end+1) = "  - wheel-moment routing: front Mx/My/Mz kept, rear My/Mz kept";
lines(end+1) = "  - runtime smoke simulation of the VDB tire S-function is separate";
lines(end+1) = "    U3c-2 evidence and is not part of this compile-only build";
lines(end+1) = "This build proves architecture + compile only; no dynamics";
lines(end+1) = "acceptance, no closed loop, no official conclusion.";
end

function writeText(path, lines, writeGuard)
assertGuardedWrite(path, writeGuard);
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:PlantUnknownVdbBuild:WriteText', ...
        'Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines(i));
end
clear cleanup;
end

function guardedWriteTable(value, path, writeGuard)
assertGuardedWrite(path, writeGuard);
try
    writetable(value, path);
catch cause
    wrapped = MException('PFCS:PlantUnknownVdbBuild:ResultPersistence', ...
        'Cannot write result table %s.', path);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function guardedSaveStruct(path, values, writeGuard)
assertGuardedWrite(path, writeGuard);
try
    save(path, '-struct', 'values', '-v7.3');
catch cause
    wrapped = MException('PFCS:PlantUnknownVdbBuild:ResultPersistence', ...
        'Cannot write result MAT %s.', path);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function assertGuardedWrite(targetPath, writeGuard)
pfcs_result_lifecycle("assert_writable", writeGuard.allowed_root, ...
    writeGuard.run_directory, writeGuard.lease, targetPath);
end
