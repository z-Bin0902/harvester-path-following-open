function def = sensor_bus_definition()
%SENSOR_BUS_DEFINITION Declared SensorBus/TruthBus field semantics (G07).
%
% The named field lists are the G07 interface contract shared by both
% Plants (interface semantics only; each Plant stack implements its own
% sensor code per the independence contract). The concrete Simulink.Bus
% objects are created when the closed loop is rebuilt (G08); the wiring-
% level Truth-leakage audit runs on that model (G08/G12A). Controllers may
% read SensorBus fields ONLY; every field prefixed true_ is Truth-only and
% must never reach a controller port.

def.sensorBusFields = { ...
    't_sync';               % synchronizer tick time [s]
    'enable';               % all critical channels valid
    'gnss_X';               % measured pose/velocity at the cab-centre
    'gnss_Y';               %   GNSS output point (USER lever arm)
    'gnss_psi';             % dual-antenna heading [rad]
    'gnss_VX';              % inertial ground velocity [m/s]
    'gnss_VY';
    'gnss_valid';
    'gnss_age';
    'imu_r';                % yaw rate [rad/s]
    'imu_ax';               % logged for G09, not in the Fixed vector
    'imu_ay';
    'imu_valid';
    'imu_age';
    'steer_delta_raw';      % uncalibrated sensor reading [rad]
    'steer_delta_cal';      % calibrated by the identified gain [rad]
    'steer_valid';
    'steer_age';
    'motor_omega';          % drive-motor speed [rad/s]; nominal ratio
    'motor_valid';          %   40:1 is UNVALIDATED (USER: exact unknown)
    'motor_age';
    'ctrl_Xc';              % derived control-point pose (G06 interface)
    'ctrl_Yc';
    'ctrl_psi';
    'ctrl_vx';              % body velocity at the structural station
    'ctrl_vy';              %   xRef = 1.40 m (USER-accepted)
    'ctrl_r'};

def.truthOnlyFields = { ...
    'true_plant_outputs';   % full 43-signal Plant-Known truth vector
    'true_Xc';              % true control-point pose (true CG offset)
    'true_Yc';
    'true_psi';
    'true_ey';              % Analysis-side true path errors (G06 truth
    'true_epsi';            %   invocation)
    'true_fault_latch'};

both = intersect(def.sensorBusFields, def.truthOnlyFields);
if ~isempty(both)
    error('PFCS:G07SensorBus:Overlap', ...
        'SensorBus and Truth-only field lists overlap.');
end
end
