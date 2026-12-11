function cfg = reference_config()
%REFERENCE_CONFIG Declared Reference (G06) geometry and algorithm constants.
%
% Values marked MEASURED/USER were provided or confirmed by the user on
% 2026-07-24 for G06 (control point, sampling, formal turn-radius
% range, validity envelope); the sampling rate was re-scoped to a fixed
% 5 Hz by user decision on 2026-08-22. The remaining scalars are declared
% algorithmic constants of the Reference module (window sizes, tolerances);
% they are not physical parameters, so they carry no UNVALIDATED tag
% (user-approved).

cfg.meta.gate = "G06";
cfg.meta.parameter_source = "USER_CONFIRMED_G06_2026_07_24";
cfg.meta.conclusion_allowed = false;

% Control point: fixed structural point on the vehicle centreline, planar
% projection (user decision). The cab front is 3.5 m ahead of the rear axle
% (measured, user 2026-07-24) and the header control point is 0.5 m ahead of
% the cab front. Coordinates use the rear-axle x=0 frame of the measured
% mass data; the mapping from any measured/true pose to this point is owned
% by G07 (sensor lever arm) and Analysis (true CG offset), not by Reference.
cfg.controlPointX = 4.0;   % [m] forward of the rear-axle centre (3.5 + 0.5)
cfg.controlPointY = 0.0;   % [m] on the centreline (user decision)

% Controller-facing sampling (user decision: fixed 5 Hz, re-scoped
% from 10 Hz on 2026-08-22).
cfg.Ts = 0.2;              % [s]

% Formal path curvature domain (user decision: turn radius in [5.2, 5.8] m;
% kappa > 0 turns left, G01). Straight segments have kappa = 0.
cfg.radiusMin = 5.2;       % [m]
cfg.radiusMax = 5.8;       % [m]
cfg.kappaMagMin = 1.0 / cfg.radiusMax;
cfg.kappaMagMax = 1.0 / cfg.radiusMin;

% User-approved compound headland path (2026-08-26): three 60 m crop
% rows at 3 m spacing, joined by outward omega turns.  The transition
% length controls the linear curvature ramps; it is geometry, not a
% controller tuning parameter.
cfg.omegaRowSpacing = 3.0;       % [m] adjacent crop-row centre spacing
cfg.omegaTransitionLength = 3.0; % [m] 0 <-> 1/R curvature ramp
cfg.omegaSampleStep = 0.02;      % [m] sampled-path maximum arc step

% Error validity envelope (user-approved defaults, fail-loud, no silent
% relocation during a run).
cfg.eyMax = 2.0;           % [m] |e_y| beyond this latches ref invalid
cfg.ePsiSuspect = pi / 2;  % [rad] |e_psi| beyond this is a suspect tick

% Nearest-point windowed tracking (declared algorithmic constants).
cfg.windowGain = 3.0;      % forward window = gain*vx*Ts + margin [-]
cfg.windowMargin = 0.5;    % [m] extra forward window
cfg.windowBack = 0.5;      % [m] allowed backward correction
cfg.suspectLimit = 5;      % consecutive suspect ticks that latch invalid

% Virtual tangent extension past the path end (keeps the error continuous;
% the formal scoring window must end before the true path end, G11).
cfg.extensionLength = 20.0;   % [m]

% Build/validation and numerical tolerances (algorithmic).
cfg.tolJoinPos = 1.0e-9;      % [m] junction position residual (G1 check)
cfg.tolJoinPsi = 1.0e-9;      % [rad] junction heading residual (G1 check)
cfg.tolJoinKappa = 1.0e-9;    % [1/m] junction curvature residual
cfg.tolKappaDomain = 1.0e-12; % curvature domain slack [1/m]
cfg.tolTie = 1.0e-9;          % projection distance tie tolerance [m]
cfg.tolEdge = 1.0e-6;         % window-edge / path-end detection [m]
end
