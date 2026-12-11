function out = plant_unknown_rear_force_routing(fzRearLeft, fzRearRight, ~)
%PLANT_UNKNOWN_REAR_FORCE_ROUTING Rear axle centre-pivot load routing (D3).
%
%   out = PLANT_UNKNOWN_REAR_FORCE_ROUTING(fzRearLeft, fzRearRight, PU)
%
% The oscillating rear axle transmits to the frame only the vertical
% resultant of the two rear tyre forces, applied at the centreline pivot,
% and NO roll moment (G05 D3, confirmed 2026-08-01). Each rear wheel keeps
% its own vertical (hop) DOF; this function is the pure force-routing law
% and adds no state.
%
% The third argument is reserved for the plant_unknown_params struct so the
% calling convention stays uniform across the PU core modules; the routing
% law itself currently depends only on the two wheel loads.
%
% out.resultant_vertical_n        = FL + FR [N]
% out.application_lateral_offset_m = 0      centreline pivot
% out.roll_moment_to_frame_nm     = 0      no roll moment to the frame
% out.left_fraction / right_fraction

if ~isnumeric(fzRearLeft) || ~isreal(fzRearLeft) || ~isscalar(fzRearLeft) ...
        || ~isfinite(fzRearLeft)
    error('PFCS:PlantUnknownRearRouting:LeftLoad', ...
        'fzRearLeft must be a finite real scalar in newtons.');
end
if ~isnumeric(fzRearRight) || ~isreal(fzRearRight) || ...
        ~isscalar(fzRearRight) || ~isfinite(fzRearRight)
    error('PFCS:PlantUnknownRearRouting:RightLoad', ...
        'fzRearRight must be a finite real scalar in newtons.');
end

out.schema_version = "PFCS_PLANT_UNKNOWN_REAR_ROUTING_V1";
out.resultant_vertical_n = fzRearLeft + fzRearRight;
out.application_lateral_offset_m = 0;   % centreline pivot
out.roll_moment_to_frame_nm = 0;        % free pivot transmits no roll moment

total = out.resultant_vertical_n;
if total > 0
    out.left_fraction = fzRearLeft / total;
    out.right_fraction = fzRearRight / total;
else
    out.left_fraction = 0.5;
    out.right_fraction = 0.5;
end
end
