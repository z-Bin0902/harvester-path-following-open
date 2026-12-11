function frame = pfcs_replay_frame(data,time)
%PFCS_REPLAY_FRAME Display interpolation only; commands use zero-order hold.
% Each controller freezes at its own last scoring sample. No extrapolation.
validateattributes(time,{'numeric'},{'real','finite','scalar'});
for k = 1:3
    trace = data.traces(k); s = trace.series;
    t = min(max(time,trace.t(1)),trace.t(end));
    pose = interp1(trace.t,trace.pose,t,'linear');
    psi = pose(3);
    f.rear = pose(1:2)-pose(4)*[cos(psi) sin(psi)];
    f.psi = psi;
    f.cp = f.rear + (rotation(psi)*trace.controlPoint(:))';
    f.delta = interp1(trace.t,s.truth.delta_rad,t,'linear');
    numerator = data.geometry.L*sin(f.delta);
    f.rear_angles = atan2([numerator numerator], ...
        data.geometry.L*cos(f.delta)+[.5 -.5]*data.geometry.tr*sin(f.delta));
    ct = min(max(t,s.controller.t_s(1)),s.controller.t_s(end));
    f.command = interp1(s.controller.t_s,s.controller.delta_cmd_rad,ct,'previous');
    f.ey = interp1(s.controller.t_s,s.controller.ey_truth_m,ct,'linear');
    f.epsi = interp1(s.controller.t_s,s.controller.epsi_truth_rad,ct,'linear');
    f.rate = interp1(trace.t,s.truth.delta_dot_rad_s,t,'linear');
    f.payload = interp1(trace.t,trace.payload,t,'linear');
    f.force = interp1(trace.t,trace.force,t,'linear');
    f.time = t; f.finished = time>=trace.t(end);
    f.trailIndex = find(trace.t<=t,1,'last');
    frame(k) = f; %#ok<AGROW>
end
end

function R = rotation(angle)
R = [cos(angle) -sin(angle);sin(angle) cos(angle)];
end
