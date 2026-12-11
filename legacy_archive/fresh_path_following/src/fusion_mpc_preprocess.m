function fb = fusion_mpc_preprocess(meas, prevDelta, scfg, ccfg)
%FUSION_MPC_PREPROCESS ANMPC-owned measured-state preprocessing.
%
% Numerically copied from the frozen baseline for fairness: the known-latency
% kinematic forward push (USER 2026-07-25) and the backward-difference
% steer-rate estimate. The push shifts the GNSS-derived control-point pose
% forward by the DECLARED GNSS latency using the measured inertial ground
% velocity and yaw rate; zero-delay sensor profiles push by zero because
% their declared latency is zero. The steering channel latency (10 ms) is
% declared negligible and not compensated.
%
% meas fields: Xc, Yc, psi, vx, vy, r, deltaCal, VX, VY, enable,
%              kappaPrev (filled by the caller after reference lookup)

tau = 0;
if ccfg.latencyCompEnabled
    iGnss = find([scfg.channels.name] == "gnss", 1);
    tau = scfg.channels(iGnss).delay;
end

fb.Xc = meas.Xc + meas.VX * tau;
fb.Yc = meas.Yc + meas.VY * tau;
fb.psi = meas.psi + meas.r * tau;
fb.vx = meas.vx;
fb.vy = meas.vy;
fb.r = meas.r;
fb.delta = meas.deltaCal;
fb.deltaDot = (meas.deltaCal - prevDelta) / ccfg.Ts;
fb.enable = meas.enable;
end



