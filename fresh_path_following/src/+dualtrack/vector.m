function v = vector(p)
% Stable order at the native plant boundary; units are SI.
v=[p.dryMass;p.yawInertia;p.trackSpacing;p.contactLength;p.cgForward;p.headerAhead; ...
   p.beltMass;p.peakForce;p.driveGain;p.tauLeft;p.tauRight;p.longSlipScale; ...
   p.sideSlipScale;p.rightDriveScale];
assert(all(isfinite(v)) && all(v([1:4 6:end])>0));
end
