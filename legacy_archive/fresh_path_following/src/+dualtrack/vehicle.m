function p = vehicle(family, z)
% Simulation-only parameters. z is a fixed vehicle draw in [-1,1].
if nargin<1, family="base"; end
if nargin<2, z=0; end
validateattributes(z,{'double'},{'scalar','>=',-1,'<=',1});
p=struct('dryMass',6100+260*z,'yawInertia',10500+450*z,'trackSpacing',1.94+.06*z, ...
    'contactLength',2.38,'cgForward',.08,'headerAhead',2.05+.08*z,'beltMass',510, ...
    'peakForce',19500,'driveGain',31500,'tauLeft',.115,'tauRight',.125, ...
    'longSlipScale',.37,'sideSlipScale',.50,'rightDriveScale',1.0);
if family=="shifted"
    p.dryMass=7100+400*z; p.yawInertia=15300+750*z; p.trackSpacing=2.17+.09*z;
    p.contactLength=2.84+.1*z; p.cgForward=.16; p.headerAhead=2.47+.1*z;
    p.beltMass=665; p.peakForce=17500; p.driveGain=26200;
    p.tauLeft=.23+.02*z; p.tauRight=.40-.035*z; p.longSlipScale=.49;
    p.sideSlipScale=.60; p.rightDriveScale=.87+.03*z;
elseif family~="base"
    error('dualtrack:family','Unknown vehicle family.');
end
end
