function [thetaApplied, nextTheta, nextHasEstimate, info] = ...
        fusion_mpc_parameter_input(estimateVector, mcfg, previousTheta, ...
        hasPreviousEstimate, theta0)
%FUSION_MPC_PARAMETER_INPUT Select the model parameters used on this control tick.
%
% A numerically accepted MHE estimate is used directly. No tracking-
% performance, information-rank, covariance or consecutive-window gate is
% applied here. When the current adaptive solve is not numerically usable,
% the most recent usable estimate is held; before the first such estimate,
% the independent ANMPC Plant-t0 snapshot theta0 is used.  MHE acceptance
% bounds remain centred on the MHE estimator's own theta0; the two vectors
% need not be equal after an approved Plant scenario override.

theta0 = requireTheta(theta0, 'theta0');
if ~isstruct(mcfg) || ~isfield(mcfg, 'theta0') || ...
        ~isfield(mcfg, 'stateCount') || ~isfield(mcfg, 'runtime') || ...
        ~isfield(mcfg.runtime, 'parameterLower') || ...
        ~isfield(mcfg.runtime, 'parameterUpper')
    error('PFCS:ANMPCParameterInput:Configuration', ...
        'mcfg does not contain the declared MHE parameter contract.');
end
mheTheta0 = requireTheta(mcfg.theta0, 'mcfg.theta0');

if isfield(mcfg,'profile') && string(mcfg.profile)=="JOINT_PAPER"
    schema = mhe_joint_output_schema();
    if ~isequal(mheTheta0,theta0)
        error('PFCS:JointMHE:InitialSnapshot','MHE and MPC initial parameters must match.');
    end
else
    schema = mhe_output_schema("schema", mcfg.stateCount);
end
if ~isnumeric(estimateVector) || ~isreal(estimateVector) || ...
        numel(estimateVector) ~= schema.estimateWidth
    error('PFCS:ANMPCParameterInput:EstimateWidth', ...
        'estimateVector does not satisfy the MHE estimate schema.');
end
estimateVector = double(estimateVector(:));
if estimateVector(schema.estimate.schemaCode) ~= schema.schema_code
    error('PFCS:ANMPCParameterInput:SchemaCode', ...
        'estimateVector has an unknown MHE output schema code.');
end
validFlag = estimateVector(schema.estimate.valid);
if ~isscalar(validFlag) || ~isfinite(validFlag) || ...
        ~ismember(validFlag, [0, 1])
    error('PFCS:ANMPCParameterInput:ValidFlag', ...
        'The MHE valid flag must be encoded as zero or one.');
end

rhoLower = requireTheta(mcfg.runtime.parameterLower, ...
    'mcfg.runtime.parameterLower');
rhoUpper = requireTheta(mcfg.runtime.parameterUpper, ...
    'mcfg.runtime.parameterUpper');
if any(rhoLower >= rhoUpper)
    error('PFCS:ANMPCParameterInput:ParameterBounds', ...
        'The normalized MHE parameter bounds must be ordered.');
end
boundA = mheTheta0 + abs(mheTheta0).*rhoLower;
boundB = mheTheta0 + abs(mheTheta0).*rhoUpper;
thetaLower = min(boundA, boundB);
thetaUpper = max(boundA, boundB);
tolerance = 0;
if isfield(mcfg.runtime, 'constraintTolerance') && ...
        isscalar(mcfg.runtime.constraintTolerance) && ...
        isfinite(mcfg.runtime.constraintTolerance) && ...
        mcfg.runtime.constraintTolerance >= 0
    tolerance = double(mcfg.runtime.constraintTolerance);
end

candidate = estimateVector(schema.estimate.theta);
candidateUsable = logical(validFlag) && all(isfinite(candidate)) && ...
    all(candidate >= thetaLower-tolerance) && ...
    all(candidate <= thetaUpper+tolerance);

if ~isscalar(hasPreviousEstimate) || ...
        ~(islogical(hasPreviousEstimate) || isnumeric(hasPreviousEstimate)) || ...
        ~isfinite(double(hasPreviousEstimate)) || ...
        ~ismember(double(hasPreviousEstimate), [0, 1])
    error('PFCS:ANMPCParameterInput:PreviousFlag', ...
        'hasPreviousEstimate must be a scalar logical flag.');
end
previousTheta = requireTheta(previousTheta, 'previousTheta');
previousUsable = logical(hasPreviousEstimate) && ...
    all(previousTheta >= thetaLower-tolerance) && ...
    all(previousTheta <= thetaUpper+tolerance);

if candidateUsable
    thetaApplied = candidate;
    nextHasEstimate = true;
    source = "CURRENT_MHE";
elseif previousUsable
    thetaApplied = previousTheta;
    nextHasEstimate = true;
    source = "LAST_FINITE_MHE";
else
    thetaApplied = theta0;
    nextHasEstimate = false;
    source = "NOMINAL_THETA0";
end
nextTheta = thetaApplied;

info.source = source;
info.currentEstimateValid = logical(validFlag);
info.currentEstimateUsable = candidateUsable;
info.previousEstimateUsable = previousUsable;
info.thetaLower = thetaLower;
info.thetaUpper = thetaUpper;
info.anmpcInitialTheta = theta0;
info.mheReferenceTheta = mheTheta0;
end

function theta = requireTheta(theta, name)
if ~isnumeric(theta) || ~isreal(theta) || numel(theta) ~= 4 || ...
        any(~isfinite(theta(:)))
    error('PFCS:ANMPCParameterInput:Theta', ...
        '%s must be a finite real four-element vector.', name);
end
theta = double(theta(:));
end
