function gate = mhe_parameter_gate(modeInput, map, dataJacobian, decision, ...
    win, arrival, mcfg)
%MHE_PARAMETER_GATE Fail-closed publication gate for adaptive parameters.
%
% Information comes only from whitened DATA residual rows.  State and
% disturbance sensitivities are projected out before rank, conditioning
% and marginal standard deviations are assessed.  Arrival/parameter priors
% can stabilize a solve but can never make an uninformative window pass.

mode = upper(string(modeInput));
gcfg = mcfg.runtime.parameterGate;
np = map.parameterDimension;
gate = defaultGate(size(dataJacobian, 1));
gate.streak = 0;
if mode == "M0"
    gate.passed = true;
    gate.reason = "M0_FIXED";
    gate.evidencePassed = true;
    gate.boundsInterior = true;
    gate.informationRank = 0;
    gate.conditionNumber = 1;
    gate.marginalStd = zeros(0, 1);
    return;
end
if np < 1 || size(dataJacobian, 2) ~= map.decisionLength || ...
        any(~isfinite(dataJacobian(:)))
    gate.reason = "INFORMATION_RANK";
    return;
end

Jnu = dataJacobian(:, [map.xIndex; map.dIndex]);
Jeta = dataJacobian(:, map.etaIndex);
[U, S, ~] = svd(Jnu, 'econ');
singularNu = diag(S);
keepNu = singularNu > gcfg.rankTolerance * ...
    max([singularNu; realmin]);
Qnu = U(:, keepNu);
Jprojected = Jeta - Qnu*(Qnu.'*Jeta);
information = (Jprojected.'*Jprojected);
information = (information + information.')/2;
eigenvalue = sort(real(eig(information)), 'descend');
threshold = gcfg.rankTolerance * max([eigenvalue; realmin]);
gate.informationRank = sum(eigenvalue > threshold);
if gate.informationRank == np
    gate.conditionNumber = max(eigenvalue) / min(eigenvalue);
    covariance = information \ eye(np);
    gate.marginalStd = sqrt(max(diag(covariance), 0));
else
    gate.conditionNumber = inf;
    gate.marginalStd = inf(np, 1);
end

eta = decision(map.etaIndex);
rho = map.T*eta;
rhoLower = mcfg.runtime.parameterLower(:);
rhoUpper = mcfg.runtime.parameterUpper(:);
margin = gcfg.boundMargin;
gate.boundsInterior = all(rho > rhoLower + margin) && ...
    all(rho < rhoUpper - margin);

[gate.evidencePassed, evidenceReason] = massCgEvidence(win, gcfg);
if ~gate.evidencePassed
    gate.reason = evidenceReason;
    return;
elseif gate.informationRank < np
    gate.reason = "INFORMATION_RANK";
    return;
elseif ~isfinite(gate.conditionNumber) || ...
        gate.conditionNumber > gcfg.maxConditionNumber
    gate.reason = "INFORMATION_CONDITION";
    return;
elseif any(~isfinite(gate.marginalStd)) || ...
        any(gate.marginalStd > gcfg.maxMarginalStd)
    gate.reason = "MARGINAL_STD";
    return;
elseif ~gate.boundsInterior
    gate.reason = "PARAMETER_AT_BOUND";
    return;
end

gate.streak = arrival.parameterGateStreak + 1;
if gate.streak < gcfg.requiredConsecutiveWindows
    gate.reason = "CONSECUTIVE_WINDOWS";
    return;
end
gate.passed = true;
gate.reason = "PASSED";
end

function gate = defaultGate(rows)
gate.passed = false;
gate.reason = "NOT_EVALUATED";
gate.streak = 0;
gate.informationRank = 0;
gate.conditionNumber = inf;
gate.marginalStd = inf(0, 1);
gate.evidencePassed = false;
gate.boundsInterior = false;
gate.dataRows = rows;
end

function [passed, reason] = massCgEvidence(win, cfg)
passed = true;
reason = "PASSED";
if ~cfg.requireMassCgEvidence
    return;
end
if ~isfield(win, 'assumptions') || ...
        ~isfield(win.assumptions, 'deltaEMeasured') || ...
        ~isfield(win.assumptions, 'eDotMeasured') || ...
        ~isscalar(win.assumptions.deltaEMeasured) || ...
        ~isscalar(win.assumptions.eDotMeasured) || ...
        ~isfinite(win.assumptions.deltaEMeasured) || ...
        ~isfinite(win.assumptions.eDotMeasured)
    passed = false;
    reason = "MASS_CG_EVIDENCE_MISSING";
    return;
end
if abs(win.assumptions.deltaEMeasured) > cfg.maxAbsDeltaE || ...
        abs(win.assumptions.eDotMeasured) > cfg.maxAbsEDot
    passed = false;
    reason = "MASS_CG_NOT_QUASI_STATIC";
end
end
