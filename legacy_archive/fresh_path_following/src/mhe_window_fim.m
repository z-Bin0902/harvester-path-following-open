function out = mhe_window_fim(z0, win, nom, scfg, opts)
%MHE_WINDOW_FIM Data-only and posterior parameter information for one window.
%
% z = [x0(8); rho(4); d(nd)]. The nuisance block eliminated by orthogonal
% projection is nu = [x0; d].
%
% The effective parameter information is formed as a GRAM MATRIX of the
% projected whitened Jacobian
%
%   Jw = R^{-1/2} J,   Jw = [Jnu, Jrho]
%   Jrho_perp = (I - P_range(Jnu)) Jrho
%   I_eff = Jrho_perp' * Jrho_perp
%
% rather than by forming normal equations and subtracting (Irr - Irn Inn^-1
% Inr). The two are algebraically identical, but the projection route does
% not square the condition number and cannot return a slightly indefinite
% result: I_eff is positive semidefinite by construction.
%
% STRICT SEPARATION. out.I_data NEVER contains a prior of any kind. A prior
% on the disturbances regularizes the nuisance block, shrinks the projected
% subspace and can therefore RAISE the apparent parameter rank -- in an
% earlier revision of this file that defect turned a genuinely rank-3 window
% into an apparent rank-4 one. Excitation rank is judged on I_data alone;
% priors appear only in out.I_posterior.
%
% opts.nuisance:
%   "fixed"  d excluded from nu (held at zero)  -> optimistic upper bound
%   "free"   d in nu, no prior                  -> conservative data-only
%   "prior"  d in nu; the prior enters ONLY the posterior report
%
% Two tolerances, deliberately distinct:
%   opts.nuisanceRankTolerance  numerical rank of the nuisance basis (how
%                               many directions are genuinely spanned)
%   opts.rankTolerance          practical identifiability threshold on the
%                               parameter information (declared 1e-6)
%
% pinv is never used to hand a finite CRLB to a direction the data does not
% support: unidentifiable coordinates are reported as Inf.

if ~isfield(opts, 'fdStep');               opts.fdStep = 1e-6;            end
if ~isfield(opts, 'rankTolerance');        opts.rankTolerance = 1e-6;     end
if ~isfield(opts, 'nuisanceRankTolerance'); opts.nuisanceRankTolerance = 1e-10; end
if ~isfield(opts, 'nuisance');             opts.nuisance = "free";        end

validateFimInputs(z0, opts);
z0 = z0(:);
nz = numel(z0);
nd = nz - 12;
[dataCaseId, posteriorCaseId] = resolveCaseId(nd, opts, nom);
paramIdx = 9:12;
switch string(opts.nuisance)
    case "fixed"
        nuIdx = 1:8;
        z0(13:end) = 0;
    case {"free", "prior"}
        nuIdx = [1:8, 13:nz];
    otherwise
        error('PFCS:G09AFim:Nuisance', ...
            'opts.nuisance must be "fixed", "free" or "prior".');
end

[zRef, meta] = mhe_window_measurements(z0, win, nom, scfg);
m = numel(zRef);
activeIdx = [nuIdx, paramIdx];
J = zeros(m, nz);
for j = activeIdx
    step = opts.fdStep * max(1, abs(z0(j)));
    zp = z0; zp(j) = zp(j) + step;
    zm = z0; zm(j) = zm(j) - step;
    J(:, j) = (mhe_window_measurements(zp, win, nom, scfg) - ...
        mhe_window_measurements(zm, win, nom, scfg)) / (2 * step);
end

sigma = buildRawSigma(meta, scfg);
Jw = J ./ sigma;

[Ieff, nuRank, Sdata, nuBasis] = projectedInformation(Jw(:, nuIdx), ...
    Jw(:, paramIdx), opts.nuisanceRankTolerance);

% The projected whitened parameter Jacobian and the nuisance basis are
% exposed so an audit can re-derive reduced-model sensitivities
% independently instead of re-applying the same formula that produced
% I_data, which would only ever confirm itself.
out.S_data = Sdata;
out.nuisance_basis = nuBasis;
out.I_data = Ieff;
out.data_case_id = dataCaseId;
out.posterior_case_id = posteriorCaseId;
out.nuisance_count = nd;
out.nuisance_mode = string(opts.nuisance);
out.nuisance_numerical_rank = nuRank;
out.nuisance_columns = numel(nuIdx);
out.measurement_rows = m;
out.residual_rows_declared = win.totalComponents;

[Ue, se, seRaw] = symmetricEigen(Ieff);
out.eigenvalues = se;
out.eigenvalues_raw = seRaw;
out.eigenvectors = Ue;
out.rank = sum(se > opts.rankTolerance * max(se));
out.rank_tolerance = opts.rankTolerance;
out.condition_number = max(se) / max(min(se), realmin);
% Judge positive semidefiniteness on the RAW spectrum. Testing the clipped
% spectrum would be vacuous: clipping negatives to zero makes the assertion
% true by construction and hides exactly the defect it should catch.
out.min_eigenvalue_raw = min(seRaw);
out.is_psd = min(seRaw) >= -1e-10 * max([abs(seRaw); realmin]);
out.crlb_marginal = marginalCrlb(Ue, se, opts.rankTolerance);

% Posterior: priors are appended as extra whitened rows and pushed through
% the SAME projection, so the posterior is computed consistently rather than
% by patching the data information matrix.
out.I_posterior = [];
out.crlb_posterior = [];
if string(opts.nuisance) == "prior" || isfield(opts, 'thetaPrior')
    validatePriorSizes(opts, nuIdx, paramIdx);
    [priorNu, priorRho] = buildPriorRows(opts, nuIdx, paramIdx);
    if ~isempty(priorNu) || ~isempty(priorRho)
        JwAugNu = [Jw(:, nuIdx); priorNu];
        JwAugRho = [Jw(:, paramIdx); priorRho];
        Ipost = projectedInformation(JwAugNu, JwAugRho, ...
            opts.nuisanceRankTolerance);
        out.I_posterior = Ipost;
        [Up, sp] = symmetricEigen(Ipost);
        out.crlb_posterior = marginalCrlb(Up, sp, opts.rankTolerance);
        out.posterior_rank = sum(sp > opts.rankTolerance * max(sp));
    end
end
end

function [dataCaseId, posteriorCaseId] = resolveCaseId(nd, opts, nom)
% Only tuples declared IN ADVANCE are runnable, and the table of declared
% tuples lives in mhe_config -- this function looks it up rather than
% keeping a second copy. Two independent identity tables drift apart, which
% is how the earlier collision (nd=2/free, nd=2/prior, nd=2/fixed and
% nd=3/fixed all reporting DX_FIXED_ZERO_UPPER_BOUND) arose.
%
% The lookup key includes whether a theta prior is present, so a
% disturbance-prior posterior and a disturbance-plus-theta-prior posterior
% cannot share an identity either.
if ~isfield(nom, 'declaredCases')
    error('PFCS:G09AFim:NoCaseTable', ...
        'nom must come from mhe_config and carry declaredCases.');
end
mode = string(opts.nuisance);
reduced = isfield(opts, 'allowReducedNuisance') && opts.allowReducedNuisance;
hasThetaPrior = isfield(opts, 'thetaPrior') && ~isempty(opts.thetaPrior);

cases = nom.declaredCases;
match = arrayfun(@(c) c.nd == nd && c.nuisance == mode && ...
    c.thetaPrior == hasThetaPrior, cases);
if ~any(match)
    error('PFCS:G09AFim:CaseTuple', ...
        ['(nd = %d, nuisance = "%s", thetaPrior = %d) is not a declared ' ...
        'case. Declared data cases: %s.'], nd, mode, hasThetaPrior, ...
        strjoin(cellstr(unique([cases.dataCaseId])), ', '));
end
entry = cases(find(match, 1));
if entry.requiresReduced && ~reduced
    error('PFCS:G09AFim:ReducedNotAllowed', ...
        ['Case %s is a labelled bound and requires ' ...
        'opts.allowReducedNuisance.'], entry.dataCaseId);
end
if ~entry.requiresReduced && reduced
    error('PFCS:G09AFim:ReducedMisapplied', ...
        ['opts.allowReducedNuisance was set for %s, which is not a ' ...
        'reduced case.'], entry.dataCaseId);
end
dataCaseId = entry.dataCaseId;
posteriorCaseId = entry.posteriorCaseId;
end

function validateFimInputs(z0, opts)
if ~isnumeric(z0) || ~isvector(z0) || ~all(isfinite(z0))
    error('PFCS:G09AFim:StateVector', ...
        'z0 must be a finite numeric vector.');
end
if isfield(opts, 'fdStep') && ...
        (~isscalar(opts.fdStep) || ~isfinite(opts.fdStep) || ...
        opts.fdStep <= 0)
    error('PFCS:G09AFim:Step', 'opts.fdStep must be positive and finite.');
end
tolFields = {'rankTolerance', 'nuisanceRankTolerance'};
for i = 1:numel(tolFields)
    if isfield(opts, tolFields{i})
        value = opts.(tolFields{i});
        if ~isscalar(value) || ~isfinite(value) || value <= 0
            error('PFCS:G09AFim:Tolerance', ...
                'opts.%s must be positive and finite.', tolFields{i});
        end
    end
end
priorFields = {'disturbancePrior', 'thetaPrior'};
for i = 1:numel(priorFields)
    if isfield(opts, priorFields{i}) && ~isempty(opts.(priorFields{i}))
        value = opts.(priorFields{i});
        if ~isnumeric(value) || ~all(isfinite(value)) || any(value <= 0)
            error('PFCS:G09AFim:Prior', ...
                'opts.%s must hold positive finite variances.', ...
                priorFields{i});
        end
    end
end
% A disturbance prior is meaningful ONLY in the "prior" nuisance mode, and
% the declared case table keys the posterior identity on the nuisance mode
% alone. Accepting a disturbance prior in any other mode gives two silent
% failures: with no theta prior it is ignored, and with a theta prior it is
% APPLIED while the result still reports the theta-prior-only identity --
% a computation that does not match its own label. Reject it outright.
if isfield(opts, 'disturbancePrior') && ~isempty(opts.disturbancePrior) ...
        && string(opts.nuisance) ~= "prior"
    error('PFCS:G09AFim:PriorModeMismatch', ...
        ['opts.disturbancePrior was supplied with nuisance "%s". A ' ...
        'disturbance prior is only admissible with nuisance "prior"; ' ...
        'otherwise the posterior identity would not describe the ' ...
        'computation actually performed.'], string(opts.nuisance));
end
end

function [Ieff, nuRank, JrhoPerp, Qn] = projectedInformation(Jnu, Jrho, ...
    nuTol)
% Orthogonal projection off the nuisance range, via SVD so a rank-deficient
% nuisance basis is handled explicitly instead of through a normal-equation
% inverse.
if isempty(Jnu)
    JrhoPerp = Jrho;
    Qn = zeros(size(Jrho, 1), 0);
    nuRank = 0;
else
    [Un, Sn, ~] = svd(Jnu, 'econ');
    sn = diag(Sn);
    keep = sn > nuTol * max([sn; realmin]);
    nuRank = sum(keep);
    Qn = Un(:, keep);
    JrhoPerp = Jrho - Qn * (Qn.' * Jrho);
end
Ieff = JrhoPerp.' * JrhoPerp;
Ieff = (Ieff + Ieff.') / 2;
end

function [V, s, sRaw] = symmetricEigen(A)
[V, D] = eig((A + A.') / 2, 'vector');
[sRaw, order] = sort(real(D), 'descend');
V = V(:, order);
% Clipped copy for downstream inversion; the raw spectrum is returned
% unchanged so the caller can test definiteness honestly.
s = max(sRaw, 0);
end

function crlb = marginalCrlb(V, s, tol)
% Marginal CRLB = diagonal of the FULL inverse covariance. A coordinate with
% any projection onto the null space is unidentifiable and reported as Inf;
% it is never rescued by a pseudo-inverse.
n = numel(s);
crlb = inf(n, 1);
keep = s > tol * max([s; realmin]);
if all(keep)
    C = (V * diag(s) * V.') \ eye(n);
    crlb = diag(C);
    return;
end
nullSpace = V(:, ~keep);
supported = vecnorm(nullSpace, 2, 2) <= 1e-12;
if any(supported)
    Ckeep = V(:, keep) * diag(1 ./ s(keep)) * V(:, keep).';
    crlb(supported) = diag(Ckeep(supported, supported));
end
end

function validatePriorSizes(opts, nuIdx, paramIdx)
% "prior" mode without a prior, or a prior of the wrong length, must fail
% loudly: silently running the posterior with a missing or recycled prior
% would report a precision nobody declared.
nDist = sum(nuIdx > 12);
if string(opts.nuisance) == "prior"
    if ~isfield(opts, 'disturbancePrior') || isempty(opts.disturbancePrior)
        error('PFCS:G09AFim:MissingPrior', ...
            'nuisance "prior" requires opts.disturbancePrior.');
    end
    if numel(opts.disturbancePrior) ~= nDist
        error('PFCS:G09AFim:PriorLength', ...
            'disturbancePrior has %d entries but %d disturbances are free.', ...
            numel(opts.disturbancePrior), nDist);
    end
end
if isfield(opts, 'thetaPrior') && ~isempty(opts.thetaPrior) && ...
        numel(opts.thetaPrior) ~= numel(paramIdx)
    error('PFCS:G09AFim:ThetaPriorLength', ...
        'thetaPrior has %d entries but %d parameters are estimated.', ...
        numel(opts.thetaPrior), numel(paramIdx));
end
end

function [priorNu, priorRho] = buildPriorRows(opts, nuIdx, paramIdx)
% Prior information enters as whitened rows: a prior with standard deviation
% sp contributes a row with 1/sp in the relevant column.
rowsNu = [];
rowsRho = [];
% Second line of defence: even if a disturbance prior somehow reaches this
% point, it may only be applied in the "prior" nuisance mode, because that
% is the only mode whose declared posterior identity accounts for it.
if string(opts.nuisance) == "prior" && ...
        isfield(opts, 'disturbancePrior') && ...
        ~isempty(opts.disturbancePrior) && any(nuIdx > 12)
    dCols = find(nuIdx > 12);
    sd = opts.disturbancePrior(:);
    for i = 1:numel(dCols)
        row = zeros(1, numel(nuIdx));
        row(dCols(i)) = 1 / sqrt(sd(min(i, numel(sd))));
        rowsNu = [rowsNu; row]; %#ok<AGROW>
        rowsRho = [rowsRho; zeros(1, numel(paramIdx))]; %#ok<AGROW>
    end
end
if isfield(opts, 'thetaPrior') && ~isempty(opts.thetaPrior)
    sp = opts.thetaPrior(:);
    for i = 1:numel(paramIdx)
        row = zeros(1, numel(paramIdx));
        row(i) = 1 / sqrt(sp(min(i, numel(sp))));
        rowsRho = [rowsRho; row]; %#ok<AGROW>
        rowsNu = [rowsNu; zeros(1, numel(nuIdx))]; %#ok<AGROW>
    end
end
priorNu = rowsNu;
priorRho = rowsRho;
end

function sigma = buildRawSigma(meta, scfg)
% Per-row measurement standard deviation. The steering channel carries the
% declared quantization on top of its noise: for a uniform quantizer of step
% q the added variance is q^2/12, which at 0.01 deg is small but must not be
% dropped silently.
total = sum(meta.rowCount);
sigma = zeros(total, 1);
for k = 1:numel(meta.channel)
    idx = find([scfg.channels.name] == meta.channel(k), 1);
    ch = scfg.channels(idx);
    comp = meta.components{k};
    s = ch.sigma(comp);
    q = ch.quant(comp);
    s = sqrt(s(:).^2 + (q(:).^2) / 12);
    rows = meta.rowStart(k):meta.rowStart(k) + meta.rowCount(k) - 1;
    sigma(rows) = s;
end
end
