function [next,detail] = fusion_trust_step(trackingError,memory,cfg)
%FUSION_TRUST_STEP Causal RMS window and next-tick paper sigmoid update.
% trackingError=[ey;ePsi] comes from Sensor/Reference, not Truth. Warm-up
% retains alpha until the declared full window exists; no zero padding.
validateattributes(trackingError,{'double'}, ...
    {'real','finite','vector','numel',2});
if isempty(memory)
    memory = struct('alpha',cfg.alpha_initial,'errors',zeros(0,2));
end
assert(isstruct(memory) && isscalar(memory) && ...
    all(isfield(memory,{'alpha','errors'})), ...
    'PFCS:Fusion:TrustState','Invalid trust memory.');
validateattributes(memory.alpha,{'double'}, ...
    {'real','finite','scalar','nonnegative','<=',cfg.alpha_max});
assert(isnumeric(memory.errors) && isreal(memory.errors) && ...
    size(memory.errors,2)==2 && size(memory.errors,1)<=cfg.trust_window && ...
    all(isfinite(memory.errors(:))), ...
    'PFCS:Fusion:TrustState','Invalid causal error window.');
errors = [memory.errors;trackingError(:).'];
errors = errors(max(1,size(errors,1)-cfg.trust_window+1):end,:);
count = size(errors,1);
statistic = sqrt(mean((errors.^2)*cfg.trust_weights));
assert(isfinite(statistic), 'PFCS:Fusion:TrustState','Error statistic overflow.');
ready = count == cfg.trust_window;
alphaNext = memory.alpha;
if ready
    sigmoid = 0.5*(1+tanh((cfg.trust_threshold-statistic)/2));
    alphaNext = min(cfg.alpha_max,max(0,memory.alpha+cfg.trust_eta*(sigmoid-0.5)));
end
next = struct('alpha',alphaNext,'errors',errors);
detail = struct('alpha_current',memory.alpha,'alpha_next',alphaNext, ...
    'window_count',count,'window_ready',ready,'weighted_rms',statistic);
end
