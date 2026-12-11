function digestText = plant_unknown_openloop_acceptance_fingerprint(cfg)
%PLANT_UNKNOWN_OPENLOOP_ACCEPTANCE_FINGERPRINT SHA-256 of canonical E0 cfg.

if nargin < 1
    cfg = plant_unknown_openloop_acceptance_config();
end
if ~isstruct(cfg) || ~isscalar(cfg)
    error('PFCS:PlantUnknownOpenloopFingerprint:Config', ...
        'cfg must be a scalar structure.');
end
bytes = unicode2native(jsonencode(cfg), 'UTF-8');
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
messageDigest.update(typecast(uint8(bytes(:)), 'int8'));
digest = typecast(messageDigest.digest(), 'uint8');
digestText = upper(string(reshape(dec2hex(digest, 2).', 1, [])));
end
