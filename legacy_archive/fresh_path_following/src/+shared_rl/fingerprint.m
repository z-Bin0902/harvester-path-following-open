function hex = fingerprint(value)
%FINGERPRINT Deterministic SHA-256 for configuration or network parameters.
value=plain(value); bytes=unicode2native(jsonencode(value),'UTF-8');
md=java.security.MessageDigest.getInstance('SHA-256'); md.update(typecast(uint8(bytes),'int8'));
hex=string(lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
function v=plain(v)
if isa(v,'dlarray'), v=extractdata(v); end
if isstruct(v)
    v=orderfields(v); names=fieldnames(v);
    for j=1:numel(v)
        for k=1:numel(names), v(j).(names{k})=plain(v(j).(names{k})); end
    end
elseif iscell(v)
    v=cellfun(@plain,v,'UniformOutput',false);
end
end
