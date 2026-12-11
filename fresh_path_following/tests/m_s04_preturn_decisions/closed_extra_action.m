function a = closed_extra_action(policy, obs, mode)
% Intervene on the frozen actor's preview-dependent response using live sensors.
% For a right observation x, f is the native actor and g(x)=-f(Sx).
% The reference x0 differs only in its three preview samples (set straight).
x = single(obs(:));
assert(numel(x) == 12);
x0 = x;
x0(10:12) = 0;
s = -ones(12,1,'single');
s(3) = 1;
responses = double(extractdata(predict(policy.actor,dlarray([x,x0,s.*x,s.*x0],'CB'))));
f = responses(1);
f0 = responses(2);
g = -responses(3);
g0 = -responses(4);
switch string(mode)
    case "preview_response"
        a = f0 + (g-g0);
    case "other_response"
        a = g0 + (f-f0);
    otherwise
        error('Preturn:UnknownAction','Unrecognised input-response intervention %s',string(mode));
end
% The original actuator interface expects a bounded normalized increment.
a = max(-1,min(1,a));
end
