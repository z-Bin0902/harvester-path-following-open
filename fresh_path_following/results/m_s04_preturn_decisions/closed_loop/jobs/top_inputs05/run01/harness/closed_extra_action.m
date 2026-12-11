function a = closed_extra_action(policy, obs, mode)
% Replace just the frozen actor response to one live feature with its mirrored response.
switch string(mode)
    case "far_response"
        feature = 12;
    case "previous_command_response"
        feature = 8;
    otherwise
        error('Preturn:UnknownProbe','Unknown response probe %s',string(mode));
end
x = single(obs(:));
neutral = x;
neutral(feature) = 0;
signs = -ones(12,1,'single');
signs(3) = 1;
v = double(extractdata(predict(policy.actor,dlarray([neutral,signs.*x,signs.*neutral],'CB'))));
% Actual prior command is still accumulated by the unchanged actuator interface.
a = max(-1,min(1,v(1)-v(2)+v(3)));
end
