function [u,effective] = action(request,previous,c)
%ACTION Same differentiable physical decoding in learning and deployment.
u=min(max(previous+c.step*min(max(request,-1),1),-c.command_max),c.command_max);
effective=(u-previous)/c.step;
end
