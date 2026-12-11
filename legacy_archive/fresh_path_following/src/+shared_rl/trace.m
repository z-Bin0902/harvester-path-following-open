function [diag,v] = trace(o,c)
%TRACE Actual response diagnostics and a reconstructable causal sequence.
s=shared_rl.schema(c); diag=zeros(30,1);
ref=o.reference; diag(1:5)=[ref.ey;ref.ePsi;ref.sStar;ref.kappaRef;ref.refValid];
diag(7)=1; diag(11)=o.enabled; diag(13)=o.command;
v=zeros(s.width,1);
v(1:15)=[s.code;o.tick*c.Ts;o.tick;o.enabled;double(o.mode=="FUSION"); ...
    o.request;o.rl_command;o.mpc_command;o.alpha;o.command;o.previous; ...
    (o.command-o.previous)/c.step;o.previous_increment;o.gain;s.reasons.(char(o.reason))];
v(s.observation)=o.observation.history(:); v(s.mask)=o.observation.mask(:);
v(s.preview)=o.observation.preview(:);
end
