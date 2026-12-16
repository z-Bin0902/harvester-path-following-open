function [ref,stress]=reference(warm,last,w,mode)
% If a steering change is late one interval, the two-step move must
% fit in one interval to regain the planned actuator state. At fixed
% local gain and curvature gradient, feedforward slew scales with v^2.
seq=[last,last;warm];d=abs(seq(3:end,:)-seq(1:end-2,:))/.105;
logDeficit=.5*log(max(1,d));stress=logDeficit*[w;1-w];
% Use average squared log-speed loss across the preview to avoid
% treating a single future maximum as a permanent speed constraint.
r=sqrt(mean(stress.^2));
if mode=="meanrisk",r=mean(stress);end
if mode=="peakrisk",r=max(stress);end
ref=max(1.6,2*exp(-r));
end
