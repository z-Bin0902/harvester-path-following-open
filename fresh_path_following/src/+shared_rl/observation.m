function [o,next,ref,enabled] = observation(sensor,path,refCfg,m,vref,c)
%OBSERVATION Only causal Sensor/1, public reference and actual command history.
validateattributes(sensor,{'double'},{'real','finite','vector','numel',12});
validateattributes(vref,{'double'},{'real','finite','scalar','positive'});
sensor=sensor(:); enabled=sensor(1)>.5; next=m;
o=struct('history',single(m.history),'mask',single(m.mask), ...
    'preview',zeros(c.preview_count,1,'single'),'previous',single(m.previous));
ref=struct('ey',0,'ePsi',0,'kappaRef',0,'sStar',0,'refValid',0,'pathEnd',false);
if ~enabled, return; end
[ref,next.reference]=reference_error(path,sensor(2:4).',sensor(5),m.reference,refCfg);
if ref.refValid<=.5, enabled=false; return; end
rate=0;
if m.has_delta, rate=(sensor(8)-m.last_delta)/c.Ts; end
vy=sensor(6)+c.velocity_lever*sensor(7);
course=ref.ePsi+atan2(vy,max(sensor(5),.1));
f=[ref.ey/c.scale.ey;sin(ref.ePsi);cos(ref.ePsi); ...
    sensor(5)/c.scale.vx;vy/c.scale.vy;sensor(7)/c.scale.r; ...
    sensor(8)/c.command_max;rate/c.rate_max;m.previous/c.command_max; ...
    m.previous_increment/c.step;vref/c.scale.vx;sin(course);cos(course)];
next.history=[m.history(:,2:end),f]; next.mask=[m.mask(2:end),1];
next.last_delta=sensor(8); next.has_delta=true;
preview=zeros(c.preview_count,1);
for j=1:numel(c.preview_times)
    q=reference_path_eval(path,min(path.totalLength,max(0, ...
        ref.sStar+max(sensor(5),0)*c.preview_times(j))));
    preview(j)=q.kappa/c.scale.kappa;
end
preview(end)=max(0,path.totalLength-ref.sStar)/max(path.totalLength,eps);
o.history=single(next.history); o.mask=single(next.mask); o.preview=single(preview);
shared_rl.validate_observation(o,c);
end
