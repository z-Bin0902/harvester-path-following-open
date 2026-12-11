function record=track_trial(route,mode,arm,seed,policy)
Ts=.2;sub=.01;maxT=route.length/1.15+45;n=ceil(maxT/Ts)+2;
road=struct('samples',route.samples,'segments',route.segments,'spacing',route.spacing);
controller=TrackController(arm,seed,road,n,policy);
family="base";if string(mode)~="base",family="shifted";end
offset=sin(route.seed*.0097);v=dualtrack.vehicle(family,offset);pv=dualtrack.vector(v);
r0=RandStream('mt19937ar','Seed',route.seed+seed);
lateral=(2*rand(r0)-1)*.23;psi0=(2*rand(r0)-1)*.04;
x=[.55-v.headerAhead*cos(psi0);lateral-v.headerAhead*sin(psi0);psi0;2;0;0;2;2;0;0];
rnoise=RandStream('mt19937ar','Seed',3*route.seed+seed+593);
noise=randn(rnoise,8,n);phase=mod(route.seed+seed,13);
roughNav=ismember(string(mode),["adverse","nav_only"]);
record=struct('mode',char(mode),'arm',char(arm),'seed',seed,'road',route.seed, ...
    'turns',size(route.gates,1),'vehicle',v,'initial',x,'Ts',Ts,'substep',sub, ...
    't',zeros(n,1),'state',zeros(n,10),'rawNav',zeros(n,8),'measured',zeros(n,8), ...
    'fix',false(n,1),'cmd',zeros(n,2),'field',zeros(n,8),'policyLog',zeros(n,8), ...
    'projection',zeros(n,3),'contact',zeros(n,10),'fine',zeros(20*n+1,4), ...
    'finish','TIMEOUT','complete',false,'fallback',0);
raw=[x(1)+v.headerAhead*cos(x(3));x(2)+v.headerAhead*sin(x(3));x(3);2;0;0;2;2];
record.fine(1,:)=[0,raw(1:3)'];nf=1;last=1;badSince=Inf;previous=[];
for tick=1:n
    t=(tick-1)*Ts;
    [last,s,ey,heading]=track_project(route,raw(1:2),last);
    eh=atan2(sin(raw(3)-heading),cos(raw(3)-heading));
    [measured,fix]=track_nav(raw,noise(:,tick),t,roughNav,phase,previous);previous=measured;
    [cmd,log]=controller.step(measured,t);
    field=track_field(t,x(1:2),mode,route);
    [~,~,diag]=dualtrack_step(x,cmd,field,pv,0,sub);
    record.t(tick)=t;record.state(tick,:)=x';record.rawNav(tick,:)=raw';
    record.measured(tick,:)=measured';record.fix(tick)=fix;record.cmd(tick,:)=cmd';
    record.field(tick,:)=field';record.policyLog(tick,:)=log;record.projection(tick,:)=[s,ey,eh];record.contact(tick,:)=diag';
    if abs(ey)>2 || abs(eh)>pi/2
        if isinf(badSince),badSince=t;end
    else,badSince=Inf;end
    if t-badSince>=1-1e-8,record.finish='LEFT_PATH';break;end
    if s>=route.length-.12 && norm(raw(1:2)-route.samples(end,2:3)')<2
        record.complete=true;record.finish='PATH_END_REACHED';break
    end
    if t>=maxT,break;end
    [x,raw,~,trace]=dualtrack_step(x,cmd,field,pv,Ts,sub);
    if any(~isfinite(x)),error('dualtrack:numerical','Nonfinite vehicle state.');end
    m=size(trace,2);record.fine(nf+(1:m),:)=[t+(1:m)'*Ts/m,trace'];nf=nf+m;
end
fields={'t','state','rawNav','measured','fix','cmd','field','policyLog','projection','contact'};
for j=1:numel(fields),k=fields{j};record.(k)=record.(k)(1:tick,:);end
record.fine=record.fine(1:nf,:);
if ismember(string(arm),["online","freeze20"]),record.updatedGains=controller.learner.gains;
elseif ismember(string(arm),["io","io20"]),record.finalIO=controller.coef;end
end
