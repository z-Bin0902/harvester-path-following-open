function [rec,checkpoints,fork]=value_trial(route,mode,arm,policySeed,driveSeed,cfg,budgets,start)
% Drive the existing private plant. Only observe(nav) crosses into the learner.
% A fork is taken after the common measurement/update and before its action.
Ts=.2;sub=.01;maxT=route.length/1.15+45;n=ceil(maxT/Ts)+2;
road=struct('samples',route.samples,'segments',route.segments,'spacing',route.spacing);
agent=ValueTrack(arm,policySeed,road,cfg);checkpoints=cell(size(budgets));fork=[];
family="base";if string(mode)~="base",family="shifted";end
vehicle=dualtrack.vehicle(family,sin(route.seed*.0097));par=dualtrack.vector(vehicle);
random=RandStream('mt19937ar','Seed',route.seed+driveSeed);
lateral=(2*rand(random)-1)*.23;heading=(2*rand(random)-1)*.04;
x=[.55-vehicle.headerAhead*cos(heading);lateral-vehicle.headerAhead*sin(heading);heading;2;0;0;2;2;0;0];
random=RandStream('mt19937ar','Seed',3*route.seed+driveSeed+593);
noise=randn(random,8,n);phase=mod(route.seed+driveSeed,13);
rough=ismember(string(mode),["adverse","nav_only"]);
rec=struct('mode',char(mode),'arm',char(arm),'seed',policySeed,'driveSeed',driveSeed,'road',route.seed, ...
    'turns',size(route.gates,1),'vehicle',vehicle,'initial',x,'Ts',Ts,'substep',sub, ...
    't',zeros(n,1),'state',zeros(n,10),'rawNav',zeros(n,8),'measured',zeros(n,8),'fix',false(n,1), ...
    'cmd',zeros(n,2),'field',zeros(n,8),'policyLog',zeros(n,8),'projection',zeros(n,3),'contact',zeros(n,10), ...
    'fine',zeros(20*n+1,4),'learnLog',nan(n,12),'weights',zeros(n,16), ...
    'finish','TIMEOUT','complete',false,'fallback',0,'forkTick',0,'forkTime',NaN);
tickFields={'t','state','rawNav','measured','fix','cmd','field','policyLog','projection','contact','learnLog','weights'};
raw=[x(1)+vehicle.headerAhead*cos(heading);x(2)+vehicle.headerAhead*sin(heading);heading;2;0;0;2;2];
rec.fine(1,:)=[0 raw(1:3)'];nf=1;last=1;badSince=Inf;previous=[];first=1;entry=[];
if isfield(start,'par'),agent.restoreFrozen(start.par);end
isBranch=isfield(start,'fork');
if isBranch
    f=start.fork;agent=copy(f.agent);agent.arm="critic";agent.learnValue=false;
    if arm=="zero",agent.weights=zeros(16,1);elseif arm=="entry",agent.weights=f.entry;end
    x=f.x;raw=f.raw;previous=f.measured;last=f.last;badSince=f.badSince;first=f.tick;
    for j=1:numel(tickFields)
        name=tickFields{j};rec.(name)(1:first-1,:)=f.prefix.(name);
    end
    nf=size(f.prefix.fine,1);rec.fine(1:nf,:)=f.prefix.fine;
    rec.forkTick=first;rec.forkTime=(first-1)*Ts;
end
for tick=first:n
    t=(tick-1)*Ts;
    if isBranch && tick==first
        measured=f.measured;fix=f.fix;s=f.s;ey=f.ey;eh=f.eh;d=f.d;
    else
        [last,s,ey,refHeading]=track_project(route,raw(1:2),last);
        eh=atan2(sin(raw(3)-refHeading),cos(raw(3)-refHeading));
        [measured,fix]=track_nav(raw,noise(:,tick),t,rough,phase,previous);previous=measured;
        d=agent.observe(measured);
    end
    if isfield(start,'capture')
        if isempty(entry) && s>=route.gates(1,1),entry=agent.weights;entryTime=t;end
        if s>=route.gates(1,4)
            fork=struct('agent',copy(agent),'entry',entry,'entryTime',entryTime,'x',x,'raw',raw, ...
                'measured',measured,'fix',fix,'last',last,'badSince',badSince,'tick',tick,'s',s,'ey',ey,'eh',eh,'d',d);
            for j=1:numel(tickFields)
                name=tickFields{j};fork.prefix.(name)=rec.(name)(1:tick-1,:);
            end
            fork.prefix.fine=rec.fine(1:nf,:);rec=[];return;
        end
    end
    b=find(abs(budgets-t)<1e-8,1);
    if ~isempty(b),checkpoints{b}=agent.parameters();end
    [cmd,log,choice]=agent.choose(t);
    field=track_field(t,x(1:2),mode,route);
    [~,~,contact]=dualtrack_step(x,cmd,field,par,0,sub);
    rec.t(tick)=t;rec.state(tick,:)=x';rec.rawNav(tick,:)=raw';rec.measured(tick,:)=measured';
    rec.fix(tick)=fix;rec.cmd(tick,:)=cmd';rec.field(tick,:)=field';rec.policyLog(tick,:)=log;
    rec.projection(tick,:)=[s,ey,eh];rec.contact(tick,:)=contact';rec.learnLog(tick,:)=[d choice];
    rec.weights(tick,:)=agent.weights';
    if abs(ey)>2 || abs(eh)>pi/2
        if isinf(badSince),badSince=t;end
    else,badSince=Inf;end
    if t-badSince>=1-1e-8,rec.finish='LEFT_PATH';break;end
    if s>=route.length-.12 && norm(raw(1:2)-route.samples(end,2:3)')<2
        rec.complete=true;rec.finish='PATH_END_REACHED';break;
    end
    if t>=maxT,break;end
    [x,raw,~,trace]=dualtrack_step(x,cmd,field,par,Ts,sub);
    assert(all(isfinite(x)),'valueTrack:nonfinite','Nonfinite vehicle state.');
    m=size(trace,2);rec.fine(nf+(1:m),:)=[t+(1:m)'*Ts/m,trace'];nf=nf+m;
end
for j=1:numel(tickFields),name=tickFields{j};rec.(name)=rec.(name)(1:tick,:);end
rec.fine=rec.fine(1:nf,:);rec.finalParameters=agent.parameters();
end
