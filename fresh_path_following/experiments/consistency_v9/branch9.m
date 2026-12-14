function branch9(job,folder,source)
% Paired evaluation. Only this driver may see truth, load events and ground.
% Plant, field, noise, start, clock and measurement projection follow normal_trial.
mode=string(job.mode);variant=string(job.variant);
bare=variant=="fixed" || variant=="mhe";
legacy=ismember(variant,["online","half","freeze10","freeze60"]);
research=~bare && ~legacy;
pattern=char(job.pattern);cycling=~strcmp(pattern,'mix');
if cycling,road=cycles(job.route,numel(pattern));else,road=track_route(job.route,6);end
if job.mirror
    assert(cycling)
    road.samples(:,3:5)=-road.samples(:,3:5);
end
path=struct('samples',road.samples,'spacing',road.spacing);
Ts=.2;maxT=road.length/1.15+45;n=ceil(maxT/Ts)+2;
veh=dualtrack.vehicle("shifted",sin(job.route*.0097));par=dualtrack.vector(veh);
rs=RandStream('mt19937ar','Seed',job.route+job.seed);ey=(2*rand(rs)-1)*.23;h=(2*rand(rs)-1)*.04;
rs=RandStream('mt19937ar','Seed',3*job.route+job.seed+593);noise=randn(rs,8,n+31);phase=mod(job.route+job.seed,13);
xy=[.55;ey];gates=road.gates(:,1:4);reference=road.samples(:,1:5);
changes=[200 475]; % completed control intervals, not one-based row numbers
if string(job.cohort)~="paired"
    changes=ceil((.75*gates(1:2,2)+.25*gates(1:2,3))/(2*Ts))';
end
if cycling
    cuts=gates(3:2:end,1)+1.6;changes=Inf(1,numel(cuts));
    fields=zeros(8,numel(pattern));for kk=1:numel(pattern),fields(:,kk)=zone71(pattern(kk));end
else
    cuts=[Inf Inf];
end
budget=job.budget;
state=struct('last',1,'prevNav',[],'mid',2,'speedI',0,'applied',0,'badSince',Inf,...
    'kg',0,'holdI',false,'active',true,'why',"TIMEOUT",'cursor',1);
state.x=[xy-veh.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
state.raw=[xy;h;2;0;0;2;2];
if bare
    state.base=adaptive_shared.LowPriorBaseline("dualtrack");
    limits=struct('alpha_max',1,'command_max_rad',1.05,'command_increment_max_rad',1.05/10);
else
    if research
        state.policy=history9.Policy(job.seed,variant);
        state.policy.method="bothFree_reserve";state.policy.variant9=mode;
        state.policy.treatment="rateSlip";
        if any(mode==["joint","rate"])
            state.policy.treatment=mode;state.policy.judge=uncertainty_v7.Model();
        end
        state.policy.stopResponse=job.stopResponse;
        state.policy.stopValue=job.stopValue;
        state.policy.refNom=job.refNom;
        if ~strcmp(job.rule,'v4')
            state.policy.rl=memory_v5.Learner(job.seed,path,job.rule);
        end
    else
        state.policy=counterfactual_v2.Controller("dualtrack",job.seed,false);
    end
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError',...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid',...
    'kMeas','proposal','override','guardEligible','guardStart','learning','controlMs'};
% Replay the full history only once. Fork a deep copy independently at each checkpoint.
data=load(source);T=data.trace;cols=setdiff(1:62,[36,37,62]);
assert(isequal(gates,data.gates) && isequal(noise(:,1:size(T,1))',data.noise));
start=find(T(:,2)>=cuts(1),1);turn=3;
starts=[start,start+20];N=101;
labels=["sync","repeat","pure","body","history","direct","smooth","cruise","bodyFixed","historyFixed","swapLag","equalLag","equalDrive","equalBoth"];
K=numel(labels);Z=nan(N,62,K,2);W=nan(N,16,K,2);startsX=zeros(10,2);
prev=1;forced=[];base=par;
for e=1:2
    start=starts(e);par=base;forced=[];
    for t0=prev:start-1
        [state,z0,~]=advance(state,t0);
        assert(isequaln(T(t0,cols),z0(cols)));
    end
    startsX(:,e)=state.x;prev=start;assert(mode=="sync")
    for l=1:K
        if e==2 && l>10,continue;end
        st=state;st.policy=copy(state.policy);
        b=slip71.Model();
        for pr=properties(b)',b.(pr{1})=state.policy.judge.(pr{1});end
        st.policy.judge=b;st.policy.variant9=labels(l);forced=[];par=base;
        if l==9 || l==10
            forced=mean(Z(:,43:44,1,e),2);
            st.policy.variant9=erase(labels(l),"Fixed");
        elseif l>=11
            st.policy.variant9="sync";
            if l==11,par(10:11)=base([11 10]);end
            if l==12 || l==14,par(10:11)=mean(base(10:11));end
            if l==13 || l==14,par(14)=1;end
        end
        assert(isequal(st.x,startsX(:,e)) && b.n==start-2)
        for jj=1:(N-20*(e-1))
            [st,zz,~]=advance(st,start+jj-1);
            Z(jj,:,l,e)=zz;W(jj,:,l,e)=st.policy.support(1:16);
            if l==1,assert(isequaln(zz(cols),T(start+jj-1,cols)));end
            assert(st.active)
        end
        assert(isequaln(Z(1,1:12,l,e),T(start,1:12)))
    end
    forced=[];
end
if ~isfolder(folder),mkdir(folder);end
labels=cellstr(labels);
save(fullfile(folder,'branches.mat'),'Z','W','base','labels','names','starts','startsX','turn','gates','job','-v7');
    function [st,z,fieldRow]=advance(st,j)
        time=(j-1)*Ts;raw=st.raw;z=nan(1,numel(names));pos=raw(1:2);
        [st.last,station,ey0,href]=track_project(road,pos,st.last);
        heading=atan2(sin(raw(3)-href),cos(raw(3)-href));
        refxy=pos-ey0*[-sin(href);cos(href)];
        if abs(ey0)>2 || abs(heading)>pi/2
            if isinf(st.badSince),st.badSince=time;end
        else,st.badSince=Inf;end
        if time-st.badSince>=1-1e-8,st.active=false;st.why="LEFT_PATH";
        elseif station>=road.length-.12 && norm(pos-road.samples(end,2:3)')<2,st.active=false;st.why="END";
        elseif time>=maxT,st.active=false;st.why="TIMEOUT";end
        [nav,fix]=track_nav(raw,noise(:,j),time,false,phase,st.prevNav);
        st.prevNav=nav;
        z(1:12)=[time,station,ey0,heading,pos',refxy',NaN,NaN,fix,st.applied];
        timer=tic;
        if bare
            % The same measured-state and curvature features as ValueTrack.observe.
            [st.cursor,a]=sensor_features(path,nav,st.cursor);
            if variant=="mhe"
                st.base.observe(nav,a,st.applied,path);
            else
                assert(isequal(st.base.trackFit,[.85;0]) && isempty(st.base.trackRows));
            end
            [u,epsM,valid]=st.base.propose(a,limits);
            st.base.commitApplied(u,a);
            wall=1000*toc(timer);
            z([9 10 13 15 19 27 28 29 33 35 37 56 61 62])=...
                [a.e a.h u 0 epsM j-1 0 0 valid st.base.fallback wall a.k(1) 0 wall];z(59:60)=0;
        else
            if j-1>budget
                % Same interaction clock for the independent speed fit after freezing.
                rl=st.policy.rl;rl.learning=false;rl.transitions=rl.transitions+1;
            end
            alphaOverride=NaN;
            if variant=="half" && j-1>20,alphaOverride=.5;end
            st.policy.testAuthority=alphaOverride;
            if research,st.policy.mid=st.mid;st.policy.integral=st.speedI;end
            [u,d]=st.policy.step(nav,path,time);
            wall=1000*toc(timer);proposal=d.alpha;
            if legacy
                au=d.audit;proposal=au(14)+max(-.15,min(.15,au(12)-au(14)));
            end
            z([9 10 13:15 19:37])=[d.ey d.heading d.uBase d.uRL d.alpha d.epsM d.epsR d.sigma d.exc d.advantage d.phase ...
                d.surprise d.lead d.n d.modelVersion d.valueVersion d.reward d.value d.td d.mheValid d.rlValid d.fallback d.baseMs d.totalMs];
            z(56:62)=[st.policy.rl.current.k(1),proposal,isfinite(st.policy.testAuthority),0,0,st.policy.rl.learning,wall];
        end
        target=2;
        if research,target=st.policy.speedTarget;end
        controlled=nav(4);
        if research,controlled=controlled+st.policy.speedBias;end
        st.holdI=job.anti && ((nav(7)+nav(8))*.5-nav(4)>.18 || abs(u)>.92) && nav(4)<target;
        if ~st.holdI,st.speedI=max(-.24,min(.55,st.speedI+.045*(target-controlled)));end
        want=target+.48*(target-controlled)+st.speedI;
        mid=max(1.3,min(2.7,st.mid+max(-.09,min(.09,want-st.mid))));if ~isempty(forced),mid=forced(j-start+1);end
        st.mid=mid;
        z(16)=u;z(17)=(raw(8)-raw(7))/2;z(41:42)=raw([4 6]);z(46)=u-st.applied;st.applied=u;
        z(47:54)=[nav(5) nav(6) nav(1:4)' nav(7:8)'];duration=Ts*double(st.active);
        if cycling
            field=fields(:,1+sum(station>=cuts));
        else
        field=track_field(time,st.x(1:2),"adverse",road);
        field(7)=200+1900*double(j-1>=changes(1)&&j-1<changes(2));
        end
        fieldRow=field';
        cmd=[mid-u;mid+u];[nx,nraw,echo]=dualtrack_step(st.x,cmd,field,par,duration,.01);
        z(18)=max(abs(echo(9:10)-cmd));z(43:44)=cmd;st.kg=field(7);valid=all(isfinite(nx));
        z(38)=st.kg;z(55)=valid;st.raw=nraw;st.x=nx;
        if ~valid,st.active=false;st.why="PLANT_INVALID";end
    end
end

function [index,a]=sensor_features(path,nav,index)
[index,s,e,heading]=track_project(path,nav(1:2),index);
h=atan2(sin(nav(3)-heading),cos(nav(3)-heading));v=nav(4);
table=path.samples;stations=s+(0:38)'*.2*max(v,.2);
i=min(size(table,1)-1,1+floor(stations/path.spacing));
fraction=max(0,min(1,(stations-table(i,1))./(table(i+1,1)-table(i,1))));
k=table(i,5)+fraction.*(table(i+1,5)-table(i,5));k(stations>table(end,1))=0;
z=[nav(6);nav(5);.5*(nav(8)-nav(7))];
a=struct('s',s,'e',e,'h',h,'v',v,'k',k,'z',z);
end
