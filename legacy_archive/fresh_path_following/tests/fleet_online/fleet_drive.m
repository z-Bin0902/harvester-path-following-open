function saved=fleet_drive(road,e,seed,arm,initial,training,folder,forks)
Ts=.2;limit=ceil((road.length/1.10+90)/Ts);noiseRs=RandStream('mt19937ar','Seed',e.noiseSeed);
noise=randn(noiseRs,8,2,limit+2);K=cell(1,2);
for a=1:2
    K{a}=FleetValue();if ~isempty(initial),K{a}.restore(initial.heads{a});end
end
shared=strcmp(arm,'shared');if shared,K{2}=K{1};end
A=vehicles(road,e,seed,K,initial);
names={'time_s','station_m','ey_m','heading_error_rad','header_x','header_y','ref_x','ref_y', ...
    'speed','demand','normalized_command','physical_command_1','physical_command_2','physical_actual_1','physical_actual_2', ...
    'payload_kg','plant_mass_kg','fix','model_updates','value_updates','value_samples','episode','cost','V','td_cost_error','n_step_target', ...
    'value_norm','predicted_tail_cost','echo_err','valid','model_samples','ey_measured','yaw_measured','terrain_left','terrain_right', ...
    'grade_x','grade_y','wheel_force_x','wheel_force_y','net_path_length','applied_steer_rate','boundary','mu_lateral','rolling','load_bias', ...
    'rated_reference_curvature','raw_heading','raw_lateral_speed','raw_yaw','meas_x','meas_y','meas_heading','meas_speed', ...
    'meas_lateral','meas_port_left','meas_port_right'};
N=numel(names);logs={nan(limit+1,N),nan(limit+1,N)};last=[0 0];branches=zeros(0,9);cursor=1;level=e.levels(1);
for tick=0:limit
    isEvent=cursor<=numel(e.events) && tick==e.events(cursor);
    if isEvent
        if forks && any([A.active])
            B=A;H=cell(1,2);
            for a=1:2,B(a).agent=copy(A(a).agent);H{a}=FleetValue();H{a}.restore(K{a}.pack());end
            if shared,H{2}=H{1};end
            for q=0:30
                [B,trial]=advance(B,H,tick+q,level,false);
                for a=find(isfinite(trial(:,1)))'
                    branches(end+1,:)=[cursor,a,(tick+q)*Ts,q*Ts,trial(a,2:3),trial(a,17),trial(a,30),trial(a,42)]; %#ok<AGROW>
                end
                if ~any([B.active]),break;end
            end
        end
        level=e.levels(cursor+1);cursor=cursor+1;
    end
    [A,frame]=advance(A,K,tick,level,training);
    for a=find(isfinite(frame(:,1)))'
        last(a)=last(a)+1;logs{a}(last(a),:)=frame(a,:);
    end
    if ~any([A.active]),break;end
end
saved=struct();stops=cell(1,2);
for a=1:2
    saved.models{a}=A(a).agent.pack();saved.heads{a}=K{a}.pack();
    stops{a}=struct('reason',A(a).reason,'breaks',A(a).breaks,'length',A(a).distance,'episodes',A(a).episode, ...
        'observed_seconds',Ts*(last(a)-1),'transitions_added',A(a).agent.transitions-A(a).base);
end
if training
    assert(all(cellfun(@(v)v.transitions_added*Ts>=900,stops)),'fleet:duration','Insufficient actual online transitions.');
end
trackLog=logs{1}(1:last(1),:);wheelLog=logs{2}(1:last(2),:); %#ok<NASGU>
save(fullfile(folder,'ticks.mat'),'trackLog','wheelLog','branches','-v7.3');
fp=fopen(fullfile(folder,'columns.json'),'w');fprintf(fp,'%s',jsonencode(names));fclose(fp);
fp=fopen(fullfile(folder,'outcome.json'),'w');fprintf(fp,'%s',jsonencode(stops));fclose(fp);
    function [V,Z]=advance(V,H,k,kg,allowRescue)
        t=k*Ts;Z=nan(2,N);rows=cell(1,2);labels=cell(1,2);logged=cell(1,2);
        for i=find([V.active])
            v=V(i);b=v.agent;
            if v.reenter
                params=b.pack();new=initialVehicle(i,road,e,v.station,kg);
                v.x=new.x;v.raw=new.raw;v.last=new.last;v.prev=[];v.lastXY=[];v.badSince=Inf;
                b=FleetAgent(seed+97*i,road);b.restore(params);b.index=v.last;v.agent=b;
                v.episode=v.episode+1;v.reenter=false;v.valid=true;v.kg=kg;v.age=0;
            end
            if i==2 && kg~=v.kg
                % Same rigid chassis/header across a change of CG coordinates.
                old=(e.wheel(1)*1.4+v.kg*2.1)/(e.wheel(1)+v.kg);
                now=(e.wheel(1)*1.4+kg*2.1)/(e.wheel(1)+kg);delta=now-old;
                v.x(1:2)=v.x(1:2)+delta*[cos(v.x(3));sin(v.x(3))];v.x(5)=v.x(5)+delta*v.x(6);
            end
            v.kg=kg;[v.last,s,ey,h]=track_project(road,v.raw(1:2),v.last);
            eh=atan2(sin(v.raw(3)-h),cos(v.raw(3)-h));v.station=s;
            if ~isempty(v.lastXY),v.distance=v.distance+norm(v.raw(1:2)-v.lastXY);end
            v.lastXY=v.raw(1:2);
            if abs(ey)>2 || abs(eh)>pi/2
                if isinf(v.badSince),v.badSince=t;end
            else,v.badSince=Inf;end
            why=0;
            if ~v.valid,why=3;elseif t-v.badSince>=1-1e-8,why=2;
            elseif s>=road.length-.12 && norm(v.raw(1:2)-road.samples(end,2:3)')<2,why=1;
            elseif k>=limit,why=4;end
            [meas,fix]=track_nav(v.raw,noise(:,i,k+1)*e.noise,t,true,e.navPhase,v.prev);v.prev=meas;
            b.sync(H{i});b.row=[];b.label=[];
            if v.valid
                d=b.observe(meas);rows{i}=b.row;labels{i}=b.label;
            else,d=nan(1,6);end
            ref=road.samples(v.last,2:3)'+(s-road.samples(v.last,1))*[cos(h);sin(h)];
            z=nan(1,N);z(1:9)=[t s ey eh v.raw(1:2)' ref' v.raw(4)];
            z(16)=kg;z(18)=fix;z(19)=b.modelVersion;z(22)=v.episode;z(23:26)=[-d(1) d(2:4)];z(30)=v.valid;
            z(31)=b.transitions;z(32)=NaN;if v.valid,z(32)=b.current.e;end
            z(33)=meas(6);z(40)=v.distance;z(42)=why;z(46:56)=[road.samples(v.last,5) v.raw(3) v.raw(5:6)' meas(1:5)' meas(7:8)'];
            logged{i}=z;V(i)=v;
        end
        if shared,H{1}.commit([rows{:}],[labels{:}]);else,for i=1:2,H{i}.commit(rows{i},labels{i});end;end
        for i=find([V.active])
            v=V(i);b=v.agent;b.sync(H{i});z=logged{i};why=z(42);
            z(20:21)=[H{i}.versions H{i}.rows];z(27)=norm(H{i}.weights);
            if v.valid
                [cmd,a,pr]=b.choose(v.age*Ts);z(10:11)=a(4:5);z(28)=pr(2);
            else,cmd=[2;2];a=zeros(1,8);end
            if i==1
                field=fleet_field(e,t,v.x,kg);z(12:15)=[cmd' v.raw(7:8)'];
                duration=Ts*(why==0);[nx,nraw,diag]=dualtrack_step(v.x,cmd,field,e.par,duration,.01);
                z(17)=diag(8);z(29)=max(abs(diag(9:10)-cmd));valid=all(isfinite(nx));
            else
                [field,input]=fleet_field(e,t,v.x,kg);input(1)=-a(5)*(.5585053606381855/1.05);
                z(12:15)=[input(1:2)' v.x(15) v.x(4)];z(38:39)=input(3:4)';z(41)=v.x(16);
                [nx,nraw,diag]=fleet_wheel_step(v.x,input,e.wheel,kg,Ts*(why==0),.002);
                z(17)=diag(1);z(29)=abs(diag(2)-input(1));valid=logical(diag(5));
            end
            z(34:37)=field([1 2 5 6])';z(43:45)=field([3 4 8])';Z(i,:)=z;
            v.x=nx;v.raw=nraw;v.valid=valid;v.age=v.age+1;
            if why==1,v.active=false;v.reason='END';
            elseif why==4,v.active=false;v.reason='TIMEOUT';
            elseif why==2 || why==3
                v.breaks(end+1,:)=[t v.station why];v.reenter=allowRescue;
                if ~allowRescue,v.active=false;if why==2,v.reason='LEFT_PATH';else,v.reason='PLANT_INVALID';end;end
            end
            V(i)=v;
        end
    end
end
function A=vehicles(road,e,seed,K,initial)
for i=1:2
    v=initialVehicle(i,road,e,.55,e.levels(1));b=FleetAgent(seed+97*i,road);
    if ~isempty(initial),b.restore(initial.models{i});end
    b.sync(K{i});
    v.agent=b;v.base=b.transitions;v.episode=1;v.breaks=zeros(0,3);v.reenter=false;
    v.valid=true;v.active=true;v.reason='TIMEOUT';v.prev=[];v.lastXY=[];v.distance=0;v.age=0;v.badSince=Inf;v.station=.55;v.kg=e.levels(1);
    A(i)=v; %#ok<AGROW>
end
end
function v=initialVehicle(i,road,e,site,kg)
j=min(size(road.samples,1)-1,1+floor(site/road.spacing));h=road.samples(j,4);heading=h+e.heading;
xy=road.samples(j,2:3)'+(site-road.samples(j,1))*[cos(h);sin(h)]+e.offset*[-sin(h);cos(h)];
v.last=j;
if i==1,off=e.tracked.headerAhead;else,off=4-(e.wheel(1)*1.40+kg*2.10)/(e.wheel(1)+kg);end
pose=[xy-off*[cos(heading);sin(heading)];heading];
if i==1,v.x=[pose;2;0;0;2;2;0;0];else,v.x=[pose;2;0;0;2./[.6;.6;.35;.35];zeros(7,1);2.0];end
v.raw=[xy;heading;2;0;0;2;2];
end
