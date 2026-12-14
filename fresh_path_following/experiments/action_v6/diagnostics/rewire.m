function rewire(folder,orig,turn,source,road)
% Mechanism test only. Replay paired control streams from the same state,
% or advance the differential by 1 or 2 samples with slew projection.
base=load(fullfile(folder,'point2_adaptive.mat'));
speed=load(fullfile(folder,"point2_"+source+".mat"));
assert(isequal(base.startX,speed.startX) && base.tick==speed.tick);
g=base.g;par=dualtrack.vector(orig.veh);N=min(size(base.Z,1),size(speed.Z,1))-3;
startX=base.startX;tick=base.tick;common=[mean(base.Z(2:end,43:44),2)];
common=[common(1:N),mean(speed.Z(2:N+1,43:44),2)];
diffs=[base.Z(2:N+1,16),speed.Z(2:N+1,16)];
for dt=1:2
    u=base.Z(1,16);
    for j=1:N
        v=base.Z(1+j+dt,16);
        u=u+min(.105,max(-.105,v-u));diffs(j,dt+2)=u;
    end
end
log=zeros(N,10,4,2); % t,s,e,X,Y,yawrate,v,diff,mid,curvature
for m=1:2
    for l=1:4
        x=startX;nav=orig.rawNav(tick+1,:)';cursor=find(road.samples(:,1)>=base.Z(1,2),1);
        for j=1:N
            u=diffs(j,l);mid=common(j,m);
            [cursor,s,ey,~]=track_project(road,nav(1:2),cursor);
            log(j,:,l,m)=[.2*j,s,ey,nav(1:2)',nav(6),nav(4),u,mid,interp1(road.samples(:,1),road.samples(:,5),s)];
            [x,nav]=dualtrack_step(x,mid+[-u;u],orig.fieldLog(tick+j,:)',par,.2,.01);
        end
        if m==l
            if m==1,a=base.Z;else,a=speed.Z;end
            assert(max(abs(log(:,2:7,l,m)-a(2:N+1,[2,3,5,6,42,41])),[],'all')<1e-8)
        end
    end
end
save(fullfile(folder,'streams.mat'),'log','tick','startX','turn','source','diffs','common','g','-v7')
end
