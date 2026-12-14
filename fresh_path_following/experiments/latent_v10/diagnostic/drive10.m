function drive10(project,here)
% Offline only. Replay real commands, then fork the simulated plant while
% holding the terrain and mean-command sequence identical across branches.
setup10(project,here);
for label=["load","short","long","mirror"]
    qs=jsondecode(fileread(fullfile(here,label+".json")));
    for k=1:numel(qs)
        job=qs(k);if ~strcmp(job.mode,'deep'),continue;end
        dir=fullfile(here,'runs','probe',job.scene,num2str(job.seed));
        file=fullfile(dir,'branches.mat');if isfile(file),continue;end
        src=fullfile(here,'runs',job.cohort,job.scene,num2str(job.seed),'deep');
        while ~isfile(fullfile(src,'outcome.json')),pause(3);end
        d=load(fullfile(src,'trajectory.mat'));T=d.trace;v=d.veh;par=dualtrack.vector(v);
        h=d.rawNav(1,3);x=[T(1,5:6)'-v.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
        s=T(:,2);ix=find(s>=d.cuts(1),1)+(0:2:100)';which=ones(numel(ix),1);
        if numel(job.pattern)>3
            last=19+2*(job.pattern(1)=='B');
            for j=0:1
                g=d.gates(last+j,:);u=find(s>=g(3)-6.4 & s<g(4));u=u(1:2:end);
                ix=[ix;u];which=[which;(j+2)*ones(numel(u),1)];
            end
        end
        assert(all(diff(ix)>0));n=numel(ix);M=zeros(n,10);U=zeros(n,5,10);
        out=zeros(n,5,10,8);force=zeros(n,5,10,2);i=1;
        for j=1:ix(end)
            if j==ix(i)
                v0=T(j,52);belt=mean(T(j,53:54));goal=d.additional(j,2);
                I=d.longitudinal(j-1,2);old=mean(T(j-1,43:44));
                pred=reshape(d.extended(j,65:134),7,10);
                for a=1:10
                    e=goal-v0-d.resources(j,6)*max(0,belt-v0);I=max(-.24,min(.55,I+.045*e));
                    old=max(1.3,min(2.7,old+max(-.09,min(.09,goal+.48*e+I-old))));
                    M(i,a)=old;v0=pred(6,a);belt=pred(7,a);
                end
                assert(max(abs(M(i,1:5)-d.lookup8(j,6:10)))<1e-9)
                U(i,1,:)=d.stage1(j,49:58);U(i,2,:)=d.supportLog(j,49:58);
                U(i,3,:)=T(j,12);U(i,4,:)=min(1.05,T(j,12)+.105*(1:10));
                U(i,5,:)=max(-1.05,T(j,12)-.105*(1:10));
                for b=1:5
                    test=x;
                    assert(max(abs(diff([T(j,12);reshape(U(i,b,:),10,1)])))<.105001)
                    for a=1:10
                        u=U(i,b,a);mid=M(i,a);
                        [test,z]=dualtrack_step(test,mid+[-u;u],d.fieldLog(j,:)',par,.2,.01);
                        out(i,b,a,:)=z;force(i,b,a,:)=test(9:10);
                    end
                end
                assert(max(abs(reshape(out(i,2,1,:),1,8)-d.rawNav(j+1,:)))<1e-9)
                assert(max(abs(reshape(force(i,2,1,:),1,2)-d.truthForce(j+1,:)))<1e-8)
                i=i+1;
            end
            [x,z]=dualtrack_step(x,T(j,43:44)',d.fieldLog(j,:)',par,.2,.01);
            assert(max(abs(z-d.rawNav(j+1,:)'))<1e-9 && max(abs(x(9:10)-d.truthForce(j+1,:)'))<1e-8)
        end
        if ~isfolder(dir),mkdir(dir);end
        save(file,'job','ix','which','U','M','out','force','-v7')
        fprintf('Verified %s %d %d\n',job.scene,job.seed,n);
    end
end
end
