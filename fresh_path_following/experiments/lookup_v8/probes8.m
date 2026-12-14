function probes8(d,here)
% Replay the *exact* same measured histories. These branches use simulator
% state only to score unseen outcomes. No hypothetical action is committed.
job=d.job;T=d.trace;v=d.veh;par=dualtrack.vector(v);p=char(job.pattern);
h=d.rawNav(1,3);x=[T(1,5:6)'-v.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
dir=fullfile(here,'runs',job.cohort,job.scene,num2str(job.seed),job.mode);
if ~isfolder(dir),mkdir(dir);end
turns=[3,(19:20)+2*(p(1)=='B')];gate=d.gates(turns,:);
% Compare a uniform grid of achievable slew rates and the provisional policy.
% For all branches hold common speed at the last applied value. 5 transitions.
ix=find((T(:,2)>=gate(1,1)+1.6 & T(:,2)<gate(1,4)) | (T(:,2)>=gate(2,1)+1.6 & T(:,2)<gate(2,4)) | (T(:,2)>=gate(3,1) & T(:,2)<gate(3,4)));
du=[-.105,-.0525,0,.0525,.105];count=numel(ix);states=zeros(count,10);
out=zeros(count,8,5,8);plan=zeros(count,8,5);common=zeros(count,1);i=1;
for j=1:ix(end)
    if j==ix(i)
        states(i,:)=x';common(i)=mean(T(j-1,43:44));
        for b=1:8
            test=x;u=T(j,12);
            for k=1:5
                if b<6,u=max(-1.05,min(1.05,u+du(b)));
                elseif b==6,u=d.supportLog(j,16+k);
                elseif b==7,u=d.stage1(j,48+k);
                else,u=d.supportLog(j,48+k);end
                plan(i,b,k)=u;
                [test,z]=dualtrack_step(test,common(i)+[-u;u],d.fieldLog(j,:)',par,.2,.01);
                out(i,b,k,:)=z;
            end
        end
        i=i+1;
    end
    [x,z]=dualtrack_step(x,T(j,43:44)',d.fieldLog(j,:)',par,.2,.01);
    assert(max(abs(z-d.rawNav(j+1,:)'))<1e-9)
end
save(fullfile(dir,'actions.mat'),'job','ix','turns','states','out','plan','du','common','-v7')
end
