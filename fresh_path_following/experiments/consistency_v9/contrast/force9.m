function force9(project,here)
setup9(project,here);base=fullfile(here,'runs');
q=[jsondecode(fileread(fullfile(here,'mirror.json')));jsondecode(fileread(fullfile(here,'long.json')))];
q=q(strcmp({q.mode},'sync')|strcmp({q.mode},'direct'));
for a=1:numel(q)
    job=q(a);
    dir=fullfile(here,'runs','contrast',job.scene,num2str(job.seed),job.mode);
    file=fullfile(dir,'forks.mat');if isfile(file),continue;end
    d=load(fullfile(base,job.cohort,job.scene,num2str(job.seed),job.mode,'trajectory.mat'));
    T=d.trace;v=d.veh;par=dualtrack.vector(v);p=char(job.pattern);
    h=d.rawNav(1,3);x=[T(1,5:6)'-v.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
    last=19+2*(p(1)=='B');G=d.gates([last last+1],:);s=T(:,2);
    ix=[find(s>=d.cuts(1),1)+(0:100)';find(s>=G(1,3)-6.4 & s<G(1,4));find(s>=G(2,3)-6.4 & s<G(2,4))];
    n=numel(ix);assert(all(diff(ix)>0));which=[ones(101,1);2+(s(ix(102:end))>=G(2,3)-6.4)];
    out=zeros(n,3,5,8);U=zeros(n,3,5);M=d.lookup8(ix,6:10);i=1;
    for j=1:ix(end)
        if j==ix(i)
            U(i,1,:)=d.stage1(j,49:53);U(i,2,:)=d.supportLog(j,49:53);
            U(i,3,:)=T(j,12);
            for b=1:3
                test=x;
                for k=1:5
                    u=U(i,b,k);mid=M(i,k);
                    [test,z]=dualtrack_step(test,mid+[-u;u],d.fieldLog(j,:)',par,.2,.01);
                    out(i,b,k,:)=z;
                end
            end
            assert(max(abs(reshape(out(i,2,1,:),1,8)-d.rawNav(j+1,:)))<1e-9)
            i=i+1;
        end
        [x,z]=dualtrack_step(x,T(j,43:44)',d.fieldLog(j,:)',par,.2,.01);
        assert(max(abs(z-d.rawNav(j+1,:)'))<1e-9)
    end
    if ~isfolder(dir),mkdir(dir);end
    save(file,'job','which','ix','M','U','out','-v7')
    if mod(a,12)==0,fprintf('Verified and branched %d/%d\n',a,numel(q));end
end
end
