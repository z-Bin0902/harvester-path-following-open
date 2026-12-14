function velocity8(project,here)
root=fullfile(project,'experiments');v3=fullfile(root,'feedback_v3');addpath(v3);setup_feedback(project,v3);
addpath(fullfile(root,'capacity_v4'),here);
for k=["long","mirror"]
    qs=jsondecode(fileread(fullfile(here,k+".json")));
    for q=qs(strcmp({qs.mode},'local'))'
        base=fullfile(here,'runs',k,q.scene,num2str(q.seed),q.mode);
        dest=fullfile(here,'runs','speed',q.scene,num2str(q.seed));
        if isfile(fullfile(dest,'speed.mat')),continue;end
        d=load(fullfile(base,'trajectory.mat'));h=load(fullfile(base,'actions.mat'));
        T=d.trace;par=dualtrack.vector(d.veh);ix=h.ix;n=numel(ix);
        original=zeros(n,5);model=original;actual=original;common=original;u=original;
        for t=1:n
            j=ix(t);hist=T(j:-1:j-25,52);fit=d.paramsLog(j,37:44)';v=zeros(16,1);
            for a1=1:16
                dv=max(-.13,min(.13,fit'*(hist([1 2 4 7 11 16 21 26])-2)));
                next=max(1,min(3,hist(1)+dv));v(a1)=.5*(hist(1)+next);hist=[next;hist(1:end-1)];
            end
            a.v=T(j,52);a.k=zeros(40,1);
            pred=capacity_v4.preview(a,v,d.additional(j,2),d.longitudinal(j-1,1),d.longitudinal(j-1,2),d.additional(j,3),d.resources(j,2)*d.resources(j,6));
            original(t,:)=pred(1:5);
            x=h.states(t,:)';common(t,:)=d.lookup8(j,6:10);u(t,:)=reshape(h.plan(t,7,:),1,5);
            vv=d.lookup8(j,11:15);z=d.rawNav(j,:)';
            for r=1:5
                v0=z(4);
                [x,z]=dualtrack_step(x,common(t,r)+[-1;1]*u(t,r),d.fieldLog(j,:)',par,.2,.01);
                actual(t,r)=.5*(v0+z(4));
            end
            model(t,1:4)=.5*(vv(1:4)+vv(2:5));
        end
        model(:,5)=NaN; % V8 logged five start states, last endpoint reconstructed independently.
        if ~isfolder(dest),mkdir(dest);end
        save(fullfile(dest,'speed.mat'),'ix','q','original','actual','model','common','u','-v7');
    end
end
end
