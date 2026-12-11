function fleet_replay(worker,reg,out,extra)
chain=ceil(worker/2);arms=string(reg.arms);arm=arms(mod(worker-1,2)+1);
base=fullfile(out,sprintf('chain%d',chain),arm);
n=reg.training_rounds+numel(reg.test_environments)*numel(reg.checkpoints_for_test);
if extra,ext=jsondecode(fileread(fullfile(out,'supplement_protocol.json')));n=numel(ext.environments);end
for trial=1:n
    if extra,id=ext.environments(trial);folder=fullfile(base,'extra06',string(id));
    elseif trial<=reg.training_rounds
        id=reg.training_environments(chain,trial);folder=fullfile(base,sprintf('round%02d',trial));
    else
        j=trial-reg.training_rounds-1;ck=reg.checkpoints_for_test(1+floor(j/numel(reg.test_environments)));
        id=reg.test_environments(mod(j,numel(reg.test_environments))+1);folder=fullfile(base,sprintf('test%02d',ck),string(id));
    end
    if isfile(fullfile(folder,'replay.json')),continue;end
    a=load(fullfile(folder,'ticks.mat'));b=load(fullfile(out,'roads',string(id),'course.mat'),'e');e=b.e;
    [track,f1]=reconstruct(a.trackLog,1,e);[wheel,f2]=reconstruct(a.wheelLog,2,e); %#ok<ASGLU>
    audit=[f1;f2];assert(max(audit(:,1))<2e-5 && max(audit(:,2))<1e-8 && max(audit(:,3))<1e-7);
    save(fullfile(folder,'fine.mat'),'track','wheel','-v7.3');
    fp=fopen(fullfile(folder,'replay.json'),'w');fprintf(fp,'%s\n',jsonencode(audit));fclose(fp);
end
end
function [fine,err]=reconstruct(z,i,e)
n=size(z,1);fine=zeros(20*n,4);err=zeros(1,3);j=0;kg=NaN;
for k=1:n
    pay=z(k,16);psi=z(k,47);raw=z(k,5:6)';t=z(k,1);
    cg=(e.wheel(1)*1.4+pay*2.1)/(e.wheel(1)+pay);off=4-cg;if i==1,off=e.tracked.headerAhead;end
    if k==1 || z(k,22)~=z(k-1,22)
        pose=[raw-off*[cos(psi);sin(psi)];psi];
        if i==1,x=[pose;2;0;0;2;2;0;0];else,x=[pose;2;0;0;2./[.6;.6;.35;.35];zeros(7,1);2];end
        j=j+1;fine(j,:)=[t raw' psi];
    elseif i==2 && pay~=kg
        old=(e.wheel(1)*1.4+kg*2.1)/(e.wheel(1)+kg);d=cg-old;x(1:2)=x(1:2)+d*[cos(x(3));sin(x(3))];x(5)=x(5)+d*x(6);
    end
    kg=pay;loc=x(1:2)+off*[cos(x(3));sin(x(3))];
    err(1)=max(err(1),norm(raw-loc));err(2)=max(err(2),abs(psi-x(3)));
    if i==1,err(3)=max(err(3),max(abs(z(k,14:15)'-x(7:8))));else,err(3)=max(err(3),abs(z(k,14)-x(15)));end
    if z(k,42)~=0,continue;end
    if i==1
        field=[z(k,34:35)';z(k,43:44)';z(k,36:37)';pay;z(k,45)];
        [x,~,~,trace]=dualtrack_step(x,z(k,12:13)',field,e.par,.2,.01);
    else
        h=(e.wheel(1)*1.70+kg*2.10)/(e.wheel(1)+kg);
        u=[z(k,12:13)';z(k,38:39)';230*e.amp*sin(.14*t+e.phase);h;h;mean(z(k,34:35));z(k,43)];
        [x,trace]=fleet_wheel_trace(x,u,e.wheel,kg);
    end
    fine(j+(1:20),:)=[t+(1:20)'*.01 trace'];j=j+20;
end
fine=fine(1:j,:);
end
