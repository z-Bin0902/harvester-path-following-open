function historical_data(root,out)
% Extend the historical demonstrations from each teacher's recorded causal sensor data.
addpath(root,fullfile(root,'src'));
R=fullfile(root,'results');
archive=load(fullfile(R,'rl_bc_coverage_r4_20261112','data','teacher_data_M.mat'),'expertTrain','expertHoldout','cfg');
r1=readtable(fullfile(R,'rl_mpg_teacher_r1_20261104','data','teacher_records.csv'),'TextType','string');
r2=readtable(fullfile(R,'rl_bc_improve_r2_20261105','data','teacher_records_r2.csv'),'TextType','string');
X_train=zeros(22,size(archive.expertTrain.obs,2),'single');
X_holdout=zeros(22,size(archive.expertHoldout.obs,2),'single');
y_train=archive.expertTrain.action; y_holdout=archive.expertHoldout.action;
records=struct('scene',{},'rows',{},'train',{},'source',{});
scenes=[r1.scene; r2.scene(logical(r2.used))];
for i=1:numel(scenes)
    n=scenes(i);
    if n>=201
        f=fullfile(R,'rl_bc_improve_r2_20261105','teacher',sprintf('t%03d',n),'run.mat');
    elseif mod(n,3)==0
        f=fullfile(R,'mhe_actuator_stage5h_20261026','matrix',sprintf('mp5h_k0_s%02d',n),'run.mat');
    else
        f=fullfile(R,'mpc_weight_schedule_s1_20261027','sweep',sprintf('c2_k0_s%02d',n),'run.mat');
    end
    z=load(f,'r');
    [values,actions]=dense_observations(z.r,archive.cfg);
    train=~ismember(n,[4,9,14]);
    if train
        select=archive.expertTrain.scene==n;
        verify(values,actions,archive.expertTrain,select); X_train(:,select)=values;
        reflected=archive.expertTrain.scene==n+1000;
        if any(reflected)
            assert(~ismember(n,[6,7]));
            signed=-ones(22,1,'single');signed(3)=1;
            verify(values.*signed,-actions,archive.expertTrain,reflected);
            X_train(:,reflected)=values.*signed;
        end
    else
        select=archive.expertHoldout.scene==n;
        verify(values,actions,archive.expertHoldout,select); X_holdout(:,select)=values;
    end
    records(end+1)=struct('scene',n,'rows',sum(select),'train',train,'source',f); %#ok<AGROW>
    fprintf('%d samples %d\n',n,sum(select));
end
assert(isequal(X_train([1:9 11 15 22],:),archive.expertTrain.obs));
assert(isequal(X_holdout([1:9 11 15 22],:),archive.expertHoldout.obs));
save(fullfile(out,'historical_dense.mat'),'X_train','X_holdout','y_train','y_holdout','records','-v7.3');
end

function verify(x,y,data,mask)
assert(nnz(mask)==size(x,2));
assert(isequal(x([1:9 11 15 22],:),data.obs(:,mask)) && isequal(y,data.action(mask)), ...
    'Dense reconstruction failed to recover original frozen observations and teacher actions');
end

function [x,y]=dense_observations(r,cfg)
[t,ix]=unique(double(r.logs.controller.t(:)),'last');
c=double(r.logs.controller.values(ix,:)); validTime=t<=r.termination.logical_time_s+1e-8;
t=t(validTime);c=c(validTime,:);
sensors=causal(r.logs.sensor,t);u=causal(r.logs.applied,t).';
ok=c(:,11)>.5 & c(:,5)>.5 & c(:,10)<.5;
idx=find(ok(1:end-1) & abs(diff(t)-cfg.Ts)<1e-8);
tot=numel(t);x=zeros(22,tot,'single');
state=[];prev=0;wheel=0;history=false;
dt=(1:13)*cfg.Ts;
for j=1:tot
    sense=sensors(j,:).';
    [old,ref,state,enabled]=rl_td3_preview_observation(sense,r.path,state,r.refCfg,cfg,prev,wheel,history);
    if enabled
        targets=min(r.path.totalLength,max(0,ref.sStar+max(0,sense(5))*dt));
        k=zeros(13,1);
        for p=1:13
            q=reference_path_eval(r.path,targets(p));
            k(p)=q.kappa/cfg.scale.kappa_m_inv;
        end
        x(:,j)=single([old(1:9);k]);
    end
    prev=u(j);wheel=sense(8);history=enabled;
end
x=x(:,idx);y=single(max(-1,min(1,(u-[0,u(1:end-1)])/cfg.action_step_rad)));y=y(idx);
end

function val=causal(log,t)
[ts,i]=unique(double(log.t(:)),'last');
val=interp1(ts,double(log.values(i,:)),t,'previous',NaN);
assert(all(isfinite(val),'all'));
end
