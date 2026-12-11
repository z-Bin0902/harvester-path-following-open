function pool_history_audit(root,out,action)
% Separate diagnosis of the locked policy, with no changes to training or selection.
addpath(fullfile(root,'tests','pooled_omega'),fullfile(root,'tests','online_omega_bends'));
p=jsondecode(fileread(fullfile(out,'protocol.json')));
w=jsondecode(fileread(fullfile(root,p.actor.file)));signs=-ones(31,1);signs(3)=1;
if strcmp(action,'gradient')
    g=RandStream('mt19937ar','Seed',82431);x=randn(g,31,13);weight=randn(g,1,13)/13;
    r=PoolPPO.initial(w,"scratch",p.seeds(1));
    check=PoolPPO.initial(struct(),"scratch",p.seeds(1));assert(isequal(r.theta,check.theta));
    net=PoolPPO.unpack(r.theta);[~,cache]=PoolPPO.forward(net,x,signs);
    exact=PoolPPO.gradient(net,cache,weight);res=zeros(12,1);h=1e-6;
    for i=1:numel(res)
        dir=randn(g,size(r.theta));dir=dir/norm(dir);
        plus=PoolPPO.forward(PoolPPO.unpack(r.theta+h*dir),x,signs);
        minus=PoolPPO.forward(PoolPPO.unpack(r.theta-h*dir),x,signs);
        res(i)=abs((plus-minus)*weight'/(2*h)-exact'*dir);
    end
    assert(max(res)<1e-7);
    bend_json(fullfile(out,'gradient_audit.json'),struct('directions',numel(res),'max_abs_error', ...
        max(res),'random_start_independent_of_released_weight_file',true));
    return;
end
assert(strcmp(action,'masks'));
q=jsondecode(fileread(fullfile(out,'history_protocol.json')));
sel=jsondecode(fileread(fullfile(out,'selected.json')));
names=fieldnames(q.masks);
for j=1:numel(sel)
    rec=sel(j);
    if strlength(string(rec.best.checkpoint))
        loaded=load(rec.best.checkpoint,'state');initial=loaded.state;
    else
        initial=PoolPPO.initial(w,string(rec.origin),rec.seed);
    end
    for k=1:numel(names)
        arm=names{k};groups=q.masks.(arm);columns=reshape((23:25)'+3*(groups(:)'-1),1,[]);
        state=initial;net=PoolPPO.unpack(state.theta);baseline=net;
        net.w1(:,columns)=0;state.theta=PoolPPO.pack(net);
        keep=setdiff(1:31,columns);
        assert(isequal(net.w1(:,keep),baseline.w1(:,keep)));
        assert(isequal(state.theta(1985:end),initial.theta(1985:end)));
        area=fullfile(out,'history_checkpoints',rec.origin,num2str(rec.seed));if ~isfolder(area),mkdir(area);end
        f=fullfile(area,[arm '.mat']);
        if isfile(f)
            old=load(f,'state');assert(isequaln(old.state,state));
        else
            tmp=fullfile(area,[arm '.partial.mat']);save(tmp,'state','-v7');movefile(tmp,f);
        end
    end
end
end
