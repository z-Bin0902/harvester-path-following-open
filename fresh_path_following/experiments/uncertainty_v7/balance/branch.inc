% Replay the full history only once. Fork a deep copy independently at each checkpoint.
data=load(source);T=data.trace;cols=setdiff(1:62,[36,37,62]);
assert(isequal(gates,data.gates) && isequal(noise(:,1:size(T,1))',data.noise));
turn=19+2*(pattern(1)=='B');
where=[cuts(1),gates(turn,3)-6.4,gates(turn+1,3)-6.4];
starts=arrayfun(@(s)find(T(:,2)>=s,1),where);
assert(starts(3)>starts(2) && starts(2)>starts(1))
labels=["joint","rate","full","drop","jointRateMid","rateJointMid"];
N=110;K=numel(labels);Z=nan(N,62,K,3);W=nan(N,16,K,3);startsX=zeros(10,3);
prev=1;forced=[];
for e=1:3
    start=starts(e);
    for t0=prev:start-1
        [state,z0,~]=advance(state,t0);
        assert(isequaln(T(t0,cols),z0(cols)));
    end
    startsX(:,e)=state.x;prev=start;original=1+double(mode=="rate");
    for l=1:K
        st=state;st.policy=copy(state.policy);
        % Controller.copyElement copies the MHE and RL learners. The auxiliary estimator is a separate handle.
        b=uncertainty_v7.Model();
        for pr=properties(b)',b.(pr{1})=state.policy.judge.(pr{1});end
        st.policy.judge=b;st.policy.treatment=labels(l);forced=[];
        if l>=5
            forced=mean(Z(:,43:44,7-l,e),2);
            st.policy.treatment=labels(l-4);
        end
        assert(isequal(st.x,startsX(:,e)) && b.n==start-2)
        for jj=1:min(N,size(T,1)-start+1)
            if ~isempty(forced) && ~isfinite(forced(jj)),break;end
            [st,zz,~]=advance(st,start+jj-1);
            Z(jj,:,l,e)=zz;W(jj,:,l,e)=st.policy.support(1:16);
            if l==original,assert(isequaln(zz(cols),T(start+jj-1,cols)));end
            if ~st.active,break;end
        end
        assert(isequaln(Z(1,1:12,l,e),T(start,1:12)))
    end
    forced=[];
end
if ~isfolder(folder),mkdir(folder);end
labels=cellstr(labels);
save(fullfile(folder,'branches.mat'),'Z','W','labels','names','starts','startsX','turn','gates','job','-v7');
