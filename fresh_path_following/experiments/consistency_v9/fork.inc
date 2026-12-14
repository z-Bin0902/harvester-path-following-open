start=find(T(:,2)>=cuts(1),1);turn=3;
starts=[start,start+20];N=101;
labels=["sync","repeat","pure","body","history","direct","smooth","cruise","bodyFixed","historyFixed","swapLag","equalLag","equalDrive","equalBoth"];
K=numel(labels);Z=nan(N,62,K,2);W=nan(N,16,K,2);startsX=zeros(10,2);
prev=1;forced=[];base=par;
for e=1:2
    start=starts(e);par=base;forced=[];
    for t0=prev:start-1
        [state,z0,~]=advance(state,t0);
        assert(isequaln(T(t0,cols),z0(cols)));
    end
    startsX(:,e)=state.x;prev=start;assert(mode=="sync")
    for l=1:K
        if e==2 && l>10,continue;end
        st=state;st.policy=copy(state.policy);
        b=slip71.Model();
        for pr=properties(b)',b.(pr{1})=state.policy.judge.(pr{1});end
        st.policy.judge=b;st.policy.variant9=labels(l);forced=[];par=base;
        if l==9 || l==10
            forced=mean(Z(:,43:44,1,e),2);
            st.policy.variant9=erase(labels(l),"Fixed");
        elseif l>=11
            st.policy.variant9="sync";
            if l==11,par(10:11)=base([11 10]);end
            if l==12 || l==14,par(10:11)=mean(base(10:11));end
            if l==13 || l==14,par(14)=1;end
        end
        assert(isequal(st.x,startsX(:,e)) && b.n==start-2)
        for jj=1:(N-20*(e-1))
            [st,zz,~]=advance(st,start+jj-1);
            Z(jj,:,l,e)=zz;W(jj,:,l,e)=st.policy.support(1:16);
            if l==1,assert(isequaln(zz(cols),T(start+jj-1,cols)));end
            assert(st.active)
        end
        assert(isequaln(Z(1,1:12,l,e),T(start,1:12)))
    end
    forced=[];
end
if ~isfolder(folder),mkdir(folder);end
labels=cellstr(labels);
save(fullfile(folder,'branches.mat'),'Z','W','base','labels','names','starts','startsX','turn','gates','job','-v7');
