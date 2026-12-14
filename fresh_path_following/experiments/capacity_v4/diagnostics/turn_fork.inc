% Replay the locked gservo history, forking copies on the approach to each turn.
orig=load(source);z=orig.trace;cols=setdiff(1:62,[36 37 62]);
assert(isequaln(orig.noise,noise(:,1:size(z,1))') && isequal(orig.gates,gates))
if ~isfolder(folder),mkdir(folder);end
starts=zeros(1,5);
for h=2:6
    starts(h-1)=max(302,find(z(:,2)>=gates(h,1)-6.4,1));
    assert(z(starts(h-1),2)<gates(h,1));
end
for tick=1:max(starts)
    if tick==301,assert(isequal(state.policy.rl.model(:)',orig.paramsLog(300,1:18)));end
    if any(tick==starts)
        turn=find(tick==starts)+1;g=gates(turn,:);frozenR=orig.paramsLog(301,1:18);
        gateR=state.policy.rl.model(:)';gateV=state.policy.rl.weights(:)';
        assert(isequal([gateR gateV],orig.paramsLog(tick-1,1:34)))
        choices=["early","gate","live"];
        for a=1:numel(choices)
            st=state;st.policy=copy(state.policy);pol=st.policy;
            pol.stopValue=tick-2;
            if a<3
                if a==1,pol.stopResponse=300;pol.frozen=reshape(frozenR,6,3);
                else,pol.stopResponse=tick-2;pol.frozen=reshape(gateR,6,3);end
            end
            Z=nan(360,62);Q=nan(360,34);exitAt=Inf;
            for i=1:360
                [st,Z(i,:),~]=advance(st,tick+i-1);
                Q(i,:)=[pol.rl.model(:)' pol.rl.weights(:)'];
                if Z(i,2)>=g(4),exitAt=min(exitAt,i);end
                if ~st.active || i>=exitAt+30,break;end
            end
            Z=Z(1:i,:);Q=Q(1:i,:);assert(isequaln(Z(1,1:12),z(tick,1:12)));
            assert(all(Q(:,19:34)==gateV,'all'))
            if a==1,assert(all(Q(:,1:18)==frozenR,'all'));end
            if a==2,assert(all(Q(:,1:18)==gateR,'all'));end
            save(fullfile(folder,"turn"+string(turn)+"_"+choices(a)+".mat"),'tick','Z','Q','g','turn','names','-v7')
        end
    end
    [state,t0,~]=advance(state,tick);
    assert(isequaln(t0(cols),z(tick,cols)));
    lr=state.policy.rl;assert(isequaln([lr.model(:)' lr.weights(:)' state.policy.base.trackFit(:)' lr.speedFit(:)'],orig.paramsLog(tick,:)))
end
result=struct('verified',true,'prefix',tick);
writelines(string(jsonencode(result)),fullfile(folder,'checked.json'));
