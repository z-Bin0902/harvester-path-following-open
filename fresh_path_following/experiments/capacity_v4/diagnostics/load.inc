state.holdPayload=NaN;cols=setdiff(1:62,[36 37 62]);orig=load(source);
start=changes+1;master=orig.trace;
assert(isequal(gates,orig.gates) && isequal(orig.noise,noise(:,1:size(master,1))'))
if ~isfolder(folder),mkdir(folder);end
for tick=1:min(max(start),size(master,1))
    if any(tick==start) && tick+30<=size(master,1)
        arm=state;arm.policy=copy(state.policy);arm.holdPayload=master(tick-1,38);
        Z=nan(31,62);Q=nan(31,44);A=master(tick:tick+30,:);
        for i=1:31
            [arm,Z(i,:),~]=advance(arm,tick+i-1);
            l=arm.policy.rl;Q(i,:)=[l.model(:)' l.weights(:)' arm.policy.base.trackFit(:)' l.speedFit(:)'];
        end
        assert(isequaln(Z(1,setdiff(cols,38)),A(1,setdiff(cols,38))))
        assert(all(Z(:,38)==arm.holdPayload) && all(Z(:,38)~=A(:,38)))
        nameset=["load","unload"];label=nameset(tick==start);
        save(fullfile(folder,label+".mat"),'Z','Q','tick','names','A','-v7')
    end
    [state,x0,~]=advance(state,tick);
    assert(isequaln(x0(cols),master(tick,cols)));
    l=state.policy.rl;assert(isequaln([l.model(:)' l.weights(:)' state.policy.base.trackFit(:)' l.speedFit(:)'],orig.paramsLog(tick,:)))
end
result=struct('verified',true,'prefix',tick);
writelines(string(jsonencode(result)),fullfile(folder,'checked.json'));
