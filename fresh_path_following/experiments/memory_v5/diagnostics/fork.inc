% Copy the state AFTER the common command at the switch. New response first
% becomes measurable one tick later. Do not read any later row for fitting.
orig=load(source);hist=orig.trace;cols=setdiff(1:62,[36 37 62]);
assert(isequaln(orig.noise,noise(:,1:size(hist,1))') && isequal(orig.gates,gates));
if ~isfolder(folder),mkdir(folder);end
starts=round(double(orig.result.change_s)*5)+1;
for tick=1:max(starts)
    [state,t0,~]=advance(state,tick);
    assert(isequaln(t0(cols),hist(tick,cols)));
    lr=state.policy.rl;assert(isequaln([lr.model(:)' lr.weights(:)' state.policy.base.trackFit(:)' lr.speedFit(:)'],orig.paramsLog(tick,:)));
    if any(tick==starts)
        phaseNo=find(tick==starts);turn=1+phaseNo*2;g=gates(turn,:);
        assert(t0(2)>=g(1) && t0(2)<g(2));startX=state.x;
        choices=["live","read","fixed","write"];
        if phaseNo==2,choices(end+1)="recent";end
        for a=1:numel(choices)
            label=choices(a);st=state;st.policy=copy(state.policy);pol=st.policy;obj=pol.rl;
            assert(isequal(obj.C,lr.C) && isequal(st.x,startX));
            if label=="read",obj.holdFast=true;end
            if label=="fixed",obj.holdAll=true;end
            if label=="write" || label=="recent"
                lo=1;
                if label=="recent",lo=tick-300;assert(lo>=starts(1));end
                h=hist(lo:tick,:);z0=[h(:,48) h(:,47) (h(:,54)-h(:,53))*.5];
                x0=[z0(1:end-1,:) h(1:end-1,[16,12]) ones(size(h,1)-1,1)];
                sl=tanh((mean(h(1:end-1,53:54),2)-h(1:end-1,52))/.25);
                f=[x0 x0.*sl];prior=blkdiag(obj.firstGram,diag([.05 .05 .05 .05 .05 .5]));
                obj.C=(f'*f+prior)\(f'*diff(z0));
            end
            stored=obj.C;Z=nan(360,62);Q=nan(360,34);exitAt=Inf;
            Z(1,:)=t0;Q(1,:)=[lr.model(:)' lr.weights(:)'];
            for j0=2:360
                [st,Z(j0,:),~]=advance(st,tick+j0-1);
                Q(j0,:)=[obj.model(:)' obj.weights(:)'];
                if Z(j0,2)>=g(4),exitAt=min(exitAt,j0);end
                if ~st.active || j0>=exitAt+30,break;end
            end
            Z=Z(1:j0,:);Q=Q(1:j0,:);assert(isequaln(Z(2,1:12),hist(tick+1,1:12)));
            if label=="live"
                assert(isequaln(Z(:,cols),hist(tick:tick+j0-1,cols)));
                assert(isequaln(Q,orig.paramsLog(tick:tick+j0-1,1:34)));
            end
            assert(isequal(obj.C,stored));
            save(fullfile(folder,"turn"+string(turn)+"_"+label+".mat"),'tick','Z','Q','g','turn','names','stored','startX','-v7')
        end
    end
end
result=struct('verified',true,'prefix',tick);
writelines(string(jsonencode(result)),fullfile(folder,'checked.json'));
