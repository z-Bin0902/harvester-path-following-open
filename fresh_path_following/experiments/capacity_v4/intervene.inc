% Branch starts and target schedules are chosen offline, never used in the main trial.
origin=load(source);master=origin.trace;goal=origin.additional(:,2);
state.payload=NaN;state.policy.forced=NaN;cols=setdiff(1:62,[36 37 62]);
assert(isequaln(origin.gates,gates) && isequaln(origin.noise,noise(:,1:size(master,1))'))
if ~isfolder(folder),mkdir(folder);end
start=changes+1;
if turn>0
    g=gates(turn,:);
    mask=master(:,2)>=g(1) & master(:,2)<g(4) & goal<2;
    rows=find(mask);assert(~isempty(rows))
    begin=rows(1)-10;finish=rows(end)+10;
    start=[start,begin];
end
for tick=1:max(start)
    if any(tick==start)
        if tick==start(1) || tick==start(2)
            % At the exact instant of load or unload, hold the pre-event mass.
            event=find(start==tick);tags=["load","unload"];nom=master(tick-1,38);
            for arm=1:2
                copyState=state;copyState.policy=copy(state.policy);
                if arm==2,copyState.payload=nom;end
                Z=nan(51,62);Q=nan(51,44);
                for b=1:51
                    [copyState,Z(b,:),~]=advance(copyState,tick+b-1);
                    Q(b,:)=param(copyState);
                end
                if arm==1
                    assert(isequaln(Z(:,cols),master(tick:tick+50,cols)) && isequaln(Q,origin.paramsLog(tick:tick+50,:)))
                    A=Z;
                else
                    assert(isequaln(Z(1,setdiff(cols,38)),A(1,setdiff(cols,38))))
                    assert(all(Z(:,38)==nom))
                    save(fullfile(folder,tags(event)+".mat"),'tick','A','Z','Q','names','-v7')
                end
            end
        else
            % Translate the observed sequence without changing its amplitude histogram.
            for shift=[0,-10,-5,5,10,Inf]
                copyState=state;copyState.policy=copy(state.policy);
                program=2*ones(finish-begin+1,1);
                if isfinite(shift),program(rows-begin+1+shift)=goal(rows);end
                Z=nan(250,62);Q=nan(250,44);speed=nan(250,1);exitAt=Inf;
                for b=1:250
                    j2=tick+b-1;copyState.policy.forced=NaN;
                    if b<=numel(program),copyState.policy.forced=program(b);end
                    [copyState,Z(b,:),~]=advance(copyState,j2);
                    Q(b,:)=param(copyState);speed(b)=copyState.policy.speedTarget;
                    if Z(b,2)>=g(4),exitAt=min(exitAt,b);end
                    if b>=exitAt+30 || ~copyState.active,break;end
                end
                Z=Z(1:b,:);Q=Q(1:b,:);speed=speed(1:b);
                valid=min(b,numel(program));assert(isequal(speed(1:valid),program(1:valid)))
                assert(isequaln(master(tick,1:12),Z(1,1:12)))
                if shift==0
                    assert(isequaln(Z(:,cols),master(tick:tick+b-1,cols)) && isequaln(Q,origin.paramsLog(tick:tick+b-1,:)))
                end
                A=master(1:tick-1,1:3);
                save(fullfile(folder,"shift"+string(shift)+".mat"),'tick','shift','A','Z','Q','names','program','speed','g','turn','-v7')
            end
        end
    end
    [state,this,~]=advance(state,tick);
    if ~isequaln(this(cols),master(tick,cols)) || ~isequaln(param(state),origin.paramsLog(tick,:)),error("Mismatch tick %d",tick);end
end
result=struct('verified',true,'prefix',tick);
writelines(string(jsonencode(result)),fullfile(folder,'checked.json'));
    function p=param(st)
        learner=st.policy.rl;
        p=[learner.model(:)' learner.weights(:)' st.policy.base.trackFit(:)' learner.speedFit(:)'];
    end
