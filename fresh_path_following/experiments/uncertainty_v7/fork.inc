% Same pre-switch vehicle state and prior measurements for all branches.
sourceData=load(source);T=sourceData.trace;cols=setdiff(1:62,[36,37,62]);
assert(isequal(gates,sourceData.gates) && isequal(noise(:,1:size(T,1))',sourceData.noise));
start=find(T(:,2)>=cuts(1),1);assert(start>30);
forced=[];labels=["live","nominal","slow","mean","reverse","fastNom","fastLive","dropNom","dropLive","sameNom","sameLive"];
for t0=1:start-1
    [state,z0,~]=advance(state,t0);
    assert(isequaln(T(t0,cols),z0(cols)));
end
% Recompute all steering trajectories. Keep speed commands identical where specified.
N=151;K=numel(labels);Z=zeros(N,62,K);models=zeros(N,54,K);pref=zeros(N,2,K);
startX=state.x;
for l=1:K
    st=state;st.policy=copy(state.policy);pol=st.policy;forced=[];refList=[];
    if l==2,pol.override=0;elseif l==3,pol.override=1;end
    if l==4,refList=mean(pref(1:31,1,1))*ones(N,1);end
    if l==5,refList=[flipud(pref(1:31,1,1));pref(32:end,1,1)];end
    if l>=6
        origin=2-mod(l,2);forced=mean(Z(:,43:44,origin),2);
        if l<=7,pol.forceGate=1;elseif l<=9,pol.forceGate=0;end
        % identical gate, opposite preference, replay the recorded common command
        if l==11,pol.override=0;end
    end
    assert(isequal(st.x,startX))
    for jj=1:N
        if ~isempty(refList),pol.override=refList(jj);end
        [st,zz,~]=advance(st,start+jj-1);
        Z(jj,:,l)=zz;obj=pol.rl;
        models(jj,:,l)=[obj.bank(:)' obj.offset(:)' reshape(obj.C(7:12,:),1,18)];
        pref(jj,:,l)=[pol.caution,pol.speedTarget];
        if l==1,assert(isequaln(zz(cols),T(start+jj-1,cols)));end
    end
    assert(isequaln(Z(1,1:12,l),T(start,1:12)))
end
if ~isfolder(folder),mkdir(folder);end
labels=cellstr(labels);
save(fullfile(folder,'trajectory.mat'),'Z','labels','names','models','pref','start','startX','gates','job','-v7');
writelines(string(jsonencode(struct('prefix',start-1,'branches',K,'checked',true))),fullfile(folder,'outcome.json'));
