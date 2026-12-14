from data9 import *
s=(H/'branch9.m').read_text()
a=s[:s.index('start=find(T(:,2)>=cuts')].replace('branch9(','exit9(')
b=s[s.index('    function [st,z,fieldRow]'):]
put('contrast/exit9.m',a+"""% Exploratory forks on the last two soft exits. Prefix always follows sync.
turn=19+2*(pattern(1)=='B');
starts=arrayfun(@(ss)find(T(:,2)>=ss,1),gates(turn:turn+1,3)-6.4);N=90;
labels=["sync","pure","history","direct","directFixed","repeat"];K=numel(labels);
Z=nan(N,62,K,2);W=nan(N,16,K,2);startsX=zeros(10,2);prev=1;forced=[];
for e=1:2
    start=starts(e);forced=[];
    for t0=prev:start-1
        [state,z0,~]=advance(state,t0);
        assert(isequaln(T(t0,cols),z0(cols)));
    end
    startsX(:,e)=state.x;prev=start;assert(mode=="sync")
    for l=1:K
        st=state;st.policy=copy(state.policy);b=slip71.Model();
        for pr=properties(b)',b.(pr{1})=state.policy.judge.(pr{1});end
        st.policy.judge=b;st.policy.variant9=labels(l);forced=[];
        if l==5,forced=mean(Z(:,43:44,1,e),2);st.policy.variant9="direct";end
        assert(isequal(st.x,startsX(:,e)) && b.n==start-2)
        for jj=1:N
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
save(fullfile(folder,'exits.mat'),'Z','W','starts','startsX','names','turn','gates','job','labels','-v7');
"""+b)

s=(H/'prefix9.m').read_text()
s=s.replace('prefix9(','force9(').replace("fullfile(project,'experiments','lookup_v8','runs')","fullfile(here,'runs')")
s=s.replace("q=jsondecode(fileread(fullfile(here,'prefix.json')));","q=[jsondecode(fileread(fullfile(here,'mirror.json')));jsondecode(fileread(fullfile(here,'long.json')))];\nq=q(strcmp({q.mode},'sync')|strcmp({q.mode},'direct'));")
s=s.replace("'runs','prefix',job.scene,num2str(job.seed)","'runs','contrast',job.scene,num2str(job.seed),job.mode").replace("'sync','trajectory.mat'","job.mode,'trajectory.mat'")
put('contrast/force9.m',s)

