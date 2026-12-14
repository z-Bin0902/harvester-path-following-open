from data10 import *
def build():
    s=(H/'followup/+trust10/Policy.m').read_text()
    s=once(s,'        preference="base"','        intervention="trust"\n        switches=0\n        preference="base"')
    s=once(s,'                for j=1:numel(refs)','''                if self.intervention=="slow",refs(:)=1.8;end
                for j=1:numel(refs)''')
    s=once(s,'                    loss=loss+sum(.985.', '''                    if self.intervention=="joint"
                        self.speedTarget=ref;
                        self.variant9="deep";
                        [la,sh,~,vel]=horizon10.update(self,preview);
                        self.variant9="trust";
                        sh.support=cumprod(1./(1+sh.lev));wt=sh.support;wt(1:5)=1./(1+sh.lev(1:5));
                        vv=vs;vv(1:10)=max(.3,min(3.4,vs(1:10)+wt'.*(vel(:)-vs(1:10))));
                        [~,~,~,~,~,loss]=trust10.geometry(x,slow,a,vv,w,ub,ur,old,controller,delta,la,sh);
                    end
                    loss=loss+sum(.985.''')
    s=once(s,'                        u=candidate;which=id;', '                        winner=ref;u=candidate;which=id;')
    s=once(s,'self.stage1=self.support;', '''                self.speedTarget=winner;initial=u;
                self.stage1=self.support;''')
    s=once(s,'                        self.variant9="deep";\n                        [lambda,shift', '''                        self.variant9="deep";
                        if self.intervention=="static",self.variant9="stop10";end
                        [lambda,shift''')
    s=once(s,'                self.extra(2)=self.speedTarget;','''                if self.intervention=="stage" || (self.intervention=="first" && self.switches==0),u=initial;end
                self.switches=self.switches+1;
                self.extra(2)=self.speedTarget;''')
    put('diagnostic/+joint10/Policy.m',s)
    s=(Q/'contrast/exit9.m').read_text().replace('function exit9(','function compare10(').replace('history9.Policy','joint10.Policy')
    s=s[:s.index('% Exploratory forks')]+"""turn=3;
start=find(T(:,2)>=cuts(1),1);N=151;
labels=["trust","light","slow","joint","static","first","stage"];K=numel(labels);
Z=nan(N,62,K);R=nan(N,K);forced=[];
for t0=1:start-1
    [state,z0,~]=advance(state,t0);
    assert(isequaln(T(t0,cols),z0(cols)));
end
startX=state.x;assert(mode=="trust" && max(abs(startX(9:10)-data.truthForce(start,:)'))<1e-9);
for l=1:K
    st=state;st.policy=copy(state.policy);b=slip71.Model();
    for pr=properties(b)',b.(pr{1})=state.policy.judge.(pr{1});end
    st.policy.judge=b;st.policy.intervention=labels(l);st.policy.switches=0;
    assert(isequal(st.x,startX) && b.n==start-2)
    light=labels(l)=="light";
    for jj=1:N
        [st,zz,~]=advance(st,start+jj-1);
        Z(jj,:,l)=zz;R(jj,l)=st.policy.speedTarget;
        if l==1,assert(isequaln(zz(cols),T(start+jj-1,cols)));end
        assert(st.active)
    end
    assert(isequaln(Z(1,1:12,l),T(start,1:12)))
end
if ~isfolder(folder),mkdir(folder);end
labels=cellstr(labels);
save(fullfile(folder,'compare.mat'),'Z','R','start','startX','names','turn','gates','job','labels','-v7');
"""+s[s.index('    function [st,z,fieldRow]'):]
    s=s.replace('R=nan(N,K);forced=[];','R=nan(N,K);forced=[];light=false;')
    s=once(s,"        fieldRow=field';","        if light,field(7)=200;end\n        fieldRow=field';")
    put('diagnostic/compare10.m',s)
    qs=[q for k in ['confirm','plusload','plussharp'] for q in jobs(k) if q['mode']=='trust' and q['pattern'] in ['AHA','ABA']]
    assert len(qs)==48
    writejobs('intervention',[dict(q,source=q['cohort']) for q in qs])
if __name__=='__main__':build()
