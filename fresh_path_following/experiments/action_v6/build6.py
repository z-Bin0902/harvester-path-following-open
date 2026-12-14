"""Derive the driver from V5. Keep inherited baselines identical."""
import os,json,sys,hashlib
from pathlib import Path
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1]))
C=P/'experiments/capacity_v4'
M=P/'experiments/memory_v5'
def one(x,a,b):
    assert x.count(a)==1, a
    return x.replace(a,b)
def put(k,s):
    p=H/k
    if p.exists():assert p.read_text()==s,k
    else:p.write_text(s)
def create():
    s=(M/'extended/long_trial.m').read_text()
    s=one(s,'long_trial','action_trial')
    s=one(s,'state.policy=capacity_v4.Policy(job.seed,variant);','state.policy=action_v6.Policy(job.seed,variant);state.policy.method=mode;')
    s=one(s,'memoryLog=nan(n,58);','memoryLog=nan(n,58);supportLog=nan(n,64);')
    s=one(s,'resources(tick,:)=state.policy.resources;', 'resources(tick,:)=state.policy.resources;supportLog(tick,:)=state.policy.support;')
    s=one(s,'memoryLog=memoryLog(1:tick,:);','memoryLog=memoryLog(1:tick,:);supportLog=supportLog(1:tick,:);')
    s=one(s,"'memoryLog','cuts'","'memoryLog','supportLog','cuts'")
    put('action_trial.m',s)
    s=(M/'memory_batch.m').read_text().replace('memory_batch','action_batch').replace('memory_trial','action_trial')
    put('action_batch.m',one(s,'addpath(here);',"mem=fullfile(project,'experiments','memory_v5');addpath(mem,fullfile(mem,'extended'),here);"))
    g=(C/'+capacity_v4/geometry.m').read_text()
    g=one(g,'ur,old,mode)','ur,old,mode,offset,lambda)')
    for i in '12':
        g=one(g,f'fit(:,:,{i}),k,v,D,b)', f'fit(:,:,{i}),k,v,D,b,offset(:,:,{i}),lambda)')
    g=one(g,'condense(x,model,k,v,D,b)','condense(x,model,k,v,D,b,offset,lambda)')
    g=one(g,'next=F*Z+G*[U(t,:);old;one];old=U(t,:);',"""next=F*Z+G*[U(t,:);old;one]+lambda(t)*offset'*[Z;U(t,:);old;one];
    old=U(t,:);""")
    put('+action_v6/geometry.m',g)
    a=(C/'+capacity_v4/Policy.m').read_text()
    a=one(a,'historyUR=zeros(0,2)','method="adaptive"\n        support=nan(1,64)\n        historyUR=zeros(0,2)')
    a=one(a,'if arm=="free",controller="fork";end','''plan=self.rl.nextPlan(1:16);label=self.method;
                basic=ismember(label,["adaptive","anchor","context","v4","freeze"]);
                if ~basic
                    lambda=action_v6.support(label,plan,last,self.rl);
                    if endsWith(label,"Free"),controller="fork";end
                    slow=feedback_v3.Policy.pair(self.base.trackFit,self.rl.bank);
                    delta=fit-slow;
                else
                    lambda=ones(16,1);
                end''')
    a=one(a,'[candidate,id,frac,log,~,loss]=capacity_v4.geometry(x,fit,a,vs,w,ub,ur,old,controller);','''if basic
                            [candidate,id,frac,log,preview,loss]=capacity_v4.geometry(x,fit,a,vs,w,ub,ur,old,controller);
                        else
                            [candidate,id,frac,log,preview,loss]=action_v6.geometry(x,slow,a,vs,w,ub,ur,old,controller,delta,lambda);
                        end''')
    a=one(a,'minimum=loss;',"""minimum=loss;
                        self.support=[lambda(:);plan(:);preview(:)]';""")
    a=one(a,'[refs,self.resources]=capacity_v4.governor(arm,self.historyUR,a,nav,last,self.refNom);','''[refs,self.resources]=capacity_v4.governor(arm,self.historyUR,a,nav,last,self.refNom);
            tokens=split(self.method,"_");label=tokens(1);
            if numel(tokens)>1
                switch tokens(2)
                    case "belt"
                        rho=1;
                    case "duty"
                        rho=max(self.resources(6),(last/1.05)^2);
                    case "smooth"
                        rho=max(self.resources(6),abs(self.lagged)/1.05);
                    case "servo"
                        rho=self.resources(6);
                    otherwise
                        error("Unknown common drive")
                end
                self.resources(6)=rho;
                if numel(tokens)>2 && tokens(3)=="one",refs=2;end
            end''')
    a=one(a,'plan=self.rl.nextPlan(1:16);label=self.method;', 'plan=self.rl.nextPlan(1:16);')
    a=one(a,'                    case "smooth"', '''                    case "reserve"
                        rho=max(self.resources(6),1-(1-abs(self.lagged)/1.05)^2);
                    case "smooth"''')
    a=one(a,'label,plan,last,self.rl);','label,plan,last,self.rl,self.memory);')
    a=one(a,'"context","v4","freeze"', '"context","v4","freeze","step"')
    put('+action_v6/Policy.m',a)
if __name__=='__main__':create()
