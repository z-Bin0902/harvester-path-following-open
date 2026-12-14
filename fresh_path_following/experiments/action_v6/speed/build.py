from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from build6 import H,put,one
from matrix import A,NEW,R,S
from schedule import task
import json
def build():
    # V6 primary method is unchanged. Only speed preference in the outer loss varies.
    h=(H/'+action_v6/Policy.m').read_text()
    h=one(h,'method="adaptive"','preference="base"\n        caution=NaN\n        method="adaptive"')
    h=one(h,'lambda=action_v6.support(label,plan,last,self.rl,self.memory);','''[lambda,exposure,near]=speed_v6.support(label,plan,last,self.rl,self.memory);
                    switch self.preference
                        case "average"
                            self.caution=mean(exposure);
                        case "maximum"
                            self.caution=max(exposure);
                        case "joint"
                            self.caution=mean(exposure.*(1-near));
                        case "constant"
                            self.caution=1;
                        otherwise
                            error("Unknown preference")
                    end
                    self.refNom=2-.4*self.caution;''')
    put('speed/+speed_v6/Policy.m',h)
    h=(H/'+action_v6/support.m').read_text()
    h=one(h,'function lambda=support','function [lambda,exposure,near]=support')
    h=one(h,'            lambda=(lambda+ratio)./(1+ratio);','            near=lambda;exposure=ratio./(1+ratio);\n            lambda=(lambda+ratio)./(1+ratio);')
    put('speed/+speed_v6/support.m',h)
    h=(H/'action_trial.m').read_text().replace('action_trial','speed_trial')
    h=one(h,'state.policy=action_v6.Policy(job.seed,variant);state.policy.method=mode;', '''if ismember(mode,["average","maximum","joint","constant"])
            state.policy=speed_v6.Policy(job.seed,variant);
            state.policy.method="bothFree_reserve";state.policy.preference=mode;
        else
            state.policy=action_v6.Policy(job.seed,variant);state.policy.method=mode;
        end''')
    h=one(h,'supportLog=nan(n,64);','supportLog=nan(n,64);caution=nan(n,1);')
    h=one(h,'supportLog(tick,:)=state.policy.support;','''supportLog(tick,:)=state.policy.support;
        if isa(state.policy,'speed_v6.Policy'),caution(tick)=state.policy.caution;end''')
    h=one(h,'supportLog=supportLog(1:tick,:);','supportLog=supportLog(1:tick,:);caution=caution(1:tick);')
    h=one(h,"'memoryLog','supportLog'", "'memoryLog','caution','supportLog'")
    put('speed/speed_trial.m',h)
    h=(H/'action_batch.m').read_text().replace('action_batch','speed_batch').replace('action_trial','speed_trial')
    put('speed/speed_batch.m',h)
def drive(k,routes,seeds,patterns,modes):
    jobs=[]
    for r in routes:
        for p in patterns:
            for s in seeds:
                for m in modes:
                    q=task(k,r,s,p,m);q['rule']='adaptive'
                    jobs.append(q)
    put('speed/'+k+'.json',json.dumps(jobs,indent=1)+'\n');print(k,len(jobs))
if __name__=='__main__':
    build();drive('timing',R,S,['BAB'],['average','maximum','joint','constant'])
