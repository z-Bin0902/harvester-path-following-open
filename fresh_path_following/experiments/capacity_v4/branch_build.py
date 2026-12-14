"""Generate an instrumented V3 simulator for offline interventions. No policy file is modified."""
import os
from pathlib import Path
ROOT=Path(__file__).resolve().parent
V=Path(os.environ.get("P",ROOT.parents[1]))/'experiments/feedback_v3'
def write(name,code):
    dest=ROOT/name
    if dest.exists():
        if dest.read_text()!=code:raise ValueError(name+' mismatch')
    else:dest.write_text(code)
def one(x,key,repl):
    if x.count(key)!=1:raise ValueError(key)
    return x.replace(key,repl)
if __name__=='__main__':
    x=(V/'+feedback_v3/Policy.m').read_text()
    x=one(x,'classdef Policy <','classdef ProbePolicy <')
    x=one(x,'function self=Policy(','function self=ProbePolicy(')
    x=one(x,'speedTarget=2\n','speedTarget=2\n        forced=NaN\n')
    x=one(x,'if j==1 || loss<minimum','if j==1 || (isnan(self.forced) && loss<minimum) || self.forced==ref')
    write('ProbePolicy.m',x)
    t=(V/'feedback_trial.m').read_text()
    t=one(t,'function result=feedback_trial(job,folder)','function result=branch_trial(job,folder,source,turn)')
    t=one(t,'state.policy=feedback_v3.Policy(job.seed,variant);','state.policy=ProbePolicy(job.seed,variant);')
    t=one(t,'field(7)=200+1900*double(j-1>=changes(1)&&j-1<changes(2));','field(7)=200+1900*double(j-1>=changes(1)&&j-1<changes(2));\n        if isfinite(st.payload),field(7)=st.payload;end')
    t=t[:t.index('for tick=1:n')]+(ROOT/'intervene.inc').read_text()+t[t.index('    function [st,z,fieldRow]'):]
    write('branch_trial.m',t)
