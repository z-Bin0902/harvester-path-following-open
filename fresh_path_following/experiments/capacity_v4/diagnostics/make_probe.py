"""Post-hoc conditional load/unload analysis, separate from the locked trial."""
from pathlib import Path
import sys
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent))
from branch_build import one,write
x=(here.parent/'capacity_trial.m').read_text()
x=one(x,'function result=capacity_trial(job,folder)','function result=load_trial(job,folder,source)')
x=one(x,'        state.policy=capacity_v4.Policy(job.seed,variant);','''        if job.v4
        state.policy=capacity_v4.Policy(job.seed,variant);''')
x=one(x,'state.policy.refNom=job.refNom;','''state.policy.refNom=job.refNom;
        else
            state.policy=feedback_v3.Policy(job.seed,variant);
        end''')
x=one(x,'if research,controlled=','if job.v4,controlled=')
x=one(x,'        fieldRow=field\';','''        if isfinite(st.holdPayload),field(7)=st.holdPayload;end
        fieldRow=field';''')
i=x.index('trace=nan(');j=x.index('    function [st,z,fieldRow]')
x=x[:i]+(here/'load.inc').read_text()+x[j:]
write('diagnostics/load_trial.m',x)
