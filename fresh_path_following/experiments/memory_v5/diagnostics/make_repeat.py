from pathlib import Path
import sys
folder=Path(__file__).resolve().parent;sys.path.insert(0,str(folder.parent))
from build import one,emit,H
x=(H/'extended/long_trial.m').read_text()
x=one(x,'function result=long_trial(job,folder)','function result=repeat_trial(job,folder,source)')
s=(folder/'fork.inc').read_text()
s=s[:s.index('starts=')]+"""% Last second bend of each domain in the 11-pair drive.
starts=[find(hist(:,2)>=gates(20,1)-6.4,1),find(hist(:,2)>=gates(22,1)-6.4,1)];
"""+s[s.index('for tick=1:max'):]
s=one(s,'if any(tick==starts)','if tick==301,early=lr.C;end\n    if any(tick==starts)')
s=one(s,'turn=1+phaseNo*2;', 'turn=18+phaseNo*2;')
s=s[:s.index('        assert(t0')]+"""        assert(t0(2)<g(1));startX=state.x;
        choices=["live","latest","early","read","earlyread"];
"""+s[s.index('        for a=1:numel(choices)'):]
s=s[:s.index('            if label=="read"')]+"""            if label~="live",obj.holdBank=true;end
            if label=="read" || label=="earlyread",obj.holdFast=true;end
            if label=="early" || label=="earlyread",obj.C=early;end
"""+s[s.index('            stored=obj.C;'):]
s=one(s,'assert(isequal(obj.C,stored));','if label~="live",assert(isequal(obj.C,stored));end')
s=s.replace('Copy the state AFTER the common command at the switch.', 'Copy the state after a common approach command.')
x=x[:x.index('trace=nan(')]+s+x[x.index('    function [st,z,fieldRow]'):]
emit('diagnostics/repeat_trial.m',x)
x=(folder/'fork_batch.m').read_text()
x=x.replace('function fork_batch','function repeat_batch').replace("addpath(here,fullfile(here,'diagnostics'));","addpath(here,fullfile(here,'diagnostics'),fullfile(here,'extended'));")
x=x.replace("here,'test.json'","here,'extended','schedule.json'").replace("strcmp({schedule.mode},'anchor') & ismember({schedule.pattern},{'ABA','BAB'})","strcmp({schedule.mode},'adaptive')").replace("here,'runs','fork'","here,'runs','repeat'").replace("a=fork_trial(","a=repeat_trial(")
emit('diagnostics/repeat_batch.m',x)
