"""Instrument a separate copy for a post-hoc, two-channel intervention. No change to the locked policy."""
from pathlib import Path
import json
D=Path(__file__).resolve().parent;H=D.parent
def change(s,a,b):
    assert s.count(a)==1,a
    return s.replace(a,b)
def put(p,s):
    if p.exists():assert p.read_text()==s
    else:p.write_text(s)
c=(H/'+feedback_v3/Policy.m').read_text()
c=change(c,'classdef Policy <','classdef SpeedProbe <')
c=change(c,'function self=Policy(','function self=SpeedProbe(')
c=change(c,'        speedTarget=2','''        keepNominalTurn=false
        keepNominalSpeed=false
        speedTarget=2''')
c=change(c,'                        if j==1 || loss<minimum','''                        if j==1,normalU=candidate;normalRecord=log;end
                        if j==1 || loss<minimum''')
c=change(c,'                    self.extra(2)=self.speedTarget;', '''                    % Change only the selected output. Both optimization
                    % problems are always evaluated on this branch's history.
                    if self.keepNominalTurn,u=normalU;rec=normalRecord;end
                    if self.keepNominalSpeed,self.speedTarget=2;end
                    self.extra(2)=self.speedTarget;''')
put(D/'SpeedProbe.m',c)
t=(H/'feedback_trial.m').read_text()
t=change(t,'function result=feedback_trial(job,folder)','function result=speed_probe_trial(job,folder)')
t=change(t,'state.policy=feedback_v3.Policy(job.seed,variant);','state.policy=SpeedProbe(job.seed,variant);')
t=change(t,'for tick=1:n','''for tick=1:n
    % The trigger index exists only in this discarded simulation driver.
    active=tick>=job.at && tick<job.at+40;
    state.policy.keepNominalTurn=active && job.nominalTurn;
    state.policy.keepNominalSpeed=active && job.nominalSpeed;''')
put(D/'speed_probe_trial.m',t)
