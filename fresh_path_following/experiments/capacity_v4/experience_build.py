"""Create the independent acquisition and common-state evaluation driver."""
from branch_build import V,one,write,ROOT
t=(V/'feedback_trial.m').read_text()
t=one(t,'function result=feedback_trial(job,folder)','function result=experience_trial(job,folder,source)')
t=t[:t.index('for tick=1:n')]+(ROOT/'experience.inc').read_text()+t[t.index('    function [st,z,fieldRow]'):]
t=one(t,'fieldRow=field\';','''if collecting
            field=track_field(time,st.x(1:2),"normal",road);field(7)=200;
        end
        fieldRow=field';''')
write('experience_trial.m',t)
