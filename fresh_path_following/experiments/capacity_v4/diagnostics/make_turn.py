from pathlib import Path
import sys
here=Path(__file__).resolve().parent;sys.path.insert(0,str(here.parent))
from branch_build import one,write
x=(here.parent/'capacity_trial.m').read_text()
x=one(x,'function result=capacity_trial(job,folder)','function result=turn_trial(job,folder,source)')
x=x[:x.index('trace=nan(')]+(here/'turn_fork.inc').read_text()+x[x.index('    function [st,z,fieldRow]'):]
write('diagnostics/turn_trial.m',x)
