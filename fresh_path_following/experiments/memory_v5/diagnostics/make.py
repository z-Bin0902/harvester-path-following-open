from pathlib import Path
import sys
folder=Path(__file__).resolve().parent
sys.path.insert(0,str(folder.parent))
from build import build,one,emit
x=one(build(),'function result=memory_trial(job,folder)','function result=fork_trial(job,folder,source)')
x=x[:x.index('trace=nan(')]+(folder/'fork.inc').read_text()+x[x.index('    function [st,z,fieldRow]'):]
emit('diagnostics/fork_trial.m',x)
