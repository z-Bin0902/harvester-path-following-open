from pathlib import Path
import sys
folder=Path(__file__).resolve().parent;sys.path.insert(0,str(folder.parent))
from build import one,emit
s=(folder/'repeat_trial.m').read_text()
s=one(s,'function result=repeat_trial','function result=exit_trial')
s=s.replace('% Last second bend of each domain in the 11-pair drive.','% Last B block, fork on approach and then 6.4 m before the end of the long arc.')
s=one(s,'starts=[find(hist(:,2)>=gates(20,1)-6.4,1),find(hist(:,2)>=gates(22,1)-6.4,1)];',"""turn=19+2*double(pattern(1)=='B');
starts=[find(hist(:,2)>=gates(turn,1)-6.4,1),find(hist(:,2)>=gates(turn,3)-6.4,1)];""")
s=one(s,'turn=18+phaseNo*2;g=gates(turn,:);','g=gates(turn,:);')
s=s.replace('assert(t0(2)<g(1));','assert(t0(2)<g(2*phaseNo-1));')
s=one(s,'"turn"+string(turn)+"_"','"point"+string(phaseNo)+"_"')
emit('diagnostics/exit_trial.m',s)
s=(folder/'repeat_batch.m').read_text().replace("function repeat_batch","function exit_batch").replace("a=repeat_trial(","a=exit_trial(").replace("here,'runs','repeat'","here,'runs','exit'")
emit('diagnostics/exit_batch.m',s)
