"""Generate a simulator-only matched-history intervention driver, leaving trial12.m intact."""
from plan12 import *
if __name__=='__main__':
    issue('forks',[q for q in design() if q['cohort']!='mixed'],['hold_drive','hold_rl','change_ref','hold_mean'])
    p=(H/'trial12.m').read_text().replace('trial12(job,folder)','forktrial12(job,folder)')
    p=p.replace('drive12.Policy(job.seed,mode)','drive12.Policy(job.seed,"linked")')
    p=p.replace('    truthForce(tick,:)', '''    % Diagnostics only. The first changed-soil action is identical.
    % Intervene before processing the first new-soil measurement.
    if tick>1 && trace(tick-1,2)>=cuts(1)
        switch mode
            case "hold_drive",state.policy.judge.learning=false;
            case "hold_rl",state.policy.rl.learning=false;
            case "change_ref",state.policy.mode="meanrisk";
            case "hold_mean",state.policy.mode="split";
        end
    end
    truthForce(tick,:)''')
    p=p.replace('    if ~state.active,break;end','''    if tick>100 && trace(tick-100,2)>=cuts(1)
        state.why="EVENT20";break
    end
    if ~state.active,break;end''')
    (H/'forktrial12.m').write_text(p)
    (H/'forkbatch12.m').write_text((H/'batch12.m').read_text().replace('batch12(','forkbatch12(').replace('trial12(','forktrial12('))
    (H/'fork.sh').write_text((H/'launch.sh').read_text().replace('batch12(','forkbatch12('))
