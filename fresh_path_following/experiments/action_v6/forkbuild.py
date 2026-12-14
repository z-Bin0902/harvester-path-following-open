from build6 import *
def create_forks(arms):
    # Inherit V5's state-copy and reproducibility assertion, replace interventions.
    s=(M/'diagnostics/exit_trial.m').read_text()
    s=one(s,'exit_trial(','branch_trial(')
    s=one(s,'state.policy=capacity_v4.Policy(job.seed,variant);','state.policy=action_v6.Policy(job.seed,variant);state.policy.method=mode;')
    s=one(s,'starts=[find(hist(:,2)>=gates(turn,1)-6.4,1),','starts=[find(hist(:,2)>=gates(3,1)+1.6,1),')
    s=one(s,'    if tick==301,early=lr.C;end\n','')
    s=s[:s.index('        phaseNo=')]+'''        phaseNo=find(tick==starts);whichTurn=turn;
        if phaseNo==1,whichTurn=3;end
        g=gates(whichTurn,:);startX=state.x;
        choices=['''+', '.join('"'+m+'"' for m in arms)+'''];
'''+s[s.index('        for a=1:numel(choices)'):]
    s=s[:s.index('            if label~="live"')]+'''            pol.method=label;
            coverage=nan(360,64);coverage(1,:)=pol.support;
'''+s[s.index('            stored=obj.C;'):]
    s=one(s,'                Q(j0,:)=','                coverage(j0,:)=pol.support;\n                Q(j0,:)=')
    s=one(s,'if label=="live"','if label=="adaptive"')
    s=one(s,'if label~="live",assert(isequal(obj.C,stored));end','coverage=coverage(1:j0,:);')
    s=one(s,"'g','turn','names','stored'", "'g','whichTurn','names','stored','coverage'")
    s=one(s,"result=struct('verified'",'''rewire(herePath(folder),folder,orig,turn,"adaptive_reserve",road);
result=struct('verified' ''').replace("herePath(folder),folder","folder").replace("struct('verified' ,","struct('verified',")
    s=one(s,'% Last B block, fork on approach and then 6.4 m before the end of the long arc.','% First switch and last B, with the original first issued action held fixed.')
    put('diagnostics/branch_trial.m',s)
    s=(M/'diagnostics/exit_batch.m').read_text().replace('exit_batch','branch_batch').replace('exit_trial','branch_trial')
    s=one(s,"addpath(here,fullfile(here,'diagnostics'),fullfile(here,'extended'));","mem=fullfile(project,'experiments','memory_v5');addpath(mem,fullfile(mem,'extended'),here,fullfile(here,'diagnostics'));")
    s=one(s,"here,'extended','schedule.json'","mem,'extended','schedule.json'")
    s=one(s,"here,'runs','exit'","here,'runs','fork'")
    s=one(s,"here,'runs',q.cohort","mem,'runs',q.cohort")
    put('branch_batch.m',s)
if __name__=='__main__':
    from matrix import arms
    create_forks(arms)
