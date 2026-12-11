function terminal_replay(root)
% Verify delivery of a real, previously observed sensor terminal to the performed action.
code=fullfile(root,'tests','online_omega_bends');addpath(code,fullfile(root,'tests','joint_mismatch_online'));
out=fullfile(root,'results','online_omega_bends_20261207');
p=jsondecode(fileread(fullfile(out,'protocol.json')));w=jsondecode(fileread(fullfile(root,p.actor.file)));
init=jsondecode(fileread(fullfile(out,'critic_init.json')));
ids=["R1_O_gap","R3_O_gap"]; results=struct([]);
for j=1:numel(ids)
    folder=fullfile(root,'results','joint_mismatch_online_20261207','runs',ids(j),'rl_probe');
    q=load(fullfile(folder,'run.mat'),'r','learned');source=jsondecode(fileread(fullfile(folder,'request.json')));
    seg=readmatrix(fullfile(folder,'segments.csv'));stop=q.r.termination.logical_time_s;
    tt=q.learned.ticks;tt=tt(tt(:,1)<=stop+1e-8,:);series=q.r.logs.policy_trace;
    assert(string(q.r.termination.logical_reason)=="REFERENCE_INVALID" && tt(end,4)==0 && tt(end-1,4)==1);
    final=cell(2,1);names=["short","penalty"];
    for k=1:2
        job=struct('head',[w.w3(:);w.b3],'value',init.value,'update',true,'explore',true,'noise_seed',source.scene.noise_seed,'arm',names(k));
        l=BendLearner(w,p.learner,job,struct('turns',2),seg,stop+1);
        for h=1:size(tt,1)
            t=tt(h,1);row=find(abs(series.t-t)<1e-9,1,'last');assert(~isempty(row));
            action=l.request(t,series.values(row,1:22)',tt(h,2),tt(h,3),logical(tt(h,4)),tt(h,5),tt(h,6),tt(h,7));
            assert(abs(action-tt(h,11))<1e-6);l.issued(t,tt(h,12));l.commit(t);
        end
        l.finalize(stop,"REFERENCE_INVALID"); final{k}=l.recordBend();
        assert(size(final{k}.updates,1)==1 && final{k}.fits(end,1)==tt(end-1,1));
    end
    d=final{1}.ticks(:,15)-final{2}.ticks(:,15);
    assert(max(abs(d(1:end-1)))==0 && abs(d(end)-p.learner.failure_cost)<1e-8);
    headDiff=norm(final{1}.heads(:,end)-final{2}.heads(:,end));assert(headDiff>0);
    results(j).route=ids(j);results(j).source=string(fullfile('..','joint_mismatch_online_20261207','runs',ids(j),'rl_probe','run.mat'));
    results(j).terminal_time_s=stop;results(j).charged_action_time_s=final{2}.fits(end,1);
    results(j).terminal_penalty=d(end);results(j).head_difference_l2=headDiff;
    results(j).preterminal_action_max_difference=max(abs(final{1}.ticks(1:end-1,11)-final{2}.ticks(1:end-1,11)));
end
bend_json(fullfile(out,'terminal_replay.json'),results);
end
