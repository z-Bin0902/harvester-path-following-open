function ref=speed_branch_targets(items,recovery,source,latest,p)
%SPEED_BRANCH_TARGETS Immutable TRAIN-only acceptance-aligned target bands.
assert(all(cellfun(@(t)t.role=="TRAIN",items)));
index=shared_rl.speed_curve_sampling('prepare',items,1800,recovery,source.cfg);
episodes=cellfun(@(t)t.episode_id,items);ep=unique(episodes(1:1800),'stable');q={source,latest};
ref=struct('old_rows',{cell(1,2)},'first_limits',zeros(3,12),'middle_limits',zeros(1,12), ...
 'late_limits',zeros(1,12),'phase_rows',{cell(1,2)},'phase_limits',struct([]),'episodes',ep);
for e=1:12
 ts=items(episodes==ep(e));mid=zeros(1,2);
 for a=1:2
  [row,detail]=shared_rl.speed_branch_action_fit('startup',ts,q{a},"TRAIN",e,p.arms(3+a),p.acceptance);
  ref.old_rows{a}=append(ref.old_rows{a},row);mid(a)=sqrt(mean(detail.error_deg(detail.tick>=10 & detail.tick<60).^2));
 end
 a=ref.old_rows{1}(e);b=ref.old_rows{2}(e);
 flags=[a.first_passed||b.first_passed;a.first_three_passed||b.first_three_passed;a.early_passed||b.early_passed];
 ref.first_limits(:,e)=[.32;.32;.20].*(p.loss.unpassed_target_factor+(1-p.loss.unpassed_target_factor)*double(flags));
 ref.middle_limits(e)=.20*(p.loss.unpassed_target_factor+(1-p.loss.unpassed_target_factor)*double(min(mid)<=.20));
 ref.late_limits(e)=min(.04,1.10*min(a.late_rmse_deg,b.late_rmse_deg));
end
for a=1:2
 for kind=1:2
  mask=(1:numel(items)>1800)&~recovery;label="NEW_TEACHER";if kind==2,mask=recovery;label="RECOVERY";end
  rows=shared_rl.speed_branch_fit('phase',items(mask),q{a},label,p.arms(3+a),p);
  ref.phase_rows{a}=[ref.phase_rows{a},rows];
 end
end
for k=1:numel(ref.phase_rows{1})
 a=ref.phase_rows{1}(k);b=ref.phase_rows{2}(k);
 assert(a.source==b.source && a.phase==b.phase && a.speed==b.speed);
 passed=a.passed||b.passed;
 row=struct('source',a.source,'phase',a.phase,'speed',a.speed,'protected',passed, ...
  'train_limit_deg',.20*(p.loss.unpassed_target_factor+(1-p.loss.unpassed_target_factor)*double(passed)));
 ref.phase_limits=append(ref.phase_limits,row);
end
oldPhase=struct([]);oldItems=items(1:13137);oldRecovery=recovery(1:13137);
for kind=1:2
 mask=(1:13137>1800)&~oldRecovery;label="NEW_TEACHER";if kind==2,mask=oldRecovery;label="RECOVERY";end
 rr=shared_rl.speed_branch_fit('phase',oldItems(mask),latest,label,"MAIN_4900",p);oldPhase=[oldPhase,rr];
end
ref.high_speed_reference=oldPhase([oldPhase.speed]==2 & ismember(string({oldPhase.phase}),["ENTRY_EXIT","CONSTANT","REVERSAL","RECOVERY"]));
assert(numel(ref.high_speed_reference)==4);ref.index=index;
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
