function varargout=speed_branch_action_fit(op,varargin)
switch string(op)
 case "startup",[varargout{1:2}]=fitActions(varargin{:});
 case "phase"
  items=varargin{1};policy=varargin{2};source=varargin{3};arm=varargin{4};threshold=varargin{5};
  [predicted,target,tick]=infer(items,policy);err=rad2deg(predicted-target);
  label=cellfun(@(t)shared_rl.speed_curve_sampling('classify',t),items);
  if source=="RECOVERY",label(:)="RECOVERY";end
  rows=struct([]);
  for phase=unique(label,'stable')
   j=label==phase;active=j & abs(rad2deg(target))>=threshold.active_increment_deg;
   row=struct('source',source,'arm',arm,'policy_id',policy.identity,'phase',phase,'samples',sum(j), ...
    'rmse_deg',sqrt(mean(err(j).^2)),'active_samples',sum(active),'sign_accuracy',NaN,'passed',false);
   if any(active),row.sign_accuracy=mean(sign(predicted(active))==sign(target(active)));end
   row.passed=row.rmse_deg<=threshold.phase_action_rmse_deg && (~any(active) || row.sign_accuracy>=threshold.direction_accuracy);
   if isempty(rows),rows=row;else,rows(end+1)=row;end
  end
  varargout={rows,struct('error_deg',err,'target_deg',rad2deg(target),'prediction_deg',rad2deg(predicted),'tick',tick,'phase',label)};
 case "static"
  q=varargin{1};rows=struct([]);
  for v=[.8,1,1.25,1.6,2]
   for remaining=[.4,.8]
    f=zeros(13,1,'single');f(3)=1;f(4)=v/2;f(11)=v/2;f(13)=1;
    o=struct('history',repmat(f,1,11),'mask',ones(1,11,'single'),'preview',single([zeros(6,1);remaining]),'previous',single(0));
    a=shared_rl.speed_branch_policy('evaluate',q,o);value=rad2deg(a.command);
    row=struct('speed',v,'remaining',remaining,'step_deg',value,'passed',abs(value)<=.02);
    if isempty(rows),rows=row;else,rows(end+1)=row;end
   end
  end
  varargout={rows};
 otherwise,error('SharedRL:Operation','Unknown fit operation.');
end
end
function [predicted,teacher,tick]=infer(items,policy)
obs=cellfun(@(x)x.obs,items,'UniformOutput',false);
h=cellfun(@(o)o.history,obs,'UniformOutput',false);m=cellfun(@(o)o.mask(:),obs,'UniformOutput',false);
p=cellfun(@(o)o.preview,obs,'UniformOutput',false);previous=cellfun(@(o)double(o.previous),obs);
o=struct('history',cat(3,h{:}),'mask',cat(2,m{:}),'preview',cat(2,p{:}),'previous',single(previous));
a=shared_rl.speed_branch_policy('evaluate',policy,o);teacher=cellfun(@(x)x.applied_command,items)-previous;
predicted=double(a.effective)*policy.cfg.step;tick=cellfun(@(x)x.tick,items);
end
function [row,detail]=fitActions(items,policy,source,initial,arm,threshold)
% Teacher-history conditional inference only; no replay relabelling or learning.
obs=cellfun(@(x)x.obs,items,'UniformOutput',false);
h=cellfun(@(o)o.history,obs,'UniformOutput',false);
m=cellfun(@(o)o.mask(:),obs,'UniformOutput',false);
p=cellfun(@(o)o.preview,obs,'UniformOutput',false);
previous=cellfun(@(o)double(o.previous),obs);
o=struct('history',cat(3,h{:}),'mask',cat(2,m{:}),'preview',cat(2,p{:}),'previous',single(previous));
output=shared_rl.speed_branch_policy("evaluate",policy,o);
teacher=cellfun(@(x)x.applied_command,items)-previous;
predicted=double(output.effective)*policy.cfg.step;
tick=cellfun(@(x)x.tick,items); errorDeg=rad2deg(predicted-teacher);
first=tick==0; early=tick<10; late=tick>=60;
assert(sum(first)==1 && sum(early)==10 && any(late),'SharedRL:Analysis','Incomplete teacher observation segments.');
row=struct('source',source,'initial_index',initial,'arm',arm,'policy_id',policy.identity, ...
    'samples',numel(items),'first_teacher_deg',rad2deg(teacher(first)), ...
    'first_actor_deg',rad2deg(predicted(first)),'first_sign_correct',predicted(first)*teacher(first)>0, ...
    'first_error_deg',abs(errorDeg(first)), ...
    'first_three_max_error_deg',max(abs(errorDeg(tick<=2))),'early_rmse_deg',sqrt(mean(errorDeg(early).^2)), ...
    'late_rmse_deg',sqrt(mean(errorDeg(late).^2)),'all_rmse_deg',sqrt(mean(errorDeg.^2)),'passed',false);
row.first_passed=row.first_sign_correct && row.first_error_deg<=threshold.first_action_error_deg;
row.first_three_passed=row.first_three_max_error_deg<=threshold.first_three_action_error_deg;
row.early_passed=row.early_rmse_deg<=threshold.early_action_rmse_deg;
row.late_passed=row.late_rmse_deg<=threshold.late_action_rmse_deg;
row.passed=row.first_passed && row.first_three_passed && row.early_passed && row.late_passed;
detail=struct('row',row,'tick',tick,'teacher_delta_deg',rad2deg(teacher), ...
    'actor_delta_deg',rad2deg(predicted),'error_deg',errorDeg);
end

