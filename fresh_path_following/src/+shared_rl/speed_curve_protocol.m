function out=speed_curve_protocol(op,varargin)
%SPEED_CURVE_PROTOCOL Approved bounded diagnostic package, inactive by default.
p=draft();
switch string(op)
    case "draft",out=p;
    case "validate"
        a=varargin{1};assert(isstruct(a) && isequal(sort(fieldnames(a)),sort(fieldnames(p))));
        assert(isequal(a.approved,true) && strlength(string(a.approval_record))>0,'SharedRL:NotApproved','Explicit package approval required.');
        assert(isequaln(rmfield(a,{'approved','approval_record'}),rmfield(p,{'approved','approval_record'})), ...
            'SharedRL:Budget','Declaration differs from the frozen package.');out=a;
    case "case_validate"
        a=varargin{1};k=find(string({p.cases.id})==a.id);
        assert(isscalar(k) && isequaln(a,p.cases(k)),'SharedRL:Scope','Case is not in the fixed declaration.');out=a;
    otherwise,error('SharedRL:Operation','Unknown protocol operation.');
end
end
function p=draft()
persistent frozen
if ~isempty(frozen),p=frozen;return;end
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
prior="results/shared_rl_teacher_startup_repair/check_20261018_225105_985/";
p=struct('schema',"SHARED_RL_SPEED_CURVE_REPAIR_V1",'approved',false,'approval_record',"", ...
 'source_checkpoint',prior+"first_three_state.mat", ...
 'source_sha256',"3cfb1c2e729d00dce1d2bc074e88024201001f5fbf7f5374976759b9ea65403c", ...
 'old_pool',"results/shared_rl_teacher_refinement/check_20261017_052544_279/training_pool.mat", ...
 'old_pool_sha256',"c32cf40ab4905cfe93178e861dfdf5d96ad3cf3a4c732e431116a6d455f22e13", ...
 'matrix_directory',"results/shared_rl_path_speed_comparison/check_20261018_235235_414", ...
 'prior_directory',extractBefore(prior,strlength(prior)), ...
 'arms',["FROZEN_EXACT","COVERAGE","RECOVERY"],'acceptance_arm',"RECOVERY", ...
 'additional_updates',[0,1800,1800],'batch_size',64,'learning_rate',1e-4,'source_updates',2300, ...
 'sampling_seed',2026101901,'max_trajectories',144,'max_simulation_seconds',18000, ...
 'max_wall_seconds',10800,'episode_wall_seconds',900,'save_reserve_seconds',180, ...
 'critic_updates',0,'td_actor_updates',0,'arbitration_updates',0,'conclusion_allowed',false);
p.acceptance=struct('rmse_factor',1.25,'rmse_margin',.01,'peak_factor',1.25,'peak_margin',.05, ...
 'straight_bias_m',.01,'static_step_deg',.02,'phase_action_rmse_deg',.20, ...
 'active_increment_deg',.20,'direction_accuracy',.95,'variation_factor',1.5, ...
 'first_action_error_deg',.32,'first_three_action_error_deg',.32, ...
 'early_action_rmse_deg',.20,'late_action_rmse_deg',.04,'startup_after15_m',.04,'no_regression_factor',1.10);
cases=struct([]);names=["straight","turn_left","turn_right","compound_omega"];
for kind=["TRAIN_FULL","TRAIN_RECOVERY"]
 for vi=1:3
  speeds=[.8,1.25,2];v=speeds(vi);
  for j=1:4
   signs=[1,-1];if kind=="TRAIN_RECOVERY",signs=(-1)^(vi+j);end
   for sg=signs
    s=item();s.phase=kind;s.role="TRAIN";s.mode="FUSION";s.path_name=names(j);
    s.path_options=struct('length',80,'radius',5.5,'leadIn',16,'leadOut',24);
    if j==4,s.path_options.length=50;end
    s.vref=v;s.ey=sg*.35;s.epsi=deg2rad(sg*2);s.seed=2026101900+numel(cases)+1;
    path=reference_path_library(s.path_name,s.path_options);s.duration=ceil(path.totalLength/v+30);
    s.policy_stage="TEACHER";s.scenario_index=(j-1)*3+vi;s.initial_index=double(sg>0)+1;s.subset="NEW_TRAIN";
    if kind=="TRAIN_RECOVERY"
     s.duration=90;s.policy_stage="RECOVERY_COLLECTION";
     if j==1,times=[4,8];elseif j<4,times=([16-2*v,16+5.5*pi/2]-2)/v;else,times=([50-2*v,56]-2)/v;end
     first=ceil(times/.2);s.recovery_ticks=[first(:),first(:)+4];
    end
    s.id=lower(kind)+"_"+compose('%02d',numel(cases)+1);cases=append(cases,s);
   end
  end
 end
end
z=load(fullfile(root,p.matrix_directory,'declaration.mat'),'scenarios');
for k=1:12
 a=z.scenarios{k}.row;
 for arm=p.arms
  s=item();s.id="matrix_"+compose('%02d',k)+"_"+lower(arm);s.phase="MATRIX";
  s.path_name=names(ceil(k/3));s.vref=a.speed_mps;s.ey=.4;s.seed=a.random_seed;
  s.duration=a.requested_duration_s;s.policy_stage=arm;s.scenario_index=k;s.subset="KNOWN_REGRESSION";
  cases=append(cases,s);
 end
end
old=shared_rl.teacher_startup_protocol("draft");
for k=1:16
 q=old.cases(find([old.cases.initial_index]==k,1));
 for arm=p.arms(2:3)
  s=item();s.id="startup_"+compose('%02d',k)+"_"+lower(arm);s.phase="STARTUP";
  s.vref=1.25;s.ey=q.ey;s.epsi=q.epsi;s.seed=q.seed;s.duration=60;
  s.policy_stage=arm;s.initial_index=k;s.scenario_index=k;s.subset="KNOWN_STARTUP";
  cases=append(cases,s);
 end
end
for vi=1:2
 speeds=[1,1.6];v=speeds(vi);
 for j=1:4
  for arm=["FIXED_MPC","MHE_MPC",p.arms]
   s=item();s.id="holdout_"+compose('%02d',(j-1)*2+vi)+"_"+lower(arm);s.phase="HOLDOUT";
   s.path_name=names(j);s.path_options=struct('length',70,'radius',5.8,'leadIn',24,'leadOut',22);
   if j==4,s.path_options.length=55;end
   s.vref=v;sg=(-1)^(j+vi);s.ey=sg*.45;s.epsi=deg2rad(sg*1.5);s.seed=2026101980+(j-1)*2+vi;
   path=reference_path_library(s.path_name,s.path_options);s.duration=ceil(path.totalLength/v+30);
   s.policy_stage=arm;s.scenario_index=(j-1)*2+vi;s.subset="NEW_HOLDOUT";cases=append(cases,s);
  end
 end
end
p.cases=cases;
assert(numel(cases)==144 && all([cases.duration]<=600) && sum([cases.duration])<=18000,'SharedRL:Budget','Declared simulation reservations exceed budget.');
frozen=p;
end
function s=item()
s=struct('id',"",'phase',"",'role',"EVALUATION",'mode',"STANDALONE", ...
 'path_name',"straight",'path_options',struct('length',60,'radius',5.2,'leadIn',20,'leadOut',20), ...
 'vref',1.25,'ey',.4,'epsi',0,'s',2,'seed',2026101901,'duration',60, ...
 'policy_stage',"",'initial_index',0,'scenario_index',0,'subset',"", ...
 'recovery_ticks',zeros(0,2),'protocol_schema',"SHARED_RL_SPEED_CURVE_REPAIR_V1");
end
function a=append(a,s)
if isempty(a),a=s;else,a(end+1)=s;end
end
