function out=speed_branch_protocol(op,varargin)
%SPEED_BRANCH_PROTOCOL Fixed, opt-in old-skill and dynamic recovery experiment.
p=draft();
switch string(op)
 case "draft",out=p;
 case "validate"
  a=varargin{1};assert(isstruct(a) && isequal(sort(fieldnames(a)),sort(fieldnames(p))));
  assert(isequal(a.approved,true) && strlength(string(a.approval_record))>0,'SharedRL:NotApproved','Explicit approval required.');
  assert(isequaln(rmfield(a,{'approved','approval_record'}),rmfield(p,{'approved','approval_record'})), ...
   'SharedRL:Budget','Frozen declaration changed.');out=a;
 case "case_validate"
  a=varargin{1};k=find(string({p.cases.id})==a.id);
  assert(isscalar(k) && isequaln(a,p.cases(k)),'SharedRL:Scope','Undeclared case.');out=a;
 otherwise,error('SharedRL:Operation','Unknown operation.');
end
end
function p=draft()
persistent frozen
if ~isempty(frozen),p=frozen;return;end
old=shared_rl.speed_curve_protocol('draft');p=old;
p.schema="SHARED_RL_PRESERVED_CONTEXT_SPEED_BRANCH_V1";
p.previous_directory="results/shared_rl_speed_curve_repair/check_20261019_033632_929";
p.current_checkpoint=p.previous_directory+"/recovery_state.mat";
p.current_sha256="8c0c825a179e49de50393263f22fe00bebf0a6696c2e7e89982bfeda8fe5d153";
p.retention_directory="results/shared_rl_retention_repair/check_20261019_054318_267";
p.source_checkpoint=p.retention_directory+"/protected_gate400_state.mat";
p.source_sha256="93a37101d2413735ab0a6037c26a3a28b1d6ee7bd4890bc69f56710560c793e1";
p.training_pool=p.previous_directory+"/training_pool.mat";
p.training_pool_sha256="f343d141068bd6e7ad1ee006bb65af488fee8ed51d47a0f24e9119020469590b";
p.original_checkpoint="results/rl_td3_preview_training/small_joint_20260914_212745_527/final_state.mat";
p.original_sha256="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6";
p.latest_directory="results/shared_rl_equilibrium_repair/check_20261019_070404_410";
p.latest_checkpoint=p.latest_directory+"/equilibrium_gate400_state.mat";
p.latest_sha256="41d67b4098171c560a6179033ca8e43cceb116f0c5113f86623847c1112c3f50";
p.arms=["FROZEN_CURRENT","BASIC_REPAIR","SPEED_BRANCH","SOURCE_4500","MAIN_4900"];p.acceptance_arm="SPEED_BRANCH";
p.additional_updates=[0,1200,1200,0,0];p.source_updates=4500;p.learning_rate=3e-5;
p.sampling_seed=2026101927;p.max_trajectories=212;p.max_simulation_seconds=23000;
p.early_gate_updates=400;p.batch_size=128;p.old_quotas=[40,8,16];p.new_phase_quotas=[8,8,8,8];p.recovery_quota=32;
p.loss=struct('unpassed_target_factor',.9,'hard_fraction',.5,'hard_pool_fraction',.2);
p.transform="CENTERED_PRESERVE_CONTEXT_V1";p.branch_transform="CENTERED_PRESERVE_CONTEXT_SPEED_BRANCH_V1";
p.speed_knots=[.8,1.25,2];p.new_branch_parameters=384;p.history_lengths=1:11;
p.structural_zero_tolerance_deg=1e-6;p.high_speed_mse_factor=.90;p.recovery_collection_count=16;
p.train_probe_speeds=[.8,1.25,1.6,2];p.probe_remaining=[0,.2,.4,.6,.8,1];
p.eval_probe_speeds=[.8,1,1.1,1.25,1.6,1.8,2];
p.acceptance.original_rl_factor=1.10;
p.recovery_threshold=struct('ey',.6,'epsi',deg2rad(12),'max_ticks',100);
cases=struct([]);template=old.cases(1);names=["straight","turn_left","turn_right","compound_omega"];
for arm=p.arms(5)
 for v=[1.6,2]
  for j=1:4
   for sg=[-1,1]
    s=template;s.phase="TRAIN_RECOVERY";s.role="TRAIN";s.mode="FUSION";s.path_name=names(j);
    s.path_options=struct('length',120,'radius',5.5,'leadIn',24,'leadOut',50);if j==4,s.path_options.length=50;end
    s.vref=v;s.ey=sg*.35;s.epsi=deg2rad(sg*2);s.duration=90;s.policy_stage=arm;
    start=2;if j==2 || j==3,start=(24-2)/v-2;elseif j==4,start=(50-2)/v-2;end
    first=ceil(start/.2);s.recovery_ticks=[first,first+99];s.scenario_index=numel(cases)+1;
    s.initial_index=double(sg>0)+1;s.seed=2026102100+numel(cases)+1;s.subset="NEW_TRAIN_RECOVERY";
    s.id="recovery_"+compose('%02d',numel(cases)+1)+"_"+lower(arm);cases=append(cases,s);
   end
  end
 end
end
for phase=["MATRIX","HOLDOUT"]
 n=12;if phase=="HOLDOUT",n=8;end
 for k=1:n
  s=old.cases(find(string({old.cases.phase})==phase & [old.cases.scenario_index]==k,1));
  for arm=[p.arms(2:3),"ORIGINAL",p.arms(4:5)]
   s.policy_stage=arm;s.phase="MATRIX";if phase=="HOLDOUT",s.phase="REGRESSION";end
   s.subset="KNOWN_REGRESSION";s.id=lower(s.phase)+"_"+compose('%02d',k)+"_"+lower(arm);cases=append(cases,s);
  end
 end
end
for vi=1:2
 speeds=[1.1,1.8];v=speeds(vi);
 for j=1:4
  s=template;s.phase="HOLDOUT";s.role="EVALUATION";s.mode="STANDALONE";s.path_name=names(j);
  s.path_options=struct('length',90,'radius',5.6,'leadIn',18,'leadOut',36);if j==4,s.path_options.length=65;end
  s.vref=v;sg=(-1)^(vi+j);s.ey=sg*.50;s.epsi=deg2rad(sg);s.scenario_index=(j-1)*2+vi;
  s.initial_index=0;s.seed=2026102200+s.scenario_index;s.subset="NEW_HOLDOUT";s.recovery_ticks=zeros(0,2);
  path=reference_path_library(s.path_name,s.path_options);s.duration=ceil(path.totalLength/v+30);
  for arm=["FIXED_MPC","MHE_MPC","ORIGINAL",p.arms]
   s.policy_stage=arm;s.id="holdout_"+compose('%02d',s.scenario_index)+"_"+lower(arm);cases=append(cases,s);
  end
 end
end
for k=1:16
 s=old.cases(find(string({old.cases.phase})=="STARTUP" & [old.cases.initial_index]==k,1));
 for arm=p.arms(2:3)
  s.policy_stage=arm;s.id="startup_"+compose('%02d',k)+"_"+lower(arm);cases=append(cases,s);
 end
end
for k=1:numel(cases),cases(k).protocol_schema=p.schema;end
p.cases=cases;
assert(numel(cases)==212 && sum([cases.duration])<=23000 && all([cases.duration]<=600));
assert(all([cases.seed]>=0 & [cases.seed]<2^32 & fix([cases.seed])==[cases.seed]));
frozen=p;
end
function a=append(a,s)
if isempty(a),a=s;else,a(end+1)=s;end
end
