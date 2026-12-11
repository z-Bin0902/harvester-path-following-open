function [c,v,source]=speed_branch_scenario(policy,s)
shared_rl.speed_branch_protocol("case_validate",s);shared_rl.speed_branch_policy("validate",policy,s.role);
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
file=fullfile(root,'results','fusion_td3_frozen_critic_training','train_20260928_084108_227','configuration.mat');
hash=shared_rl.save_run('hash',file);
assert(hash=="1c71639d1adcb55de57ec33db24959b895533850c3be3b0bad368f3a55476e2b");
a=load(file,'c','frozenScenario');original=a.c;v=a.frozenScenario;cfg=policy.cfg;package=shared_rl.speed_branch_protocol('draft');
assert(isequaln(cfg,shared_rl.config()));
path=reference_path_library(s.path_name,s.path_options);ref=original.reference;
if s.phase=="MATRIX"
 p=shared_rl.speed_branch_protocol('draft');z=load(fullfile(root,p.matrix_directory,'declaration.mat'),'scenarios');
 expected=z.scenarios{s.scenario_index}.path;path.characterizationId=expected.characterizationId;
 assert(isequaln(path,expected),'SharedRL:Pairing','Matrix path differs from the sealed declaration.');
end
validation=reference_path_validate(path,ref);assert(validation.pass);
c=struct('mode',s.mode,'cfg',cfg,'policy',policy,'purpose',s.role,'path',path, ...
 'reference',ref,'vref',s.vref,'arbiter',shared_rl.arbitration('empty'), ...
 'pilot_case',s,'exact_previous_decode',true,'recovery_ticks',s.recovery_ticks,'recovery_threshold',package.recovery_threshold);
if s.mode=="FUSION"
 c.mpc=original.mpc;c.mpc.uMax=cfg.command_max;c.mpc.meta.residual_reservation_rad=0;
 c.sensor=original.sensor;c.mhe=original.mhe;c.nom=original.nom;c.force_mpc_only=true;
end
base=init_pfcs18_params();v.plant=base.plant;v.plant.Calpha0=1.1*v.plant.Calpha0;
v.plant.massModel.time=[0;s.duration];v.plant.massModel.payload=[0;0];
props=pfcs_mass_properties(v.plant.massModel,0);q=reference_path_eval(path,s.s);psi=q.psi+s.epsi;
lever=ref.controlPointX-props.lr;x0=zeros(18,1);
x0(1:4)=[q.X-s.ey*sin(q.psi)-lever*cos(psi);q.Y+s.ey*cos(q.psi)-lever*sin(psi);psi;s.vref];
radius=v.plant.wheelRadius(:);if isscalar(radius),radius=repmat(radius,4,1);end
x0(7:10)=s.vref./radius;v.plant.x0=x0;
for name={'m','lf','lr','hG','Iz'},f=name{1};v.plant.(f)=props.(f);end
v.tEnd=s.duration;v.wallLimit=900;v.seed=s.seed;v.role=s.role;
v.origin="EVALUATION_ROLLOUT";if s.role=="TRAIN",v.origin="TRAIN_ROLLOUT";end
v.episode_id=s.id;v.pilot_case=s;v.sensor=original.sensor;v.reference=ref;v.vxRef=s.vref;
v.muX=base.environment.mu_x;v.muY=base.environment.mu_y;v.initial_s=s.s;v.initial_ey=s.ey;v.initial_epsi=s.epsi;
v.conclusion_allowed=false;
source=struct('teacher_configuration',string(file),'teacher_configuration_sha256',hash, ...
 'teacher',"ORIGINAL_FUSION_MPC_ALPHA_ZERO",'initial_state18',x0,'path',path,'conclusion_allowed',false);
end
