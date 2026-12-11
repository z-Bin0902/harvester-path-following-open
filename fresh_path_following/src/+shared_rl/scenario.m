function [c,v,source] = scenario(mode,policy,spec)
%SCENARIO Approved diagnostic scene, from sealed configuration only.
mode=string(mode);
assert(isscalar(mode) && ismember(mode,["STANDALONE","FUSION"]),'SharedRL:Mode','Unknown mode.');
purpose="INTEGRATION_DIAGNOSTIC";
if nargin==3
    shared_rl.protocol("collection_case",spec); purpose=spec.role;
    assert(mode==spec.mode,'SharedRL:Scope','Case mode mismatch.');
end
shared_rl.policy("validate",policy,purpose);
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
folder=fullfile(root,'results','fusion_td3_frozen_critic_training','train_20260928_084108_227');
file=fullfile(folder,'configuration.mat'); manifest=fullfile(folder,'run_lifecycle.mat');
expected="1c71639d1adcb55de57ec33db24959b895533850c3be3b0bad368f3a55476e2b";
hash=shared_rl.save_run("hash",file);
assert(hash==expected,'SharedRL:Source','Frozen configuration identity changed.');
saved=load(manifest,'run_lifecycle'); lifecycle=saved.run_lifecycle;
entry=find(string({lifecycle.manifest.relative_path})=="configuration.mat");
assert(lifecycle.state=="SEALED" && isscalar(entry) && ...
    string(lifecycle.manifest(entry).sha256)==hash,'SharedRL:Source','Configuration is not sealed.');
a=load(file,'c','frozenScenario'); v=a.frozenScenario; original=a.c;
cfg=shared_rl.config();
assert(isequaln(policy.cfg,cfg),'SharedRL:PolicyIdentity','Use the approved production network/configuration.');
c=struct('mode',mode,'cfg',cfg,'policy',policy,'purpose',purpose, ...
    'path',original.path,'reference',original.reference,'vref',v.vxRef, ...
    'arbiter',shared_rl.arbitration("empty"));
if mode=="FUSION"
    c.mpc=original.mpc; c.mpc.uMax=cfg.command_max; c.mpc.meta.residual_reservation_rad=0;
    c.sensor=original.sensor; c.mhe=original.mhe; c.nom=original.nom; c.force_mpc_only=false;
end
v.tEnd=10; v.wallLimit=120; v.seed=2026101304;
v.role="INTEGRATION_DIAGNOSTIC"; v.origin="PLANT_DIAGNOSTIC";
v.episode_id="shared_rl_interface_"+mode; v.conclusion_allowed=false;
v.sensor=original.sensor; v.reference=original.reference;
assert(c.path.name=="straight" && c.path.totalLength==60 && ...
    v.initial_s==2 && v.initial_ey==.4 && v.initial_epsi==0 && v.vxRef==1.25 && ...
    all(v.plant.massModel.payload==0) && v.sensor.profile=="SENS-IDEAL-SYNC" && ...
    v.sensor.Tsync==.2 && isequal(v.plant,a.frozenScenario.plant), ...
    'SharedRL:Scope','Scene differs from the approved frozen configuration.');
source=struct('configuration',string(file),'configuration_sha256',hash, ...
    'manifest',string(manifest),'manifest_sha256',shared_rl.save_run("hash",manifest), ...
    'original_mpc',original.mpc,'original_seed',a.frozenScenario.seed, ...
    'initial_state_18',v.plant.x0,'plant_unchanged',true,'conclusion_allowed',false);
if nargin==3
    lever=c.reference.controlPointX-v.plant.lr;
    assert(abs(lever-2.6)<1e-12,'SharedRL:InitialState','Unexpected control point lever.');
    v.plant.x0(1:3)=[2-lever*cos(spec.epsi);spec.ey-lever*sin(spec.epsi);spec.epsi];
    v.initial_ey=spec.ey; v.initial_epsi=spec.epsi;
    v.tEnd=spec.duration; v.wallLimit=180; v.seed=spec.seed;
    v.role=spec.role; v.origin="TRAIN_ROLLOUT";
    if spec.role=="EVALUATION", v.origin="EVALUATION_ROLLOUT"; end
    v.episode_id=spec.id; v.pilot_case=spec; c.pilot_case=spec;
    c.exploration_std=spec.exploration_std; c.exploration_seed=spec.seed;
    if mode=="FUSION", c.force_mpc_only=true; end
    source.initial_state_18=v.plant.x0; source.plant_unchanged=false;
    source.physical_parameters_unchanged=isequaln(rmfield(v.plant,'x0'),rmfield(a.frozenScenario.plant,'x0'));
    assert(source.physical_parameters_unchanged,'SharedRL:Source','Plant parameters changed.');
end
end
