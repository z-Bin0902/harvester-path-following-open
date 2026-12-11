function runtime_parity(root)
% Train-geometry positive control: a zero-extended actor receives all 13 true previews.
code=fullfile(root,'tests','dense_preview_90');
dest=fullfile(root,'results','dense_preview_90','runtime');
addpath(root,fullfile(root,'src'),code,fullfile(dest,'harness'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
saved=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
w=jsondecode(fileread(fullfile(root,'results','rl_closed_loop_search_20261124','network.json')));
indices=[1:9 11 15 22];
wide=w; wide.w1=zeros(size(w.w1,1),22,'single');wide.w1(:,indices)=w.w1;
raw=dense_runtime_policy(saved.policy,wide,false);
projected=dense_runtime_policy(saved.policy,wide,true);
assert(isequal(raw.cfg.reward,saved.policy.cfg.reward));
rng(2711);X=randn(22,1000,'single');Y=X(indices,:);
signs=-ones(22,1,'single');signs(3)=1;
infer=@(p,x) double(extractdata(predict(p.actor,dlarray(x,'CB'))));
a=infer(saved.policy,Y);sa=infer(saved.policy,Y.*signs(indices));
stats.max_random_raw_delta_deg=max(abs(a-infer(raw,X)))*3.2;
stats.max_random_projected_delta_deg=max(abs(.5*(a-sa)-infer(projected,X)))*3.2;
assert(max([stats.max_random_raw_delta_deg,stats.max_random_projected_delta_deg])<2e-5);
j=jsondecode(fileread(fullfile(root,'results','symmetric_rl_90','training','protocol.json')));
s=j.train(1);
p=reference_path_library("turn_left",struct('radius',s.radius,'arcAngle',deg2rad(s.angle),'leadIn',s.lead,'leadOut',s.tail));
duration=p.totalLength/s.speed+30;
initial=struct('s',2,'ey',s.ey,'ePsi',deg2rad(s.heading));
prior=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','roll_M_s04','c1_s06','predeclared.mat'),'rctx');
v=init_pfcs18_params();v.plant.Calpha0=1.1*v.plant.Calpha0;
force=struct('time_s',[0;1;1.2;2.8;3;duration],'lateral_force_n',zeros(6,1),'application_height_m',1);
variant=pfcs_mismatch_plant("constant_load_force_test",v,0,0,force);
c={p,s.speed,"variant","SENS-IDEAL-SYNC",s.seed,initial,duration};
native=rl_td3_scenario_runner(c{:},saved.policy,struct(),prior.rctx,variant);
sparse=dense_runtime_runner(c{:},saved.policy,struct(),prior.rctx,variant);
dense=dense_runtime_runner(c{:},raw,struct(),prior.rctx,variant);
for item={native,sparse,dense}
    r=item{1};assert(strcmp(r.execution_status,"COMPLETED") && strcmp(r.termination.logical_reason,"PATH_END_REACHED"));
    assert(r.meta.truth_isolation_wiring_verified);
end
primary=native.logs.policy_trace.values; twin=sparse.logs.policy_trace.values; ext=dense.logs.policy_trace.values;
clock=native.logs.policy_trace.t; assert(isequal(clock,sparse.logs.policy_trace.t,dense.logs.policy_trace.t));
valid=clock<=native.termination.logical_time_s+1e-8;primary=primary(valid,:);twin=twin(valid,:);ext=ext(valid,:);
assert(size(primary,2)==14 && size(ext,2)==24);
stats.checked_control_ticks=sum(valid);
stats.sparse_vs_native_max_logged_difference=max(abs(twin-primary),[],'all');
stats.zero_extended_vs_native_action_deg=max(abs(primary(:,14)-ext(:,24)))*180/pi;
stats.zero_extended_vs_native_lat_cm=max(abs(primary(:,1)-ext(:,1)))*200;
% Independent analytic check at the actual sensor speed and nearest measured station.
referenceStation=dense.logs.controller.values(valid,3);
speed=ext(:,3)*raw.cfg.scale.vx_m_s;
future=referenceStation+max(speed,0)*((1:13)/5);
k=double(future>=s.lead & future<s.lead+pi*s.radius/2)/s.radius;
stats.max_analytic_curvature_error_per_m=max(abs(k-ext(:,10:22)*raw.cfg.scale.kappa_m_inv),[],'all');
stats.trained_geometry_id=s.id;
stats.same_state_native_action_replay_deg=max(abs(ext(:,23)'-infer(saved.policy,single(ext(:,indices).'))))*3.2;
stats.max_future_curvature_mismatch_shared_columns=max(abs(ext(:,[11 15 22])-primary(:,10:12)),[],'all');
file=fullfile(dest,'parity.json');fz=fopen(file,'w');fprintf(fz,'%s\n',jsonencode(stats,'PrettyPrint',true));fclose(fz);
assert(stats.sparse_vs_native_max_logged_difference==0 && stats.same_state_native_action_replay_deg<2e-5);
assert(stats.max_analytic_curvature_error_per_m<1e-10 && stats.max_future_curvature_mismatch_shared_columns<1e-10);
assert(stats.zero_extended_vs_native_lat_cm<.1);
end
