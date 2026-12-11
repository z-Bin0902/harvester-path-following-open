function [c,v]=residual_config(root,scene,level,actor,mode,noise)
%RESIDUAL_CONFIG B1 residual-fusion bundle on the unified matrix platform.
% Scene, initial state, MHE (D options) and gentle weights follow the unified
% fusion matrix configuration. Base controller: fusion MPC with the second-order
% actuator and the speed-blended steady reference; controller-side mismatch by
% level (stage-4 K0/K3/K4; the Plant is untouched). Residual: alpha fixed at 0.8,
% residual_max 4 deg, actor = plain-matrix MLP, mode "eval" or "explore".
if nargin<4 || isempty(actor), actor=residual_td3("zero_actor"); end
if nargin<5, mode="eval"; end
if nargin<6, noise=zeros(1,0); end
root=char(root); level=string(level); mode=string(mode);
addpath(fullfile(root,'tests','unified_four_algorithm_20261023'));
S=unified_scenes(root); d=S.scenes{scene};
[c0,v,~]=fusion_shared_rl_scenario_runner('matrix_configuration',d,"FUSION",900);
c.path=c0.path; c.reference=c0.reference; c.sensor=c0.sensor; c.nom=c0.nom;
c.mhe=c0.mhe; c.mhe.inputReconstruction="linear_measured"; c.mhe.curvatureReconstruction="path_station";
spec=struct('parameter_source',"B1_RESIDUAL_PILOT_NOT_FORMAL",'residual_max_rad',deg2rad(4), ...
    'alpha_max',.8,'alpha_initial',.8,'trust_window',3,'trust_weights',[1;4],'trust_threshold',.5, ...
    'trust_eta',.1,'theta_center',c0.nom.modelGain,'theta_scale',abs(c0.nom.modelGain), ...
    'theta_filter_tau_s',.2/log(2),'state_scale',[2;.5;3;1],'history_scale_rad',deg2rad(32), ...
    'initial_history_rad',[0;0],'reward_weights',[2;3;5;7],'violation_penalty',11);
c.fusion=fusion_config(spec);
c.mpc=fusion_mpc_config(c.fusion);
names=fieldnames(S.weights);
for j=1:numel(names), c.mpc.(names{j})=S.weights.(names{j}); end
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));
levels=struct('K0',[1 P.P_eff.wn P.P_eff.zeta 0],'K3',[1 P.P_eff.wn P.P_eff.zeta 1.5], ...
    'K4',[.6 1.5 .9 1.5],'K1',[.6 P.P_eff.wn P.P_eff.zeta 0],'K2',[1 1.5 .9 0]);
q=levels.(char(level));
c.mpc.actuatorModel="second"; c.mpc.referenceModel="steady_state_blend"; c.mpc.referenceBlendSpeeds=[.8 2];
c.nom.actuator=struct('wn',q(2),'zeta',q(3),'offset',deg2rad(q(4)),'rate',c.mpc.rateMax);
if q(1)~=1
    % Controller-side stiffness assumption, as controller_calpha_scale in the
    % stage-3/4 runner: nominal model and the MHE prior centre are scaled.
    c.nom.modelGain=q(1)*c.nom.modelGain; c.nom.Cf=q(1)*c.nom.Cf; c.nom.Cr=q(1)*c.nom.Cr;
    c.mhe.theta0=q(1)*c.mhe.theta0;
end
c.residual=struct('actor',actor,'mode',mode,'noise',noise(:).','level',level,'scene',scene);
v.wallLimit=900; v.scene=scene; v.level=level;
end
