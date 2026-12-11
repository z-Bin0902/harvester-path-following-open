function [xi,theta,nextTheta,nextHas,info] = fusion_mhe_feedback(estimate,measuredXi,ref,vx,previous,hasPrevious,mcfg,nom)
%FUSION_MHE_FEEDBACK Decode current joint-MHE quantities without Truth.
s=mhe_joint_output_schema(); e=double(estimate(:));
assert(numel(e)==s.estimateWidth && e(s.estimate.schemaCode)==s.schema_code, ...
    'PFCS:Fusion:MheSchema','Unexpected MHE output schema.');
validateattributes(measuredXi,{'double'},{'real','finite','vector','numel',4});
assert(all(isfinite(e([s.estimate.sStar,s.estimate.refValid,s.estimate.vx]))) && ...
    abs(e(s.estimate.sStar)-ref.sStar)<=1e-8 && ...
    e(s.estimate.refValid)==ref.refValid && abs(e(s.estimate.vx)-vx)<=1e-8, ...
    'PFCS:Fusion:ReferenceFrame','MHE and controller reference or speed disagree.');
[theta,nextTheta,nextHas,info]=fusion_mpc_parameter_input(e,mcfg,previous,hasPrevious,nom.modelGain);
xi=measuredXi(:);
info.state_estimate_used=info.currentEstimateUsable;
if info.state_estimate_used
    candidate=e(s.estimate.xi);
    assert(all(isfinite(candidate)),'PFCS:Fusion:MheState','Nonfinite published MHE state.');
    xi=candidate;
end
end
