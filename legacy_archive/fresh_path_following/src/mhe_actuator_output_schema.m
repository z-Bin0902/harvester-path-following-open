function s = mhe_actuator_output_schema()
%MHE_ACTUATOR_OUTPUT_SCHEMA Opt-in steering-actuator estimate (MHE output 3).
% Published only when cfg.actuatorIdentification is present; the joint MHE
% estimate/diagnostic contract (mhe_joint_output_schema) is unchanged.
s.schema_version = "PFCS_MHE_ACTUATOR_V1"; s.schema_code = 4201;
s.estimate = struct('schemaCode',1,'valid',2,'wn',3,'zeta',4,'rate',5, ...
    'offset',6,'fitRmsDeg',7,'excitationDeg',8,'ticksSinceUpdate',9, ...
    'updates',10,'windowTicks',11);
s.estimateNames = {'schemaCode','valid','wn','zeta','rate','offset', ...
    'fitRmsDeg','excitationDeg','ticksSinceUpdate','updates','windowTicks'};
s.estimateWidth = numel(s.estimateNames);
end
