function context=fusion_td3_context(input,cfg)
%FUSION_TD3_CONTEXT Whitelisted measured/reference/controller quantities only.
fields={'actor_observation','theta_control','vx_measured','delta_measured', ...
    'base_command','alpha_used','residual_enabled','remaining_m','path_length_m','kappa_preview'};
assert(isstruct(input) && isscalar(input) && isequal(sort(fieldnames(input)),sort(fields(:))), ...
    'PFCS:FusionTD3:ContextFields','Only declared Sensor/Reference/MHE/control fields are accepted.');
validateattributes(input.actor_observation,{'double'},{'finite','real','vector','numel',10});
validateattributes(input.theta_control,{'double'},{'finite','real','vector','numel',4});
validateattributes(input.kappa_preview,{'double'},{'finite','real','vector','numel',14});
validateattributes(input.vx_measured,{'double'},{'finite','real','scalar','positive'});
validateattributes(input.path_length_m,{'double'},{'finite','real','scalar','positive'});
validateattributes(input.remaining_m,{'double'}, ...
    {'finite','real','scalar','nonnegative','<=',input.path_length_m});
assert(islogical(input.residual_enabled) && isscalar(input.residual_enabled));
validateattributes(input.alpha_used,{'double'}, ...
    {'finite','real','scalar','nonnegative','<=',cfg.fusion.alpha_max});
validateattributes(input.delta_measured,{'double'},{'finite','real','scalar'});
validateattributes(input.base_command,{'double'},{'finite','real','scalar'});
assert(input.residual_enabled || input.alpha_used==0, ...
    'PFCS:FusionTD3:DisabledAlpha','Disabled residual must publish zero applied trust.');
theta=(input.theta_control(:)-cfg.fusion.theta_center)./cfg.fusion.theta_scale;
context=[input.actor_observation(:);theta;input.vx_measured/cfg.speed_scale; ...
    input.delta_measured/cfg.delta_scale;input.base_command/cfg.base_scale; ...
    input.alpha_used;double(input.residual_enabled);input.remaining_m/input.path_length_m; ...
    input.kappa_preview(:)/cfg.curvature_scale];
fusion_td3_projection(0,context,cfg); % validate physical histories and base feasibility
end
