function action = rl_td3_select_action(agent, observation, cfg)
%RL_TD3_SELECT_ACTION Evaluate and hard-limit one deterministic TD3 action.

if ~isa(agent, 'rl.agent.rlTD3Agent')
    error('PFCS:RLTD3:AgentType', 'agent must be an rlTD3Agent object.');
end
if ~isnumeric(observation) || ~isreal(observation) || ...
        numel(observation) ~= cfg.observation_dimension || ...
        any(~isfinite(observation(:)))
    error('PFCS:RLTD3:ActionObservation', ...
        'observation must be finite and match the declared dimension.');
end
% Respect the agent's explicitly selected greedy/exploration mode.  The
% deployment and frozen-test runners leave UseExplorationPolicy=false;
% only the approved stage-two training runner enables exploration.
raw = getAction(agent, {double(observation(:))});
if iscell(raw)
    raw = raw{1};
end
if ~isnumeric(raw) || ~isscalar(raw) || ~isfinite(raw)
    error('PFCS:RLTD3:ActionOutput', ...
        'TD3 policy returned an invalid rear-steering command.');
end
action = min(max(double(raw), cfg.action_lower_rad), cfg.action_upper_rad);
end
