function report = run_shared_rl_training(mode,declaration,collector)
%RUN_SHARED_RL_TRAINING Default is a zero-side-effect draft, never a rollout.
% collector(policy, scenario, budget) must return validated TRAIN transitions
% and enforce the given step and wall bounds inside its simulation harness.
root=fileparts(mfilename('fullpath')); previousPath=path;
cleanup=onCleanup(@()path(previousPath)); %#ok<NASGU>
addpath(fullfile(root,'src')); c=shared_rl.config();
if nargin==0, mode="draft"; end
if string(mode)=="draft", report=shared_rl.protocol("draft",c); return; end
if string(mode)=="pilot"
    assert(nargin==2,'SharedRL:TrainingMode','Pilot requires its explicit declaration.');
    report=run_shared_rl_training_pilot(declaration); return;
end
assert(string(mode)=="train" && nargin==3,'SharedRL:TrainingMode','Explicit train mode, declaration and collector required.');
shared_rl.protocol("validate",declaration,c);
assert(isa(collector,'function_handle'),'SharedRL:Collector','An explicitly supplied bounded collector is required.');
old=rng; rngCleanup=onCleanup(@()rng(old)); %#ok<NASGU>
rng(declaration.training_seed,'twister'); state=shared_rl.learner("init",c);
pool=shared_rl.replay("init",c); watch=tic; steps=0; episodes=0;
report=struct('status',"IN_PROGRESS",'declaration',declaration,'environment_steps',0, ...
    'episodes',0,'state',[],'policy',[],'conclusion_allowed',false);
for episode=1:declaration.max_episodes
    remaining=declaration.max_environment_steps-steps;
    seconds=declaration.max_wall_seconds-toc(watch);
    if remaining<=0 || seconds<=0 || state.critic_updates>=declaration.max_critic_updates, break; end
    scenario=declaration.scenarios(mod(episode-1,numel(declaration.scenarios))+1);
    budget=struct('steps',min(remaining,scenario.max_steps), ...
        'seconds',min(seconds,declaration.episode_wall_seconds),'role',"TRAIN");
    policy=shared_rl.policy("create",state); collected=collector(policy,scenario,budget);
    assert(isstruct(collected) && all(isfield(collected,{'transitions','environment_steps','wall_seconds','completed'})), ...
        'SharedRL:Collector','Collector must report all consumed steps and wall time.');
    assert(collected.environment_steps<=budget.steps && collected.wall_seconds<=budget.seconds && ...
        numel(collected.transitions)<=collected.environment_steps && ...
        toc(watch)<=declaration.max_wall_seconds, 'SharedRL:Budget','Collector exceeded its budget.');
    steps=steps+collected.environment_steps; episodes=episodes+1;
    for j=1:numel(collected.transitions)
        transition=collected.transitions{j};
        assert(transition.origin=="TRAIN_ROLLOUT" && transition.policy_id==policy.identity, ...
            'SharedRL:Collector','Wrong rollout origin or behavior-policy identity.');
        pool=shared_rl.replay("append",pool,transition,c);
        nextActor=mod(state.critic_updates+1,c.learn.delay)==0;
        if pool.count>=c.learn.batch_size && state.critic_updates<declaration.max_critic_updates && ...
                (~nextActor || state.actor_updates<declaration.max_actor_updates) && toc(watch)<declaration.max_wall_seconds
            ids=randperm(pool.count,c.learn.batch_size);
            state=shared_rl.learner("update",state,pool.items(ids));
        end
    end
end
report.status="BUDGETED_TRAINING_FINISHED"; report.environment_steps=steps;
report.episodes=episodes; report.state=state; report.policy=shared_rl.policy("create",state);
report.wall_seconds=toc(watch);
% Deliberately returns the candidate; no default checkpoint replacement,
% validation selection, automatic fusion training, or result overwrite.
end
