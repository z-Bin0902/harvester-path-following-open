function varargout = protocol(op,varargin)
%PROTOCOL Explicit declaration, TRAIN-only optimization, no implicit run.
switch string(op)
    case "startup_repair_draft"
        varargout={startupRepairDraft()};
    case "startup_repair_validate"
        p=varargin{1}; expected=startupRepairDraft();
        assert(isstruct(p) && isequal(sort(fieldnames(p)),sort(fieldnames(expected))), ...
            'SharedRL:Protocol','Unexpected startup repair declaration.');
        assert(isequal(p.approved,true) && strlength(string(p.approval_record))>0, ...
            'SharedRL:NotApproved','Explicit approval is required.');
        ignored={'approved','approval_record'};
        assert(isequaln(rmfield(p,ignored),rmfield(expected,ignored)), ...
            'SharedRL:Budget','Startup repair differs from the approved fixed package.');
        varargout={p};
    case "collection_case"
        s=varargin{1};
        if isfield(s,'protocol_schema') && string(s.protocol_schema)=="SHARED_RL_TEACHER_STARTUP_V1"
            varargout={shared_rl.teacher_startup_protocol("case_validate",s)};
        elseif isfield(s,'protocol_schema') && string(s.protocol_schema)=="SHARED_RL_TEACHER_REFINEMENT_V1"
            varargout={shared_rl.teacher_refinement_protocol("case_validate",s)};
        elseif isfield(s,'protocol_schema')
            p=startupRepairDraft(); match=find(string({p.cases.id})==string(s.id));
            assert(isscalar(match) && isequaln(s,p.cases(match)), ...
                'SharedRL:Scope','Case differs from the approved startup repair.');
            varargout={s};
        else
            varargout={shared_rl.protocol("pilot_case",s)};
        end
    case "pilot_draft"
        varargout={pilotDraft()};
    case "pilot_validate"
        p=varargin{1}; expected=pilotDraft();
        assert(isstruct(p) && isequal(sort(fieldnames(p)),sort(fieldnames(expected))), ...
            'SharedRL:Protocol','Unexpected pilot declaration.');
        assert(isequal(p.approved,true) && strlength(string(p.approval_record))>0, ...
            'SharedRL:NotApproved','Explicit approved pilot declaration required.');
        ignored={'approved','approval_record'};
        assert(isequaln(rmfield(p,ignored),rmfield(expected,ignored)), ...
            'SharedRL:Budget','Pilot schedule differs from the approved fixed budget.');
        varargout={p};
    case "pilot_case"
        s=varargin{1}; p=pilotDraft();
        match=find(string({p.cases.id})==string(s.id));
        assert(isscalar(match) && isequaln(s,p.cases(match)), ...
            'SharedRL:Scope','Case differs from the approved pilot declaration.');
        varargout={s};
    case "draft"
        c=varargin{1}; p=struct('schema',"SHARED_TRAIN_PROTOCOL_V1", ...
            'approved',false,'approval_record',"",'config_id',shared_rl.fingerprint(c), ...
            'role',"TRAIN",'training_seed',2026101302,'validation_seed',2026101303, ...
            'max_episodes',0,'max_environment_steps',0,'max_critic_updates',0, ...
            'max_actor_updates',0,'max_wall_seconds',0,'episode_wall_seconds',0, ...
            'scenarios',struct([]),'conclusion_allowed',false);
        varargout={p};
    case "validate"
        p=varargin{1}; c=varargin{2};
        expected=shared_rl.protocol("draft",c);
        assert(isequal(sort(fieldnames(p)),sort(fieldnames(expected))), ...
            'SharedRL:Protocol','Incomplete or unexpected protocol fields.');
        assert(islogical(p.approved) && isscalar(p.approved) && p.approved && ...
            strlength(string(p.approval_record))>0,'SharedRL:NotApproved','No approved training declaration.');
        assert(p.role=="TRAIN" && ~p.conclusion_allowed && p.schema==expected.schema && ...
            p.config_id==shared_rl.fingerprint(c),'SharedRL:Protocol','Protocol/configuration mismatch.');
        limits={'max_episodes','max_environment_steps','max_critic_updates','max_actor_updates', ...
            'max_wall_seconds','episode_wall_seconds'};
        for k=1:numel(limits)
            validateattributes(p.(limits{k}),{'double'},{'scalar','finite','integer','positive'});
        end
        assert(p.max_actor_updates<=floor(p.max_critic_updates/c.learn.delay) && ...
            p.training_seed~=p.validation_seed,'SharedRL:Protocol','Invalid update bounds or split seeds.');
        assert(~isempty(p.scenarios) && numel(p.scenarios)<=p.max_episodes, ...
            'SharedRL:Protocol','Explicit TRAIN scenarios required.');
        fields={'id','path_name','path_options','speed','initial_progress','initial_ey','initial_epsi', ...
            'initial_state_18','plant_spec','measurement_spec','seed','max_steps','exploration_std'};
        for k=1:numel(p.scenarios)
            s=p.scenarios(k);
            assert(isequal(sort(fieldnames(s)),sort(fields(:))), ...
                'SharedRL:Protocol','Every scenario needs complete physical and measurement declarations.');
            validateattributes(s.initial_state_18,{'double'},{'finite','real','vector','numel',18});
            validateattributes(s.speed,{'double'},{'scalar','finite','positive','<=',2});
            validateattributes(s.max_steps,{'double'},{'scalar','integer','positive','<=',p.max_environment_steps});
            validateattributes(s.exploration_std,{'double'},{'scalar','finite','nonnegative','<=',1});
            assert(isstruct(s.plant_spec) && ~isempty(fieldnames(s.plant_spec)) && ...
                isstruct(s.measurement_spec) && ~isempty(fieldnames(s.measurement_spec)) && ...
                strlength(string(s.id))>0 && strlength(string(s.path_name))>0, ...
                'SharedRL:Protocol','Scenario physics and measurement descriptions cannot be empty.');
        end
        varargout={p};
    otherwise
        error('SharedRL:ProtocolOperation','Unknown protocol operation.');
end
end

function p=pilotDraft()
p=struct('schema',"SHARED_RL_PILOT_V1",'approved',false,'approval_record',"", ...
    'config_id',shared_rl.fingerprint(shared_rl.config()),'warmstart_updates',400, ...
    'critic_preheat_updates',200,'td_critic_updates',1200,'td_actor_updates',600, ...
    'max_trajectories',20,'max_simulation_seconds',840,'max_wall_seconds',5400, ...
    'episode_wall_seconds',180,'sampling_seed',2026101302,'conclusion_allowed',false);
ey=[.3,-.3,.6,-.6]; psi=deg2rad([0,0,3,-3]);
cases=repmat(item("","","","",0,0,0,0,0,""),1,0);
for k=1:4
    cases(end+1)=item("teacher_"+k,"TEACHER","FUSION","TRAIN",ey(k),psi(k),2026101310+k,30,0,"INITIAL"); %#ok<AGROW>
end
for k=1:8
    j=mod(k-1,4)+1; noise=.15; if k>4, noise=.08; end
    cases(end+1)=item("td_"+k,"TD3","STANDALONE","TRAIN",ey(j),psi(j),2026101320+k,30,noise,"CURRENT"); %#ok<AGROW>
end
stages=["ORIGINAL","PRETRAINED","FINAL","MPC_ONLY"];
for k=1:2
    signValue=3-2*k;
    for j=1:4
        mode="STANDALONE"; if j==4, mode="FUSION"; end
        cases(end+1)=item("eval_"+k+"_"+lower(stages(j)),"EVALUATION",mode,"EVALUATION", ...
            signValue*.45,signValue*deg2rad(1.5),2026101340+k,60,0,stages(j)); %#ok<AGROW>
    end
end
p.cases=cases;
end
function s=item(id,phase,mode,role,ey,epsi,seed,duration,noise,stage)
s=struct('id',id,'phase',phase,'mode',mode,'role',role,'ey',ey,'epsi',epsi, ...
    'seed',seed,'duration',duration,'exploration_std',noise,'policy_stage',stage);
end

function p=startupRepairDraft()
p=struct('schema',"SHARED_RL_STARTUP_REPAIR_V1",'approved',false,'approval_record',"", ...
    'config_id',shared_rl.fingerprint(shared_rl.config()), ...
    'source_checkpoint',"results/shared_rl_training_pilot/check_20261013_100553_269/pretrained_state.mat", ...
    'source_sha256',"f5370e517c2c93b18a24a5824bca324bc83e17bdcc456ce1029adc38a3eaaac0", ...
    'source_warmstart_updates',400,'additional_updates_per_arm',400,'batch_size',64, ...
    'arms',["UNIFORM","BALANCED"],'teacher_samples',600, ...
    'critic_updates',0,'td_actor_updates',0,'max_trajectories',24, ...
    'max_simulation_seconds',1440,'max_wall_seconds',5400,'episode_wall_seconds',180, ...
    'sampling_seed',2026101601,'conclusion_allowed',false);
p.acceptance=struct('first_action_error_deg',.32,'early_action_rmse_deg',.20, ...
    'late_action_rmse_deg',.04,'first10_teacher_factor',1.25, ...
    'first10_teacher_margin_m',.01,'after15_ey_rmse_m',.04);
ey=[.3,-.3,.6,-.6,.4,-.4,.5,-.5]; psi=deg2rad([0,0,3,-3,0,0,2,-2]);
stages=["MPC_ONLY","UNIFORM","BALANCED"]; cases=struct([]);
for k=1:8
    role="TRAIN"; if k>4, role="EVALUATION"; end
    for j=1:3
        mode="STANDALONE"; if j==1, mode="FUSION"; end
        s=item("startup_"+compose('%02d',k)+"_"+lower(stages(j)),"STARTUP_REPAIR", ...
            mode,role,ey(k),psi(k),2026101610+k,60,0,stages(j));
        s.protocol_schema=p.schema; s.initial_index=k;
        if isempty(cases), cases=s; else, cases(end+1)=s; end %#ok<AGROW>
    end
end
p.cases=cases;
end
