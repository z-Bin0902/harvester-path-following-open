function out=fusion_td3_replay(mode,varargin)
%FUSION_TD3_REPLAY Explicit evidence buffer; no random sampling or learning.
switch string(mode)
    case "init"
        capacity=varargin{1};
        validateattributes(capacity,{'double'},{'integer','scalar','>=',1,'<=',80});
        out=struct('schema',"PFCS_FUSION_COLLECTION_REPLAY_V1", ...
            'data_role',"COLLECTION_ACCEPTANCE_ONLY",'capacity',capacity,'count',0, ...
            'records',struct([]),'keys',strings(1,0),'conclusion_allowed',false);
    case "append"
        out=append(varargin{:});
    case "init_frozen"
        cfg=varargin{1};
        assert(isfield(cfg,'phase') && isequaln(cfg,fusion_td3_config(cfg.fusion,cfg.phase)));
        out=struct('schema',"PFCS_FUSION_FROZEN_REPLAY_V1", ...
            'data_role',cfg.data_role,'capacity',cfg.replay_capacity,'count',0, ...
            'records',struct([]),'keys',strings(1,0),'conclusion_allowed',false);
    case "read"
        out=read(varargin{:});
    otherwise
        error('PFCS:FusionReplay:Mode','Unknown collection replay operation.');
end
end

function pool=append(pool,records,cfg)
validatePool(pool,cfg);
b=fusion_td3_transition(batchMode(cfg),records,cfg);
assert(pool.count+numel(records)<=pool.capacity,'PFCS:FusionReplay:Capacity','No silent overwrite.');
assert(~any(ismember(b.transition_keys,pool.keys)), ...
    'PFCS:FusionReplay:Duplicate','Each actual interval can be inserted only once.');
if pool.count==0
    pool.records=records(:).';
else
    pool.records=[pool.records,records(:).'];
end
pool.keys=[pool.keys,b.transition_keys]; pool.count=numel(pool.records);
validatePool(pool,cfg);
end

function b=read(pool,index,cfg)
validatePool(pool,cfg);
validateattributes(index,{'double'},{'real','finite','vector','integer','positive','<=',pool.count});
assert(numel(unique(index))==numel(index),'PFCS:FusionReplay:Duplicate','Read indices must be distinct.');
b=fusion_td3_transition(batchMode(cfg),pool.records(index),cfg);
end

function validatePool(pool,cfg)
fields={'schema','data_role','capacity','count','records','keys','conclusion_allowed'};
schema="PFCS_FUSION_COLLECTION_REPLAY_V1"; role="COLLECTION_ACCEPTANCE_ONLY"; cap=80;
if isfield(cfg,'phase')
    schema="PFCS_FUSION_FROZEN_REPLAY_V1"; role=cfg.data_role; cap=cfg.replay_capacity;
end
assert(isstruct(pool) && isscalar(pool) && isequal(sort(fieldnames(pool)),sort(fields(:))) && ...
    pool.schema==schema && pool.data_role==role && ~pool.conclusion_allowed, ...
    'PFCS:FusionReplay:Role','Only declared collection evidence is accepted.');
assert(pool.capacity>=1 && pool.capacity<=cap && pool.count==numel(pool.records) && ...
    pool.count==numel(pool.keys) && pool.count<=pool.capacity, ...
    'PFCS:FusionReplay:Count','Invalid replay size.');
if pool.count>0
    b=fusion_td3_transition(batchMode(cfg),pool.records,cfg);
    assert(isequal(pool.keys,b.transition_keys),'PFCS:FusionReplay:Identity','Record identities changed.');
end
end

function mode=batchMode(cfg)
mode="collection_batch";
if isfield(cfg,'phase'), mode="frozen_batch"; end
end
