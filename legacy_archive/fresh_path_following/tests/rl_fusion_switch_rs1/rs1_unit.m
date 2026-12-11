function rs1_unit(root,out)
%RS1_UNIT No-simulation checks of docs/RL_FUSION_SWITCH_RS1_PROTOCOL.md: the original fusion entries still return the
% 2026-09-15 Actor, and the new adopted entries differ from them only by the M-s04 policy and the policy_role label.
root=char(root); out=char(out); addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
r=struct('conclusion_allowed',false,'passed',false);
try
    assert(strcmp(which('fusion_shared_rl_scenario_runner'),fullfile(root,'src','fusion_shared_rl_scenario_runner.m')));
    assert(strcmp(which('rl_adopted_policy'),fullfile(root,'src','rl_adopted_policy.m')));
    old=load(fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat'),'state');
    ms=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
    [c0,v0,s0]=fusion_shared_rl_scenario_runner('configuration');
    [c1,v1,s1]=fusion_shared_rl_scenario_runner('adopted_configuration');
    r.short=compare(c0,v0,s0,c1,v1,s1,old,ms);
    z=load(fullfile(root,'results','frozen_fusion_mhe_evidence_20261021','prepared.mat'),'scenes'); d=z.scenes{2};
    r.matrix_scene=struct('path_id',string(d.row.path_id),'speed_mps',d.row.speed_mps);
    [c0,v0,s0]=fusion_shared_rl_scenario_runner('matrix_configuration',d,"FUSION",900);
    [c1,v1,s1]=fusion_shared_rl_scenario_runner('adopted_matrix_configuration',d,"FUSION",900);
    r.matrix=compare(c0,v0,s0,c1,v1,s1,old,ms);
    % Report only: which cfg fields of M-s04 differ from the original Actor cfg.
    a=ms.policy.cfg; b=old.state.cfg; names=union(fieldnames(a),fieldnames(b));
    r.cfg_fields_differing=string(names(cellfun(@(n)~(isfield(a,n) && isfield(b,n) && ...
        isequaln(canon(a.(n)),canon(b.(n)))),names)));
    suite=matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','fusionSharedRlClosedLoopTest.m'));
    tests=run(suite);
    r.existing_tests=struct('count',numel(tests),'passed',sum([tests.Passed]));
    r.passed=r.short.passed && r.matrix.passed && r.existing_tests.count>0 && ...
        r.existing_tests.passed==r.existing_tests.count;
catch ME
    r.exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'stack',string(getReport(ME,'extended','hyperlinks','off')));
end
fid=fopen(fullfile(out,'unit.json'),'w'); fprintf(fid,'%s\n',jsonencode(r,'PrettyPrint',true)); fclose(fid);
fprintf('UNIT_FINISH passed=%d\n',r.passed);
end

function q=compare(c0,v0,s0,c1,v1,s1,old,ms)
q.old_sha256=s0.sha256(1);
q.old_entry_sha_ok=s0.sha256(1)=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6";
q.old_entry_weight_diff_to_final_state=weightDiff(c0.policy.actor,old.state.actor);
q.new_entry_weight_diff_to_m_s04=weightDiff(c1.policy.actor,ms.policy.actor);
q.new_entry_weight_diff_to_old=weightDiff(c1.policy.actor,c0.policy.actor);
q.new_entry_cfg_equal_m_s04=isequaln(canon(c1.policy.cfg),canon(ms.policy.cfg));
q.new_entry_exploration_off=isequal(c1.policy.UseExplorationPolicy,false);
q.configuration_equal_without_policy=isequaln(canon(rmfield(c0,'policy')),canon(rmfield(c1,'policy')));
q.scenario_equal_without_role=isequaln(canon(rmfield(v0,'policy_role')),canon(rmfield(v1,'policy_role')));
q.old_role=string(v0.policy_role); q.new_role=string(v1.policy_role);
q.source_files_equal=isequal(s0.files,s1.files) && isequal(s0.sha256,s1.sha256);
q.adopted_sha256=string(s1.adopted_policy.sha256);
q.passed=q.old_entry_sha_ok && q.old_entry_weight_diff_to_final_state==0 && ...
    q.new_entry_weight_diff_to_m_s04==0 && q.new_entry_weight_diff_to_old>0 && q.new_entry_cfg_equal_m_s04 && ...
    q.new_entry_exploration_off && q.configuration_equal_without_policy && q.scenario_equal_without_role && ...
    q.new_role=="ADOPTED_M_S04_FROZEN_BC_NO_TRAINING" && q.source_files_equal && ...
    q.adopted_sha256=="3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8";
end

function d=weightDiff(a,b)
A=a.Learnables; B=b.Learnables; d=inf;
if height(A)~=height(B) || ~isequal(string(A.Layer),string(B.Layer)) || ~isequal(string(A.Parameter),string(B.Parameter))
    return
end
d=0;
for k=1:height(A)
    x=double(extractdata(A.Value{k})); y=double(extractdata(B.Value{k}));
    if ~isequal(size(x),size(y)), d=inf; return; end
    d=max(d,max(abs(x(:)-y(:))));
end
end

function x=canon(x)
% Function handles compare by their text; everything else by value.
if isa(x,'function_handle')
    x=string(func2str(x));
elseif isstruct(x)
    f=fieldnames(x);
    for i=1:numel(x)
        for j=1:numel(f), x(i).(f{j})=canon(x(i).(f{j})); end
    end
elseif iscell(x)
    for i=1:numel(x), x{i}=canon(x{i}); end
end
end
