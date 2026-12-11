function summary=b1r_regression(root,out)
%B1R_REGRESSION Regression gate: default and zero-residual runs equal the stage-4 MP records.
% Cases (each after a harness reset): mp_k4_s08 without the residual option;
% mp_k0_s02, mp_k3_s07, mp_k4_s15 with a zero actor. Pass: equal lengths and
% max |difference| <= 1e-9 for truth (43), controller diagnostic without the
% timing columns, applied command, MHE estimate and actuator estimate; zero
% residual also requires r == 0 and command == base on every tick.
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),here,fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
cases={8,"K4",false;2,"K0",true;7,"K3",true;15,"K4",true};
timing=[8 14 15 16 19 20 21 24]; keep=setdiff(1:30,timing);
ix=residual_command_runtime("trace_index",[]); rows={};
for i=1:size(cases,1)
    [scene,level,zero]=cases{i,:};
    residual=[]; if zero, residual=b1r_common("residual",b1r_td3("zero_actor"),"eval",zeros(1,0)); end
    [r,elapsed,info]=b1r_run(root,scene,level,residual,true,600);
    z=load(fullfile(root,'results','mhe_actuator_stage4_20261025','matrix',sprintf('mp_%s_s%02d',lower(level),scene),'run.mat'),'r');
    o=z.r; c=struct('scene',scene,'level',level,'zero_residual',zero,'wall_s',elapsed,'completed',info.completed);
    pairs={'truth',o.logs.truth.values,r.logs.truth.values; ...
        'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
        'applied',o.logs.applied.values,r.logs.applied.values; ...
        'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
        'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
    ok=info.completed;
    for k=1:size(pairs,1)
        dmax=maxDiff(pairs{k,2},pairs{k,3}); c.([pairs{k,1} '_max_abs_difference'])=dmax; ok=ok && dmax<=1e-9;
    end
    c.residual_logged=isfield(r.logs,'residual');
    if zero
        T=r.logs.residual.values;
        c.residual_all_zero=all(T(:,ix.r)==0); c.command_equals_base=isequal(T(:,ix.command),T(:,ix.base));
        c.active_ticks=nnz(T(:,ix.active)>.5);
        ok=ok && c.residual_all_zero && c.command_equals_base && c.active_ticks>0;
    else
        ok=ok && ~c.residual_logged;
    end
    c.passed=ok; rows{end+1}=c; %#ok<AGROW>
    fprintf('REG scene %d %s zero=%d passed=%d wall=%.0fs\n',scene,level,zero,ok,elapsed);
    if ~ok, break; end
end
summary=struct('passed',numel(rows)==size(cases,1) && all(cellfun(@(c)c.passed,rows)),'cases',{rows}, ...
    'tolerance',1e-9,'excluded_timing_columns',timing,'conclusion_allowed',false);
fid=fopen(fullfile(out,'regression_summary.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('REGRESSION passed=%d\n',summary.passed);
end

function d=maxDiff(a,b)
if ~isequal(size(a),size(b)), d=Inf; return; end
e=abs(a-b); e(a==b | (isnan(a)&isnan(b)))=0;
if any(isnan(e(:))), d=Inf; elseif isempty(e), d=0; else, d=max(e(:)); end
end
