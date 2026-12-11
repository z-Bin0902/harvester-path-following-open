function pm1_regcmp(newDir,oldDir)
%PM1_REGCMP Regression comparison of docs/RL_PLANT_MISMATCH_PM1_PROTOCOL.md: a rerun of one C1 K0 MHE-MPC case
% against its C1 record, with the log pairs and controller timing columns excluded exactly as in the C1 regression.
z=load(fullfile(newDir,'run.mat'),'r'); r=z.r; z=load(fullfile(oldDir,'run.mat'),'r'); o=z.r;
keep=setdiff(1:30,[8 14 15 16 19 20 21 24]);
pairs={'truth',o.logs.truth.values,r.logs.truth.values;'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
    'applied',o.logs.applied.values,r.logs.applied.values;'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
    'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
cmp=struct('new',string(newDir),'old',string(oldDir)); ok=true;
for k=1:size(pairs,1)
    dmax=maxDiff(pairs{k,2},pairs{k,3}); cmp.([pairs{k,1} '_max_abs_difference'])=dmax; ok=ok && dmax<=1e-9;
end
cmp.passed=ok; cmp.conclusion_allowed=false;
fid=fopen(fullfile(newDir,'regression.json'),'w'); fprintf(fid,'%s\n',jsonencode(cmp,'PrettyPrint',true)); fclose(fid);
fprintf('REGCMP_FINISH passed=%d\n',ok);
end

function d=maxDiff(a,b)
if ~isequal(size(a),size(b)), d=Inf; return; end
e=abs(a-b); e(a==b | (isnan(a)&isnan(b)))=0;
if any(isnan(e(:))), d=Inf; elseif isempty(e), d=0; else, d=max(e(:)); end
end
