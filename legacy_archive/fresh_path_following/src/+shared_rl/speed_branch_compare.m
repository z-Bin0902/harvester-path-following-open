function [out,startup,accepted]=speed_branch_compare(rows,base,fits,phaseFits,probes,prior,refined,old,p)
out=struct([]);startup=struct([]);accepted=false(1,5);
for arm=1:5
 for phase=["MATRIX","REGRESSION","HOLDOUT"]
  selected=rows(string({rows.arm})==p.arms(arm) & string({rows.phase})==phase);
  for a=selected
   ref=base;if phase=="HOLDOUT",ref=rows;end
   ref=ref(string({ref.phase})==phase & [ref.scenario_index]==a.scenario_index & ismember(string({ref.arm}),["FIXED_MPC","MHE_MPC"]));
   assert(numel(ref)==2);full=p.acceptance.rmse_factor*min([ref.rmse])+p.acceptance.rmse_margin;
   tail=p.acceptance.rmse_factor*min([ref.after15])+p.acceptance.rmse_margin;peak=p.acceptance.peak_factor*min([ref.peak])+p.acceptance.peak_margin;
   variation=p.acceptance.variation_factor*min([ref.tv]);rate=p.acceptance.variation_factor*min([ref.rate_rms]);
   comparable=all([ref.complete]) && a.complete;biasApplicable=a.path=="straight";
   r=struct('phase',phase,'case_index',a.scenario_index,'arm',p.arms(arm),'speed',a.speed,'path',a.path, ...
    'complete',a.complete,'completion_percent',a.completion_percent,'operational',a.operational,'comparable',comparable, ...
    'rmse',a.rmse,'rmse_limit',full,'after15',a.after15,'after15_limit',tail,'peak',a.peak,'peak_limit',peak, ...
    'bias',a.bias,'bias_applicable',biasApplicable,'tv',a.tv,'tv_limit',variation,'rate_rms',a.rate_rms,'rate_limit',rate, ...
    'tracking_pass',comparable && a.rmse<=full && a.after15<=tail && a.peak<=peak, ...
    'bias_pass',~biasApplicable || (comparable && abs(a.bias)<=.01), ...
    'oscillation_pass',comparable && a.tv<=variation && a.rate_rms<=rate,'passed',false);
   orig=rows(string({rows.arm})=="ORIGINAL" & string({rows.phase})==phase & [rows.scenario_index]==a.scenario_index);
   assert(numel(orig)==1);r.original_complete=orig.complete;r.original_rmse=orig.rmse;r.original_after15=orig.after15;
   r.original_pass=a.complete && orig.complete && a.rmse<=1.10*orig.rmse && a.after15<=1.10*orig.after15;
   r.passed=r.operational && r.tracking_pass && r.bias_pass && r.oscillation_pass && r.original_pass;out=append(out,r);
  end
 end
 if ismember(arm,[2,3])
  selected=rows(string({rows.arm})==p.arms(arm) & string({rows.phase})=="STARTUP");
  for a=selected
   k=a.initial_index;teacher=prior(prior.initial_index==k & prior.policy_stage=="MPC_ONLY",:);assert(height(teacher)==1);
   firstLimit=1.25*teacher.first10_ey_rmse_m+.01;lateLimit=.04;oldPass=true;refinedPass=true;
   if k<=12,b=refined(refined.initial_index==k & refined.policy_stage=="COVERAGE_REFINED",:);assert(height(b)==1);refinedPass=a.first10<=1.10*b.first10_ey_rmse_m && a.after15<=1.10*b.after15_ey_rmse_m;end
   if k<=8,b=old(old.initial_index==k & old.policy_stage=="BALANCED",:);assert(height(b)==1);oldPass=a.first10<=1.10*b.first10_ey_rmse_m && a.after15<=1.10*b.after15_ey_rmse_m;end
   r=struct('arm',p.arms(arm),'initial_index',k,'complete',a.complete,'operational',a.operational, ...
    'first10',a.first10,'first10_limit',firstLimit,'after15',a.after15,'after15_limit',lateLimit, ...
    'old800_pass',oldPass,'old1400_pass',refinedPass,'passed',a.operational && a.first10<=firstLimit && a.after15<=lateLimit && oldPass && refinedPass);
   startup=append(startup,r);
  end
 end

end
end

function a=append(a,b)
if isempty(a),a=b;else,a(end+1)=b;end
end
