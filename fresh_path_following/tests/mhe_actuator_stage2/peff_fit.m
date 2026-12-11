function summary=peff_fit(root,out)
%PEFF_FIT P1 of docs/MHE_ACTUATOR_STAGE2_PROTOCOL.md (zero Plant).
% 1) Baseline of the nine zero-Plant suites before any stage-2 code change.
% 2) Independent per-window fits of the identifier's second-order actuator
%    structure on all 183 unified-test records (window command-rate RMS
%    >= 5 deg/s fitted; >= 6 deg/s defines P_eff), declared checks.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'));
suites=stage2_suites();
baseline=runSuites(root,suites);
base=fullfile(root,'results','unified_four_algorithm_20261023');
manifest=jsondecode(fileread(fullfile(base,'manifest.json')));
p=init_pfcs18_params(); nom=anmpc_nominal_model(p); c=anmpc_config();
cfg=mhe_actuator_identify("config",struct('Ts',c.Ts,'wn',nom.steerWn,'zeta',nom.steerZeta, ...
    'rate',c.rateMax,'angleMax',c.deltaSoftMax));
opts=optimoptions('lsqnonlin','Display','off','Algorithm','trust-region-reflective', ...
    'MaxIterations',cfg.maxIterations,'FunctionTolerance',1e-12,'StepTolerance',1e-10);
n=cfg.windowTicks; rows=zeros(0,10);   % case cond scene endTick rateRms range wn zeta offsetDeg fitDeg
for i=1:numel(manifest)
    e=manifest(i); z=load(fullfile(base,sprintf('case_%03d',e.case_id),'run.mat'),'r'); r=z.r;
    u=r.logs.applied.values(:,1); d=r.logs.sensor.values(:,8); uPrev=[0;u(1:end-1)];
    for k=n+1:5:numel(d)
        uw=uPrev(k-n+1:k); dw=d(k-n:k);           % 75 intervals ending at tick k
        rateRms=rad2deg(sqrt(mean((diff(uw)/c.Ts).^2)));
        if rateRms<5, continue; end
        x0=[nom.steerWn;nom.steerZeta;0;(dw(2)-dw(1))/c.Ts];
        lb=[cfg.lower;-cfg.rate]; ub=[cfg.upper;cfg.rate];
        x0=min(max(x0,lb),ub);
        res=@(q)mhe_actuator_identify("simulate",cfg,q(1:3),uw,dw(1),q(4))-dw(2:end);
        [q,~,rr,flag]=lsqnonlin(res,x0,lb,ub,opts);
        fit=rad2deg(sqrt(mean(rr.^2)));
        if flag>0 && all(isfinite(q)) && fit<=rad2deg(cfg.maxFitRms)
            rows(end+1,:)=[e.case_id,e.condition_index,e.scene,k,rateRms,rad2deg(max(uw)-min(uw)), ...
                q(1),q(2),rad2deg(q(3)),fit]; %#ok<AGROW>
        end
    end
    if mod(i,30)==0, fprintf('fitted %d/%d records, %d accepted windows\n',i,numel(manifest),size(rows,1)); end
end
speeds=[.8 1.25 2.0]; speed=@(scene)speeds(mod(scene-1,3)+1);
pick=@(cond,th)rows(:,2)==cond & rows(:,5)>=th;
c1=pick(1,6); c23=rows(:,2)>1 & rows(:,5)>=6;
summary=struct();
summary.baseline_suites=baseline;
summary.threshold_deg_s=6;
summary.cond1_accepted=nnz(c1); summary.cond23_accepted=nnz(c23);
summary.P_eff=struct('wn',round(median(rows(c1,7)),3),'zeta',round(median(rows(c1,8)),3),'offset_deg',0, ...
    'median_offset_deg',median(rows(c1,9)),'wn_p05_p95',prctile(rows(c1,7),[5 95]), ...
    'zeta_p05_p95',prctile(rows(c1,8),[5 95]));
summary.cond23_median=struct('wn',median(rows(c23,7)),'zeta',median(rows(c23,8)));
checks.in_band=summary.P_eff.wn>=2.0 && summary.P_eff.wn<=2.5 && summary.P_eff.zeta>=.45 && summary.P_eff.zeta<=.70;
checks.stable_across_conditions=abs(summary.cond23_median.wn/summary.P_eff.wn-1)<=.03 && ...
    abs(summary.cond23_median.zeta-summary.P_eff.zeta)<=.03;
checks.enough_windows=summary.cond1_accepted>=200;
summary.checks=checks; summary.passed=checks.in_band && checks.stable_across_conditions && checks.enough_windows;
sens=struct([]);
for th=[5 6 8]
    s=rows(:,2)==1 & rows(:,5)>=th;
    sens=[sens,struct('threshold_deg_s',th,'n',nnz(s),'wn',median(rows(s,7)),'zeta',median(rows(s,8)))]; %#ok<AGROW>
end
summary.sensitivity=sens;
bySpeed=struct([]);
for v=[.8 1.25 2.0]
    s=rows(:,5)>=6 & abs(arrayfun(speed,rows(:,3))-v)<1e-9;
    bySpeed=[bySpeed,struct('speed_mps',v,'n',nnz(s),'wn',median(rows(s,7)),'zeta',median(rows(s,8)))]; %#ok<AGROW>
end
summary.by_speed_report_only=bySpeed; summary.conclusion_allowed=false;
fid=fopen(fullfile(out,'peff_fits.csv'),'w'); assert(fid>=0);
fprintf(fid,'case_id,condition,scene,end_tick,rate_rms_deg_s,range_deg,wn,zeta,offset_deg,fit_rms_deg\n');
fprintf(fid,'%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n',rows.'); fclose(fid);
fid=fopen(fullfile(out,'peff_summary.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('PEFF passed=%d wn=%.3f zeta=%.3f cond1=%d\n',summary.passed,summary.P_eff.wn,summary.P_eff.zeta,summary.cond1_accepted);
end

function results=runSuites(root,suites)
results=cell(1,numel(suites));
for i=1:numel(suites)
    res=run(matlab.unittest.TestSuite.fromFile(fullfile(root,'tests',suites(i)+".m")));
    results{i}=struct('suite',suites(i),'tests',numel(res),'passed',nnz([res.Passed]), ...
        'failed',string({res(~[res.Passed]).Name}));
end
end
