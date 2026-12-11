function summary=offline_gate_replay(root,out)
%OFFLINE_GATE_REPLAY T1 of docs/MHE_ACTUATOR_STAGE1B_PROTOCOL.md (zero Plant).
% Replays the production actuator identifier on the applied command and the
% measured steering angle of all 183 unified-test records for the candidate
% excitation gates, applies the predeclared selection rule (condition 1),
% validates on conditions 2-3, and derives the fixed effective parameters.
% Reads sealed records only; writes into out.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'));
assert(strcmp(which('mhe_actuator_identify'),fullfile(root,'src','mhe_actuator_identify.m')));
base=fullfile(root,'results','unified_four_algorithm_20261023');
manifest=jsondecode(fileread(fullfile(base,'manifest.json')));
p=init_pfcs18_params(); nom=anmpc_nominal_model(p); c=anmpc_config();
cfg0=mhe_actuator_identify("config",struct('Ts',c.Ts,'wn',nom.steerWn,'zeta',nom.steerZeta, ...
    'rate',c.rateMax,'angleMax',c.deltaSoftMax));
gates=[2 4 6 8 10]; band=struct('wn',[2.0 2.5],'zeta',[.45 .70],'offsetDeg',.3);
n=numel(manifest); rows=zeros(0,12);   % gate case cond scene tick t wn zeta offsetDeg excDeg fitDeg armCode
arms=["RL","A","D","FUSION","ZERO_WEIGHT"]; records=struct([]);
for i=1:n
    e=manifest(i); z=load(fullfile(base,sprintf('case_%03d',e.case_id),'run.mat'),'r'); r=z.r;
    u=r.logs.applied.values(:,1); s=r.logs.sensor.values; t=r.logs.sensor.t;
    assert(isequal(r.logs.applied.t,t),'Case %d: applied and sensor ticks differ.',e.case_id);
    uPrev=[0;u(1:end-1)];
    rec=struct('case_id',e.case_id,'condition',e.condition_index,'scene',e.scene,'arm',string(e.arm), ...
        'ticks',numel(t),'accepted',zeros(1,numel(gates)),'out_of_band',zeros(1,numel(gates)));
    for g=1:numel(gates)
        cfg=cfg0; cfg.minCommandRange=deg2rad(gates(g));
        st=mhe_actuator_identify("init",cfg);
        for k=1:numel(t)
            if s(k,1)<=.5, continue; end
            [st,est]=mhe_actuator_identify("step",cfg,st,uPrev(k),s(k,8));
            if st.ticksSinceUpdate==0
                row=[gates(g),e.case_id,e.condition_index,e.scene,k,t(k),est(3),est(4), ...
                    rad2deg(est(6)),est(8),est(7),find(arms==string(e.arm))];
                rows(end+1,:)=row; %#ok<AGROW>
                rec.accepted(g)=rec.accepted(g)+1;
                rec.out_of_band(g)=rec.out_of_band(g)+double(~inBand(row(7),row(8),row(9),band));
            end
        end
    end
    records=[records,rec]; %#ok<AGROW>
    if mod(i,20)==0, fprintf('replayed %d/%d\n',i,n); end
end
% Selection on condition 1, validation on conditions 2-3.
cond=[records.condition]; per=struct([]);
for g=1:numel(gates)
    acc=arrayfun(@(x)x.accepted(g),records); oob=arrayfun(@(x)x.out_of_band(g),records);
    per=[per,struct('gate_deg',gates(g), ...
        'cond1_records',nnz(cond==1),'cond1_accepted',sum(acc(cond==1)),'cond1_out_of_band',sum(oob(cond==1)), ...
        'cond1_coverage',mean(acc(cond==1)>0),'cond23_accepted',sum(acc(cond>1)), ...
        'cond23_out_of_band',sum(oob(cond>1)),'cond23_coverage',mean(acc(cond>1)>0))]; %#ok<AGROW>
end
selected=NaN;
for g=2:numel(gates)
    if per(g).cond1_out_of_band==0 && per(g).cond1_coverage>=.9, selected=g; break; end
end
summary=struct('gates',per,'band',band,'selection_rule', ...
    "smallest of 4/6/8/10 deg with zero condition-1 out-of-band accepted estimates and >=90% coverage", ...
    'selected_gate_deg',NaN,'validation_passed',false,'P_eff',struct(),'stop',"");
if isnan(selected)
    summary.stop="NO_CANDIDATE_MEETS_RULE";
else
    summary.selected_gate_deg=gates(selected);
    summary.validation_passed=per(selected).cond23_out_of_band==0;
    pick=rows(:,1)==gates(selected) & rows(:,3)==1;
    summary.P_eff=struct('wn',round(median(rows(pick,7)),3),'zeta',round(median(rows(pick,8)),3), ...
        'offset_deg',0,'median_offset_deg',median(rows(pick,9)),'samples',nnz(pick), ...
        'wn_p05_p95',prctile(rows(pick,7),[5 95]),'zeta_p05_p95',prctile(rows(pick,8),[5 95]));
    if ~summary.validation_passed, summary.stop="VALIDATION_FAILED"; end
end
summary.records=numel(records); summary.conclusion_allowed=false;
save(fullfile(out,'offline_replay.mat'),'rows','records','summary','-v7');
fid=fopen(fullfile(out,'offline_accepted_estimates.csv'),'w'); assert(fid>=0);
fprintf(fid,'gate_deg,case_id,condition,scene,tick,t_s,wn,zeta,offset_deg,excitation_deg,fit_rms_deg,arm\n');
for j=1:size(rows,1)
    fprintf(fid,'%g,%d,%d,%d,%d,%.3f,%.17g,%.17g,%.17g,%.17g,%.17g,%s\n',rows(j,1:11),arms(rows(j,12)));
end
fclose(fid);
fid=fopen(fullfile(out,'offline_summary.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(rmfield(summary,'records'),PrettyPrint=true)); fclose(fid);
fprintf('OFFLINE selected=%g validation=%d P_eff wn=%g zeta=%g stop=%s\n',summary.selected_gate_deg, ...
    summary.validation_passed,fieldOrNaN(summary.P_eff,'wn'),fieldOrNaN(summary.P_eff,'zeta'),summary.stop);
end

function ok=inBand(wn,zeta,offsetDeg,band)
ok=wn>=band.wn(1) && wn<=band.wn(2) && zeta>=band.zeta(1) && zeta<=band.zeta(2) && abs(offsetDeg)<=band.offsetDeg;
end

function v=fieldOrNaN(s,name)
if isfield(s,name), v=s.(name); else, v=NaN; end
end
