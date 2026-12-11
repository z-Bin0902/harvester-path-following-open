function f1_scan(c1,out,limitDeg)
%F1_SCAN Step 1 of docs/MHE_MPC_FIX_F1_PROTOCOL.md (read-only, before the src edit): a C1 MHE run is affected
% when some tick increments the actuator update counter while the logged fit RMS exceeds limitDeg.
c1=char(c1); out=char(out);
if ~isfolder(out), mkdir(out); end
D=[dir(fullfile(c1,'matrix','mp5h_*')); dir(fullfile(c1,'matrix','mpg_*'))];
names=sort(string({D.name}));
rows=struct([]);
for k=1:numel(names)
    z=load(fullfile(c1,'matrix',names(k),'run.mat'),'r'); A=z.r.logs.mhe.actuator; a=A.named;
    upd=[false; diff(a.updates)>0]; hit=upd & a.fitRmsDeg>limitDeg;
    rows=[rows struct('name',names(k),'updates',a.updates(end),'accepted_fit_rms_max_deg',max([0; a.fitRmsDeg(upd)]), ...
        'updates_over_limit',sum(hit),'first_over_limit_t_s',min([NaN; A.t(hit)]),'affected',any(hit))]; %#ok<AGROW>
end
writetable(struct2table(rows),fullfile(out,'scan.csv'));
res=struct('runs',numel(rows),'limit_deg',limitDeg,'affected',{cellstr(names([rows.affected]))}, ...
    'affected_count',sum([rows.affected]),'accepted_fit_rms_max_deg_unaffected', ...
    max([0 rows(~[rows.affected]).accepted_fit_rms_max_deg]),'conclusion_allowed',false);
assert(~isfile(fullfile(out,'scan.json')),'PFCS:F1:Overwrite','scan.json exists.');
fid=fopen(fullfile(out,'scan.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('SCAN_FINISH runs=%d affected=%d\n',res.runs,res.affected_count);
end
