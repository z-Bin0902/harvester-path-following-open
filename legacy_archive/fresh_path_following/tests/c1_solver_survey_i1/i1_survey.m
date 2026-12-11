function i1_survey(root,c1,out)
%I1_SURVEY Read-only survey of docs/C1_SOLVER_SURVEY_I1_PROTOCOL.md: steering-equation residual of the Plant record
% in every C1 run (difference quotient of the logged rate against the Plant steering equation, as in H1).
root=char(root); c1=char(c1); out=char(out);
addpath(root);
if ~isfolder(out), mkdir(out); end
P=init_pfcs18_params(); p=P.plant;
D=dir(fullfile(c1,'matrix')); D=D([D.isdir] & ~startsWith({D.name},'.'));
names=sort(string({D.name}));
rows=struct([]); ex=struct([]);
for k=1:numel(names)
    z=load(fullfile(c1,'matrix',names(k),'run.mat'),'r'); r=z.r;
    [t,iu]=unique(r.logs.truth.t,'last'); v=r.logs.truth.values(iu,:);
    d=v(:,7); dd=v(:,8); zh=v(:,34); dt=diff(t); a=@(x)(x(1:end-1)+x(2:end))/2;
    acc=p.steerWn^2*(a(zh)-a(d))-2*p.steerZeta*p.steerWn*a(dd); ad=a(dd); tol=p.projectionTolerance;
    acc(ad>=p.deltaRateMax-tol & acc>0)=0; acc(ad<=-p.deltaRateMax+tol & acc<0)=0;
    res=rad2deg(diff(dd)./max(dt,eps)-acc); res(dt<=0)=0;
    big=abs(res)>50; st=find(big & ~[false; big(1:end-1)]); en=find(big & ~[big(2:end); false]);
    nSub=0; nInst=0; worstDip=0; worstRes=0;
    for j=1:numel(st)
        t0=t(st(j)); t1=t(en(j)+1); dur=t1-t0; peakRes=max(abs(res(st(j):en(j))));
        if dur<0.005, nInst=nInst+1; continue; end
        nSub=nSub+1;
        before=t>=t0-0.1 & t<=t0; after=t>=t0 & t<=t1+0.3;
        rb=rad2deg(max(abs(dd(before)))); sgn=sign(dd(find(before,1,'last')));
        ra=rad2deg(min(sgn*dd(after)));
        dip=rb-ra; worstDip=max(worstDip,dip); worstRes=max(worstRes,peakRes);
        ex=[ex struct('name',names(k),'t_start_s',t0,'t_end_s',t1,'duration_s',dur,'resid_max_degps2',peakRes, ...
            'rate_before_degps',rb,'rate_min_after_degps',ra,'rate_dip_degps',dip)]; %#ok<AGROW>
    end
    rows=[rows struct('name',names(k),'substantive_excursions',nSub,'instant_points',nInst, ...
        'resid_max_degps2',max([0; abs(res)]),'worst_dip_degps',worstDip,'worst_substantive_resid_degps2',worstRes, ...
        'samples',numel(t))]; %#ok<AGROW>
end
writetable(struct2table(rows),fullfile(out,'survey.csv'));
if ~isempty(ex), writetable(struct2table(ex),fullfile(out,'excursions.csv')); end
res=struct('runs',numel(rows),'runs_with_substantive',sum([rows.substantive_excursions]>0), ...
    'substantive_total',sum([rows.substantive_excursions]),'runs_with_instant_points',sum([rows.instant_points]>0), ...
    'affected',{cellstr(names([rows.substantive_excursions]>0))},'excursions',ex,'conclusion_allowed',false);
fid=fopen(fullfile(out,'survey.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('SURVEY_FINISH runs=%d affected=%d substantive=%d\n',res.runs,res.runs_with_substantive,res.substantive_total);
end
