function e2_stall_check(e1,out)
%E2_STALL_CHECK Read-only check (docs/MHE_MPC_DIAG_E2_PROTOCOL.md, part 1 d): controller command, applied
% command and truth steering of the E1 target (base) and hold_wn between 46.8 and 48.2 s.
e1=char(e1); out=char(out);
runs={'base',fullfile(e1,'target','run.mat'); 'hold_wn',fullfile(out,'hold_wn','run.mat')};
res=struct('conclusion_allowed',false);
for i=1:2
    z=load(runs{i,2},'r'); r=z.r;
    c=r.logs.controller; a=r.logs.applied; [tu,iu]=unique(r.logs.truth.t,'last'); tv=r.logs.truth.values(iu,:);
    wc=c.t>=46.8-1e-9 & c.t<=48.2+1e-9; wa=a.t>=46.8-1e-9 & a.t<=48.2+1e-9;
    tq=(46.8:0.05:48.2).';
    res.(runs{i,1})=struct('controller_t',c.t(wc).','controller_u0_deg',rad2deg(c.values(wc,13)).', ...
        'controller_exitflag',c.values(wc,7).','controller_iterations',c.values(wc,22).', ...
        'applied_t',a.t(wa).','applied_deg',rad2deg(a.values(wa,1)).', ...
        'truth_t',tq.','truth_delta_deg',rad2deg(interp1(tu,tv(:,7),tq)).', ...
        'truth_rate_degps',rad2deg(interp1(tu,tv(:,8),tq)).');
end
fid=fopen(fullfile(out,'stall_check.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('STALL_CHECK_FINISH\n');
end
