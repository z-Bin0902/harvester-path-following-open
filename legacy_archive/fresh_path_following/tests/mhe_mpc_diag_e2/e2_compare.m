function e2_compare(root,c1,e1,out)
%E2_COMPARE Part 2 figure of docs/MHE_MPC_DIAG_E2_PROTOCOL.md: truth e_y, steering and identified w_n of the
% E1 target (base), hold_wn and hold_all reruns of mp5h_k3_s16, with the fixed MPC f_k3_s16 (Analysis only).
root=char(root); c1=char(c1); e1=char(e1); out=char(out);
runs={'base',fullfile(e1,'target'),[.85 .2 .15]; 'hold_wn',fullfile(out,'hold_wn'),[.1 .35 .75]; ...
    'hold_all',fullfile(out,'hold_all'),[.15 .6 .3]};
F=readtable(fullfile(c1,'matrix','f_k3_s16','series.csv'));
fig=figure('Visible','off','Color','w','Position',[10 10 1300 1000]);
tl=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(tl,'E2 part 2: MPC actuator held over 46-62 s (mp5h\_k3\_s16, double \Omega, 2.0 m/s, K3, with retry)');
a1=nexttile(tl); hold(a1,'on'); grid(a1,'on');
a2=nexttile(tl); hold(a2,'on'); grid(a2,'on');
a3=nexttile(tl); hold(a3,'on'); grid(a3,'on');
plot(a1,F.t_s,100*F.ey_truth_m,'Color',[.45 .45 .45],'LineWidth',1.1,'DisplayName','fixed MPC (F)');
res=struct('conclusion_allowed',false);
for i=1:size(runs,1)
    S=readtable(fullfile(runs{i,2},'series.csv')); z=load(fullfile(runs{i,2},'run.mat'),'r'); r=z.r;
    plot(a1,S.t_s,100*S.ey_truth_m,'Color',runs{i,3},'LineWidth',1.3,'DisplayName',runs{i,1});
    [tu,iu]=unique(r.logs.truth.t,'last');
    plot(a2,tu,rad2deg(r.logs.truth.values(iu,7)),'Color',runs{i,3},'LineWidth',1.2,'DisplayName',[runs{i,1} ' steering']);
    stairs(a2,S.t_s,rad2deg(S.delta_cmd_rad),':','Color',runs{i,3},'DisplayName',[runs{i,1} ' command']);
    A=r.logs.mhe.actuator;
    stairs(a3,A.t,A.named.wn,'Color',runs{i,3},'LineWidth',1.2,'DisplayName',[runs{i,1} ' identified w_n (MHE)']);
    [pk,ip]=max(abs(S.ey_truth_m));
    res.(runs{i,1})=struct('peak_cm',100*pk,'peak_t_s',S.t_s(ip),'wn_min',min(A.named.wn), ...
        'wn_before_46',A.named.wn(find(A.t<46-1e-9,1,'last')));
end
held=res.hold_wn.wn_before_46;
plot(a3,[46 62],[held held],'--','Color',[.1 .35 .75],'LineWidth',1.5,'DisplayName','w_n used by MPC while held');
xline(a1,[46 62],'--','Color',[.5 .5 .5],'HandleVisibility','off'); xline(a3,[46 62],'--','Color',[.5 .5 .5],'HandleVisibility','off');
ylabel(a1,'truth e_y / cm'); legend(a1,'Location','best'); xlim(a1,[0 133]);
ylabel(a2,'steering / deg'); legend(a2,'Location','eastoutside'); xlim(a2,[44 58]);
ylabel(a3,'w_n / (rad/s)'); xlabel(a3,'time / s'); legend(a3,'Location','best'); xlim(a3,[40 70]);
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
exportgraphics(fig,fullfile(figdir,'fig03_hold_counterfactual.png'),'Resolution',130); close(fig);
fid=fopen(fullfile(out,'part2_figure_values.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('COMPARE_FINISH\n');
end
