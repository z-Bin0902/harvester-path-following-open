function f1_figure(root,out)
%F1_FIGURE Report figure of docs/MHE_MPC_FIX_F1_PROTOCOL.md (Analysis only): truth e_y, steering and identified
% w_n of mp5h_k3_s16 for E1 (retry), F1 (retry + 0.5 deg fit limit), E2 hold_wn and the fixed MPC f_k3_s16.
root=char(root); out=char(out); R=fullfile(root,'results');
runs={'E1 (retry)',fullfile(R,'mhe_mpc_fix_e1_20261104','target'),[.85 .2 .15]; ...
    'F1 (retry + fit limit)',fullfile(out,'rerun_mp5h_k3_s16'),[.1 .35 .75]; ...
    'E2 hold w_n from 46 s',fullfile(R,'mhe_mpc_diag_e2_20261104','hold_wn'),[.15 .6 .3]; ...
    'fixed MPC',fullfile(R,'mpc_confirm_c1_20261028','matrix','f_k3_s16'),[.45 .45 .45]};
fig=figure('Visible','off','Color','w','Position',[10 10 1300 1000]);
tl=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(tl,'F1: mp5h\_k3\_s16 (double \Omega, 2.0 m/s, K3) - fit limit vs. E1 and E2');
a1=nexttile(tl); hold(a1,'on'); grid(a1,'on'); a2=nexttile(tl); hold(a2,'on'); grid(a2,'on');
a3=nexttile(tl); hold(a3,'on'); grid(a3,'on');
for i=1:size(runs,1)
    S=readtable(fullfile(runs{i,2},'series.csv')); z=load(fullfile(runs{i,2},'run.mat'),'r'); r=z.r;
    plot(a1,S.t_s,100*S.ey_truth_m,'Color',runs{i,3},'LineWidth',1.3,'DisplayName',runs{i,1});
    [tu,iu]=unique(r.logs.truth.t,'last');
    plot(a2,tu,rad2deg(r.logs.truth.values(iu,7)),'Color',runs{i,3},'LineWidth',1.3,'DisplayName',runs{i,1});
    if isfield(r.logs,'mhe') && isfield(r.logs.mhe,'actuator')
        stairs(a3,r.logs.mhe.actuator.t,r.logs.mhe.actuator.named.wn,'Color',runs{i,3},'LineWidth',1.2,'DisplayName',runs{i,1});
    end
end
xline(a2,47.35,':','Color',[.3 .3 .3],'DisplayName','E1/F1 steering stall');
xlim(a1,[40 60]); ylabel(a1,'truth e_y / cm'); legend(a1,'Location','best');
xlim(a2,[46 54]); ylabel(a2,'truth steering / deg'); legend(a2,'Location','best');
xlim(a3,[40 70]); ylabel(a3,'identified w_n / (rad/s)'); xlabel(a3,'time / s'); legend(a3,'Location','best');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
exportgraphics(fig,fullfile(figdir,'fig01_f1_target.png'),'Resolution',130); close(fig);
fprintf('FIGURE_FINISH\n');
end
