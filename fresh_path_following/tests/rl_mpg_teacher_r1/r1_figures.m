function r1_figures(root,out)
%R1_FIGURES Closed-loop figures of docs/RL_MPG_TEACHER_R1_PROTOCOL.md (Truth in Analysis only): for four C1 scenes,
% the BC Actor against MPG (MP5H at 2.0 m/s) and the fixed MPC F (K0): path, lateral and heading error, command
% and actual steering angle, actual steering rate.
root=char(root); out=char(out); C1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
scenes=[2 7 12 16]; speed=[.8 1 1.25 2];
for n=scenes
    fast=speed(mod(n-1,4)+1)>1.5;
    mpg=sprintf('mpg_k0_s%02d',n); if fast, mpg=sprintf('mp5h_k0_s%02d',n); end
    runs={'RL (BC on MPG)',fullfile(out,sprintf('c1_s%02d',n)),[.85 .2 .15]; ...
        'MHE-MPC (MPG)',fullfile(C1,mpg),[.1 .35 .75]; 'fixed MPC (F)',fullfile(C1,sprintf('f_k0_s%02d',n)),[.45 .45 .45]};
    fig=figure('Visible','off','Color','w','Position',[10 10 1300 1250]);
    tl=tiledlayout(fig,5,1,'TileSpacing','compact','Padding','compact');
    ax=gobjects(5,1); for k=1:5, ax(k)=nexttile(tl); hold(ax(k),'on'); grid(ax(k),'on'); end
    for i=1:3
        if ~isfile(fullfile(runs{i,2},'series.csv')), continue; end
        S=readtable(fullfile(runs{i,2},'series.csv')); z=load(fullfile(runs{i,2},'run.mat'),'r'); r=z.r;
        [tu,iu]=unique(r.logs.truth.t,'last'); v=r.logs.truth.values(iu,:);
        if i==1, plot(ax(1),S.ref_x_m,S.ref_y_m,'k--','LineWidth',1,'DisplayName','reference'); end
        plot(ax(1),v(:,1),v(:,2),'Color',runs{i,3},'LineWidth',1.2,'DisplayName',runs{i,1});
        plot(ax(2),S.t_s,100*S.ey_truth_m,'Color',runs{i,3},'LineWidth',1.2,'DisplayName',runs{i,1});
        plot(ax(3),S.t_s,rad2deg(S.epsi_truth_rad),'Color',runs{i,3},'LineWidth',1.2,'DisplayName',runs{i,1});
        stairs(ax(4),S.t_s,rad2deg(S.delta_cmd_rad),':','Color',runs{i,3},'DisplayName',[runs{i,1} ' command']);
        plot(ax(4),tu,rad2deg(v(:,7)),'Color',runs{i,3},'LineWidth',1.2,'DisplayName',[runs{i,1} ' actual']);
        plot(ax(5),tu,rad2deg(v(:,8)),'Color',runs{i,3},'LineWidth',1.1,'DisplayName',runs{i,1});
    end
    axis(ax(1),'equal'); xlabel(ax(1),'X / m'); ylabel(ax(1),'Y / m');
    ylabel(ax(2),'truth e_y / cm'); ylabel(ax(3),'truth e_\psi / deg'); ylabel(ax(4),'steering / deg');
    ylabel(ax(5),'steering rate / (deg/s)'); xlabel(ax(5),'time / s');
    for k=1:5, legend(ax(k),'Location','eastoutside'); end
    title(tl,sprintf('R1: C1 scene %d (%.2f m/s) - BC Actor vs MHE-MPC and fixed MPC, K0',n,speed(mod(n-1,4)+1)));
    set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
    set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
    tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
    exportgraphics(fig,fullfile(figdir,sprintf('fig_c1_s%02d.png',n)),'Resolution',110); close(fig);
end
fprintf('FIGURES_FINISH\n');
end
