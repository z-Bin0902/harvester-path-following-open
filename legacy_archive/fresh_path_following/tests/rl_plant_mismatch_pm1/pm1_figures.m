function pm1_figures(root,out)
%PM1_FIGURES Figures of docs/RL_PLANT_MISMATCH_PM1_PROTOCOL.md from the tables written by pm1_metrics.py.
% Reads only PM1/C1/R4 result files; Truth e_y comes from the exported series.csv (Analysis only).
root=char(root); out=char(out); fig=fullfile(out,'figures');
if ~isfolder(fig), mkdir(fig); end
set(groot,'defaultFigureVisible','off');
names={'RL (M-s04)','MHE-MPC','Fixed MPC (best of F/FG)'};

M=readtable(fullfile(out,'fig_means.csv'),'TextType','string');
f=figure('Position',[100 100 760 420]);
bar(categorical(M.condition,M.condition),[M.RL M.MHE M.FIXED]); grid on;
ylabel('Mean full-run RMS e_y (cm)'); legend(names,'Location','northwest');
title('PM1: 16 C1 scenes; K0 = nominal Plant, P1 = tyres 0.6x, P2 = 2300 kg payload');
exportgraphics(f,fullfile(fig,'fig01_mean_full_rms.png'),'Resolution',150); close(f);

S=readtable(fullfile(out,'fig_speed_gap.csv'));
f=figure('Position',[100 100 760 420]);
bar(categorical(string(S.speed),string(S.speed)),[S.K0 S.P1 S.P2]); grid on; yline(0,'k-');
xlabel('Speed (m/s)'); ylabel('RL vs MHE-MPC, mean per-scene change (%)');
legend({'K0','P1 tyres 0.6x','P2 2300 kg'},'Location','northwest');
title('PM1: RL relative to MHE-MPC by speed (negative = RL better)');
exportgraphics(f,fullfile(fig,'fig02_rl_vs_mhe_by_speed.png'),'Resolution',150); close(f);

D=readtable(fullfile(out,'fig_degradation.csv'),'TextType','string');
f=figure('Position',[100 100 760 420]);
bar(categorical(D.arm,D.arm),[D.P1 D.P2]); grid on; yline(0,'k-');
ylabel('Change of full RMS vs own K0 result (%)'); legend({'P1 tyres 0.6x','P2 2300 kg'},'Location','northwest');
title('PM1: degradation of each controller under the Plant-side mismatch');
exportgraphics(f,fullfile(fig,'fig03_degradation_vs_k0.png'),'Resolution',150); close(f);

T=readtable(fullfile(out,'fig_traces.csv'),'TextType','string','Delimiter',',');
conds=["K0","P1","P2"]; scenes=[15 16]; arms=["RL","MHE","FIXED"]; colors=lines(3);
f=figure('Position',[100 100 1100 900]); tl=tiledlayout(3,2,'TileSpacing','compact');
for i=1:3
    for j=1:2
        nexttile; hold on; grid on; h=gobjects(0); lab={};
        for k=1:3
            m=T.condition==conds(i) & T.scene==scenes(j) & T.arm==arms(k);
            if ~any(m), continue; end
            s=readtable(fullfile(root,T.series(find(m,1))));
            h(end+1)=plot(s.time_from_score_start_s,100*s.ey_truth_m,'Color',colors(k,:)); %#ok<AGROW>
            lab{end+1}=names{k}; %#ok<AGROW>
        end
        title(sprintf('%s, scene %d (double \\Omega, %.2f m/s)',conds(i),scenes(j),1.25+0.75*(scenes(j)==16)));
        xlabel('t (s)'); ylabel('truth e_y (cm)');
        if ~isempty(h), legend(h,lab,'Location','best'); end
    end
end
title(tl,'PM1: truth lateral error on the C1 double \Omega');
exportgraphics(f,fullfile(fig,'fig04_double_omega_traces.png'),'Resolution',130); close(f);
fprintf('FIGURES_FINISH\n');
end
