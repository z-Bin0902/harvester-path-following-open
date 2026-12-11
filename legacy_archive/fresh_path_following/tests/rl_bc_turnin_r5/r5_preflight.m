function r5_preflight(root,out)
%R5_PREFLIGHT No-simulation preflight of docs/RL_BC_TURNIN_R5_PROTOCOL.md: builds the 15 teacher and 3 validation scenes
% (printing order, path, speed, duration, first-bend station and start) and dry-runs r5_data on the R4 M data with no
% teacher runs (L equals M), so scene or data-script errors stop the package before any run is spent.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'),fileparts(mfilename('fullpath')));
R=r5_scenes(root);
assert(numel(R.teacher)==15 && numel(R.v)==3,'PFCS:R5:Preflight','Unexpected scene count.');
for set=["teacher","v"]
    Ls=R.(set);
    for k=1:numel(Ls)
        a=Ls{k}.scene.row; i=Ls{k}.init; p=Ls{k}.scene.path;
        s=0:0.01:min(30,p.totalLength); kap=arrayfun(@(x)reference_path_eval(p,x).kappa,s);
        b=s(find(abs(kap)>1e-9,1));
        fprintf('SCENE %s %2d order=%d path=%s v=%.2f L=%.1f dur=%.1f bend_at=%.2f m start=(s %.1f, %.2f m, %.1f deg) %s\n', ...
            set,k,a.scenario_order,string(a.path_id),a.speed_mps,p.totalLength,a.requested_duration_s,b,i.s,i.ey, ...
            rad2deg(i.ePsi),Ls{k}.label);
    end
end
r5_data(root,fullfile(root,'results','rl_bc_coverage_r4_20261112','data','teacher_data_M.mat'), ...
    fullfile(out,'no_teacher_runs'),fullfile(out,'data_dryrun'));
z=jsondecode(fileread(fullfile(out,'data_dryrun','data.json')));
assert(z.new_samples==0 && z.l_train_samples==z.m_train_samples,'PFCS:R5:Preflight','Dry-run counts.');
fprintf('PREFLIGHT_OK m=%d turnin2ms_M=%d\n',z.m_train_samples,z.turnin_2ms.M);
end
