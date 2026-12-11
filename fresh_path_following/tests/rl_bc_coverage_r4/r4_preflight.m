function r4_preflight(root,out)
%R4_PREFLIGHT No-simulation preflight of docs/RL_BC_COVERAGE_R4_PROTOCOL.md: builds the 6 mirror-check and 24 teacher
% scenes (printing order, path, speed, duration and start) and dry-runs r4_data on the R2 D data with no teacher runs
% (G equals D, M is D plus its mirror), so scene or data-script errors stop the package before any run is spent.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','rl_bc_improve_r2'),fileparts(mfilename('fullpath')));
R=r4_scenes(root);
assert(numel(R.mirror)==6 && numel(R.teacher)==24,'PFCS:R4:Preflight','Unexpected scene count.');
for set=["mirror","teacher"]
    L=R.(set);
    for k=1:numel(L)
        a=L{k}.scene.row; i=L{k}.init;
        fprintf('SCENE %s %2d order=%d path=%s v=%.2f dur=%.1f seed=%d start=(%.2f m, %.1f deg) %s\n',set,k, ...
            a.scenario_order,string(a.path_id),a.speed_mps,a.requested_duration_s,a.random_seed,i.ey,rad2deg(i.ePsi),L{k}.label);
    end
end
r4_data(root,fullfile(root,'results','rl_bc_improve_r2_20261105','data','teacher_data_D.mat'), ...
    fullfile(out,'no_teacher_runs'),fullfile(out,'data_dryrun'));
z=jsondecode(fileread(fullfile(out,'data_dryrun','data.json')));
assert(z.g_new_samples==0 && z.m_mirrored_samples+z.m_excluded_samples==z.d_train_samples,'PFCS:R4:Preflight','Dry-run counts.');
fprintf('PREFLIGHT_OK d=%d m_mirrored=%d m_excluded=%d D(neg_away=%d pos_away=%d) M(neg_away=%d pos_away=%d)\n', ...
    z.d_train_samples,z.m_mirrored_samples,z.m_excluded_samples,z.regions.D.neg_away,z.regions.D.pos_away, ...
    z.regions.M.neg_away,z.regions.M.pos_away);
end
