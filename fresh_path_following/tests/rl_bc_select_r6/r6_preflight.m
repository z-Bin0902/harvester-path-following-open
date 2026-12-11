function r6_preflight(root,out)
%R6_PREFLIGHT No-simulation preflight of docs/RL_BC_SELECT_R6_PROTOCOL.md: builds the 9 V2 scenes (printing order, path,
% speed, length, duration, first-bend station and start) and checks that V2 7..9 are the R5 validation scenes.
root=char(root); out=char(out); %#ok<NASGU>
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','rl_bc_turnin_r5'),fileparts(mfilename('fullpath')));
R=r6_scenes(root);
assert(numel(R.v2)==9,'PFCS:R6:Preflight','Unexpected scene count.');
for k=1:9
    a=R.v2{k}.scene.row; i=R.v2{k}.init; p=R.v2{k}.scene.path;
    s=0:0.05:min(40,p.totalLength); kap=arrayfun(@(x)reference_path_eval(p,x).kappa,s); b=s(find(abs(kap)>1e-9,1));
    fprintf('SCENE v2 %d order=%d path=%s v=%.2f L=%.1f dur=%.1f bend_at=%.2f start=(s %.1f, %.2f m, %.1f deg) %s\n',k, ...
        a.scenario_order,string(a.path_id),a.speed_mps,p.totalLength,a.requested_duration_s,b,i.s,i.ey,rad2deg(i.ePsi),R.v2{k}.label);
end
for p=1:3
    x=R.v2{6+p}; y=R.r5_v{p};
    assert(isequaln(x.scene.row,y.scene.row) && isequaln(x.scene.path,y.scene.path) && isequaln(x.init,y.init), ...
        'PFCS:R6:Preflight','V2 scene %d differs from the R5 validation scene %d.',6+p,p);
    assert(x.scene.row.scenario_order==520+p,'PFCS:R6:Preflight','Unexpected R5 scenario order.');
end
fprintf('PREFLIGHT_OK v2=9 r5_identical=3\n');
end
