function verify_saved_policy(root,out)
% Load the published policy in a fresh MATLAB process and replay frozen test actions.
base=load(fullfile(root,'results','dense_preview_90','training','candidate.mat'),'policy');
s=load(fullfile(out,'candidate.mat'),'policy','actor');
assert(isequaln(s.policy.cfg,base.policy.cfg) && ~s.policy.UseExplorationPolicy);
assert(isequal(s.policy.cfg.preview_times_s,(1:13)/5));
folders=dir(fullfile(out,'fresh','*','*_trained'));
n=0;maxError=0;mirrorError=0;
mirror=-ones(22,1,'single');mirror(3)=1;
for i=1:numel(folders)
    q=readmatrix(fullfile(folders(i).folder,folders(i).name,'trace.csv'));
    good=q(:,26)>.5;
    x=single(q(good,2:23)');a=q(good,24)';
    native=double(extractdata(predict(s.policy.actor,dlarray(x,'CB'))));
    exported=double(extractdata(predict(s.actor,dlarray(x,'CB'))));
    reflected=double(extractdata(predict(s.actor,dlarray(x.*mirror,'CB'))));
    assert(isequal(native,exported));
    maxError=max(maxError,max(abs(a-native)));
    mirrorError=max(mirrorError,max(abs(native+reflected)));
    n=n+numel(a);
end
assert(numel(folders)==36 && n>0 && maxError<2e-6 && mirrorError<2e-6);
r=struct('frozen',true,'cfg_identical_to_r06',true,'trajectories',numel(folders),'actions',n, ...
         'max_normalized_action_error',maxError,'max_mirror_action_error',mirrorError);
fid=fopen(fullfile(out,'export_verification.json'),'w');
assert(fid>=0);finish=onCleanup(@()fclose(fid));fwrite(fid,jsonencode(r));
end
