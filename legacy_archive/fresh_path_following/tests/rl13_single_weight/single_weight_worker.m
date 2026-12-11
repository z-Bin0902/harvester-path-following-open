function single_weight_worker(root,out,worker)
% The force generator, evaluation runner, vehicle and steering limits are
% identical to the paired speed-fluctuation study. Jobs specify a frozen actor.
addpath(fullfile(root,'tests','rl13_speed_fluctuation'), ...
        fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'));
checkpoint=fullfile(root,'results','rl13_omega_focus_20261128','candidate.mat');
wave_native_worker(root,out,worker,checkpoint);
end
