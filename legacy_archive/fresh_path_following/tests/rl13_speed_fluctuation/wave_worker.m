function wave_worker(root,out,worker)
% Use the frozen policy and the isolated native runners with a plant-only Fx port.
addpath(fullfile(out,'runtime'));
checkpoint=fullfile(root,'results','rl13_omega_focus_20261128','candidate.mat');
wave_native_worker(root,out,worker,checkpoint);
end
