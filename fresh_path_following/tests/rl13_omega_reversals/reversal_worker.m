function reversal_worker(root,out,worker)
% Use the same four controller entry points as the frozen double-Omega study.
addpath(fullfile(root,'tests','rl13_omega_focus'));
base=fullfile(root,'results','rl13_omega_focus_20261128','candidate.mat');
omega_worker(root,out,worker,base);
end
