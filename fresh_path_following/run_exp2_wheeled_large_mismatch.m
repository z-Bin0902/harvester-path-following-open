function run_exp2_wheeled_large_mismatch(out)
% One-command reproduction. E2 and E3 share the same paired simulations.
root=setup_adaptive_shared();
if nargin<1,out=fullfile(root,'results','adaptive_shared_v1');end
run_registered_shared(["GJ","large"],out);
shared_report(root,out,2);
end
