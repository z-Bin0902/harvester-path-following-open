function run_exp1_coldstart_safety(out)
% One-command reproduction. E2 and E3 share the same paired simulations.
root=setup_adaptive_shared();
if nargin<1,out=fullfile(root,'results','adaptive_shared_v1');end
run_registered_shared("E1",out);
shared_report(root,out,1);
end
