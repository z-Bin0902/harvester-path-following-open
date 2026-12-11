function report = run_fixed_mpc_characterization(resumeDir)
%RUN_FIXED_MPC_CHARACTERIZATION Compatibility entry for the Fixed-MPC characterization sweep.

if nargin < 1
    report = run_fixed_mpc_characterization_sweep();
else
    report = run_fixed_mpc_characterization_sweep(resumeDir);
end
end
