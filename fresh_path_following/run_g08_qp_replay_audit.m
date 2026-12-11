function report = run_g08_qp_replay_audit(sourceMat)
%RUN_G08_QP_REPLAY_AUDIT Compatibility entry.
%
% The implementation now lives in analyze_qp_solver_replay. This entry
% preserves the original optional-input, one-output call behavior.

if nargin == 0
    report = analyze_qp_solver_replay();
else
    report = analyze_qp_solver_replay(sourceMat);
end
end
