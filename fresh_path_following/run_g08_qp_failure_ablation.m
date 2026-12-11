function report = run_g08_qp_failure_ablation(sourceMat, replayMat)
%RUN_G08_QP_FAILURE_ABLATION Compatibility entry.
%
% The implementation now lives in analyze_qp_failure_ablation. This entry
% preserves the original two-input, one-output call and missing-input errors.

if nargin == 0
    report = analyze_qp_failure_ablation();
elseif nargin == 1
    report = analyze_qp_failure_ablation(sourceMat);
else
    report = analyze_qp_failure_ablation(sourceMat, replayMat);
end
end
