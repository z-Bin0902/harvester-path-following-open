function report = run_g09a_identifiability()
%RUN_G09A_IDENTIFIABILITY Compatibility entry.
%
% The implementation now lives in analyze_parameter_identifiability. This
% entry preserves the original zero-input, one-output call behavior.

report = analyze_parameter_identifiability();
end
