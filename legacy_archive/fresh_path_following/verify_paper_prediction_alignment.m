function report = verify_paper_prediction_alignment()
%VERIFY_PAPER_PREDICTION_ALIGNMENT Bounded unit/regression evidence, no Plant run.
root = fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'));
outDir = fullfile(root,'results','paper_prediction_alignment', ...
    ['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(outDir);
report = struct('scope',"UNIT_AND_INDEPENDENCE_ONLY", ...
    'conclusion_allowed',false,'output_dir',string(outDir));
protected = [dir(fullfile(root,'pfcs_*.m'));dir(fullfile(root,'init_pfcs18_params.m')); ...
    dir(fullfile(root,'src','mhe_*.m'));dir(fullfile(root,'src','sensor_*.m')); ...
    dir(fullfile(root,'src','reference_*.m'))];
before = hashFiles(protected);
a = runtests(fullfile(root,'tests','paperPredictionAlignmentTest.m'));
b = runtests(fullfile(root,'tests','anmpcIndependentControllerTest.m'));
results = [a(:);b(:)];
testTable = table(string({results.Name}).',[results.Passed].', ...
    [results.Failed].',[results.Incomplete].',[results.Duration].', ...
    'VariableNames',{'Name','Passed','Failed','Incomplete','Duration'});
writetable(testTable,fullfile(outDir,'test_results.csv'));
report.test_count = numel(results);
report.passed_count = nnz([results.Passed]);
report.all_passed = all([results.Passed]);
report.protected_files_unchanged = isequal(before,hashFiles(protected));
report.fixed_fingerprint = pfcs_controller_config_fingerprint(controller_config());
report.adaptive_fingerprint = pfcs_controller_config_fingerprint(anmpc_config());
report.same_configuration = report.fixed_fingerprint.controller_config_hash == ...
    report.adaptive_fingerprint.controller_config_hash;
source = [dir(fullfile(root,'src','controller_*.m')); ...
    dir(fullfile(root,'src','anmpc_*.m')); ...
    dir(fullfile(root,'src','pfcs_controller_config_fingerprint.m'))];
report.source_hashes = hashFiles(source);
report.protected_hashes = before;
save(fullfile(outDir,'report.mat'),'report','testTable');
writetable(report.source_hashes,fullfile(outDir,'source_hashes.csv'));
writetable(before,fullfile(outDir,'protected_hashes.csv'));
fprintf('RESULT_DIR=%s\nTESTS=%d PASSED=%d PROTECTED=%d SAME_CONFIG=%d\n', ...
    outDir,report.test_count,report.passed_count, ...
    report.protected_files_unchanged,report.same_configuration);
assert(report.all_passed && report.protected_files_unchanged && ...
    report.same_configuration,'PFCS:PaperAlignment:Validation','Validation failed; preserve evidence.');
end

function hashes = hashFiles(files)
paths = strings(numel(files),1); sha256 = paths;
for k = 1:numel(files)
    paths(k) = string(fullfile(files(k).folder,files(k).name));
    bytes = unicode2native(fileread(paths(k)),'UTF-8');
    md = java.security.MessageDigest.getInstance('SHA-256');
    md.update(typecast(uint8(bytes),'int8'));
    sha256(k) = lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
hashes = table(paths,sha256);
end
