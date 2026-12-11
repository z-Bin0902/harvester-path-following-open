function report = run_shared_rl_verification()
%RUN_SHARED_RL_VERIFICATION Approved synthetic-only checks in a clean session.
root=fileparts(mfilename('fullpath')); oldPath=path;
pathCleanup=onCleanup(@()path(oldPath)); %#ok<NASGU>
addpath(root,fullfile(root,'src'),fullfile(root,'tests','shared_rl_redesign'));
allowed=fullfile(root,'results','shared_rl_redesign_validation');
if ~isfolder(allowed), mkdir(allowed); end
directory=fullfile(allowed,char("offline_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema',"SHARED_RL_OFFLINE_V1",'kind',"SYNTHETIC_ONLY", ...
    'plant_simulations',0,'real_policy_training',0,'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle("create",allowed,directory,identity);
release=@pfcs_result_lifecycle;
leaseCleanup=onCleanup(@()release("release",allowed,directory,lease)); %#ok<NASGU>
watch=tic; report=identity; report.passed=false; report.exception=""; report.directory=string(directory);
report.test_count=0; report.passed_count=0; report.failed_count=0; report.incomplete_count=0;
try
    protected=protectedSources(fileparts(root));
    report.protected_before=protected;
    report.protected_before_match=all([protected.matches_expected]);
    assert(report.protected_before_match,'SharedRL:Protected','A protected baseline has changed.');
    files=dir(fullfile(root,'src','+shared_rl','*.m'));
    files=[files;dir(fullfile(root,'tests','shared_rl_redesign','*.m')); ...
        dir(fullfile(root,'src','shared_rl_controller_sfun.m')); ...
        dir(fullfile(root,'src','shared_rl_fusion_controller_sfun.m')); ...
        dir(fullfile(root,'run_shared_rl_training.m'));dir(fullfile(root,'run_shared_rl_verification.m'))];
    analysis=struct('file',{},'messages',{}); sources=struct('path',{},'sha256',{});
    snapshot=fullfile(directory,'source_snapshot'); writable(snapshot); mkdir(snapshot);
    for k=1:numel(files)
        source=fullfile(files(k).folder,files(k).name);
        analysis(k)=struct('file',string(source),'messages',checkcode(source,'-id')); %#ok<AGROW>
        sources(k)=struct('path',string(source),'sha256',hashFile(source)); %#ok<AGROW>
        name=sprintf('%02d_%s',k,files(k).name); target=fullfile(snapshot,name);
        writable(target); copyfile(source,target);
    end
    report.source_manifest=sources;
    target=fullfile(directory,'static_analysis.mat'); writable(target); save(target,'analysis');
    suite=matlab.unittest.TestSuite.fromClass(?sharedRlRedesignTest);
    results=run(suite);
    tableResults=table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
        [results.Incomplete].',[results.Duration].', ...
        'VariableNames',{'Test','Passed','Failed','Incomplete','Seconds'});
    target=fullfile(directory,'tests.csv'); writable(target); writetable(tableResults,target);
    target=fullfile(directory,'tests.mat'); writable(target); save(target,'results','tableResults');
    report.test_count=numel(results); report.passed_count=sum([results.Passed]);
    report.failed_count=sum([results.Failed]); report.incomplete_count=sum([results.Incomplete]);
    report.static_message_count=sum(arrayfun(@(x)numel(x.messages),analysis));
    report.protected_after=protectedSources(fileparts(root));
    report.protected_after_match=all([report.protected_after.matches_expected]);
    unchanged=true;
    for k=1:numel(sources), unchanged=unchanged && sources(k).sha256==hashFile(sources(k).path); end
    report.verified_sources_unchanged=unchanged;
    report.passed=all([results.Passed]) && ~any([results.Incomplete]) && ...
        report.protected_after_match && unchanged;
catch exception
    report.exception=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception);
end
report.wall_seconds=toc(watch); report.passed=report.passed && report.wall_seconds<=1800;
report.runtime_integration_verified=false; report.control_performance_verified=false;
report.actor_checkpoint_loaded=false;
target=fullfile(directory,'report.mat'); writable(target); save(target,'report');
target=fullfile(directory,'report.json'); writable(target);
writeText(target,jsonencode(report,'PrettyPrint',true));
target=fullfile(directory,'README.md'); writable(target);
writeText(target,sprintf(['# 共享Actor框架离线验证\n\n通过：%d；测试 %d/%d。\n\n' ...
    '仅合成测量、合成网络、离线梯度和接口测试。Plant轨迹0，真实策略训练0，旧Actor加载0。\n' ...
    '未编译或仿真Simulink模型，未证明闭环接入、实时预算或控制性能。conclusion_allowed=false。\n\n' ...
    '原策略与指定基准指纹核对见report.json；源码快照见source_snapshot。\n'], ...
    report.passed,report.passed_count,report.test_count));
pfcs_result_lifecycle("seal",allowed,directory,lease);
inspection=pfcs_result_lifecycle("inspect",allowed,directory);
assert(inspection.state=="SEALED" && inspection.manifest_verified,'SharedRL:Seal','Result sealing failed.');
fprintf('SHARED_RL_VERIFY passed=%d tests=%d/%d path=%s\n',report.passed,report.passed_count,report.test_count,directory);
    function writable(target)
        pfcs_result_lifecycle("assert_writable",allowed,directory,lease,target);
    end
end
function a=protectedSources(workspace)
rows={
    "fresh_path_following/src/rl_td3_preview_learner.m", "7598f3d625b68288073ad1ddc92f121317f41020ededd2b746eb308d5b1bba07";
    "fresh_path_following/src/rl_td3_preview_observation.m", "1d16e57f23ba01ef0a6e70b0d3b2282558616178a99cdefc0afb6d1dd2b35382";
    "fresh_path_following/src/rl_td3_preview_action.m", "371cf112946002cae9ebe87579a8c227c994b01dac7d5e650c8f688749a53102";
    "fresh_path_following/src/fusion_shared_rl_runtime.m", "d801da6d69d3521d5ed96c4f77ba25066312f2d27cff24de3b6255059b630df6";
    "fresh_path_following/src/fusion_shared_rl_policy.m", "de4815f14605373ca24013b158148a7398357c72a9d6472a28c2e545048e5960";
    "fresh_path_following/src/fusion_mpc_core_step.m", "7323c02a2b75cc6198be16b2e44de396d1dbe806844ca79412d68bd9bd2a3ba2";
    "fresh_path_following/results/rl_td3_preview_training/small_joint_20260914_212745_527/final_state.mat", "d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6";
    "fresh_path_following/results/fusion_shared_rl_straight_comparison/compare_20261003_105656_481/metrics.csv", "e073ad4717d8a39468e4f7a409c6166205ad754e3194e75e9ec22fe6802bb721";
};
a=struct('path',{},'expected',{},'actual',{},'matches_expected',{});
for k=1:size(rows,1)
    file=fullfile(workspace,rows{k,1}); actual=hashFile(file);
    a(k)=struct('path',string(file),'expected',rows{k,2},'actual',actual, ... %#ok<AGROW>
        'matches_expected',actual==rows{k,2});
end
end
function h=hashFile(file)
fid=fopen(file,'rb'); assert(fid>=0,'SharedRL:Read','Cannot read protected file.');
cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
md=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid), md.update(typecast(fread(fid,1048576,'*uint8'),'int8')); end
h=string(lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
function writeText(file,value)
fid=fopen(file,'w','n','UTF-8'); assert(fid>=0,'SharedRL:Write','Cannot write result.');
cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s',value);
end
