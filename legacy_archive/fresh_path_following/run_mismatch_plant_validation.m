function report=run_mismatch_plant_validation()
%RUN_MISMATCH_PLANT_VALIDATION Unit checks and 12 bounded three-second runs.
% The 300->301 kg / 100 N fixture is NOT an adopted experiment setting.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
resultRoot=fullfile(root,'results','mismatch_plant_validation');
if ~isfolder(resultRoot),mkdir(resultRoot);end
directory=fullfile(resultRoot,"interface_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
changed=["src/plant_fixed_parameter_mismatch.m";"src/plant_time_varying_mismatch.m"; ...
    "src/plant_time_varying_disturbed_mismatch.m";"src/pfcs_mismatch_plant.m";"src/pfcs_mismatch_plant_bind.m"; ...
    "src/fixed_mpc_scenario_runner.m";"src/mhe_mpc_scenario_runner.m";"src/rl_td3_scenario_runner.m"; ...
    "tests/mismatchPlantTest.m";"tests/mismatchPlantIntegrationTest.m";"run_mismatch_plant_validation.m"];
protected=["src/plant_known_18state_sfun.m";"src/pfcs_mass_properties.m"; ...
    "src/controller_core_step.m";"src/anmpc_core_step.m";"src/mhe_joint_solve.m";"src/mhe_joint_config.m"; ...
    "src/controller_config.m";"src/anmpc_config.m";"src/rl_td3_preview_controller_sfun.m"; ...
    "src/rl_td3_preview_learner.m";"init_pfcs18_params.m"; ...
    "results/rl_td3_preview_training/small_joint_20260914_212745_527/final_state.mat"];
before=hashes(root,protected);
declaration=struct('changed_sources',hashes(root,changed),'protected_sources',before, ...
    'purpose',"PLANT_INTERFACE_VERIFICATION_NOT_TRACKING_EXPERIMENT",'conclusion_allowed',false, ...
    'fixture_payload_kg',[300,301],'fixture_force_n',100,'fixture_duration_s',3, ...
    'maximum_closed_loops',12,'training_runs',0,'stop_on_first_failed_integration_check',true);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,declaration);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
oldOutput=getenv('PFCS_MISMATCH_VALIDATION_OUTPUT');
restore=onCleanup(@()setenv('PFCS_MISMATCH_VALIDATION_OUTPUT',oldOutput));
setenv('PFCS_MISMATCH_VALIDATION_OUTPUT',char(directory));
save(fullfile(directory,'declaration.mat'),'declaration');
fprintf('MISMATCH_VALIDATION_DIRECTORY=%s\n',directory);
report=struct('directory',string(directory),'conclusion_allowed',false,'training_runs',0);
try
    issues=cell(numel(changed),1);
    for k=1:numel(changed),issues{k}=checkcode(fullfile(root,changed(k)),'-id');end
    report.static_checks=issues;
    save(fullfile(directory,'static_checks.mat'),'issues','changed');
    assert(all(cellfun(@isempty,issues)),'Static checks must be clear before simulation.');
    unit=runtests(fullfile(root,'tests','mismatchPlantTest.m'));
    save(fullfile(directory,'unit_tests.mat'),'unit');
    assert(all([unit.Passed]),'Unit checks failed; no integration run will start.');
    suite=testsuite(fullfile(root,'tests','mismatchPlantIntegrationTest.m'));
    integration=[];
    for k=1:numel(suite)
        result=run(suite(k)); integration=[integration,result]; %#ok<AGROW>
        save(fullfile(directory,'integration_tests.mat'),'integration');
        assert(all([result.Passed]),'Integration failed; preserve evidence and stop.');
    end
    after=hashes(root,protected); assert(isequal(before,after));
    report.unit_passed=sum([unit.Passed]); report.integration_passed=sum([integration.Passed]);
    report.protected_sources_unchanged=true;
    report.formal_scenario_values_selected=false;
    save(fullfile(directory,'report.mat'),'report','declaration');
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);
    fprintf('MISMATCH_INTERFACE_COMPLETE unit=%d integration=%d\n',report.unit_passed,report.integration_passed);
catch err
    failure=string(getReport(err,'extended','hyperlinks','off'));
    save(fullfile(directory,'stopped.mat'),'report','failure');
    pfcs_result_lifecycle('seal',resultRoot,directory,lease); rethrow(err);
end
end

function t=hashes(root,paths)
digest=strings(size(paths));
for k=1:numel(paths)
    f=fopen(fullfile(root,paths(k)),'rb'); assert(f>=0); closeFile=onCleanup(@()fclose(f));
    h=java.security.MessageDigest.getInstance('SHA-256'); h.update(fread(f,inf,'*uint8'));
    digest(k)=string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[]))); clear closeFile;
end
t=table(paths,digest,'VariableNames',{'path','sha256'});
end
