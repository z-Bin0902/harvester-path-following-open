function tests = test_pfcs_result_lifecycle
%TEST_PFCS_RESULT_LIFECYCLE Result ownership and sealing regressions.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
projectRoot = fileparts(fileparts(mfilename('fullpath')));
sourceDirectory = fullfile(projectRoot, 'src');
addpath(sourceDirectory);
testCase.TestData.SourceDirectory = sourceDirectory;
end

function teardownOnce(testCase)
rmpath(testCase.TestData.SourceDirectory);
end

function setup(testCase)
testRoot = [tempname(tempdir), '_pfcs_result_lifecycle_test'];
mkdir(testRoot);
testCase.TestData.TestRoot = testRoot;
end

function teardown(testCase)
testRoot = testCase.TestData.TestRoot;
if isfolder(testRoot)
    rmdir(testRoot, 's');
end
end

function testCreateCommitsOpenLifecycleAsFirstContent(testCase)
root = testCase.TestData.TestRoot;
runDirectory = fullfile(root, 'run_create');
[info, lease] = pfcs_result_lifecycle( ...
    "create", root, runDirectory, sampleIdentity());

verifyEqual(testCase, info.state, "OPEN");
verifyTrue(testCase, info.writable);
entries = contentNames(runDirectory);
verifyEqual(testCase, entries, {'run_lifecycle.mat'});
loaded = load(fullfile(runDirectory, 'run_lifecycle.mat'), ...
    'run_lifecycle');
verifyEqual(testCase, loaded.run_lifecycle.state, "OPEN");

target = fullfile(runDirectory, 'future.mat');
writeInfo = pfcs_result_lifecycle("assert_writable", root, ...
    runDirectory, lease, target);
verifyTrue(testCase, writeInfo.writable);
verifyTrue(testCase, pfcs_result_lifecycle( ...
    "release", root, runDirectory, lease));
end

function testResumeValidatesIdentityAndIncrementsCount(testCase)
[root, runDirectory, identity, lease] = createRun(testCase, 'run_resume');
pfcs_result_lifecycle("release", root, runDirectory, lease);

[info, resumedLease] = pfcs_result_lifecycle( ...
    "resume", root, runDirectory, identity);
verifyEqual(testCase, info.lifecycle.resume_count, 1);
verifyGreaterThan(testCase, ...
    strlength(info.lifecycle.last_resumed_utc), 0);
pfcs_result_lifecycle("release", root, runDirectory, resumedLease);
end

function testResumeMismatchMakesNoRunDirectoryWrite(testCase)
[root, runDirectory, identity, lease] = createRun( ...
    testCase, 'run_mismatch');
pfcs_result_lifecycle("release", root, runDirectory, lease);
before = load(fullfile(runDirectory, 'run_lifecycle.mat'), ...
    'run_lifecycle');
changed = identity;
changed.controller_config_hash = repmat('0', 1, 64);

verifyError(testCase, @() resumeDiscardOutputs(root, runDirectory, changed), ...
    'PFCS:ResultLifecycle:IdentityMismatch');
after = load(fullfile(runDirectory, 'run_lifecycle.mat'), ...
    'run_lifecycle');
verifyEqual(testCase, after.run_lifecycle, before.run_lifecycle);
verifyFalse(testCase, isfolder(writerLock(runDirectory)));
end

function testUnmarkedDirectoryIsLegacyReadOnly(testCase)
root = testCase.TestData.TestRoot;
runDirectory = fullfile(root, 'legacy_run');
mkdir(runDirectory);
writeBytes(fullfile(runDirectory, 'legacy.txt'), uint8('legacy'));

info = pfcs_result_lifecycle("inspect", root, runDirectory);
verifyEqual(testCase, info.state, "LEGACY_READ_ONLY");
verifyFalse(testCase, info.writable);
verifyError(testCase, ...
    @() resumeDiscardOutputs(root, runDirectory, sampleIdentity()), ...
    'PFCS:ResultLifecycle:LegacyReadOnly');
verifyFalse(testCase, isfolder(writerLock(runDirectory)));
end

function testExistingWriterLockIsNeverRemoved(testCase)
[root, runDirectory, identity, lease] = createRun(testCase, 'run_locked');
verifyError(testCase, ...
    @() resumeDiscardOutputs(root, runDirectory, identity), ...
    'PFCS:ResultLifecycle:WriterLockExists');
verifyTrue(testCase, isfolder(writerLock(runDirectory)));
pfcs_result_lifecycle("release", root, runDirectory, lease);

mkdir(writerLock(runDirectory));
verifyError(testCase, ...
    @() resumeDiscardOutputs(root, runDirectory, identity), ...
    'PFCS:ResultLifecycle:WriterLockExists');
verifyTrue(testCase, isfolder(writerLock(runDirectory)));
rmdir(writerLock(runDirectory));
end

function testOnlyOwnedEmptyLockCanBeReleased(testCase)
[root, runDirectory, ~, lease] = createRun(testCase, 'run_lock_owner');
forged = lease;
forged.owner_token = "forged-token";
verifyError(testCase, @() pfcs_result_lifecycle( ...
    "release", root, runDirectory, forged), ...
    'PFCS:ResultLifecycle:WriterLeaseNotOwned');
verifyTrue(testCase, isfolder(writerLock(runDirectory)));

marker = fullfile(writerLock(runDirectory), 'unexpected-entry.txt');
writeBytes(marker, uint8('do-not-delete'));
verifyError(testCase, @() pfcs_result_lifecycle( ...
    "release", root, runDirectory, lease), ...
    'PFCS:ResultLifecycle:WriterLockNotEmpty');
verifyTrue(testCase, isfile(marker));
delete(marker);
verifyTrue(testCase, pfcs_result_lifecycle( ...
    "release", root, runDirectory, lease));
end

function testReplacedLockIsNotTreatedAsOwned(testCase)
[root, runDirectory, ~, lease] = createRun(testCase, 'run_replaced_lock');
lockDirectory = writerLock(runDirectory);
rmdir(lockDirectory);
mkdir(lockDirectory);

verifyError(testCase, @() pfcs_result_lifecycle( ...
    "assert_writable", root, runDirectory, lease, ...
    fullfile(runDirectory, 'must_not_write.mat')), ...
    'PFCS:ResultLifecycle:WriterLockReplaced');
verifyTrue(testCase, isfolder(lockDirectory));
verifyError(testCase, @() pfcs_result_lifecycle( ...
    "release", root, runDirectory, lease), ...
    'PFCS:ResultLifecycle:WriterLeaseNotOwned');
verifyTrue(testCase, isfolder(lockDirectory));
rmdir(lockDirectory);
end

function testSealRecordsContentAndRejectsFurtherWrites(testCase)
[root, runDirectory, ~, lease] = createRun(testCase, 'run_seal');
payload = fullfile(runDirectory, 'nested', 'payload.bin');
pfcs_result_lifecycle("assert_writable", root, runDirectory, ...
    lease, payload);
writeBytes(payload, uint8('abc'));

sealed = pfcs_result_lifecycle("seal", root, runDirectory, lease);
verifyEqual(testCase, sealed.state, "SEALED");
verifyEqual(testCase, sealed.manifest_file_count, 1);
verifyEqual(testCase, sealed.lifecycle.manifest.relative_path, ...
    "nested/payload.bin");
verifyEqual(testCase, sealed.lifecycle.manifest.bytes, 3);
verifyEqual(testCase, sealed.lifecycle.manifest.sha256, ...
    "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
verifyFalse(testCase, isfolder(writerLock(runDirectory)));

inspected = pfcs_result_lifecycle("inspect", root, runDirectory);
verifyTrue(testCase, inspected.manifest_verified);
verifyError(testCase, @() pfcs_result_lifecycle( ...
    "assert_writable", root, runDirectory, lease, ...
    fullfile(runDirectory, 'late.mat')), ...
    'PFCS:ResultLifecycle:SealedReadOnly');
verifyError(testCase, @() resumeDiscardOutputs( ...
    root, runDirectory, sampleIdentity()), ...
    'PFCS:ResultLifecycle:SealedReadOnly');
end

function testInspectDetectsChangeAfterSeal(testCase)
[root, runDirectory, ~, lease] = createRun(testCase, 'run_tamper');
payload = fullfile(runDirectory, 'payload.bin');
pfcs_result_lifecycle("assert_writable", root, runDirectory, lease, payload);
writeBytes(payload, uint8('before'));
pfcs_result_lifecycle("seal", root, runDirectory, lease);

writeBytes(payload, uint8('tamper'));
info = pfcs_result_lifecycle("inspect", root, runDirectory);
verifyFalse(testCase, info.manifest_verified);
verifyEqual(testCase, info.integrity_status, "MISMATCH");
end

function testPathsCannotEscapeAllowedScopes(testCase)
root = testCase.TestData.TestRoot;
outside = [tempname(tempdir), '_outside_run'];
verifyError(testCase, @() createDiscardOutputs( ...
    root, outside, sampleIdentity()), ...
    'PFCS:ResultLifecycle:PathOutsideRoot');

[~, runDirectory, ~, lease] = createRun(testCase, 'run_containment');
verifyError(testCase, @() pfcs_result_lifecycle( ...
    "assert_writable", root, runDirectory, lease, ...
    fullfile(root, 'sibling.mat')), ...
    'PFCS:ResultLifecycle:TargetOutsideRun');
pfcs_result_lifecycle("release", root, runDirectory, lease);
end

function testLifecycleFileIsReserved(testCase)
[root, runDirectory, ~, lease] = createRun(testCase, 'run_reserved');
verifyError(testCase, @() pfcs_result_lifecycle( ...
    "assert_writable", root, runDirectory, lease, ...
    fullfile(runDirectory, 'run_lifecycle.mat')), ...
    'PFCS:ResultLifecycle:LifecycleTargetReserved');
pfcs_result_lifecycle("release", root, runDirectory, lease);
end

function testUnsafeStoredManifestPathIsRejected(testCase)
[root, runDirectory, ~, lease] = createRun(testCase, 'run_bad_manifest');
pfcs_result_lifecycle("release", root, runDirectory, lease);
lifecyclePath = fullfile(runDirectory, 'run_lifecycle.mat');
loaded = load(lifecyclePath, 'run_lifecycle');
run_lifecycle = loaded.run_lifecycle; %#ok<NASGU>
run_lifecycle.manifest = struct( ...
    'relative_path', "..", ...
    'bytes', 0, ...
    'sha256', ...
    "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
run_lifecycle.manifest_file_count = 1;
save(lifecyclePath, 'run_lifecycle', '-mat');

verifyError(testCase, @() pfcs_result_lifecycle( ...
    "inspect", root, runDirectory), ...
    'PFCS:ResultLifecycle:MalformedLifecycle');
end

function [root, runDirectory, identity, lease] = createRun(testCase, name)
root = testCase.TestData.TestRoot;
runDirectory = fullfile(root, name);
identity = sampleIdentity();
[~, lease] = pfcs_result_lifecycle( ...
    "create", root, runDirectory, identity);
end

function identity = sampleIdentity()
identity = struct();
identity.study = "FIXED_MPC_CHARACTERIZATION";
identity.controller_config_hash = ...
    "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
identity.design_hash = ...
    "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789";
end

function resumeDiscardOutputs(root, runDirectory, identity)
[~, lease] = pfcs_result_lifecycle("resume", root, runDirectory, identity);
pfcs_result_lifecycle("release", root, runDirectory, lease);
end

function createDiscardOutputs(root, runDirectory, identity)
[~, lease] = pfcs_result_lifecycle("create", root, runDirectory, identity);
pfcs_result_lifecycle("release", root, runDirectory, lease);
end

function writeBytes(pathValue, bytes)
parent = fileparts(pathValue);
if ~isfolder(parent)
    mkdir(parent);
end
[fid, message] = fopen(pathValue, 'wb');
if fid < 0
    error('PFCS:Test:WriteFailed', 'Cannot write test file: %s', message);
end
cleanup = onCleanup(@() fclose(fid));
fwrite(fid, bytes, 'uint8');
clear cleanup;
end

function names = contentNames(folder)
entries = dir(fullfile(folder, '*'));
entries = entries(~ismember({entries.name}, {'.', '..'}));
names = sort({entries.name});
end

function pathValue = writerLock(runDirectory)
[parent, name, extension] = fileparts(runDirectory);
pathValue = fullfile(parent, [name, extension, '.writer.lock']);
end
