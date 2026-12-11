function varargout = pfcs_result_lifecycle(action, varargin)
%PFCS_RESULT_LIFECYCLE Fail-closed ownership and sealing for result trees.
%   [INFO, LEASE] = PFCS_RESULT_LIFECYCLE("create", ALLOWEDROOT,
%   RUNDIR, IDENTITY) creates a new managed run directory. The first file
%   committed inside RUNDIR is run_lifecycle.mat and its state is OPEN.
%
%   [INFO, LEASE] = PFCS_RESULT_LIFECYCLE("resume", ALLOWEDROOT,
%   RUNDIR, EXPECTEDIDENTITY) validates an existing OPEN lifecycle and its
%   identity before making any write inside RUNDIR. A second validation is
%   performed after acquiring the exclusive sibling writer lock.
%
%   INFO = PFCS_RESULT_LIFECYCLE("assert_writable", ALLOWEDROOT,
%   RUNDIR, LEASE, TARGET) rejects writes outside RUNDIR, writes to the
%   lifecycle file, writes without the owning lease, and all writes after
%   sealing. Call this before every result-tree write.
%
%   INFO = PFCS_RESULT_LIFECYCLE("seal", ALLOWEDROOT, RUNDIR, LEASE)
%   records every content file by relative path, byte count and SHA-256,
%   atomically changes OPEN to SEALED, then releases the owned empty lock.
%
%   INFO = PFCS_RESULT_LIFECYCLE("inspect", ALLOWEDROOT, RUNDIR) is
%   read-only. Unmarked existing directories are classified as
%   LEGACY_READ_ONLY. For a SEALED directory it also verifies the stored
%   manifest against current content.
%
%   RELEASED = PFCS_RESULT_LIFECYCLE("release", ALLOWEDROOT, RUNDIR,
%   LEASE) releases an OPEN writer lock during failure cleanup. It only
%   removes an empty lock owned by this MATLAB process. A missing lock after
%   a prior successful release is an idempotent no-op. Existing unowned,
%   stale, or nonempty locks are never removed.
%
%   The exclusive lock is the empty sibling directory
%   <run-name>.writer.lock. Ownership is deliberately process-local; after
%   MATLAB exits or this function is cleared, a remaining lock is stale and
%   must be handled by an explicitly approved recovery operation.

action = normalizeAction(action);
switch action
    case "create"
        requireArgumentCount(action, varargin, 3);
        requireOutputCount(action, nargout, 2);
        [info, lease] = createOpen(varargin{1}, varargin{2}, varargin{3});
        varargout = {info, lease};
    case "resume"
        requireArgumentCount(action, varargin, 3);
        requireOutputCount(action, nargout, 2);
        [info, lease] = resumeOpen(varargin{1}, varargin{2}, varargin{3});
        varargout = {info, lease};
    case "assert_writable"
        requireArgumentCount(action, varargin, 4);
        info = assertWritable(varargin{1}, varargin{2}, varargin{3}, ...
            varargin{4});
        if nargout > 0
            varargout = {info};
        end
    case "seal"
        requireArgumentCount(action, varargin, 3);
        info = sealRun(varargin{1}, varargin{2}, varargin{3});
        if nargout > 0
            varargout = {info};
        end
    case "inspect"
        requireArgumentCount(action, varargin, 2);
        info = inspectRun(varargin{1}, varargin{2});
        if nargout > 0
            varargout = {info};
        end
    case "release"
        requireArgumentCount(action, varargin, 3);
        released = releaseWriter(varargin{1}, varargin{2}, varargin{3});
        if nargout > 0
            varargout = {released};
        end
    otherwise
        error('PFCS:ResultLifecycle:UnknownAction', ...
            'Unknown result-lifecycle action "%s".', action);
end
end

function [info, lease] = createOpen(allowedRoot, runDirectory, identity)
[rootPath, runPath] = resolveManagedPaths(allowedRoot, runDirectory);
identity = normalizeIdentity(identity, 'identity');
if isfolder(runPath) || isfile(runPath)
    error('PFCS:ResultLifecycle:RunDirectoryExists', ...
        'A managed run can only be created at a new path: %s', runPath);
end

lease = acquireWriter(rootPath, runPath);
runCreated = false;
runInstanceId = "";
try
    validateOwnedLease(rootPath, runPath, lease);
    createDirectoryAtomic(runPath, ...
        'PFCS:ResultLifecycle:RunDirectoryCreateFailed', ...
        'run directory');
    runInstanceId = filesystemInstanceIdentity(runPath, 'run directory');
    runCreated = true;
    lifecycle = newOpenLifecycle(rootPath, runPath, identity);
    validateOwnedLease(rootPath, runPath, lease);
    writeLifecycleAtomic(runPath, lifecycle, false);
    info = managedInfo(rootPath, runPath, lifecycle, false);
    info.writable = true;
    info.writer_owned_by_this_process = true;
catch exception
    if runCreated
        removeDirectoryOnlyIfEmpty(runPath, runInstanceId);
    end
    releaseWriterQuietly(rootPath, runPath, lease);
    rethrow(exception);
end
end

function [info, lease] = resumeOpen(allowedRoot, runDirectory, expected)
[rootPath, runPath] = resolveManagedPaths(allowedRoot, runDirectory);
expected = normalizeIdentity(expected, 'expectedIdentity');
requireExistingRunDirectory(runPath);

% This preflight occurs before acquiring a lock and, critically, before any
% write inside the existing run directory.
preflight = readLifecycle(rootPath, runPath, true);
requireOpen(preflight);
requireMatchingIdentity(preflight.identity, expected);

lease = acquireWriter(rootPath, runPath);
try
    validateOwnedLease(rootPath, runPath, lease);
    % Close the read/lock race without writing: another cooperating process
    % could have sealed the run between preflight and lock acquisition.
    lifecycle = readLifecycle(rootPath, runPath, true);
    requireOpen(lifecycle);
    requireMatchingIdentity(lifecycle.identity, expected);
    validateOwnedLease(rootPath, runPath, lease);
    lifecycle.resume_count = lifecycle.resume_count + 1;
    lifecycle.last_resumed_utc = utcTimestamp();
    lifecycle.updated_utc = lifecycle.last_resumed_utc;
    writeLifecycleAtomic(runPath, lifecycle, true);
    info = managedInfo(rootPath, runPath, lifecycle, false);
    info.writable = true;
    info.writer_owned_by_this_process = true;
catch exception
    releaseWriterQuietly(rootPath, runPath, lease);
    rethrow(exception);
end
end

function info = assertWritable(allowedRoot, runDirectory, lease, target)
[rootPath, runPath] = resolveManagedPaths(allowedRoot, runDirectory);
requireExistingRunDirectory(runPath);
lifecycle = readLifecycle(rootPath, runPath, true);
requireOpen(lifecycle);
validateOwnedLease(rootPath, runPath, lease);

targetPath = canonicalPath(target, 'target');
if ~isStrictlyInside(targetPath, runPath)
    error('PFCS:ResultLifecycle:TargetOutsideRun', ...
        'The write target must be strictly inside the managed run: %s', ...
        targetPath);
end
lifecyclePath = canonicalPath(fullfile(runPath, lifecycleFileName()), ...
    'lifecycle path');
if pathsEqual(targetPath, lifecyclePath)
    error('PFCS:ResultLifecycle:LifecycleTargetReserved', ...
        'Only pfcs_result_lifecycle may write %s.', lifecyclePath);
end

info = managedInfo(rootPath, runPath, lifecycle, false);
info.writable = true;
info.writer_owned_by_this_process = true;
info.validated_target = string(targetPath);
end

function info = sealRun(allowedRoot, runDirectory, lease)
[rootPath, runPath] = resolveManagedPaths(allowedRoot, runDirectory);
requireExistingRunDirectory(runPath);
lifecycle = readLifecycle(rootPath, runPath, true);
requireOpen(lifecycle);
validateOwnedLease(rootPath, runPath, lease);

manifest = buildContentManifest(runPath);
validateOwnedLease(rootPath, runPath, lease);
lifecycle.state = "SEALED";
lifecycle.manifest = manifest;
lifecycle.manifest_file_count = numel(manifest);
if isempty(manifest)
    lifecycle.manifest_total_bytes = 0;
else
    lifecycle.manifest_total_bytes = sum([manifest.bytes]);
end
lifecycle.content_tree_sha256 = manifestSha256(manifest);
lifecycle.sealed_utc = utcTimestamp();
lifecycle.updated_utc = lifecycle.sealed_utc;
writeLifecycleAtomic(runPath, lifecycle, true);

% The state transition is committed before lock release. If an unexpected
% nonempty lock prevents release, the run remains safely SEALED and the
% lock remains untouched for explicit diagnosis.
releaseWriter(rootPath, runPath, lease);
info = managedInfo(rootPath, runPath, lifecycle, false);
info.manifest_verified = true;
info.integrity_status = "MATCH";
end

function info = inspectRun(allowedRoot, runDirectory)
[rootPath, runPath] = resolveManagedPaths(allowedRoot, runDirectory);
lockPath = writerLockPath(runPath);
if ~isfolder(runPath) && ~isfile(runPath)
    info = baseInfo(rootPath, runPath);
    info.classification = "MISSING";
    info.state = "MISSING";
    info.writer_lock_present = pathExists(lockPath);
    if info.writer_lock_present
        info.integrity_status = "MISSING_WITH_WRITER_LOCK";
    end
    return;
end
requireExistingRunDirectory(runPath);

lifecyclePath = fullfile(runPath, lifecycleFileName());
if ~isfile(lifecyclePath)
    info = baseInfo(rootPath, runPath);
    info.classification = "LEGACY_UNMARKED_READ_ONLY";
    info.state = "LEGACY_READ_ONLY";
    info.writer_lock_present = pathExists(lockPath);
    info.integrity_status = "NOT_MANAGED";
    return;
end

lifecycle = readLifecycle(rootPath, runPath, false);
info = managedInfo(rootPath, runPath, lifecycle, true);
end

function released = releaseWriter(allowedRoot, runDirectory, lease)
[rootPath, runPath] = resolveManagedPaths(allowedRoot, runDirectory);
released = releaseOwnedLock(rootPath, runPath, lease);
end

function lifecycle = newOpenLifecycle(rootPath, runPath, identity)
nowUtc = utcTimestamp();
lifecycle = struct();
lifecycle.schema_version = "PFCS_RESULT_LIFECYCLE_V1";
lifecycle.state = "OPEN";
lifecycle.relative_run_path = string(relativePath(rootPath, runPath));
lifecycle.created_utc = nowUtc;
lifecycle.updated_utc = nowUtc;
lifecycle.last_resumed_utc = "";
lifecycle.sealed_utc = "";
lifecycle.resume_count = 0;
lifecycle.identity = identity;
lifecycle.manifest_schema_version = "PFCS_RESULT_MANIFEST_V1";
lifecycle.manifest = emptyManifest();
lifecycle.manifest_file_count = 0;
lifecycle.manifest_total_bytes = 0;
lifecycle.content_tree_sha256 = "";
end

function info = managedInfo(rootPath, runPath, lifecycle, verifyManifest)
info = baseInfo(rootPath, runPath);
info.classification = "MANAGED";
info.state = lifecycle.state;
info.writer_lock_present = pathExists(writerLockPath(runPath));
info.resumable = lifecycle.state == "OPEN" && ...
    ~info.writer_lock_present;
info.lifecycle = lifecycle;
info.manifest_file_count = lifecycle.manifest_file_count;
info.manifest_total_bytes = lifecycle.manifest_total_bytes;
info.content_tree_sha256 = lifecycle.content_tree_sha256;
if lifecycle.state == "OPEN"
    info.integrity_status = "OPEN_NOT_YET_SEALED";
elseif verifyManifest
    current = buildContentManifest(runPath);
    currentHash = manifestSha256(current);
    sameManifest = isequaln(current, lifecycle.manifest);
    sameHash = currentHash == lifecycle.content_tree_sha256;
    info.manifest_verified = sameManifest && sameHash;
    if info.manifest_verified
        info.integrity_status = "MATCH";
    else
        info.integrity_status = "MISMATCH";
    end
else
    info.integrity_status = "NOT_RECOMPUTED";
end
end

function info = baseInfo(rootPath, runPath)
info = struct();
info.schema_version = "PFCS_RESULT_LIFECYCLE_INSPECTION_V1";
info.classification = "";
info.state = "";
info.allowed_root = string(rootPath);
info.run_directory = string(runPath);
info.lifecycle_file = string(fullfile(runPath, lifecycleFileName()));
info.writer_lock = string(writerLockPath(runPath));
info.writer_lock_present = false;
info.writer_owned_by_this_process = false;
info.writable = false;
info.resumable = false;
info.manifest_verified = false;
info.integrity_status = "NOT_APPLICABLE";
info.manifest_file_count = 0;
info.manifest_total_bytes = 0;
info.content_tree_sha256 = "";
info.lifecycle = struct();
end

function lifecycle = readLifecycle(rootPath, runPath, legacyIsError)
lifecyclePath = fullfile(runPath, lifecycleFileName());
if ~isfile(lifecyclePath)
    if legacyIsError
        error('PFCS:ResultLifecycle:LegacyReadOnly', ...
            ['The directory has no run_lifecycle.mat and is therefore ' ...
             'legacy read-only: %s'], runPath);
    end
    lifecycle = struct();
    return;
end
try
    loaded = load(lifecyclePath, 'run_lifecycle');
catch exception
    wrapped = MException('PFCS:ResultLifecycle:MalformedLifecycle', ...
        'Cannot load lifecycle file %s.', lifecyclePath);
    wrapped = addCause(wrapped, exception);
    throw(wrapped);
end
if ~isfield(loaded, 'run_lifecycle')
    error('PFCS:ResultLifecycle:MalformedLifecycle', ...
        '%s does not contain variable run_lifecycle.', lifecyclePath);
end
lifecycle = loaded.run_lifecycle;
validateLifecycle(lifecycle, rootPath, runPath);
end

function validateLifecycle(lifecycle, rootPath, runPath)
required = {'schema_version', 'state', 'relative_run_path', ...
    'created_utc', 'updated_utc', 'last_resumed_utc', 'sealed_utc', ...
    'resume_count', 'identity', 'manifest_schema_version', 'manifest', ...
    'manifest_file_count', 'manifest_total_bytes', ...
    'content_tree_sha256'};
if ~isstruct(lifecycle) || ~isscalar(lifecycle)
    malformed('run_lifecycle must be a scalar struct.');
end
for i = 1:numel(required)
    if ~isfield(lifecycle, required{i})
        malformed('run_lifecycle is missing field "%s".', required{i});
    end
end
if scalarText(lifecycle.schema_version, 'schema_version') ~= ...
        "PFCS_RESULT_LIFECYCLE_V1"
    malformed('Unsupported lifecycle schema version.');
end
state = scalarText(lifecycle.state, 'state');
if ~any(state == ["OPEN", "SEALED"])
    malformed('Lifecycle state must be OPEN or SEALED.');
end
storedRelative = scalarText(lifecycle.relative_run_path, ...
    'relative_run_path');
expectedRelative = string(relativePath(rootPath, runPath));
if storedRelative ~= expectedRelative
    malformed('Lifecycle path does not match its managed directory.');
end
scalarText(lifecycle.created_utc, 'created_utc');
scalarText(lifecycle.updated_utc, 'updated_utc');
scalarText(lifecycle.last_resumed_utc, 'last_resumed_utc');
scalarText(lifecycle.sealed_utc, 'sealed_utc');
if ~isnumeric(lifecycle.resume_count) || ...
        ~isscalar(lifecycle.resume_count) || ...
        ~isfinite(lifecycle.resume_count) || lifecycle.resume_count < 0 || ...
        lifecycle.resume_count ~= floor(lifecycle.resume_count)
    malformed('resume_count must be a nonnegative integer scalar.');
end
normalizeIdentity(lifecycle.identity, 'lifecycle.identity');
if scalarText(lifecycle.manifest_schema_version, ...
        'manifest_schema_version') ~= "PFCS_RESULT_MANIFEST_V1"
    malformed('Unsupported manifest schema version.');
end
validateManifest(lifecycle.manifest);
if ~isNonnegativeInteger(lifecycle.manifest_file_count) || ...
        lifecycle.manifest_file_count ~= numel(lifecycle.manifest)
    malformed('manifest_file_count does not match the manifest.');
end
if ~isNonnegativeInteger(lifecycle.manifest_total_bytes)
    malformed('manifest_total_bytes must be a nonnegative integer.');
end
if isempty(lifecycle.manifest)
    actualBytes = 0;
else
    actualBytes = sum([lifecycle.manifest.bytes]);
end
if lifecycle.manifest_total_bytes ~= actualBytes
    malformed('manifest_total_bytes does not match the manifest.');
end
treeHash = scalarText(lifecycle.content_tree_sha256, ...
    'content_tree_sha256');
if state == "OPEN"
    if ~isempty(lifecycle.manifest) || ...
            lifecycle.manifest_file_count ~= 0 || ...
            lifecycle.manifest_total_bytes ~= 0 || strlength(treeHash) ~= 0
        malformed('An OPEN lifecycle cannot contain a sealed manifest.');
    end
    if strlength(scalarText(lifecycle.sealed_utc, 'sealed_utc')) ~= 0
        malformed('An OPEN lifecycle cannot have sealed_utc.');
    end
else
    requireSha256(treeHash, 'content_tree_sha256');
    if treeHash ~= manifestSha256(lifecycle.manifest)
        malformed('content_tree_sha256 does not match the stored manifest.');
    end
    if strlength(scalarText(lifecycle.sealed_utc, 'sealed_utc')) == 0
        malformed('A SEALED lifecycle must have sealed_utc.');
    end
end
end

function validateManifest(manifest)
required = {'relative_path', 'bytes', 'sha256'};
if ~isstruct(manifest)
    malformed('manifest must be a struct array.');
end
for i = 1:numel(required)
    if ~isfield(manifest, required{i})
        malformed('manifest is missing field "%s".', required{i});
    end
end
if isempty(manifest)
    return;
end
paths = strings(numel(manifest), 1);
for i = 1:numel(manifest)
    paths(i) = scalarText(manifest(i).relative_path, ...
        'manifest.relative_path');
    if ~isSafeRelativeManifestPath(paths(i))
        malformed('Manifest contains an unsafe relative path.');
    end
    if ~isNonnegativeInteger(manifest(i).bytes)
        malformed('Manifest byte counts must be nonnegative integers.');
    end
    requireSha256(scalarText(manifest(i).sha256, ...
        'manifest.sha256'), 'manifest.sha256');
end
if numel(unique(paths)) ~= numel(paths)
    malformed('Manifest relative paths must be unique.');
end
if ~isequal(paths, sort(paths))
    malformed('Manifest entries must be sorted by relative path.');
end
end

function manifest = buildContentManifest(runPath)
first = listContentFiles(runPath);
manifest = emptyManifest();
for i = 1:numel(first)
    before = dir(first(i).full_path);
    if numel(before) ~= 1 || before.isdir
        error('PFCS:ResultLifecycle:ManifestChanged', ...
            'A manifest input disappeared or changed type: %s', ...
            first(i).full_path);
    end
    digest = fileSha256(first(i).full_path);
    after = dir(first(i).full_path);
    if numel(after) ~= 1 || after.isdir || ...
            before.bytes ~= after.bytes || before.datenum ~= after.datenum
        error('PFCS:ResultLifecycle:ManifestChanged', ...
            'A file changed while its manifest was being built: %s', ...
            first(i).full_path);
    end
    entry = struct();
    entry.relative_path = string(first(i).relative_path);
    entry.bytes = double(after.bytes);
    entry.sha256 = digest;
    manifest(end + 1, 1) = entry; %#ok<AGROW>
end

% Detect additions, removals, renames, and metadata changes across the scan.
second = listContentFiles(runPath);
if numel(first) ~= numel(second)
    error('PFCS:ResultLifecycle:ManifestChanged', ...
        'The result tree changed while its manifest was being built.');
end
for i = 1:numel(first)
    if first(i).relative_path ~= second(i).relative_path || ...
            first(i).bytes ~= second(i).bytes || ...
            first(i).datenum ~= second(i).datenum
        error('PFCS:ResultLifecycle:ManifestChanged', ...
            'The result tree changed while its manifest was being built.');
    end
end
end

function files = listContentFiles(runPath)
files = emptyFileList();
visited = containers.Map('KeyType', 'char', 'ValueType', 'logical');
files = walkDirectory(runPath, "", runPath, visited, files);
if isempty(files)
    return;
end
relative = string({files.relative_path}).';
[~, order] = sort(relative);
files = files(order);
end

function files = walkDirectory(folder, relativeFolder, runPath, visited, files)
canonicalFolder = canonicalPath(folder, 'manifest directory');
if ~isInsideOrEqual(canonicalFolder, runPath)
    error('PFCS:ResultLifecycle:ManifestPathEscape', ...
        'A manifest directory resolves outside the managed run: %s', folder);
end
key = comparisonKey(canonicalFolder);
if isKey(visited, key)
    error('PFCS:ResultLifecycle:ManifestDirectoryCycle', ...
        'A directory cycle or alias was found while sealing: %s', folder);
end
visited(key) = true;

names = directoryNames(folder);
for i = 1:numel(names)
    name = names{i};
    fullPath = fullfile(folder, name);
    if strlength(relativeFolder) == 0
        relative = string(name);
    else
        relative = relativeFolder + "/" + string(name);
    end
    canonicalEntry = canonicalPath(fullPath, 'manifest entry');
    if ~isInsideOrEqual(canonicalEntry, runPath)
        error('PFCS:ResultLifecycle:ManifestPathEscape', ...
            'A manifest entry resolves outside the managed run: %s', ...
            fullPath);
    end
    if isfolder(fullPath)
        files = walkDirectory(fullPath, relative, runPath, visited, files);
    elseif isfile(fullPath)
        lifecyclePath = fullfile(runPath, lifecycleFileName());
        if pathsEqual(fullPath, lifecyclePath)
            continue;
        end
        if pathsEqual(canonicalEntry, canonicalPath(lifecyclePath, ...
                'lifecycle path'))
            error('PFCS:ResultLifecycle:ManifestLifecycleAlias', ...
                ['A content alias points to run_lifecycle.mat and cannot ' ...
                 'be sealed without a recursive manifest: %s'], fullPath);
        end
        metadata = dir(fullPath);
        if numel(metadata) ~= 1 || metadata.isdir
            error('PFCS:ResultLifecycle:ManifestReadFailed', ...
                'Cannot read manifest metadata for %s.', fullPath);
        end
        item = struct();
        item.relative_path = replace(relative, "\", "/");
        item.full_path = string(fullPath);
        item.bytes = double(metadata.bytes);
        item.datenum = double(metadata.datenum);
        files(end + 1, 1) = item; %#ok<AGROW>
    else
        error('PFCS:ResultLifecycle:ManifestReadFailed', ...
            'Manifest entry is neither a readable file nor directory: %s', ...
            fullPath);
    end
end
end

function names = directoryNames(folder)
jFolder = javaObject('java.io.File', char(folder));
jNames = jFolder.list();
if isempty(jNames)
    if ~jFolder.isDirectory() || ~jFolder.canRead()
        error('PFCS:ResultLifecycle:ManifestReadFailed', ...
            'Cannot list result directory %s.', folder);
    end
    names = cell(0, 1);
    return;
end
names = cell(numel(jNames), 1);
for i = 1:numel(jNames)
    names{i} = char(jNames(i));
end
names = sort(names);
end

function digestText = fileSha256(filePath)
[fid, message] = fopen(char(filePath), 'rb');
if fid < 0
    error('PFCS:ResultLifecycle:ManifestReadFailed', ...
        'Cannot open %s for hashing: %s', filePath, message);
end
cleanup = onCleanup(@() fclose(fid));
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
while true
    bytes = fread(fid, 1024 * 1024, '*uint8');
    if isempty(bytes)
        break;
    end
    messageDigest.update(typecast(bytes(:), 'int8'));
end
[errorMessage, errorNumber] = ferror(fid);
% MATLAB reports end-of-file as a negative status after the terminating
% fread. Positive values are actual stream errors.
if errorNumber > 0
    error('PFCS:ResultLifecycle:ManifestReadFailed', ...
        'Cannot hash %s: %s', filePath, errorMessage);
end
clear cleanup;
digestText = digestToText(messageDigest.digest());
end

function digestText = manifestSha256(manifest)
encoded = jsonencode(manifest);
bytes = unicode2native(encoded, 'UTF-8');
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
messageDigest.update(typecast(uint8(bytes(:)), 'int8'));
digestText = digestToText(messageDigest.digest());
end

function digestText = digestToText(digest)
bytes = typecast(digest, 'uint8');
digestText = lower(string(reshape(dec2hex(bytes, 2).', 1, [])));
end

function lease = acquireWriter(rootPath, runPath)
lockPath = writerLockPath(runPath);
if ~isStrictlyInside(lockPath, rootPath)
    error('PFCS:ResultLifecycle:PathOutsideRoot', ...
        'Writer lock resolves outside the allowed root: %s', lockPath);
end
if pathExists(lockPath)
    error('PFCS:ResultLifecycle:WriterLockExists', ...
        ['Writer lock already exists and will not be removed ' ...
         'automatically: %s'], lockPath);
end
try
    createDirectoryAtomic(lockPath, ...
        'PFCS:ResultLifecycle:WriterLockCreateFailed', 'writer lock');
catch exception
    if pathExists(lockPath)
        error('PFCS:ResultLifecycle:WriterLockExists', ...
            ['Writer lock already exists and will not be removed ' ...
             'automatically: %s'], lockPath);
    end
    rethrow(exception);
end

% Capture an instance identity immediately after the atomic directory create.
% Some supported Windows JVMs return an empty BasicFileAttributes.fileKey even
% on NTFS, so the identity helper falls back to the native creation timestamp.
lockInstanceId = filesystemInstanceIdentity(lockPath, 'writer lock');
token = string(char(javaMethod('randomUUID', 'java.util.UUID')));
try
    leaseRegistry("register", lockPath, token);
catch exception
    removeEmptyDirectoryDirect(lockPath, lockInstanceId);
    rethrow(exception);
end
lease = struct();
lease.schema_version = "PFCS_RESULT_WRITER_LEASE_V1";
lease.run_directory = string(runPath);
lease.lock_directory = string(lockPath);
lease.owner_token = token;
lease.lock_instance_id = lockInstanceId;
lease.process_id = currentProcessId();
lease.acquired_utc = utcTimestamp();
validateOwnedLease(rootPath, runPath, lease);
end

function validateOwnedLease(rootPath, runPath, lease)
lockPath = validateLeaseShape(rootPath, runPath, lease);
token = string(lease.owner_token);
if ~leaseRegistry("owns", lockPath, token)
    error('PFCS:ResultLifecycle:WriterLeaseNotOwned', ...
        'This MATLAB process does not own the supplied writer lease.');
end
if ~isfolder(lockPath)
    leaseRegistry("forget", lockPath, token);
    error('PFCS:ResultLifecycle:WriterLockMissing', ...
        'The owned writer lock is missing: %s', lockPath);
end
requireSameLockInstance(lockPath, lease, token);
requireEmptyLock(lockPath);
end

function released = releaseOwnedLock(rootPath, runPath, lease)
lockPath = validateLeaseShape(rootPath, runPath, lease);
token = string(lease.owner_token);
owned = leaseRegistry("owns", lockPath, token);
if ~owned
    if ~pathExists(lockPath)
        released = false;
        return;
    end
    error('PFCS:ResultLifecycle:WriterLeaseNotOwned', ...
        ['The existing writer lock is not owned by this MATLAB process ' ...
         'and will not be removed: %s'], lockPath);
end
if ~isfolder(lockPath)
    leaseRegistry("forget", lockPath, token);
    error('PFCS:ResultLifecycle:WriterLockMissing', ...
        'The owned writer lock is missing or is not a directory: %s', ...
        lockPath);
end
requireSameLockInstance(lockPath, lease, token);
requireEmptyLock(lockPath);
[ok, message] = rmdir(lockPath);
if ~ok
    error('PFCS:ResultLifecycle:WriterLockReleaseFailed', ...
        'Cannot release owned writer lock %s: %s', lockPath, message);
end
leaseRegistry("forget", lockPath, token);
released = true;
end

function lockPath = validateLeaseShape(rootPath, runPath, lease)
required = {'schema_version', 'run_directory', 'lock_directory', ...
    'owner_token', 'lock_instance_id'};
if ~isstruct(lease) || ~isscalar(lease)
    error('PFCS:ResultLifecycle:WriterLeaseInvalid', ...
        'Writer lease must be a scalar struct.');
end
for i = 1:numel(required)
    if ~isfield(lease, required{i})
        error('PFCS:ResultLifecycle:WriterLeaseInvalid', ...
            'Writer lease is missing field "%s".', required{i});
    end
end
if scalarText(lease.schema_version, 'lease.schema_version') ~= ...
        "PFCS_RESULT_WRITER_LEASE_V1"
    error('PFCS:ResultLifecycle:WriterLeaseInvalid', ...
        'Unsupported writer lease schema.');
end
leaseRun = canonicalPath(lease.run_directory, 'lease.run_directory');
leaseLock = canonicalPath(lease.lock_directory, 'lease.lock_directory');
expectedLock = writerLockPath(runPath);
if ~pathsEqual(leaseRun, runPath) || ~pathsEqual(leaseLock, expectedLock)
    error('PFCS:ResultLifecycle:WriterLeaseInvalid', ...
        'Writer lease does not belong to the requested run directory.');
end
if ~isStrictlyInside(leaseLock, rootPath)
    error('PFCS:ResultLifecycle:PathOutsideRoot', ...
        'Writer lease lock resolves outside the allowed root.');
end
token = scalarText(lease.owner_token, 'lease.owner_token');
if strlength(token) == 0
    error('PFCS:ResultLifecycle:WriterLeaseInvalid', ...
        'Writer lease owner token cannot be empty.');
end
instanceId = scalarText(lease.lock_instance_id, ...
    'lease.lock_instance_id');
if strlength(instanceId) == 0
    error('PFCS:ResultLifecycle:WriterLeaseInvalid', ...
        'Writer lease filesystem-instance identity cannot be empty.');
end
lockPath = expectedLock;
end

function requireSameLockInstance(lockPath, lease, token)
currentId = filesystemInstanceIdentity(lockPath, 'writer lock');
expectedId = scalarText(lease.lock_instance_id, ...
    'lease.lock_instance_id');
if currentId ~= expectedId
    leaseRegistry("forget", lockPath, token);
    error('PFCS:ResultLifecycle:WriterLockReplaced', ...
        ['Writer lock was replaced after acquisition. The current lock ' ...
         'is unowned and will not be removed: %s'], lockPath);
end
end

function value = leaseRegistry(action, lockPath, token)
persistent ownedLocks
if isempty(ownedLocks)
    ownedLocks = containers.Map('KeyType', 'char', 'ValueType', 'char');
end
key = comparisonKey(lockPath);
token = char(token);
switch action
    case "register"
        if isKey(ownedLocks, key)
            error('PFCS:ResultLifecycle:WriterRegistryConflict', ...
                'This process already registered writer lock %s.', lockPath);
        end
        ownedLocks(key) = token;
        value = true;
    case "owns"
        value = isKey(ownedLocks, key) && strcmp(ownedLocks(key), token);
    case "forget"
        if isKey(ownedLocks, key) && strcmp(ownedLocks(key), token)
            remove(ownedLocks, key);
            value = true;
        else
            value = false;
        end
    otherwise
        error('PFCS:ResultLifecycle:WriterRegistryAction', ...
            'Unknown writer-registry action.');
end
end

function requireEmptyLock(lockPath)
names = directoryNames(lockPath);
if ~isempty(names)
    error('PFCS:ResultLifecycle:WriterLockNotEmpty', ...
        ['Writer lock is not empty and will not be removed ' ...
         'automatically: %s'], lockPath);
end
end

function releaseWriterQuietly(rootPath, runPath, lease)
try
    releaseOwnedLock(rootPath, runPath, lease);
catch
    % Fail-closed cleanup: never broaden deletion to recover a lock.
end
end

function writeLifecycleAtomic(runPath, lifecycle, replaceExisting)
target = fullfile(runPath, lifecycleFileName());
parent = fileparts(runPath);
temporary = [tempname(parent), '.mat'];
temporaryCleanup = onCleanup(@() deleteFileIfPresent(temporary));
run_lifecycle = lifecycle;
try
    save(temporary, 'run_lifecycle', '-mat');
catch exception
    wrapped = MException('PFCS:ResultLifecycle:AtomicWriteFailed', ...
        'Cannot write temporary lifecycle file for %s.', target);
    wrapped = addCause(wrapped, exception);
    throw(wrapped);
end
atomicMove(temporary, target, replaceExisting);
clear temporaryCleanup;
end

function atomicMove(source, destination, replaceExisting)
sourcePath = javaPath(source);
destinationPath = javaPath(destination);
if replaceExisting
    options = javaArray('java.nio.file.CopyOption', 2);
    options(1) = javaMethod('valueOf', ...
        'java.nio.file.StandardCopyOption', 'ATOMIC_MOVE');
    options(2) = javaMethod('valueOf', ...
        'java.nio.file.StandardCopyOption', 'REPLACE_EXISTING');
else
    options = javaArray('java.nio.file.CopyOption', 1);
    options(1) = javaMethod('valueOf', ...
        'java.nio.file.StandardCopyOption', 'ATOMIC_MOVE');
end
try
    javaMethod('move', 'java.nio.file.Files', sourcePath, ...
        destinationPath, options);
catch exception
    wrapped = MException('PFCS:ResultLifecycle:AtomicCommitFailed', ...
        'Atomic lifecycle commit failed for %s.', destination);
    wrapped = addCause(wrapped, exception);
    throw(wrapped);
end
end

function createDirectoryAtomic(pathValue, identifier, label)
pathObject = javaPath(pathValue);
attributes = javaArray('java.nio.file.attribute.FileAttribute', 0);
try
    javaMethod('createDirectory', 'java.nio.file.Files', pathObject, ...
        attributes);
catch exception
    wrapped = MException(identifier, ...
        'Cannot atomically create %s %s.', label, pathValue);
    wrapped = addCause(wrapped, exception);
    throw(wrapped);
end
end

function instanceId = filesystemInstanceIdentity(pathValue, label)
options = javaArray('java.nio.file.LinkOption', 1);
options(1) = javaMethod('valueOf', ...
    'java.nio.file.LinkOption', 'NOFOLLOW_LINKS');
try
    attributeClass = javaMethod('forName', 'java.lang.Class', ...
        'java.nio.file.attribute.BasicFileAttributes');
    attributes = javaMethod('readAttributes', 'java.nio.file.Files', ...
        javaPath(pathValue), attributeClass, options);
    directoryFlag = attributes.isDirectory();
    fileKey = attributes.fileKey();
    creationTime = attributes.creationTime();
catch exception
    wrapped = MException( ...
        'PFCS:ResultLifecycle:FilesystemIdentityUnavailable', ...
        'Cannot read filesystem identity for %s %s.', label, pathValue);
    wrapped = addCause(wrapped, exception);
    throw(wrapped);
end
if isempty(directoryFlag) || ~isscalar(directoryFlag) || ...
        ~logical(directoryFlag) || isempty(creationTime)
    error('PFCS:ResultLifecycle:FilesystemIdentityUnavailable', ...
        'Stable directory timestamps are required for %s %s.', ...
        label, pathValue);
end
fileKeyText = "UNAVAILABLE";
if ~isempty(fileKey)
    fileKeyText = string(char(fileKey.toString()));
end
instanceId = "fileKey=" + fileKeyText + ...
    "|creationTime=" + string(char(creationTime.toString()));
end

function pathObject = javaPath(pathValue)
emptyMore = javaArray('java.lang.String', 0);
pathObject = javaMethod('get', 'java.nio.file.Paths', ...
    char(pathValue), emptyMore);
end

function [rootPath, runPath] = resolveManagedPaths(allowedRoot, runDirectory)
rootPath = canonicalPath(allowedRoot, 'allowedRoot');
if ~isfolder(rootPath)
    error('PFCS:ResultLifecycle:AllowedRootMissing', ...
        'The allowed result root must already exist: %s', rootPath);
end
runPath = canonicalPath(runDirectory, 'runDirectory');
if ~isStrictlyInside(runPath, rootPath)
    error('PFCS:ResultLifecycle:PathOutsideRoot', ...
        'The run directory must be strictly inside the allowed root: %s', ...
        runPath);
end
end

function requireExistingRunDirectory(runPath)
if ~isfolder(runPath)
    error('PFCS:ResultLifecycle:RunDirectoryMissing', ...
        'Managed run directory does not exist: %s', runPath);
end
end

function requireOpen(lifecycle)
if lifecycle.state ~= "OPEN"
    error('PFCS:ResultLifecycle:SealedReadOnly', ...
        'SEALED result directories are immutable and cannot be resumed.');
end
end

function requireMatchingIdentity(actual, expected)
actual = normalizeIdentity(actual, 'lifecycle.identity');
expected = normalizeIdentity(expected, 'expectedIdentity');
if ~isequaln(actual, expected)
    error('PFCS:ResultLifecycle:IdentityMismatch', ...
        ['Resume identity does not exactly match the OPEN run. No result ' ...
         'directory write was performed.']);
end
end

function identity = normalizeIdentity(identity, label)
if ~isstruct(identity) || ~isscalar(identity)
    error('PFCS:ResultLifecycle:IdentityType', ...
        '%s must be a scalar struct.', label);
end
identity = normalizeValue(identity);
end

function value = normalizeValue(value)
if isstruct(value)
    names = sort(fieldnames(value));
    value = orderfields(value, names);
    for element = 1:numel(value)
        for field = 1:numel(names)
            name = names{field};
            value(element).(name) = normalizeValue(value(element).(name));
        end
    end
elseif iscell(value)
    for i = 1:numel(value)
        value{i} = normalizeValue(value{i});
    end
end
end

function pathValue = canonicalPath(rawValue, label)
rawValue = scalarText(rawValue, label);
if strlength(rawValue) == 0
    error('PFCS:ResultLifecycle:PathType', ...
        '%s cannot be empty.', label);
end
try
    fileObject = javaObject('java.io.File', char(rawValue));
    pathValue = char(fileObject.getCanonicalPath());
catch exception
    wrapped = MException('PFCS:ResultLifecycle:PathResolutionFailed', ...
        'Cannot resolve %s.', label);
    wrapped = addCause(wrapped, exception);
    throw(wrapped);
end
end

function tf = isStrictlyInside(candidate, rootPath)
candidate = canonicalPath(candidate, 'candidate path');
rootPath = canonicalPath(rootPath, 'root path');
tf = ~pathsEqual(candidate, rootPath) && ...
    isInsideOrEqual(candidate, rootPath);
end

function tf = isInsideOrEqual(candidate, rootPath)
candidate = char(candidate);
rootPath = char(rootPath);
if pathsEqual(candidate, rootPath)
    tf = true;
    return;
end
prefix = rootPath;
if isempty(prefix) || prefix(end) ~= filesep
    prefix = [prefix, filesep];
end
if ispc
    tf = length(candidate) >= length(prefix) && ...
        strncmpi(candidate, prefix, length(prefix));
else
    tf = length(candidate) >= length(prefix) && ...
        strncmp(candidate, prefix, length(prefix));
end
end

function tf = pathsEqual(first, second)
if ispc
    tf = strcmpi(char(first), char(second));
else
    tf = strcmp(char(first), char(second));
end
end

function key = comparisonKey(pathValue)
key = char(pathValue);
if ispc
    key = lower(key);
end
end

function relative = relativePath(rootPath, childPath)
if ~isStrictlyInside(childPath, rootPath)
    error('PFCS:ResultLifecycle:PathOutsideRoot', ...
        'Cannot compute a relative path outside the allowed root.');
end
prefix = char(rootPath);
if prefix(end) ~= filesep
    prefix = [prefix, filesep];
end
relative = char(childPath);
relative = relative(length(prefix) + 1:end);
relative = strrep(relative, '\', '/');
end

function lockPath = writerLockPath(runPath)
[parent, name, extension] = fileparts(char(runPath));
lockPath = canonicalPath(fullfile(parent, ...
    [name, extension, '.writer.lock']), 'writer lock');
end

function tf = pathExists(pathValue)
tf = isfolder(pathValue) || isfile(pathValue);
end

function removeDirectoryOnlyIfEmpty(pathValue, expectedInstanceId)
if ~isfolder(pathValue)
    return;
end
try
    if filesystemInstanceIdentity(pathValue, 'cleanup directory') ~= ...
            expectedInstanceId
        return;
    end
    names = directoryNames(pathValue);
    if isempty(names)
        rmdir(pathValue);
    end
catch
    % Never broaden cleanup to a recursive deletion.
end
end

function removeEmptyDirectoryDirect(pathValue, expectedInstanceId)
if ~isfolder(pathValue)
    return;
end
try
    if filesystemInstanceIdentity(pathValue, 'cleanup directory') ~= ...
            expectedInstanceId
        return;
    end
    requireEmptyLock(pathValue);
    rmdir(pathValue);
catch
    % The caller is already failing; leave any uncertain lock in place.
end
end

function deleteFileIfPresent(pathValue)
if isfile(pathValue)
    delete(pathValue);
end
end

function manifest = emptyManifest()
manifest = struct('relative_path', {}, 'bytes', {}, 'sha256', {});
manifest = reshape(manifest, 0, 1);
end

function files = emptyFileList()
files = struct('relative_path', {}, 'full_path', {}, 'bytes', {}, ...
    'datenum', {});
files = reshape(files, 0, 1);
end

function requireSha256(value, label)
if isempty(regexp(char(value), '^[0-9a-f]{64}$', 'once'))
    malformed('%s must be a lowercase hexadecimal SHA-256.', label);
end
end

function tf = isSafeRelativeManifestPath(pathValue)
pathValue = string(pathValue);
if strlength(pathValue) == 0 || contains(pathValue, "\") || ...
        ~isempty(regexp(char(pathValue), '^[A-Za-z]:/', 'once'))
    tf = false;
    return;
end
segments = split(pathValue, "/");
tf = ~any(segments == "" | segments == "." | segments == "..");
end

function tf = isNonnegativeInteger(value)
tf = isnumeric(value) && isscalar(value) && isfinite(value) && ...
    value >= 0 && value == floor(value);
end

function value = scalarText(raw, label)
if ~(ischar(raw) || (isstring(raw) && isscalar(raw)))
    error('PFCS:ResultLifecycle:TextType', ...
        '%s must be scalar text.', label);
end
value = string(raw);
if ~isscalar(value) || ismissing(value)
    error('PFCS:ResultLifecycle:TextType', ...
        '%s must be scalar text.', label);
end
end

function action = normalizeAction(action)
action = lower(strtrim(scalarText(action, 'action')));
end

function requireArgumentCount(action, arguments, expected)
if numel(arguments) ~= expected
    error('PFCS:ResultLifecycle:ArgumentCount', ...
        'Action "%s" requires %d arguments after action.', ...
        action, expected);
end
end

function requireOutputCount(action, actual, expected)
if actual ~= expected
    error('PFCS:ResultLifecycle:OutputCount', ...
        'Action "%s" requires exactly %d outputs.', action, expected);
end
end

function timestamp = utcTimestamp()
timestamp = string(datetime('now', 'TimeZone', 'UTC', ...
    'Format', "yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end

function pid = currentProcessId()
try
    pid = double(feature('getpid'));
catch
    pid = NaN;
end
end

function name = lifecycleFileName()
name = 'run_lifecycle.mat';
end

function malformed(message, varargin)
error('PFCS:ResultLifecycle:MalformedLifecycle', message, varargin{:});
end
