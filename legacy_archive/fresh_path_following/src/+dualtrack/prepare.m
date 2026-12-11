function folder = prepare()
% Prepare the native dynamics shared by the MATLAB and Simulink entry points.
src = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(src));
folder = fullfile(root, 'results', 'dualtrack_20261208', 'runtime');
if ~isfolder(folder)
    mkdir(folder);
end
source = fullfile(src, 'advance.cpp');
binary = fullfile(folder, ['dualtrack_step.' mexext]);
record = [binary '.build.json'];

if needsBuild(source, binary, record)
    buildFolder = tempname(folder);
    mkdir(buildFolder);
    cleanup = onCleanup(@() rmdir(buildFolder, 's'));
    mex('-R2018a', 'CXXFLAGS=$CXXFLAGS -std=c++17 -O3', ...
        '-outdir', buildFolder, '-output', 'dualtrack_step', source);
    built = fullfile(buildFolder, ['dualtrack_step.' mexext]);
    if usejava('jvm')
        hashes = struct('source_sha256', fileSha256(source), 'binary_sha256', fileSha256(built));
        writelines(string(jsonencode(hashes)), fullfile(buildFolder, 'build.json'));
    end
    movefile(built, binary, 'f');
    if isfile(fullfile(buildFolder, 'build.json'))
        movefile(fullfile(buildFolder, 'build.json'), record, 'f');
    end
end
addpath(folder);
end

function required = needsBuild(source, binary, record)
if ~isfile(binary)
    required = true;
elseif isfile(record) && usejava('jvm')
    % Git checkout times do not describe when the supplied MEX was compiled.
    hashes = jsondecode(fileread(record));
    required = ~strcmp(fileSha256(source), hashes.source_sha256) || ...
        ~strcmp(fileSha256(binary), hashes.binary_sha256);
else
    % Older local builds have no receipt. Preserve their timestamp check.
    compiled = dir(binary);
    code = dir(source);
    required = compiled.datenum < code.datenum;
end
end

function hex = fileSha256(path)
[fid, message] = fopen(path, 'rb');
assert(fid >= 0, 'DualTrack:ReadBuildInput', 'Cannot read %s (%s).', path, message);
cleanup = onCleanup(@() fclose(fid));
bytes = fread(fid, Inf, '*uint8');
hash = java.security.MessageDigest.getInstance('SHA-256');
hash.update(typecast(bytes, 'int8'));
hex = lower(reshape(dec2hex(typecast(hash.digest(), 'uint8'), 2).', 1, []));
end
