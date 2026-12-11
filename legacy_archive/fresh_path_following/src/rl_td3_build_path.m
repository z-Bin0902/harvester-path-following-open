function path = rl_td3_build_path(libraryName, characterizationId)
%RL_TD3_BUILD_PATH Build one of the current four RL matrix paths.

libraryName = lower(string(libraryName));
if ~isscalar(libraryName)
    error('PFCS:RLTD3Path:LibraryName', ...
        'libraryName must be one text scalar.');
end
switch libraryName
    case "straight"
        options = struct('length', 60.0);
    case {"turn_left", "turn_right"}
        options = struct('radius', 5.2);
    case "compound_omega"
        options = struct('length', 60.0, 'rowSpacing', 3.0, ...
            'radius', 5.2, 'transitionLength', 3.0, ...
            'sampleStep', 0.02);
    otherwise
        error('PFCS:RLTD3Path:UnknownLibrary', ...
            'Unsupported RL path library name %s.', libraryName);
end
path = reference_path_library(libraryName, options);
if nargin >= 2 && strlength(string(characterizationId)) > 0
    path.characterizationId = string(characterizationId);
end
validation = reference_path_validate(path, reference_config());
if ~validation.pass
    error('PFCS:RLTD3Path:Validation', ...
        'Declared RL path %s failed validation.', libraryName);
end
end
