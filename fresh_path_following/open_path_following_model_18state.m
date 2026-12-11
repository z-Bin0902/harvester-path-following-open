function open_path_following_model_18state()
%OPEN_PATH_FOLLOWING_MODEL_18STATE Open the 18-state Plant integration model.

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir, fullfile(rootDir, 'src'));
PFCS = init_pfcs18_params();
assignin('base', 'PFCS', PFCS);

modelPath = fullfile(rootDir, 'models', ...
    'PathFollowingControlSystem18State.slx');
if ~exist(modelPath, 'file')
    modelPath = build_path_following_model_18state();
end
load_system(modelPath);
open_system('PathFollowingControlSystem18State');
end
