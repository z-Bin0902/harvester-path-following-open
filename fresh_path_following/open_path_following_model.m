function open_path_following_model()
%OPEN_PATH_FOLLOWING_MODEL Load the generated Simulink model with parameters.

root_dir = fileparts(mfilename('fullpath'));
addpath(root_dir, fullfile(root_dir, 'src'));
PFCS = init_pfcs_params();
assignin('base', 'PFCS', PFCS);

model_path = fullfile(root_dir, 'models', ...
    'PathFollowingControlSystem.slx');
if ~exist(model_path, 'file')
    model_path = build_path_following_model();
end
load_system(model_path);
open_system('PathFollowingControlSystem');
end
