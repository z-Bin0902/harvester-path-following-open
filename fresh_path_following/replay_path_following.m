function app = replay_path_following(varargin)
%REPLAY_PATH_FOLLOWING Open the Analysis-only harvester animation.
%   replay_path_following opens saved three-controller results. No simulation
%   or training is performed. Optional arguments: condition, path, speedIndex.
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'src'));
app = PFCSReplayApp(root,varargin{:});
if nargout == 0, clear app; end
end
