function open_dualtrack_harvester(runFile)
% Open the firm-ground demo, or replay the recorded commands and field of a saved trial.
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'src'));dualtrack.prepare();
file=build_dualtrack_harvester();
if nargin>0
    raw=load(runFile,'record');r=raw.record;
    assert(size(r.cmd,2)==2 && size(r.field,2)==8 && numel(r.t)==size(r.cmd,1) && numel(r.t)==size(r.field,1));
    load_system(file);ws=get_param('DualTrackHarvester','ModelWorkspace');
    assignin(ws,'vehicleVector',dualtrack.vector(r.vehicle));assignin(ws,'initialState',r.initial);
    assignin(ws,'trackInputs',[r.t r.cmd]);assignin(ws,'fieldInputs',[r.t r.field]);
    set_param('DualTrackHarvester','StopTime',num2str(r.t(end),17));
end
open_system(file);
end
