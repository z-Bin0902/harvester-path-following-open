function file = build_dualtrack_harvester()
% Create the reusable Simulink plant. Run open_dualtrack_harvester for the demo.
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'src'));dualtrack.prepare();
name='DualTrackHarvester';file=fullfile(root,'models',[name '.slx']);
if isfile(file),return;end
load_system('simulink');new_system(name);guard=onCleanup(@()close_system(name,0));
ws=get_param(name,'ModelWorkspace');p=dualtrack.vehicle();
assignin(ws,'vehicleVector',dualtrack.vector(p));
assignin(ws,'initialState',[0;0;0;2;0;0;2;2;0;0]);
assignin(ws,'trackInputs',[0 2 2;3 1.7 2.3;8 2 2;12 2 2]);
assignin(ws,'fieldInputs',[0 .72 .72 .46 .036 0 0 0 0;12 .72 .72 .46 .036 0 0 0 0]);
set_param(name,'Solver','FixedStepDiscrete','FixedStep','0.2','StopTime','12', ...
   'SaveOutput','on','OutputSaveName','yout','SaveFormat','Dataset','ReturnWorkspaceOutputs','on');
for pair={ {'Left and right belt commands','trackInputs',46}, {'Ground and payload','fieldInputs',151} }
    q=pair{1};add_block('simulink/Sources/From Workspace',[name '/' q{1}],'VariableName',q{2}, ...
        'Interpolate','off','OutputAfterFinalValue','Holding final value','Position',[25 q{3} 170 q{3}+35]);
end
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[name '/Dual-track dynamics'], ...
    'FunctionName','dualtrack_plant_sfun','Parameters','vehicleVector,initialState,0.2,0.01','Position',[235 45 400 200]);
add_line(name,'Left and right belt commands/1','Dual-track dynamics/1','autorouting','on');
add_line(name,'Ground and payload/1','Dual-track dynamics/2','autorouting','on');
ports={'Physical state','Header navigation and encoders','Track contact diagnostics'};
for k=1:numel(ports)
    y=36+70*(k-1);add_block('simulink/Sinks/Out1',[name '/' ports{k}],'Port',num2str(k),'Position',[495 y 525 y+20]);
    add_line(name,sprintf('Dual-track dynamics/%d',k),[ports{k} '/1'],'autorouting','on');
end
save_system(name,file);
end
