function [step,learner]=create_dualtrack_value_controller(reference,seed,variant)
% Create a fresh online controller; [cmd,log]=step(measuredNav,timeSeconds).
% Public reference columns: station, X, Y, tangent heading, curvature.
% Measured columns: header X/Y, heading, forward/header lateral speed, gyro,
% left and right encoder speed. Output is [left;right] belt speed in m/s.
if nargin<3,variant="both";end
variant=string(variant);assert(isscalar(variant) && ismember(variant,["model","critic","active","both"]));
table=reference.samples;spacing=reference.spacing;
validateattributes(table,{'double'},{'2d','finite','ncols',5});
validateattributes(spacing,{'double'},{'scalar','finite','positive'});
increments=diff(table(:,1));
assert(~isempty(increments) && abs(table(1,1))<1e-8 && all(increments>0) && ...
       all(abs(increments(1:end-1)-spacing)<1e-7) && increments(end)<=spacing+1e-7);
validateattributes(seed,{'numeric'},{'scalar','integer','nonnegative','finite','<=',2^32-1});
root=fileparts(mfilename('fullpath'));source=fullfile(root,'tests','dualtrack_value');
out=fullfile(root,'results','dualtrack_value_20261208');runtime=fullfile(out,'runtime');
addpath(source,fullfile(root,'tests','dualtrack'));
binary=fullfile(runtime,['dualtrack_value_plan.' mexext]);
if ~isfile(binary)
    if ~isfolder(runtime),mkdir(runtime);end
    cpp=fullfile(source,'value_plan.cpp');
    if strcmp(mexext,'mexmaca64') && isfile('/Library/Developer/CommandLineTools/usr/bin/clang++')
        [status,msg]=system(sprintf('/bin/sh "%s" "%s" "%s" "%s"',fullfile(source,'build_macos.sh'),matlabroot,cpp,binary));
        assert(status==0,'%s',msg);
    else
        mex('-R2018a','-outdir',runtime,'-output','dualtrack_value_plan',cpp);
    end
end
addpath(runtime);settings=jsondecode(fileread(fullfile(out,'selection.json')));
learner=ValueTrack(variant,seed,struct('samples',table,'spacing',spacing),settings);
expectedTick=0;step=@advance;
    function [commands,diagnostics]=advance(nav,t)
        validateattributes(nav,{'double'},{'vector','numel',8,'finite'});
        assert(isscalar(t) && isfinite(t) && abs(t-expectedTick*.2)<1e-7, ...
               'The controller requires a measurement every 0.2 seconds, starting at zero.');
        update=learner.observe(nav(:));
        [commands,tracking,choice]=learner.choose(t);expectedTick=expectedTick+1;
        diagnostics=struct('tracking',tracking,'learning',update,'planning',choice);
    end
end
