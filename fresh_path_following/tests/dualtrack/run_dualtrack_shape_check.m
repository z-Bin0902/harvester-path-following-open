function run_dualtrack_shape_check()
% Match distance, turn radii and all Ω events. Straighten only the three S-connectors.
test=fileparts(mfilename('fullpath'));root=fileparts(fileparts(test));addpath(test,fullfile(root,'src'));dualtrack.prepare();
out=fullfile(root,'results','dualtrack_20261208');dst=fullfile(out,'geometry_check');if ~isfolder(dst),mkdir(dst);end
reg=jsondecode(fileread(fullfile(out,'protocol.json')));pol=jsondecode(fileread(fullfile(out,'policy.json')));
name=fullfile(dst,'design.json');design=struct('timing','Supplementary geometry comparison after the main scores, without retuning.', ...
  'arm','IO continuous; four registered roads, all original seeds, base and shifted vehicle on firm ground.', ...
  'contrast','Replace only connecting S-curves by straight sections of identical station length. Preserve the six headland shapes, their stations, time limit, noise, initialization, vehicle and learning parameters. No terrain patches in either arm.');
if ~isfile(name),fp=fopen(name,'w');fprintf(fp,'%s\n',jsonencode(design,'PrettyPrint',true));fclose(fp);end
for g=reg.evaluation_geometries(:)'
    tag=sprintf('r%d_6',g);data=load(fullfile(out,'roads',tag,'route.mat'));route=data.route;
    seg=route.segments;mids=seg(:,1)+.5*seg(:,2);turn=false(size(mids));
    for i=1:6,turn=turn | (mids>=route.gates(i,1) & mids<=route.gates(i,4));end
    bends=~turn & (seg(:,3)~=0 | seg(:,4)~=0);assert(nnz(bends)==12);
    route.segments(bends,3:4)=0;
    s=route.samples(:,1);sg=route.segments;head0=[0;cumsum(.5*sg(1:end-1,2).*sum(sg(1:end-1,3:4),2))];
    [head,k]=evaluate(s,sg,head0);[mh,~]=evaluate(.5*(s(1:end-1)+s(2:end)),sg,head0);
    adjusted=[s,[0;cumsum(diff(s).*cos(mh))],[0;cumsum(diff(s).*sin(mh))],head,k];
    before=s<min(seg(bends,1));assert(max(abs(adjusted(before,:)-route.samples(before,:)),[],'all')<1e-8);
    adjusted(before,:)=route.samples(before,:);route.samples=adjusted;
    folder=fullfile(dst,'roads',tag);if ~isfolder(folder),mkdir(folder);end
    writematrix(adjusted,fullfile(folder,'reference.csv'));writematrix(seg(bends,1:2),fullfile(folder,'changed_segments.csv'));
    for mode=["base","mechanical"]
        for seed=reg.initialization_seeds(:)'
            runfolder=fullfile(dst,'runs',tag,char(mode),'io',num2str(seed));
            if ~isfolder(runfolder),mkdir(runfolder);end
            if isfile(fullfile(runfolder,'run.mat')),continue;end
            record=track_trial(route,mode,"io",seed,pol);
            save(fullfile(runfolder,'pending.mat'),'record','-v7.3');movefile(fullfile(runfolder,'pending.mat'),fullfile(runfolder,'run.mat'));
        end
    end
end
end
function [h,k]=evaluate(s,sg,origin)
i=discretize(s,[sg(:,1);Inf]);d=s-sg(i,1);slope=(sg(i,4)-sg(i,3))./sg(i,2);
h=origin(i)+sg(i,3).*d+.5*slope.*d.^2;k=sg(i,3)+d.*slope;
end
