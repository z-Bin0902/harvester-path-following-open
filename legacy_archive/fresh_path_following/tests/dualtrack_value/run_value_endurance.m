function run_value_endurance(worker,workers)
if nargin==0,worker=1;workers=1;end
test=fileparts(mfilename('fullpath'));root=fileparts(fileparts(test));
out=fullfile(root,'results','dualtrack_value_20261208');home=fullfile(out,'endurance');
addpath(test,fullfile(root,'src'),fullfile(root,'tests','dualtrack'),fullfile(out,'runtime'));dualtrack.prepare();
p=jsondecode(fileread(fullfile(out,'protocol.json')));cfg=jsondecode(fileread(fullfile(out,'selection.json')));
reg=jsondecode(fileread(fullfile(test,'long_protocol.json')));budgets=reg.learning_seconds(:)';
if ~isfolder(home),mkdir(home);end
allRoads=cell(4,1);
for i=1:4
    v=load(fullfile(out,'roads',sprintf('r%d_6',p.new_roads(i)),'route.mat'));allRoads{i}=v.route;
end
count=0;
for idx=1:4
    g=p.new_roads(idx);original=allRoads{idx};road=extend(allRoads(mod(idx-1+(0:2),4)+1));
    tag=sprintf('r%d_18',g);
    if worker==1
        folder=fullfile(home,'roads',tag);if ~isfolder(folder),mkdir(folder);end
        writematrix(road.samples,fullfile(folder,'reference.csv'));writematrix(road.gates,fullfile(folder,'turns.csv'));
    end
    for seed=p.new_seeds'
        for arm=string(p.arms(:))'
            count=count+1;if mod(count-1,workers)+1~=worker,continue;end
            folder=fullfile(home,'runs',tag,arm,num2str(seed));
            if ~isfile(fullfile(folder,'run.mat'))
                if ~isfolder(folder),mkdir(folder);end
                [record,checkpoints]=value_trial(road,"adverse",arm,seed,seed,cfg,budgets,struct());
                save(fullfile(folder,'checkpoints.mat'),'checkpoints','-v7');saveRecord(folder,record);
            else
                data=load(fullfile(folder,'checkpoints.mat'),'checkpoints');checkpoints=data.checkpoints;
            end
            for j=1:numel(budgets)
                dirProbe=fullfile(home,'probes',sprintf('r%d_6',g),arm,num2str(seed),sprintf('s%d',budgets(j)));
                if isfile(fullfile(dirProbe,'run.mat')) || isfile(fullfile(dirProbe,'error.json')),continue;end
                if ~isfolder(dirProbe),mkdir(dirProbe);end
                if isempty(checkpoints{j})
                    file=fullfile(dirProbe,'error.json');fp=fopen(file,'w');assert(fp>=0);
                    fprintf(fp,'{"reason":"BUDGET_NOT_REACHED"}\n');fclose(fp);continue
                end
                record=value_trial(original,"adverse",arm,seed,seed+27183,cfg,[],struct('par',checkpoints{j}));
                saveRecord(dirProbe,record);
            end
        end
    end
end
end
function r=extend(sectors)
r=sectors{1};chain=[];gates=[];offset=0;
for j=1:numel(sectors)
    seg=sectors{j}.segments;gt=sectors{j}.gates;
    gates=[gates;[gt(:,1:4)+offset,gt(:,5:6)]];chain=[chain;seg(:,2:4)]; %#ok<AGROW>
    offset=offset+sectors{j}.length;
    if j<numel(sectors),chain=[chain;180 0 0];offset=offset+180;end %#ok<AGROW>
end
start=[0;cumsum(chain(1:end-1,1))];head0=[0;cumsum(.5*chain(1:end-1,1).*sum(chain(1:end-1,2:3),2))];
L=sum(chain(:,1));ss=(0:r.spacing:L)';if ss(end)<L-1e-8,ss(end+1)=L;end
[k,h]=curve(ss);[~,hm]=curve(.5*(ss(1:end-1)+ss(2:end)));
samples=[ss,[0;cumsum(diff(ss).*cos(hm))],[0;cumsum(diff(ss).*sin(hm))],h,k];
% MATLAB's colon grid rounds some stations differently when its endpoint
% changes. Keep the exact archived prefix, after checking geometric continuity.
original=r.samples;prefix=1:size(original,1)-1;
assert(max(abs(original(prefix,:)-samples(prefix,:)),[],'all')<1e-8);
samples(prefix,:)=original(prefix,:);
r.samples=samples;r.segments=[start,chain];r.gates=gates;r.length=L;
r.terrainCenters=interp1(ss,samples(:,2:3),mean(gates(:,2:3),2));
assert(max(abs(r.terrainCenters(1:6,:)-sectors{1}.terrainCenters),[],'all')<1e-11);
r.terrainCenters(1:6,:)=sectors{1}.terrainCenters;
    function [kap,head]=curve(s)
        ind=discretize(s,[start;Inf]);local=s-start(ind);slope=(chain(ind,3)-chain(ind,2))./chain(ind,1);
        kap=chain(ind,2)+local.*slope;head=head0(ind)+chain(ind,2).*local+.5*slope.*local.^2;
    end
end
function saveRecord(folder,record)
tmp=fullfile(folder,'pending.mat');save(tmp,'record','-v7.3');movefile(tmp,fullfile(folder,'run.mat'));
end
