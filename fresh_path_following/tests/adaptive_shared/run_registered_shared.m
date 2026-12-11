function run_registered_shared(groups,out,shard,count)
root=setup_adaptive_shared();proto=fullfile(root,'tests','adaptive_shared','protocol.json');
if nargin<2 || strlength(string(out))==0,out=fullfile(root,'results','adaptive_shared_v1');end
if nargin<3,shard=1;count=1;end
if ~isfolder(out),mkdir(out);end
p=jsondecode(fileread(proto));jobs=p.jobs;selected=find(ismember(string({jobs.family}),groups));
for n=shard:count:numel(selected)
    j=jobs(selected(n));folder=fullfile(out,'runs',j.family,j.scene,num2str(j.seed),j.arm);
    if isfile(fullfile(folder,'outcome.json')),continue;end
    fprintf('[%d/%d] %s %s %d %s\n',n,numel(selected),j.family,j.scene,j.seed,j.arm);
    if ~isfolder(folder),mkdir(folder);end
    try
        tmp=tempname(folder);mkdir(tmp);guard=onCleanup(@()rmdir(tmp,'s'));
        shared_trial(j,root,tmp);
        movefile(fullfile(tmp,'trajectory.mat'),fullfile(folder,'trajectory.mat'),'f');
        movefile(fullfile(tmp,'outcome.json'),fullfile(folder,'outcome.json'),'f');
        errorFile=fullfile(folder,'error.txt');if isfile(errorFile),delete(errorFile);end
        clear guard
    catch err
        writelines(string(getReport(err,'extended','hyperlinks','off')),fullfile(folder,'error.txt'));
        rethrow(err)
    end
end
end
