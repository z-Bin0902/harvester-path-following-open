function run_fleet_value_audit(worker)
% Evaluate copies of the original training checkpoints and export the actual fit statistics.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
source=fullfile(root,'results','fleet_online_20261208');
out=fullfile(root,'results','fleet_convergence_20261208');
addpath(fullfile(root,'src'),fullfile(root,'tests','dualtrack'),fullfile(root,'tests','dualtrack_value'), ...
    fullfile(root,'tests','fleet_online'),fullfile(root,'results','dualtrack_value_20261208','runtime'),fullfile(source,'runtime'));
dualtrack.prepare();
protocol=jsondecode(fileread(fullfile(source,'protocol.json')));roads=protocol.test_environments(:)';
assert(isequal(roads,[278017 278029]) && protocol.training_rounds==6);
chain=ceil(worker/2);arms=string(protocol.arms);arm=arms(mod(worker-1,2)+1);
original=fullfile(source,sprintf('chain%d',chain),arm);
folder=fullfile(out,sprintf('chain%d',chain),arm);ensureFolder(folder);
if worker==1
    for id=roads
        reference=load(fullfile(source,'roads',string(id),'course.mat'),'road');
        path=fullfile(source,'chain1','independent','test00',string(id));
        z=load(fullfile(path,'ticks.mat'),'trackLog','wheelLog');
        track=extractFeatures(reference.road,z.trackLog);wheel=extractFeatures(reference.road,z.wheelLog); %#ok<NASGU>
        save(fullfile(out,sprintf('probe_%d.mat',id)),'track','wheel','-v7.3');
    end
end
w=zeros(16,2,7);target=w;gram=zeros(16,16,2,7);rhs=w;
for r=1:6
    c=load(fullfile(original,sprintf('round%02d',r),'checkpoint.mat'),'saved');
    for a=1:2
        h=c.saved.heads{a};w(:,a,r+1)=h.weights;target(:,a,r+1)=h.target;
        gram(:,:,a,r+1)=h.gram;rhs(:,a,r+1)=h.rhs;
    end
    if ismember(r,protocol.checkpoints_for_test),continue;end
    for id=roads
        dest=fullfile(folder,sprintf('test%02d',r),string(id));ensureFolder(dest);
        if isfile(fullfile(dest,'complete.json')),continue;end
        env=load(fullfile(source,'roads',string(id),'course.mat'),'road','e');
        fprintf('Testing saved round %d, road %d, chain %d, %s\n',r,id,chain,arm);
        final=fleet_drive(env.road,env.e,protocol.policy_seeds(chain),arm,c.saved,false,dest,false);
        for a=1:2
            assert(final.models{a}.transitions>c.saved.models{a}.transitions);
        end
        f=fopen(fullfile(dest,'complete.json'),'w');assert(f>=0);fprintf(f,'true\n');fclose(f);
    end
end
save(fullfile(folder,'snapshots.mat'),'w','target','gram','rhs','-v7.3');
end
function F=extractFeatures(road,z)
% Use precisely the same causal observation and path projection as ValueTrack.
agent=FleetAgent(1,road);agent.learning=false;agent.exploration=false;
agent.weights=(1:16)'/16;F=zeros(size(z,1),16);
for i=1:size(z,1)
    nav=[z(i,50:54),z(i,33),z(i,55:56)]';
    d=agent.observe(nav);a=agent.current;
    assert(abs(a.e-z(i,32))<1e-10);
    f=dualtrack_value_plan([a.e;a.h;a.z(1);a.z(2);a.v;a.k(1);mean(a.k(2:11))]);
    assert(abs(d(2)+agent.weights'*f)<1e-10);
    F(i,:)=f';
end
end
function ensureFolder(folder)
if ~isfolder(folder),mkdir(folder);end
end
