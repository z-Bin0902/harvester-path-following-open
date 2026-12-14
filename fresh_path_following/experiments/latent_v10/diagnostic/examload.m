function examload(project,here,manifest)
% A separate open-loop drive, never shown to the controller or the fit.
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);addpath(fullfile(project,'experiments','memory_v5'),here)
setup10(project,here);q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
root=fullfile(here,'runs','examload');if ~isfolder(root),mkdir(root);end
for route=unique([q.route])
    if isfile(fullfile(root,string(route)+".mat")),continue;end
    veh=dualtrack.vehicle("shifted",sin(route*.0097));par=dualtrack.vector(veh);
    t=.2*(0:179)';u=.51*sin(.66*t)+.14*sin(1.17*t);
    assert(max(abs(diff(u)))<.105 && max(abs(u))<1.05);
    cmd=[2-u,2+u];nav=zeros(numel(u)+1,8,1);labels='H';
    for b=1
        f=zone71(labels(b));x=[-veh.headerAhead;0;0;2;0;0;2;2;0;0];
        nav(1,:,b)=[0 0 0 2 0 0 2 2];
        for j=1:numel(u)
            [x,z]=dualtrack_step(x,cmd(j,:)',f,par,.2,.01);
            nav(j+1,:,b)=z';
        end
    end
    save(fullfile(root,string(route)+".mat"),'route','veh','t','u','cmd','nav','labels','-v7')
end
end
