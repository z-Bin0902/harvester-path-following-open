function train_worker(root,folder)
% Execute predeclared training/development trials at the normal closed-loop entry.
addpath(root,fullfile(root,'src'),fullfile(root,'tests','symmetry_followup_20261127'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','mpc_confirm_c1'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder', ...
    fullfile(pwd,'codegen'),'createDir',true);
z=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
prior=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','roll_M_s04','c1_s06','predeclared.mat'),'rctx');
ctx=prior.rctx; assert(~z.policy.UseExplorationPolicy && ~ctx.training_exploration);
fwritejson(fullfile(pwd,'entered.json'),struct('ok',true));
while ~isfile(fullfile(folder,'stop'))
    files=dir(fullfile(folder,'job_*.json'));
    idle=true;
    for i=1:numel(files)
        source=fullfile(folder,files(i).name); done=[source '.done'];
        if isfile(done), continue; end
        j=jsondecode(fileread(source)); p=makePolicy(z.policy,j.network);
        if strcmp(j.mode,'lock')
            policy=p; actor=p.actor; %#ok<NASGU>
            tmp=[j.destination '.tmp.mat']; save(tmp,'policy','actor','-v7.3'); movefile(tmp,j.destination);
        else
            for k=1:numel(j.cases)
                c=j.cases(k); if isfile(c.score), continue; end
                d=oneTrial(p,ctx,c.scene);
                fwritejson(c.score,d);
                fprintf('FINISHED %s score %.6f\n',c.score,d.cost);
            end
        end
        fwritejson(done,struct('ok',true)); idle=false;
    end
    if idle, pause(.25); end
end
end

function p=makePolicy(p,path)
w=jsondecode(fileread(path)); net=p.actor;
for k=1:3
    layer=["hidden1","hidden2","output"];
    for pair=["Weights","Bias"]
        z=net.Learnables.Layer==layer(k) & net.Learnables.Parameter==pair;
        if pair=="Weights", name=['w' num2str(k)]; else, name=['b' num2str(k)]; end
        net.Learnables.Value{z}=dlarray(reshape(single(w.(name)),size(net.Learnables.Value{z})));
    end
end
p.actor=net; p=candidate_mirror(p);
end

function score=oneTrial(p,ctx,s)
if strcmp(s.side,'L'), direction="turn_left"; else, direction="turn_right"; end
path=reference_path_library(direction,struct('radius',s.radius,'arcAngle',deg2rad(s.angle), ...
    'leadIn',s.lead,'leadOut',s.tail));
init=struct('s',2,'ey',s.ey,'ePsi',deg2rad(s.heading));
duration=path.totalLength/s.speed+30;
v=init_pfcs18_params(); v.plant.Calpha0=1.1*v.plant.Calpha0;
force=struct('time_s',[0;1;1.2;2.8;3;duration],'lateral_force_n',zeros(6,1),'application_height_m',1);
plant=pfcs_mismatch_plant("constant_load_force_test",v,0,0,force);
wall=tic;
r=rl_td3_scenario_runner(path,s.speed,"variant","SENS-IDEAL-SYNC",s.seed, ...
     init,duration,p,struct(),ctx,plant);
score=struct('scene',s.id,'complete',false,'cost',1000,'initial_cm',NaN,'straight_cm',NaN,'bend_cm',NaN, ...
    'safe',false,'ticks',0,'elapsed',toc(wall),'status',string(r.execution_status));
if ~isfield(r,'termination') || ~isfield(r,'logs') || ~isfield(r.logs,'policy_trace'), return; end
score.complete=strcmp(r.termination.logical_reason,'PATH_END_REACHED');
if ~score.complete, return; end
assert(r.meta.truth_isolation_wiring_verified);
[t,ix]=unique(double(r.logs.controller.t(:)),'last'); diag=double(r.logs.controller.values(ix,:));
[pt,idx]=unique(double(r.logs.policy_trace.t(:)),'last'); assert(isequal(t,pt));
valid=t<=r.termination.logical_time_s+1e-8 & diag(:,11)>.5;
z=double(r.logs.policy_trace.values(idx(valid),:)); ts=t(valid);
assert(max(abs(z(:,1)*200-diag(valid,1)*100))<1e-3);
ey=z(:,1)*200; curve=abs(z(:,7))>1e-7; assert(any(curve));
bend=curve | (ts>ts(find(curve,1,'last')) & ts<=ts(find(curve,1,'last'))+6+1e-8);
initial=ts<6; straight=~initial & ~bend;
score.initial_cm=sqrt(mean(ey(initial).^2)); score.straight_cm=sqrt(mean(ey(straight).^2));
score.bend_cm=sqrt(mean(ey(bend).^2)); score.ticks=sum(valid);
score.mirror_defect=max(abs(double(extractdata(predict(p.actor,dlarray(single(z(:,1:12).'),'CB'))))+ ...
    double(extractdata(predict(p.actor,dlarray(single(z(:,1:12).').*single([-1;-1;1;-ones(9,1)]),'CB'))))));
assert(score.mirror_defect<3e-6);
commands=z(:,14); tr=r.logs.truth; tv=tr.values(tr.t<=ts(end)+1e-8,:);
score.safe=all(diag(valid,5)>.5 & diag(valid,10)<.5 & diag(valid,30)<.5) && ...
    all(abs(commands)<=deg2rad(32)+1e-8) && all(abs(diff([0;commands]))<=deg2rad(3.2)+1e-8) && ...
    all(abs(tv(:,7))<=deg2rad(33)+1e-8) && all(abs(tv(:,8))<=deg2rad(16)+1e-8);
if score.safe, score.cost=score.bend_cm+.32*score.straight_cm+.018*score.initial_cm; end
end

function fwritejson(file,data)
temp=[char(file) '.tmp']; fid=fopen(temp,'w'); assert(fid>=0);
fwrite(fid,jsonencode(data)); fclose(fid); movefile(temp,file);
end
