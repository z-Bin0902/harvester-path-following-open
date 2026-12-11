function summary=s1_unit(root,out)
%S1_UNIT Zero-Plant tests of docs/RL_SCHEDULE_S1_PROTOCOL.md.
%   U1 hook absent: anmpc_core_step bitwise equal to the pre-edit snapshot (timing fields excluded)
%   U2 constant and bend schedules with gain 1 bitwise equal to the hook-free core
%   U3 constant 0.5 / 2 hold g from the first tick and change the command; bend 2 follows the RTI
%      trigger with at most x1.2 per tick inside [0.5, 2]
%   U4 runner accepts a valid schedule and rejects bad mode, gain, fields and Fixed-MPC scope
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('anmpc_core_step'),fullfile(root,'src','anmpc_core_step.m')));
ids=["U1","U2","U3","U4"];
handles={@()u1(here),@()u2(),@()u3(),@()u4(root)};
results=cell(1,4);
for i=1:4
    watch=tic;
    try
        [passed,detail]=handles{i}(); rec=struct('id',ids(i),'passed',passed,'detail',detail,'error',"");
    catch ME
        rec=struct('id',ids(i),'passed',false,'detail',struct(),'error',string(getReport(ME,'extended','hyperlinks','off')));
    end
    rec.seconds=toc(watch); results{i}=rec;
    fprintf('%s passed=%d (%.1f s)\n',ids(i),rec.passed,rec.seconds);
    if strlength(rec.error)>0, fprintf(2,'%s\n',rec.error); end
end
summary=struct('passed',all(cellfun(@(r)r.passed,results)),'results',{results},'vehicle_trajectories',0,'conclusion_allowed',false);
fid=fopen(fullfile(out,'unit_summary_s1.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNIT_S1 passed=%d\n',summary.passed);
end

function [ccfg,nom,seq]=setupCore()
% MP5H-like core: second-order actuator at P_eff, steady_state_blend reference, 1.25 m/s.
% Synthetic straight -> R5.2 bend (ticks 15-30) -> straight sequence; the preview is in ticks.
ccfg=anmpc_config(); nom=anmpc_nominal_model();
ccfg.actuatorModel="second"; nom.actuator=struct('wn',2.217,'zeta',.565,'offset',0,'rate',ccfg.rateMax);
ccfg.referenceModel="steady_state_blend"; ccfg.referenceBlendSpeeds=[0.8 2.0];
vx=1.25; N=50; kAt=@(k)double(k>=15 && k<=30)/5.2; seq=cell(1,N);
for k=1:N
    fb=struct('e_y',.3*exp(-k/10)+.02*sin(k/3),'e_psi',.05*sin(k/5),'vy',.01*sin(k/4), ...
        'r',vx*kAt(k)+.01*cos(k/6),'delta',deg2rad(5)*sin(k/7),'vx',vx, ...
        'kappaPrev',arrayfun(@(j)kAt(k+j),0:ccfg.Np),'enable',true,'deltaDot',deg2rad(3)*cos(k/7));
    seq{k}=fb;
end
end

function rec=runSeq(ccfg,nom,seq)
anmpc_terminal_weight("reset"); mem=[]; N=numel(seq);
rec=struct('u',zeros(1,N),'lastU',zeros(1,N),'fail',zeros(1,N),'fault',false(1,N),'cost',zeros(1,N), ...
    'exitflag',zeros(1,N),'fallback',zeros(1,N),'nl',zeros(1,N),'g',nan(1,N));
rec.plan=cell(1,N); rec.z0=cell(1,N); rec.slack=cell(1,N); rec.status=strings(1,N);
for k=1:N
    [u,o,mem]=anmpc_core_step(seq{k},nom.modelGain(:),mem,nom,ccfg);
    rec.u(k)=u; rec.plan{k}=mem.plan; rec.z0{k}=mem.z0; rec.lastU(k)=mem.lastU; rec.fail(k)=mem.failCount;
    rec.fault(k)=mem.fault; rec.status(k)=o.status; rec.cost(k)=o.cost; rec.exitflag(k)=o.exitflag;
    rec.slack{k}=o.slack; rec.fallback(k)=o.fallbackCode; rec.nl(k)=o.nlMode;
    if isfield(mem,'weightScale'), rec.g(k)=mem.weightScale; end
end
end

function c=withSchedule(ccfg,mode,gain)
c=ccfg; c.weightSchedule=struct('mode',string(mode),'gain',gain,'gMin',.5,'gMax',2,'slewRatio',1.2);
end

%% U1
function [passed,detail]=u1(here)
before=fullfile(here,'source_before'); name='anmpc_core_step';
[ccfg,nom,seq]=setupCore();
addpath(before,'-begin'); clear(name); rehash path; restore=onCleanup(@()leave(before,name));
assert(strcmp(which(name),fullfile(before,[name '.m'])));
old=runSeq(ccfg,nom,seq);
rmpath(before); clear(name); rehash path;
assert(endsWith(which(name),fullfile('src',[name '.m'])));
new=runSeq(ccfg,nom,seq);
passed=isequaln(old,new);
detail=struct('bitwise_equal',passed,'ticks',numel(seq),'nl_ticks',nnz(new.nl),'max_abs_u_difference',max(abs(old.u-new.u)));
end

function leave(before,name)
if contains(path,before), rmpath(before); end
clear(name); rehash path
end

%% U2
function [passed,detail]=u2()
[ccfg,nom,seq]=setupCore();
base=runSeq(ccfg,nom,seq); base=rmfield(base,'g');
c1=runSeq(withSchedule(ccfg,"constant",1),nom,seq); b1=runSeq(withSchedule(ccfg,"bend",1),nom,seq);
okC=isequaln(rmfield(c1,'g'),base) && all(c1.g==1); okB=isequaln(rmfield(b1,'g'),base) && all(b1.g==1);
passed=okC && okB; detail=struct('constant_gain1_equal',okC,'bend_gain1_equal',okB);
end

%% U3
function [passed,detail]=u3()
[ccfg,nom,seq]=setupCore(); base=runSeq(ccfg,nom,seq);
c2=runSeq(withSchedule(ccfg,"constant",2),nom,seq); c05=runSeq(withSchedule(ccfg,"constant",.5),nom,seq);
b2=runSeq(withSchedule(ccfg,"bend",2),nom,seq);
okConst=all(c2.g==2) && all(c05.g==.5) && max(abs(c2.u-base.u))>1e-6 && max(abs(c05.u-base.u))>1e-6;
% Expected bend sequence from the RTI trigger: target 2 while nl, else 1; x1.2 per tick; first tick at target.
nLook=min(round(ccfg.lookaheadTime/ccfg.Ts)+1,ccfg.Np+1); expected=zeros(1,numel(seq)); trig=false(1,numel(seq));
for k=1:numel(seq)
    trig(k)=max(abs(seq{k}.kappaPrev(1:nLook)))>ccfg.kappaSwitch; target=1+trig(k);
    if k==1, expected(k)=target; else, expected(k)=min(max(target,expected(k-1)/1.2),expected(k-1)*1.2); end
end
ratio=b2.g(2:end)./b2.g(1:end-1);
okBend=isequal(logical(b2.nl),trig) && max(abs(b2.g-expected))<=1e-12 && max(ratio)<=1.2+1e-12 && ...
    min(ratio)>=1/1.2-1e-12 && max(b2.g)==2 && b2.g(1)==1 && b2.g(end)==1 && all(b2.g>=.5 & b2.g<=2) && ...
    max(abs(b2.u-base.u))>1e-6;
noFallback=all([c2.fallback,c05.fallback,b2.fallback]==0);
passed=okConst && okBend && noFallback;
detail=struct('constant_ok',okConst,'bend_ok',okBend,'no_fallback',noFallback,'bend_trigger_ticks',nnz(trig), ...
    'bend_g',b2.g,'max_abs_u_change_c2_deg',rad2deg(max(abs(c2.u-base.u))), ...
    'max_abs_u_change_c05_deg',rad2deg(max(abs(c05.u-base.u))),'max_abs_u_change_b2_deg',rad2deg(max(abs(b2.u-base.u))));
end

%% U4
function [passed,detail]=u4(root)
S=unified_scenes(root); d=S.scenes{6}; a=d.row;
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
D=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC",'estimator_profile',"JOINT_PAPER", ...
    'arrival_penalty_mode',"joint",'stop_at_path_end',true,'input_reconstruction',"linear_measured", ...
    'curvature_reconstruction',"path_station",'published_state',"estimate", ...
    'actuator_identification',true,'mpc_actuator_model',"second",'mpc_actuator_source',"mhe", ...
    'actuator_identification_gate',"burst_hybrid",'mpc_reference_model',"steady_state_blend");
c={};
s=D; s.mpc_weight_schedule=struct('mode',"bend",'gain',2); c(end+1,:)={"valid_bend",s,'PFCS:FixedMpcRunner:PositiveScalar'};
s=D; s.mpc_weight_schedule=struct('mode',"constant",'gain',.5); c(end+1,:)={"valid_constant",s,'PFCS:FixedMpcRunner:PositiveScalar'};
s=D; s.mpc_weight_schedule=struct('mode',"ramp",'gain',2); c(end+1,:)={"bad_mode",s,'PFCS:FixedMpcRunner:WeightSchedule'};
s=D; s.mpc_weight_schedule=struct('mode',"bend",'gain',3); c(end+1,:)={"bad_gain",s,'PFCS:FixedMpcRunner:WeightSchedule'};
s=D; s.mpc_weight_schedule=struct('mode',"bend",'gain',2,'slew',1.5); c(end+1,:)={"extra_field",s,'PFCS:FixedMpcRunner:WeightSchedule'};
s=struct('enabled',false,'mode',"M0",'mpc_weight_schedule',struct('mode',"bend",'gain',2));
c(end+1,:)={"fixed_scope",s,'PFCS:FixedMpcRunner:WeightScheduleScope'};
detail.cases={}; passed=true; w=tic;
for i=1:size(c,1)
    try
        fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
            struct('s',2,'ey',.4,'ePsi',0),struct('rhoCalpha',-1),a.requested_duration_s,ctx,c{i,2},[]);
        id="NO_ERROR";
    catch ME
        id=string(ME.identifier);
    end
    detail.cases{end+1}=struct('name',c{i,1},'expected',string(c{i,3}),'observed',id);
    passed=passed && id==string(c{i,3});
end
fixed_mpc_scenario_runner("reset"); passed=passed && toc(w)<60; detail.seconds=toc(w);
end
