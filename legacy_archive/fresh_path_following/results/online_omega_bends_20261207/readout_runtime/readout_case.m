function readout_case(root,out,job,base,policy,release)
folder=job.directory; assert(startsWith(string(folder)+filesep,string(out)+filesep));
p=jsondecode(fileread(fullfile(out,'protocol.json')));
assert(strcmp(release.policy.sha256,p.release.sha256));
w=jsondecode(fileread(fullfile(root,p.actor.file)));
c=job.scene; d=base.d; d.path=bend_path(c.geometry,c.turns);
ts=d.path.totalLength/2+30; d.row.path_id=string(c.id);d.row.path_library_name="compound_omega";
d.row.speed_mps=2;d.row.sensor_profile_id="SENS-IDEAL-SYNC";d.row.random_seed=c.seed;
d.row.requested_duration_s=ts;d.row.path_total_length_m=d.path.totalLength;d.row.path_segment_count=d.path.nSegments;
sg=d.path.segments; segments=[[sg.s0]',[sg.length]',[sg.kappa0]',[sg.kappa1]'];
writematrix(segments,fullfile(folder,'segments.csv'));
x=init_pfcs18_params();x.plant.Calpha0=1.1*x.plant.Calpha0;x.plant.steerWn=2.217;x.plant.steerZeta=.565;
side=struct('time_s',[0;ts/2;ts],'lateral_force_n',zeros(3,1),'application_height_m',1);
plant=pfcs_mismatch_plant('constant_load_force_test',x,0,0,side);
fx=wave_force_input(ts,c); init=struct('s',2,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
learner=ReadoutBendLearner(w,p.learner,job,c,segments,ts);
joint_learner(learner);cleanup=onCleanup(@()joint_learner([]));
ctx=base.decl.run_context;ctx.training_exploration=false;
started=tic; native=fullfile(folder,'run.mat');
try
    r=joint_rl_runner(d.path,2,"variant","SENS-IDEAL-SYNC",c.seed,init,ts,policy,struct(),ctx,plant,fx);
catch err
    detail=getReport(err,'extended','hyperlinks','off');
    if ~contains(lower(detail),'step size') && ~contains(lower(detail),'nonlinear iteration'),rethrow(err);end
    r=struct('execution_status',"FAILED",'error',detail);
end
wall=toc(started);known=isfield(r,'logs') && isfield(r,'termination') && isfinite(r.termination.logical_time_s);
s=struct('id',c.id,'arm',job.arm,'known',known,'complete',false,'termination',"SIMULATION_EXCEPTION", ...
    'wall_s',wall,'steps',0,'updates',0,'checkpoint',release.policy.sha256,'study_hash',job.study_hash, ...
    'faults',0,'fallback',0,'violations',[0 0 0 0]);
if known
    stop=r.termination.logical_time_s; reason=string(r.termination.logical_reason);
    learner.finalize(stop,reason);
    s.termination=reason;s.stop_s=stop;s.complete=(reason=="PATH_END_REACHED");
    assert(r.meta.truth_isolation_wiring_verified);
end
learning=learner.recordBend();s.steps=max(0,size(learning.ticks,1)-1);
s.updates=size(learning.updates,1);s.events=size(learning.events,1);s.penalized=learner.penalized;
tmp=fullfile(folder,'run.partial.mat');save(tmp,'r','learning','job','-v7.3');movefile(tmp,native,'f');
writematrix(learning.ticks,fullfile(folder,'ticks.csv'));writematrix(learning.updates,fullfile(folder,'updates.csv'));
writematrix(learning.events,fullfile(folder,'events.csv'));
writematrix(learning.features,fullfile(folder,'value_features.csv'));writematrix(learning.fits,fullfile(folder,'fits.csv'));
bend_json(fullfile(folder,'checkpoint.json'),struct('head',learner.theta,'value',learner.valueWeights));
if known
    score=unified_analyze(r,d,"RL",wall,1,folder,[]);
    s.faults=score.fault_count;s.fallback=score.fallback_count;
    s.violations=[score.command_angle_violations,score.command_rate_violations,score.physical_angle_violations,score.physical_rate_violations];
    s.header_offset=score.control_point_x_m;
    applied=r.logs.applied;[at,ix]=unique(applied.t(:),'last'); active=at<=stop+1e-8;at=at(active);ix=ix(active);
    [hit,j]=ismembertol(learning.ticks(:,1),at,1e-8,'DataScale',1);assert(nnz(hit)>=numel(at)-1 && any(hit));
    s.command_error=max(abs(learning.ticks(hit,12)-applied.values(ix(j(hit)),1)));assert(s.command_error<1e-10);
end
bend_json(fullfile(folder,'result.json'),s);
end
