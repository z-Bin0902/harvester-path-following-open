function joint_fusion_sfun(b)
b.NumDialogPrms=3;
b.DialogPrmsTunable=repmat({'Nontunable'},1,3);
b.NumInputPorts=5; b.NumOutputPorts=3;
b.SetPreCompInpPortInfoToDynamic; b.SetPreCompOutPortInfoToDynamic;
inputs=[12,mhe_joint_output_schema().estimateWidth,1,30,1];
outputs=[1,30,numel(continuous_trace_names())];
for k=1:numel(inputs)
    b.InputPort(k).Dimensions=inputs(k);
    b.InputPort(k).DirectFeedthrough=true; b.InputPort(k).SamplingMode='Sample';
end
for k=1:numel(outputs)
    b.OutputPort(k).Dimensions=outputs(k); b.OutputPort(k).SamplingMode='Sample';
end
b.SampleTimes=[b.DialogPrm(1).Data.policy.cfg.Ts,0]; b.SimStateCompliance='DefaultSimState';
b.RegBlockMethod('PostPropagationSetup',@setupState);
b.RegBlockMethod('InitializeConditions',@initialize);
b.RegBlockMethod('Outputs',@compute);
b.RegBlockMethod('Update',@commit);
end

function setupState(b)
b.NumDworks=2;
names={'committed','pending'};
for k=1:2
    b.Dwork(k).Name=names{k}; b.Dwork(k).Dimensions=18; b.Dwork(k).DatatypeID=0;
    b.Dwork(k).Complexity='Real'; b.Dwork(k).UsedAsDiscState=k==1;
end
end

function initialize(b)
cfg=b.DialogPrm(1).Data;
h=zeros(18,1); h(17:18)=-1;
if cfg.mode=="error", h(7)=cfg.trust.alpha_initial; end
b.Dwork(1).Data=h; b.Dwork(2).Data=h;
end

function compute(b)
diag=b.InputPort(4).Data;
[applied,h,trace]=continuous_step(b.CurrentTime,b.InputPort(1).Data,b.InputPort(2).Data,b.InputPort(3).Data, ...
    diag,b.InputPort(5).Data,b.Dwork(1).Data,b.DialogPrm(1).Data,b.DialogPrm(2).Data,b.DialogPrm(3).Data);
learner=joint_learner(); cfg=b.DialogPrm(1).Data;
valid=trace(11)>.5;
action=learner.request(b.CurrentTime,trace(19:40),diag(3),diag(1), ...
    valid,trace(7),trace(1),trace(12));
[rl,action]=rl_td3_preview_action(action,trace(1),cfg.policy.cfg);
if trace(7)>0
    limits=struct('alpha_max',1,'command_max_rad',cfg.policy.cfg.action_upper_rad, ...
        'command_increment_max_rad',cfg.policy.cfg.action_step_rad);
    mix=fusion_command_mix(trace(3),rl,trace(1),trace(7),limits); applied=mix.command_rad;
end
trace([4 5 12])=[rl;applied;action]; learner.issued(b.CurrentTime,applied);
b.Dwork(2).Data=h; diag(13)=applied;
b.OutputPort(1).Data=applied; b.OutputPort(2).Data=diag; b.OutputPort(3).Data=trace;
end

function commit(b)
learner=joint_learner(); learner.commit(b.CurrentTime);
b.Dwork(1).Data=b.Dwork(2).Data;
end
