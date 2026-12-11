function speed_branch_sfunction(block,mode)
%SFUNCTION Shared adapter setup. Kept separate Sensor-only and Sensor/MHE ports.
block.NumDialogPrms=1; block.DialogPrmsTunable={'Nontunable'};
c=block.DialogPrm(1).Data;
assert(c.mode==string(mode),'SharedRL:Mode','Adapter and context execution modes differ.');
s=shared_rl.schema(c.cfg);
block.NumInputPorts=1+double(mode=="FUSION"); block.NumOutputPorts=3;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
inputs=[12,15]; outputs=[1,30,s.width];
for k=1:block.NumInputPorts
    block.InputPort(k).Dimensions=inputs(k); block.InputPort(k).DirectFeedthrough=true;
    block.InputPort(k).SamplingMode='Sample';
end
for k=1:3
    block.OutputPort(k).Dimensions=outputs(k); block.OutputPort(k).SamplingMode='Sample';
end
block.SampleTimes=[c.cfg.Ts,0]; block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@post);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputsAtTick);
block.RegBlockMethod('Update',@commit);
end
function f=engine(mode)
f=@shared_rl.speed_branch_runtime; if mode=="FUSION", f=@shared_rl.speed_branch_fusion_runtime; end
end
function post(b)
c=b.DialogPrm(1).Data; f=engine(c.mode); v=f("pack",c,f("init",c)); s=shared_rl.schema(c.cfg);
widths=[numel(v),numel(v),31+s.width,1];
names={'committed','pending','cached_outputs','cached_time'}; b.NumDworks=4;
for k=1:4
    b.Dwork(k).Name=names{k}; b.Dwork(k).Dimensions=widths(k);
    b.Dwork(k).DatatypeID=0; b.Dwork(k).Complexity='Real'; b.Dwork(k).UsedAsDiscState=k==1;
end
end
function initialize(b)
c=b.DialogPrm(1).Data; f=engine(c.mode); v=f("pack",c,f("init",c));
b.Dwork(1).Data=v; b.Dwork(2).Data=v;
b.Dwork(3).Data=zeros(b.Dwork(3).Dimensions,1); b.Dwork(4).Data=-inf;
end
function outputsAtTick(b)
if abs(b.CurrentTime-b.Dwork(4).Data)>1e-10
    c=b.DialogPrm(1).Data; f=engine(c.mode); m=f("unpack",c,b.Dwork(1).Data);
    if c.mode=="FUSION"
        [m,u,d,v]=f("step",c,m,b.CurrentTime,b.InputPort(1).Data,b.InputPort(2).Data);
    else
        tick=round(b.CurrentTime/c.cfg.Ts);
        assert(abs(b.CurrentTime-tick*c.cfg.Ts)<1e-9,'SharedRL:Tick','Off-grid sample.');
        input=struct('tick',tick,'sensor',b.InputPort(1).Data,'mode',"STANDALONE");
        [m,o]=f("outputs",c,m,input); m=f("commit",c,m,tick);
        u=o.command; [d,v]=shared_rl.trace(o,c.cfg);
    end
    b.Dwork(2).Data=f("pack",c,m); b.Dwork(3).Data=[u;d;v]; b.Dwork(4).Data=b.CurrentTime;
end
v=b.Dwork(3).Data;
b.OutputPort(1).Data=v(1); b.OutputPort(2).Data=v(2:31); b.OutputPort(3).Data=v(32:end);
end
function commit(b)
b.Dwork(1).Data=b.Dwork(2).Data;
end
