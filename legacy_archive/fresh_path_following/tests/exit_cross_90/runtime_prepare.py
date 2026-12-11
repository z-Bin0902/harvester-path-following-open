"""Build study-local S-functions that restore the committed buffers only at initialization."""
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/exit_cross_90/runtime'
OUT.mkdir(parents=True,exist_ok=True)
sensor=(ROOT/'src/sensor_sfun.m').read_text().replace('function sensor_sfun(block)','function runtime_exit_sensor(block)',1)
marker='block.Dwork(24).Data = zeros(12, 1);'
assert sensor.count(marker)==1
sensor=sensor.replace(marker,marker+"""
% Restore the last committed buffers BEFORE the first straight control tick, using absolute sample IDs.
stored=scfg.exit_checkpoint;
assert(~scfg.applyNoise && ~scfg.applyDelay && ~scfg.applyQuant);
n=zeros(4,1);
for c=1:4
    stream=stored.streams(c); n(c)=numel(stream.sampleId);
    assert(isequal(stream.sampleId(:),(1:n(c)).'));
    tBuf=block.Dwork(3*c-1).Data; vBuf=reshape(block.Dwork(3*c).Data,scfg.channels(c).dim,[]);
    tBuf(1:n(c))=stream.tSample; vBuf(:,1:n(c))=stream.values;
    block.Dwork(3*c-1).Data=tBuf;block.Dwork(14+2*c).Data=tBuf;
    block.Dwork(3*c).Data=vBuf(:);block.Dwork(15+2*c).Data=vBuf(:);
end
block.Dwork(1).Data=n; block.Dwork(15).Data=n;
block.Dwork(14).Data=stored.last_snapshot;block.Dwork(24).Data=stored.last_snapshot;""")
controller=(ROOT/'results/dense_preview_90/runtime/harness/dense_runtime_controller.m').read_text().replace('function dense_runtime_controller(block)','function runtime_exit_controller(block)',1)
for n in (1,2):
    marker=f'b.Dwork({n}).Data = zeros(7,1);'
    assert controller.count(marker)==1
    controller=controller.replace(marker,f'b.Dwork({n}).Data = b.DialogPrm(4).Data.exit_history;')
for name,src in [('runtime_exit_sensor.m',sensor),('runtime_exit_controller.m',controller)]:
    path=OUT/name
    if not path.exists() or path.read_text()!=src:path.write_text(src)
