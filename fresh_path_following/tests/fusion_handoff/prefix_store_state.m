function prefix_store_state(simOut,job)
file=simOut.SimulationMetadata.ModelInfo.LoggingInfo.OperatingPointLoggingFile;
assert(isfile(file));last=load(file,'LatestVariableName');slot=char(last.LatestVariableName);
blob=load(file,slot);op=blob.(slot);
assert(isa(op,'Simulink.op.ModelOperatingPoint') && abs(op.snapshotTime-job.checkpoint_s)<=.011);
ds=op.loggedStates;assert(isa(ds,'Simulink.SimulationData.Dataset'));
n=ds.numElements;parts=cell(n,1);names=cell(n,1);sizes=zeros(n,1);
for k=1:n
    state=ds.getElement(k);path=state.BlockPath.getBlock(state.BlockPath.getLength);
    names{k}=[char(path) '/' char(state.Name)];
    value=state.Values;
    if isa(value,'timeseries'),value=value.Data;end
    if istimetable(value),value=value.Variables;end
    assert(isnumeric(value)||islogical(value),'Unexpected state representation %s',class(value));
    parts{k}=double(value(:));sizes(k)=numel(parts{k});
end
values=vertcat(parts{:});time=op.snapshotTime;
dst=fullfile(job.directory,'fork_states.mat');tmp=[dst '.partial.mat'];
save(tmp,'names','sizes','values','time','-v7.3');movefile(tmp,dst,'f');
% Keep the original native object, including its nonpublic integration state.
stable=fullfile(job.directory,'native_operating_point.mat');
if ~strcmp(char(file),stable),movefile(file,stable,'f');end
end
