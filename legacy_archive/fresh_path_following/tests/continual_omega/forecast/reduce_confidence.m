function reduce_confidence(parent,output)
% Reweight old sufficient statistics without moving the last applied control policy.
l=load(parent,'checkpoint'); checkpoint=l.checkpoint; original=checkpoint;
bodyInfo=reshape(checkpoint.registers(7:15),3,3); effective=bodyInfo(3,3);
factor=min(1,30/max(30,effective));
checkpoint.registers=checkpoint.registers*factor;
checkpoint.extra(1:84)=checkpoint.extra(1:84)*factor;
assert(isequaln(checkpoint.model,original.model) && isequal(checkpoint.extra(85:95),original.extra(85:95)));
assert(checkpoint.version==original.version && checkpoint.count==original.count);
for k=1:2
    if k==1
        A=reshape(original.registers(7:15),3,3); b=reshape(original.registers(16:21),3,2);
        B=reshape(checkpoint.registers(7:15),3,3); c=reshape(checkpoint.registers(16:21),3,2);
    else
        A=reshape(original.extra(1:64),8,8); b=original.extra(65:72);
        B=reshape(checkpoint.extra(1:64),8,8);c=checkpoint.extra(65:72);
    end
    assert(norm((A\b)-(B\c),'fro')<1e-7);
end
if ~isfolder(fileparts(output)),mkdir(fileparts(output));end
save(output,'checkpoint','effective','factor','-v7');
end
