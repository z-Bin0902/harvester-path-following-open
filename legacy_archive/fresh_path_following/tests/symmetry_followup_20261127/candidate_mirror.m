function candidate = candidate_mirror(frozen)
%CANDIDATE_MIRROR Exact reflection projection of the frozen M-s04 increment.
% The current policy runner accepts the returned policy without modification.
assert(~frozen.UseExplorationPolicy);
old = frozen.actor;
layers = old.Layers;
assert(isequal(string({layers.Name}),["input","hidden1","relu1","hidden2","relu2","output","normalized_increment"]));
signs = -ones(1,12,'single'); signs(3) = 1;
W1 = layers(2).Weights; b1 = layers(2).Bias;
W2 = layers(4).Weights; b2 = layers(4).Bias;
W3 = layers(6).Weights; b3 = layers(6).Bias;
assert(size(W1,2)==12 && size(W3,1)==1 && size(W1,1)==size(W2,2));
one = fullyConnectedLayer(2*size(W1,1),'Name','hidden1_pair');
one.Weights = [W1; W1.*signs]; one.Bias = [b1;b1];
two = fullyConnectedLayer(2*size(W2,1),'Name','hidden2_pair');
two.Weights = blkdiag(W2,W2); two.Bias = [b2;b2];
out = fullyConnectedLayer(2,'Name','output_pair');
out.Weights = blkdiag(W3,W3); out.Bias = [b3;b3];
project = fullyConnectedLayer(1,'Name','mirror_projection');
project.Weights = single([.5,-.5]); project.Bias = single(0);
candidate = frozen;
candidate.actor = dlnetwork([featureInputLayer(12,'Normalization','none','Name','input')
    one
    reluLayer('Name','relu1_pair')
    two
    reluLayer('Name','relu2_pair')
    out
    tanhLayer('Name','bounded_pair')
    project]);
% Include both reflection signs and the reflection-invariant speed channel.
X = single(reshape(sin(1:120),12,10));
predictOn = @(net,x) extractdata(predict(net,dlarray(x,'CB')));
y = predictOn(candidate.actor,X);
expected = .5*(predictOn(old,X)-predictOn(old,signs.'.*X));
assert(max(abs(y-expected),[],'all') < 3e-6);
assert(max(abs(y+predictOn(candidate.actor,signs.'.*X)),[],'all') < 3e-6);
end
