function p = dense_runtime_policy(frozen, network, project)
% Build an independent inference actor and preserve the original action and reward settings.
if nargin<3, project=true; end
if isstruct(network), w=network; else, w=jsondecode(fileread(network)); end
W1=single(w.w1); W2=single(w.w2); W3=reshape(single(w.w3),1,[]);
b1=single(w.b1(:)); b2=single(w.b2(:)); b3=single(w.b3);
n=size(W1,2);
assert(ismember(n,[12 22]) && isequal(size(W2),[64 64]) && ~frozen.UseExplorationPolicy);
p=frozen; p.cfg.observation_dimension=n;
if n==22
    p.schema_version="PFCS_DENSE_90_POLICY";
    p.cfg.preview_times_s=(1:13)/5;
    p.cfg.observation_names=[reshape(frozen.cfg.observation_names(1:9),[],1);compose("curvature_%.1fs",p.cfg.preview_times_s(:))];
    if isfield(p,'observation_dimension'),p.observation_dimension=n;end
end
if project
    signs=-ones(1,n,'single'); signs(3)=1;
    W1=[W1;W1.*signs]; b1=[b1;b1];
    W2=blkdiag(W2,W2); b2=[b2;b2];
    W3=blkdiag(W3,W3); b3=[b3;b3];
end
base=[featureInputLayer(n,'Normalization','none','Name','input')
    affine('hidden1',W1,b1)
    reluLayer('Name','relu1')
    affine('hidden2',W2,b2)
    reluLayer('Name','relu2')
    affine('output',W3,b3)
    tanhLayer('Name','normalized_increment')];
if project,base=[base;affine('mirror_projection',single([0.5,-0.5]),single(0))];end
p.actor=dlnetwork(base);
assert(numel(p.cfg.observation_names)==n);
end

function l=affine(name,W,b)
l=fullyConnectedLayer(size(W,1),'Name',name);
l.Weights=W; l.Bias=b(:);
end
