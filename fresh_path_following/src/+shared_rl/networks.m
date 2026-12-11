function varargout = networks(op,varargin)
%NETWORKS Small explicit GRU, using dlarray automatic differentiation.
switch string(op)
    case "initialize"
        c=varargin{1}; old=rng; cleanup=onCleanup(@()rng(old)); %#ok<NASGU>
        rng(c.network.seed,'twister');
        varargout={make(c,false),make(c,true),make(c,true)};
    case {"actor","actor_logit"}
        p=varargin{1}; o=varargin{2}; c=varargin{3};
        z=encode(p,o,c); z=max(p.F1*z+p.b1,0); z=max(p.F2*z+p.b2,0);
        raw=p.out*z+p.bo;
        if string(op)=="actor", varargout={tanh(raw)};
        else, varargout={raw}; end
    case "critic"
        p=varargin{1}; o=varargin{2}; a=varargin{3}; c=varargin{4};
        z=[encode(p,o,c);a]; z=max(p.F1*z+p.b1,0); z=max(p.F2*z+p.b2,0);
        varargout={p.out*z+p.bo};
    otherwise
        error('SharedRL:NetworkOperation','Unknown network operation.');
end
end
function p=make(c,critic)
h=c.network.memory; f=c.feature_count; w=c.network.hidden;
p=struct('Wz',weight(h,f),'Uz',weight(h,h),'bz',zero(h), ...
    'Wr',weight(h,f),'Ur',weight(h,h),'br',zero(h), ...
    'Wn',weight(h,f),'Un',weight(h,h),'bn',zero(h), ...
    'F1',weight(w,h+c.preview_count+double(critic)),'b1',zero(w), ...
    'F2',weight(w,w),'b2',zero(w),'out',weight(1,w)*.01,'bo',zero(1));
end
function a=weight(m,n)
a=dlarray(single(randn(m,n)*sqrt(2/(m+n))));
end
function a=zero(m)
a=dlarray(zeros(m,1,'single'));
end
function h=encode(p,o,c)
b=size(o.history,3); h=dlarray(zeros(c.network.memory,b,'single'));
mask=reshape(o.mask,c.history_length,b);
for k=1:c.history_length
    x=reshape(o.history(:,k,:),c.feature_count,b);
    z=sigmoid(p.Wz*x+p.Uz*h+p.bz); r=sigmoid(p.Wr*x+p.Ur*h+p.br);
    proposed=(1-z).*tanh(p.Wn*x+p.Un*(r.*h)+p.bn)+z.*h;
    h=mask(k,:).*proposed+(1-mask(k,:)).*h;
end
h=[h;o.preview];
end
function z=sigmoid(x)
z=1./(1+exp(-x));
end
