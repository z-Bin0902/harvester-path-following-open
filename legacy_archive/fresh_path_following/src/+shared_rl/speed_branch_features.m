function h=speed_branch_features(w,o,c)
%SPEED_BRANCH_FEATURES Isolated, algebraically identical shared Actor features.
b=size(o.history,3);h=dlarray(zeros(c.network.memory,b,'single'));mask=reshape(o.mask,c.history_length,b);
for k=1:c.history_length
 x=reshape(o.history(:,k,:),c.feature_count,b);
 z=1./(1+exp(-(w.Wz*x+w.Uz*h+w.bz)));r=1./(1+exp(-(w.Wr*x+w.Ur*h+w.br)));
 proposed=(1-z).*tanh(w.Wn*x+w.Un*(r.*h)+w.bn)+z.*h;
 h=mask(k,:).*proposed+(1-mask(k,:)).*h;
end
h=max(w.F1*[h;o.preview]+w.b1,0);h=max(w.F2*h+w.b2,0);
end
