function shift=align(x,A,D,lam,keep,gain,plan)
% Preserve the nominal learning-branch state path from keep at this plan.
% Only exchange the affine sensitivities from gain. The optimizer remains free to move.
shift=gain;
z=x(3:5);last=x(6);dz=0;du=0;
for k=1:5
    q=[z;plan(k);last;1;dz;du];
    shift(6,:,k)=shift(6,:,k)+q'*(keep(:,:,k)-gain(:,:,k));
    assert(max(abs(q'*(keep(:,:,k)-shift(:,:,k))))<1e-9)
    step=(A+lam(k)*D)'*q(1:6)+keep(:,:,k)'*q;
    dz=step(1);du=plan(k)-last;z=z+step;last=plan(k);
end
end
