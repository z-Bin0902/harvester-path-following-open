function aux=equilibrium_aux(items,ids,seq,index,anchor,c)
ticks=index.tick(ids);old=ids<=1800;
bound=.20*ones(1,64);bound(ticks<=2)=.32;bound(old & ticks>=60)=.04;
aux=struct('error_bound',single(deg2rad(bound)/c.step), ...
 'retention_mask',zeros(1,64,'single'),'retention_bound',zeros(1,64,'single'), ...
 'sequence_obs',shared_rl.equilibrium_sampling('observations',items(seq(:).')));
aux.retention_mask(old)=single(anchor.mask(ids(old)));aux.retention_bound(old)=anchor.bound(ids(old));
aux.protection_masks=single([ticks<=2;old & ticks>=60;index.recovery(ids) & abs(index.speed(ids)-2)<1e-5]);
ts=items(seq(:).');aux.sequence_target=single(cellfun(@(t)(t.applied_command-double(t.obs.previous))/c.step,ts));
end
