function [state,fit]=adopt(state,z,last,current,count,method)
% Prequential comparison: a just-fitted model never scores itself on its own
% training batch. Both models predict the next ten delivered transitions.
if count==0
    state=struct('active',current,'pending',current,'old',z,'prev',0, ...
        'risk',zeros(1,2),'version',0,'wins',0);
else
    phi=[state.old;last;state.prev;1];obs=z-state.old;
    errors=[obs-state.active'*phi,obs-state.pending'*phi];
    state.risk=state.risk+sum((errors./[.35;.45;1.05]).^2,1);
    if mod(count,10)==0
        if count==10
            state.active=current;state.version=1;
        elseif method=="delay" || state.risk(2)<state.risk(1)
            state.active=state.pending;state.version=count/10-1;state.wins=state.wins+1;
        end
        state.pending=current;state.risk=[0 0];
    end
end
state.old=z;state.prev=last;fit=state.active;
end
