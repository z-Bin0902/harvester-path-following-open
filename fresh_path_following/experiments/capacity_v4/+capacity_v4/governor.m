function [refs,log]=governor(mode,h,a,nav,last,refNom)
% Prior, command lag, and two-second window follow the existing yaw estimator.
% Track speed exceeding body speed is a measurable proxy for longitudinal slip.
% Steering utilization is the nominal yaw demand relative to available yaw.
phi=h(:,1);r=h(:,2);
gain=max(.12,min(2.8,(phi'*r+.020*.85)/(phi'*phi+.020)));
slip=max(0,mean(nav(7:8))-a.v);
demand=2*sqrt(mean(a.k(1:6).^2));
if ismember(mode,["prior","nominal"]),gain=.85;end
capacity=1.05*gain;
util=min(1,demand/capacity);
switch mode
    case "slip"
        weight=1;
    case {"act","used"}
        weight=(last/1.05)^2;
    case {"cap","coord","free","prior","servo","servo2","nominal"}
        weight=util^2;
    case {"constant","mirror","time"}
        weight=0;
    otherwise
        error("Unknown speed method")
end
bound=max(1.6,2-weight*slip);
refs=bound;
if ismember(mode,["coord","free","mirror"]),refs=min(bound,[2 1.8 1.6]);end
if mode=="constant",refs=refNom;end
% Alternative: use the effective speed as feedback, without clipping the target.
if ismember(mode,["servo","nominal","used"]),refs=[2 1.8 1.6];bound=2;end
if mode=="servo2",refs=2;bound=2;end
if mode=="time",refs=max(1.6,[refNom refNom-.2 refNom-.4]);end
log=[gain,slip,demand,capacity,util,weight,bound,refs,NaN(1,3-numel(refs))];
end
