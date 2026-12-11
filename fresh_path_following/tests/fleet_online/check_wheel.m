function check_wheel(root,out)
% Use the archived RHS itself as oracle; copy its local functions only into a temporary namespace.
txt=fileread(fullfile(root,'src','plant_known_18state_sfun.m'));ix=strfind(txt,'function ev = evaluatePlant(');
temp=tempname;mkdir(temp);f=fopen(fullfile(temp,'fleet_oracle.m'),'w');
fprintf(f,'function ev=fleet_oracle(x,u,raw)\np=normalizePlant(raw);ev=evaluatePlant(x,u,p,0,true);\nend\n%s',txt(ix(end):end));fclose(f);
addpath(temp);guard=onCleanup(@()rmpath(temp));
rs=RandStream('mt19937ar','Seed',173);u01=@()rand(rs);cfg=init_pfcs18_params();p=cfg.plant;maxdx=0;maxmass=0;count=0;poseerr=0;stateerr=0;maxsign=0;
for j=1:48
    kg=80+2050*u01();v=[7000+1600*u01();20000+5000*u01();.65+.50*u01();2.1+.9*u01();.4+.2*u01();.05+.04*u01()];
    raw=p;raw.massModel.chassisMass=v(1);raw.massModel.chassisIz=v(2);raw.massModel.time=0;raw.massModel.payload=kg;raw.Calpha0=p.Calpha0*v(3);
    raw.steerWn=v(4);raw.steerZeta=v(5);raw.cRr=v(6);x=p.x0;x(3)=3*u01();x(4)=1.7+.6*u01();x(5)=.2*(u01()-.5);x(6)=.35*(u01()-.5);
    x(7:10)=x(4)./p.wheelRadius.*(.98+.04*rand(rs,4,1));x(11:14)=.12*(rand(rs,4,1)-.5);x(15:18)=[.4*(u01()-.5);.10*(u01()-.5);.2*(u01()-.5);1+u01()];
    u=[.45*(2*u01()-1);2;1500*(u01()-.5);3000*(u01()-.5);230*(u01()-.5);1.3;1.6;.55;.44];
    ev=fleet_oracle(x,u,raw);[~,~,dg,dx]=fleet_wheel_step(x,u,v,kg,0,.002);
    assert(ev.valid==dg(5) && ev.valid);count=count+1;maxdx=max(maxdx,max(abs(ev.dx-dx)));maxmass=max(maxmass,abs(ev.scheduled.m-dg(1)));
    if j<=6
        a=x;b=x;
        for k=1:40
            u(1)=.22*sin(k*.16);[a,na,da]=fleet_wheel_step(a,u,v,kg,.2,.002);[b,nb,db]=fleet_wheel_step(b,u,v,kg,.2,.001);
            assert(da(5)&&db(5));poseerr=max(poseerr,norm(na(1:2)-nb(1:2)));stateerr=max(stateerr,max(abs(a-b)));
        end
        u(1)=.25;a=p.x0;a(3:6)=[0;2;0;0];a(7:10)=2./p.wheelRadius;a(15:18)=0;u(3:5)=0;
        for k=1:15,[a,~,d]=fleet_wheel_step(a,u,v,kg,.2,.002);end
        assert(a(6)<0 && d(3)>0);maxsign=max(maxsign,abs(a(6)));
    end
end
assert(maxdx<3e-5 && maxmass<1e-8 && poseerr<.006,'fleet:parity','Wheel18 mismatch %.7g %.7g',maxdx,poseerr);
audit=struct('valid_reference_states',count,'maximum_RHS_component_difference',maxdx,'mass_error_kg',maxmass, ...
    'max_header_xy_difference_m_2ms_vs_1ms_over_8s',poseerr,'max_state_difference',stateerr,'clockwise_response_for_positive_rear_steering',maxsign);
f=fopen(fullfile(out,'wheel_parity.json'),'w');fprintf(f,'%s\n',jsonencode(audit));fclose(f);disp(audit);
end
