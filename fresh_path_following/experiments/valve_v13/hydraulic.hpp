#pragma once
#include "api.hpp"
#include "chassis.hpp"
// Simulation only. Assumed pressure-flow characteristic and hybrid unilateral
// braking. No commanded left or right belt speed. Plant-only hidden states.
struct Tape {
    double I=0,side=0,wheel=0;
};
struct Hydraulic {
    bool wheel;double z,shift,phase;int lag;std::deque<Tape> q;
    std::array<double,14> par;tracked::Vehicle p;tracked::State t{};
    wheels::State x{};double hand=0,fluid=0,left=0,right=0,pressure=0,dose=0,oldKg=200;
    int lock=0;bool valid=true;
    double lr(double kg) const {return (7800*1.4+kg*2.10)/(7800+kg);}
    Hydraulic(bool w,double vehicle,double delay,double ph,Nav n,double boot):
        wheel(w),z(vehicle),shift(delay),phase(ph),lag(int(std::round(delay/(w?.0005:.005)))),
        par{7100+400*z,15300+750*z,2.17+.09*z,2.84+.1*z,.16,2.47+.1*z,665,17500,26200,.23+.02*z,.40-.035*z,.49,.60,.87+.03*z},p(par.data()){
        q.assign(lag,Tape{boot,0,0});
        auto init=[&](auto &s,double off){s[0]=n.x-off*cos(n.psi);s[1]=n.y-off*sin(n.psi);s[2]=n.psi;s[3]=n.v;};
        init(t,p.header);init(x,4-lr(oldKg));t[6]=t[7]=n.v;
        for(int j=0;j<4;j++)x[6+j]=n.v/(j<2?.60:.35);
        x[17]=2.;dose=boot;
    }
    Nav read()const{
        if(wheel){double d=4-lr(oldKg);return {x[0]+d*cos(x[2]),x[1]+d*sin(x[2]),x[2],x[3]};}
        auto n=tracked::sensors(t,p);return {n[0],n[1],n[2],n[3]};
    }
    void step(Command c,double clock,double kg,int soil,double speed,bool wave){
        double h=wheel?.0005:.005;lock=0;
        double dx=lr(oldKg)-lr(kg);oldKg=kg;
        if(wheel){x[0]-=dx*cos(x[2]);x[1]-=dx*sin(x[2]);x[4]-=dx*x[5];}
        wheels::Echo e;
        for(int j=0;j<(wheel?400:40);j++){
            const double tm=clock+j*h;
            q.push_back({c.current,double(5*j<c.ms?c.side:0),c.hand});
            auto a=q.front();q.pop_front();dose=a.I;
            if(!wheel){
                // One shared hydraulic supply with drag, pump drift and delay.
                // A disengaged side loses drive. Dry brake can hold it at zero
                // if the ground reaction can be balanced in this interval.
                const double drift=1+.09*sin(tm/36+phase)-.10*(1-exp(-tm/150));
                double dead=.075+.018*z,flow=std::max(0.,(a.I-dead)/(1-dead));
                double l=double(a.side>0),r=double(a.side<0);
                left+=(l-left)*(1-exp(-h/(l>left?.105+.015*z:.14)));
                right+=(r-right)*(1-exp(-h/(r>right?.135-.02*z:.155)));
                double wl=1-left,wr=1-right;
                double shaft=(wl*t[6]+wr*t[7])/(wl+wr);
                double net=45000*(1+.135*z)*drift*std::pow(flow,1.14)-10600*shaft;
                pressure+=h/(.19+.04*z)*(clip(net,-13000.,p.peak)-pressure);
                double diff=6200*wl*wr*(t[7]-t[6]);
                t[8]=wl*pressure+diff;t[9]=wr*pressure*(.975+.017*z)-diff;
                const double grade=wave?.034*sin(2*M_PI*tm/13+phase):0;
                tracked::Field f=soil?tracked::Field{.29,.21,.23,.105,0,0,kg,.10}:
                    tracked::Field{.70,.72,.45,.032+(wave?.016*sin(2*M_PI*tm/9+phase):0.),grade*cos(t[2]),grade*sin(t[2]),kg,.02};
                auto force=tracked::derivative(t,p,f,nullptr);
                auto advance=[&](auto v,double dh){
                    auto m=t;
                    for(int k=0;k<8;k++)m[k]+=dh*v[k];
                    for(int k=0;k<2;k++){
                        double limit=dh*(k?35500.:38200.)*(k?right:left)/p.beltMass;
                        m[6+k]-=clip(m[6+k],-limit,limit);
                    }
                    return m;
                };
                auto pred=advance(force,.5*h);
                t=advance(tracked::derivative(pred,p,f,nullptr),h);
                if((t[6]==0&&left>.3)||(t[7]==0&&right>.3))lock+=5;
            }else{
                // Handwheel position servo -> metering displacement -> hidden hydraulic
                // equilibrium -> existing rear steer dynamics. Only navigation is exposed.
                double dh=h*clip((a.wheel-hand)/(.135+.03*z),-280.,280.);
                hand+=dh;
                double gain=(1+.12*z)*(1+.08*sin(tm/35+phase))*(1-.12*(kg-200)/1900);
                fluid=clip(fluid-gain*dh*rad/17.5-h*.001*fluid,-wheels::angle,wheels::angle);
                double pars[]={7800,7800*(5.4*5.4+2.5*2.5)/12,.98+.06*z,2.671+.19*z,.503+.065*z,.07};
                double in[]={fluid,speed,wave?1150*sin(2*M_PI*tm/11+phase):0.,0,0,1,1,.64,.64};
                wheels::Plant plant(pars,in,kg);
                auto k=wheels::deriv(x,plant,e),mid=x;
                for(int l=0;l<18;l++)mid[l]+=.5*h*k[l];
                auto b=wheels::deriv(mid,plant,e);
                if(!e.valid){valid=false;return;}
                for(int l=0;l<18;l++)x[l]+=h*b[l];
                wheels::project(x);
            }
        }
    }
};
