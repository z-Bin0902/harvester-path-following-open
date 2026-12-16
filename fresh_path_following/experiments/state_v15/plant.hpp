#pragma once
#include "public.hpp"
#include "chassis.hpp"
// All three mappings are simulated examples, not firmwares or identification results.
// A received upper request produces a new lower register value. Both registers
// latch until an explicit replacement, even through skipped decision instants.
enum Chassis {Wheel, Differential, Brake};
struct Register {
    double a=0,b=0;
    int side=0,stamp=-1;
};
struct Bus {
    Target held{};
    Register out{};
    int alternate=0;double remainder=0;
    void write(Chassis kind,Target cmd,double bias,int tick){
        held=cmd;
        if(alternate==1){
            // A different internal calibration for effort and curvature.
            cmd.v*=.92;
            if(kind!=Brake)cmd.omega*=.80;
        }
        if(alternate==2){
            // Held-out mapping: slow calibration drift, speed-dependent
            // nonlinear gain. No such state equation in the model bank.
            cmd.v*=.97+.055*std::cos(tick*dt/23.+bias);
            cmd.omega*=.95+.13*std::sin(tick*dt/31.)+.22*(cmd.v-1.2);
        }
        out.stamp=tick;
        if(kind==Wheel){
            double hand=std::atan(2.90*cmd.omega/std::max(.5,cmd.v))*17./rad*(1+.055*bias);
            out.a=clip(cmd.v*(1+.067*bias),.5,2.8);
            out.b=clip(hand,-720.,720.);
        } else if(kind==Differential){
            double center=(cmd.v+.15)*(1+.085*bias);
            double d=1.86*(1.-.11*bias)*cmd.omega;
            out.a=clip(center-d,.05,3.6);
            out.b=clip(center+d,.05,3.6);
        } else {
            // A hypothetical lower converter with signed error diffusion.
            // No sub-frame timing, autonomous reset, or brake-speed feedback.
            out.a=clip(.404+.192*(cmd.v-1.2)+.12*abs(cmd.omega)+.013*bias,.1,.95);
            if(alternate==1){
                // Three-position hysteresis without an accumulating timer.
                out.side=abs(cmd.omega)>=.115?(cmd.omega>0?1:-1):
                         abs(cmd.omega)<.075?0:out.side;
                return;
            }
            if(alternate==2)remainder*=.955;
            remainder+=cmd.omega/(1.06+.125*bias);
            out.side=std::lround(clip(remainder,-1,1));
            remainder-=out.side;
        }
    }
};
struct Plant {
    Chassis kind;
    double z,phase;int lag;
    std::array<double,14> par;
    tracked::Vehicle p;
    tracked::State t{};
    wheels::State x{};
    double hand=0,fluid=0,left=0,right=0,pressure=0,oldKg=200;
    bool valid=true;
    Bus bus;std::deque<Register> queue;Register active;double lockL=0,lockR=0;
    double lr(double kg) const {return (7800*1.4+kg*2.10)/(7800+kg);}
    Plant(Chassis k,double draw,double delay,double ph,Nav n,double cruise):
        kind(k),z(draw),phase(ph),lag(int(std::round(delay/(k==Wheel?.0005:.005)))),
        par{7100+400*z,15300+750*z,2.17+.09*z,2.84+.1*z,.16,2.47+.1*z,665,17500,26200,.23+.02*z,.40-.035*z,.49,.60,.87+.03*z},p(par.data()){
        bus.write(kind,{cruise,0},z,-1);active=bus.out;queue.assign(lag,active);
        auto init=[&](auto &s,double off){s[0]=n.x-off*cos(n.psi);s[1]=n.y-off*sin(n.psi);s[2]=n.psi;s[3]=n.v;};
        init(t,p.header);init(x,4-lr(oldKg));t[6]=t[7]=n.v;
        for(int j=0;j<4;j++)x[6+j]=n.v/(j<2?.60:.35);
        x[17]=2.;
    }
    Nav read()const{
        if(kind==Wheel){double d=4-lr(oldKg);return {x[0]+d*cos(x[2]),x[1]+d*sin(x[2]),x[2],x[3]};}
        auto n=tracked::sensors(t,p);return {n[0],n[1],n[2],n[3]};
    }
    void step(int frame,double kg,int soil){
        double dx=lr(oldKg)-lr(kg);oldKg=kg;
        if(kind==Wheel){x[0]-=dx*cos(x[2]);x[1]-=dx*sin(x[2]);x[4]-=dx*x[5];}
        wheels::Echo echo;
        int sub=kind==Wheel?400:40;double h=dt/sub;
        lockL=lockR=0;
        for(int j=0;j<sub;j++){
            double tm=frame*dt+j*h;
            queue.push_back(bus.out);active=queue.front();queue.pop_front();
            double drift=1+.09*sin(tm/36+phase)-.10*(1-exp(-tm/150));
            double grade=.034*sin(2*M_PI*tm/13+phase);
            if(kind==Wheel){
                double dh=h*clip((active.b-hand)/(.135+.03*z),-280.,280.);
                hand+=dh;
                double gain=(1+.12*z)*(1+.08*sin(tm/35+phase))*(1-.12*(kg-200)/1900);
                fluid=clip(fluid-gain*dh*rad/17.5-h*.001*fluid,-wheels::angle,wheels::angle);
                double pars[]={7800,7800*(5.4*5.4+2.5*2.5)/12,.98+.06*z,2.671+.19*z,.503+.065*z,soil?.097:.07};
                double in[]={fluid,active.a*(.78+.22*drift),1150*sin(2*M_PI*tm/11+phase),0,0,1,1,soil?.45:.64,soil?.43:.64};
                wheels::Plant plant(pars,in,kg);
                auto k=wheels::deriv(x,plant,echo),mid=x;
                for(int l=0;l<18;l++)mid[l]+=.5*h*k[l];
                auto b=wheels::deriv(mid,plant,echo);
                if(!echo.valid){valid=false;return;}
                for(int l=0;l<18;l++)x[l]+=h*b[l];
                wheels::project(x);
            } else {
                const bool l=active.side>0,r=active.side<0;
                tracked::Field f=soil?tracked::Field{.29,.21,.23,.105,0,0,kg,.10}:
                    tracked::Field{.70,.72,.45,.032+.016*sin(2*M_PI*tm/9+phase),grade*cos(t[2]),grade*sin(t[2]),kg,.02};
                if(kind==Brake){
                    double dead=.075+.018*z,flow=std::max(0.,(active.a-dead)/(1-dead));
                    left+=(double(l)-left)*(1-exp(-h/(l>left?.105+.015*z:.14)));
                    right+=(double(r)-right)*(1-exp(-h/(r>right?.135-.02*z:.155)));
                    double wl=l?0:1-left,wr=r?0:1-right;
                    if(l){t[6]=0.;lockL+=5;}
                    if(r){t[7]=0.;lockR+=5;}
                    double shaft=(wl*t[6]+wr*t[7])/(wl+wr);
                    double net=45000*(1+.135*z)*drift*std::pow(flow,1.14)-10600*shaft;
                    pressure+=h/(.19+.04*z)*(clip(net,-13000.,p.peak)-pressure);
                    double diff=6200*wl*wr*(t[7]-t[6]);
                    t[8]=wl*pressure+diff;t[9]=wr*pressure*(.975+.017*z)-diff;
                }
                double cmd[]={active.a*(.5+.5*drift),active.b*(.5+.5*drift)};
                auto advance=[&](const tracked::State& v,double dh){
                    auto m=t;
                    for(int i=0;i<(kind==Brake?8:10);i++)m[i]+=dh*v[i];
                    if(kind==Brake)for(int k=0;k<2;k++){
                        double limit=dh*(k?35500.:38200.)*(k?right:left)/p.beltMass;
                        if(k?r:l)m[6+k]=0.;
                        else m[6+k]-=clip(m[6+k],-limit,limit);
                    }
                    return m;
                };
                auto mid=advance(tracked::derivative(t,cmd,p,f,nullptr),.5*h);
                t=advance(tracked::derivative(mid,cmd,p,f,nullptr),h);
                if(l||r)assert(t[l?6:7]==0.);
            }
        }
    }
};
