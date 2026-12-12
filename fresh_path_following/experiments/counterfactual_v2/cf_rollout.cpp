// Shared 0.2 s action interval. All commands, actuator position and actuator
// rates use the native learner's half-difference coordinate d on both chassis.
// Wheel angle in the physical equations is scale*d (negative for rear steer).
#include "mex.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace {
constexpr double Ts=.2;
constexpr int sub=20;
using State=std::array<double,4>; // header e, heading error, yaw rate, header lateral velocity

const double* input(const mxArray* a, size_t size){
    if(!mxIsDouble(a)||mxIsComplex(a)||mxIsSparse(a)||mxGetNumberOfElements(a)!=size)
        mexErrMsgIdAndTxt("cf:rollout:shape","Expected a dense real matrix of the registered size.");
    const auto* v=mxGetPr(a);
    for(size_t i=0;i<size;i++) if(!std::isfinite(v[i]))
        mexErrMsgIdAndTxt("cf:rollout:finite","Nonfinite rollout input.");
    return v;
}
State rhs(const State& x,double vx,double k,double delta,const double* p){
    const auto [e,h,r,lat]=x;
    const double co=std::cos(h),si=std::sin(h);
    const double vy=lat-p[8]*r;
    const double front=std::atan2(vy+p[6]*r,vx);
    const double rear=(std::atan2(vy-p[7]*r,vx)-delta)*std::cos(delta);
    const double dr=p[11]*front-p[12]*rear;
    return {vx*si+lat*co,r-k*(vx*co-lat*si)/std::max(p[16],1-k*e),
            dr,p[9]*front+p[10]*rear-vx*r+p[8]*dr};
}
State stage(const State& x,const State& slope,double dt){
    State y; for(int i=0;i<4;i++)y[i]=x[i]+dt*slope[i];return y;
}
void wheel(State& x,double vx,double k0,double k1,double d0,double d1,const double* p){
    // Same bicycle/tire equations as the frozen MHE; integrate in header coordinates.
    const double dt=Ts/sub,km=.5*(k0+k1),dm=.5*(d0+d1)*p[1];
    const State a=rhs(x,vx,k0,d0*p[1],p);
    const State b=rhs(stage(x,a,.5*dt),vx,km,dm,p);
    const State c=rhs(stage(x,b,.5*dt),vx,km,dm,p);
    const State d=rhs(stage(x,c,dt),vx,k1,d1*p[1],p);
    for(int i=0;i<4;i++)x[i]+=dt*(a[i]+2*b[i]+2*c[i]+d[i])/6;
}
void measuredDynamics(State& x,double r1,double lat1,double vx,double k,double denFloor){
    const double lat=.5*(x[3]+lat1),h=x[1];
    const double progress=(vx*std::cos(h)-lat*std::sin(h))/std::max(denFloor,1-k*x[0]);
    const double dh=Ts*(.5*(x[2]+r1)-k*progress);
    x[0]+=Ts*(vx*std::sin(h+.5*dh)+lat*std::cos(h+.5*dh));x[1]+=dh;
    x[2]=r1;x[3]=lat1;
}
}
extern "C" void mexFunction(int nlhs,mxArray* out[],int nrhs,const mxArray* in[]){
    if(nrhs!=6||nlhs!=1)mexErrMsgIdAndTxt("cf:rollout:args","Expected state, physical model, RLS, curvatures, speeds, command columns.");
    const auto H=mxGetM(in[5]),N=mxGetN(in[5]);
    if(H<1||H>16||N<1||N>9)mexErrMsgIdAndTxt("cf:rollout:horizon","Invalid horizon or candidate count.");
    const double* x0=input(in[0],7);const double* p=input(in[1],17);const double* fits=input(in[2],18);
    const double* k=input(in[3],2*H);const double* speeds=input(in[4],H);const double* actions=input(in[5],H*N);
    const mwSize dims[]={10,H,N};out[0]=mxCreateNumericArray(3,dims,mxDOUBLE_CLASS,mxREAL);double* dest=mxGetPr(out[0]);
    for(size_t c=0;c<N;c++){
        State m{x0[0],x0[1],x0[2],x0[3]},l=m;
        double d=x0[4],rate=x0[5],previous=x0[6];
        for(size_t j=0;j<H;j++){
            const double u=actions[j+H*c],v=std::max(p[15],speeds[j]),k0=k[2*j],k1=k[2*j+1];
            const double act0=d;
            for(int s=0;s<sub;s++){
                const double from=d,dt=Ts/sub;
                rate=std::clamp(rate+dt*(p[2]*p[2]*(u+p[4]-d)-2*p[3]*p[2]*rate),-p[5],p[5]);
                const double next=d+rate*dt;d=std::clamp(next,-1.05,1.05);
                if(d!=next)rate=0;
                if(p[0]>.5)wheel(m,v,k0+(k1-k0)*s/sub,k0+(k1-k0)*(s+1)/sub,from,d,p);
            }
            if(p[0]<.5){
                const double r1=.55*m[2]+.45*(p[13]*.5*(act0+d)+p[14]);
                measuredDynamics(m,r1,2.3*r1+.55*(m[3]-2.3*m[2]),v,.5*(k0+k1),p[16]);
            }
            // The learned r and header-velocity increments were fitted on both
            // delivered commands and measured actuation. Carry the physically
            // reachable actuator forward instead of a second learned actuator.
            const double phi[]={l[2],l[3],act0,u,previous,1};
            double r1=l[2],lat1=l[3];
            for(int i=0;i<6;i++){r1+=fits[i]*phi[i];lat1+=fits[6+i]*phi[i];}
            measuredDynamics(l,std::clamp(r1,-1.5,1.5),std::clamp(lat1,-2.5,2.5),v,.5*(k0+k1),p[16]);
            double* y=dest+10*(j+H*c);
            std::copy(m.begin(),m.end(),y);std::copy(l.begin(),l.end(),y+4);
            y[8]=d;y[9]=rate;previous=u;
        }
    }
}
