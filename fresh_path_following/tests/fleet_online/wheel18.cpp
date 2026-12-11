// Same continuous force, load-transfer, actuator and speed-loop equations as
// plant_known_18state_sfun.m. A projected midpoint integrator advances one tick.
#include "mex.h"
#include <algorithm>
#include <array>
#include <cmath>
using State = std::array<double,18>;
constexpr double g=9.80665,L=2.95,tf=2.28,tr=2.08;
constexpr double angle=0.5759586531581288, rate=0.2792526803190927, band=.005235987755982989;
double sym(double x,double v){return std::clamp(x,-v,v);}
double bounded(double x,double dx,double low,double high){
    return (x>=high-1e-10 && dx>0)||(x<=low+1e-10 && dx<0)?0.:dx;
}
struct Plant {
    double mass,lr,lf,h,iz,tire,wn,zeta,rr,mux,muy,fx,fy,mz,dhx,dhy,cmd,speed;
    double f0[4],wheelx[4],wheely[4]={tf/2,-tf/2,tr/2,-tr/2};
    Plant(const double* v,const double* u,double load){
        mass=v[0]+load;lr=(v[0]*1.40+load*2.10)/mass;lf=L-lr;h=(v[0]*1.70+load*2.10)/mass;
        iz=v[1]+v[0]*std::pow(1.40-lr,2)+load*(.92+std::pow(2.10-lr,2));
        tire=v[2];wn=v[3];zeta=v[4];rr=v[5];cmd=sym(u[0],angle);speed=u[1];
        fx=u[2];fy=u[3];mz=u[4];dhx=u[5];dhy=u[6];mux=u[7];muy=u[8];
        for(int j=0;j<4;j++){
            f0[j]=7800*g*(j<2?1.40:L-1.40)/(2*L);wheelx[j]=j<2?lf:-lr;
        }
    }
};
struct Echo {double ax=0,ay=0,valid=1;};
void project(State& x){
    x[14]=sym(x[14],angle);x[15]=sym(x[15],rate);x[16]=sym(x[16],angle);x[17]=sym(x[17],4.);
    if((x[14]>=angle-1e-10 && x[15]>0)||(x[14]<=-angle+1e-10 && x[15]<0))x[15]=0;
}
State deriv(const State& x,const Plant& p,Echo& d){
    const double steer=sym(x[14],angle),cs=std::cos(steer),ss=std::sin(steer);
    double cd[4]={1,1},sd[4]={0,0},slipFx[4],tangent[4],relax[4],normal[4],fx[4],fy[4];
    const double low=.08*p.f0[0];
    for(int j=0;j<4;j++){
        if(j>=2){const double a=L*cs+(j==2?.5:-.5)*tr*ss,b=L*ss,n=std::hypot(a,b);cd[j]=a/n;sd[j]=b/n;}
        double ux=x[3]-x[5]*p.wheely[j],uy=x[4]+x[5]*p.wheelx[j],vx=ux*cd[j]+uy*sd[j],vy=-ux*sd[j]+uy*cd[j];
        double vrt=std::hypot(vx,.12),wheel=(j<2?.6:.35)*x[6+j];
        slipFx[j]=5*p.f0[j]*(wheel-vx)/std::max({std::abs(vx),std::abs(wheel),.12});
        tangent[j]=std::tan(sym(x[10+j],.5585053606381855));
        relax[j]=vrt/(j<2?.55:.32)*(std::atan2(vy,vrt)-x[10+j]);
        if(vx<=.05||std::abs(x[10+j])>=.5585053606381855)d.valid=0;
    }
    double ax=d.ax,ay=d.ay,mom=0;
    for(int it=0;it<40;it++){
        const double pitch=(p.mass*ax*p.h-p.fx*p.dhx)/L,roll=p.mass*ay*p.h-p.fy*p.dhy;
        const double front=.5*(p.mass*g*p.lr/L-pitch),rear=.5*(p.mass*g*p.lf/L+pitch);
        double sumX=p.fx,sumY=p.fy;mom=p.mz;double minN=1e9;
        for(int j=0;j<4;j++){
            const double zj=(j<2?front:rear)+(j%2?1:-1)*roll*(j<2?.85/tf:.15/tr);
            minN=std::min(minN,zj);double n=std::max(low,zj);normal[j]=n;
            const double st=(j<2?4.:3.2)*p.f0[j]*p.tire*std::pow(n/p.f0[j],.80);
            const double lim=p.muy*n,a=tangent[j],q=st*std::abs(a)/(3*lim);
            double lateral=q<1?-st*a*(1.-q+q*q/3.):-std::copysign(lim,a);
            const double c=std::max(1.,std::hypot(slipFx[j]/(p.mux*n),lateral/lim));
            fx[j]=slipFx[j]/c;fy[j]=lateral/c;
            double bx=fx[j]*cd[j]-fy[j]*sd[j],by=fx[j]*sd[j]+fy[j]*cd[j];
            sumX+=bx;sumY+=by;mom+=p.wheelx[j]*by-p.wheely[j]*bx;
        }
        double nx=sumX/p.mass,ny=sumY/p.mass,diff=std::max(std::abs(nx-ax),std::abs(ny-ay));
        ax=nx;ay=ny;
        if(diff<2e-8){if(minN<=low)d.valid=0;break;}
        if(it==39)d.valid=0;
    }
    d.ax=ax;d.ay=ay;State a{};if(!d.valid)return a;
    double cp=std::cos(x[2]),sp=std::sin(x[2]),ev=p.speed-x[3],raw=5400*ev+1800*x[17],torque=std::clamp(raw,-14000.,15200.);
    a[0]=x[3]*cp-x[4]*sp;a[1]=x[3]*sp+x[4]*cp;a[2]=x[5];a[3]=ax+x[4]*x[5];a[4]=ay-x[3]*x[5];a[5]=mom/p.iz;
    for(int j=0;j<4;j++){double r=j<2?.6:.35;
        a[6+j]=((j<2?.5*torque:0)-r*(fx[j]+p.rr*normal[j]*std::tanh(x[6+j]/.35)))/(j<2?130.:9.);
        a[10+j]=relax[j];
    }
    double dr=sym(x[15],rate),mem=sym(x[16],angle),dd=p.wn*p.wn*(mem-steer)-2*p.zeta*p.wn*dr;
    a[14]=bounded(steer,dr,-angle,angle);
    a[15]=bounded(dr,dd,-rate,rate);
    if((steer>=angle-1e-10&&dr>=0&&dd>0)||(steer<=-angle+1e-10&&dr<=0&&dd<0))a[15]=0;
    const double gap=p.cmd-mem;
    a[16]=bounded(x[16],8*std::copysign(std::max(0.,std::abs(gap)-band),gap),-angle,angle);
    a[17]=bounded(x[17],ev+(torque-raw)/(1800*.35),-4.,4.);
    return a;
}
template<size_t N> mxArray* col(const std::array<double,N>& a){mxArray* o=mxCreateDoubleMatrix(N,1,mxREAL);std::copy(a.begin(),a.end(),mxGetPr(o));return o;}
extern "C" void mexFunction(int n,mxArray* out[],int k,const mxArray* in[]){
    const int len[6]={18,9,6,1,1,1};
    if(k!=6||n<3||n>4)mexErrMsgIdAndTxt("fleet:wheel","Expected x, physical input, vehicle, payload, dt, max step.");
    for(int j=0;j<6;j++)if(!mxIsDouble(in[j])||mxGetNumberOfElements(in[j])!=len[j])mexErrMsgIdAndTxt("fleet:wheel","Input dimensions.");
    State x;std::copy_n(mxGetPr(in[0]),18,x.begin());const double* u=mxGetPr(in[1]);Plant p(mxGetPr(in[2]),u,mxGetScalar(in[3]));
    double dt=mxGetScalar(in[4]),sub=mxGetScalar(in[5]);if(dt<0||dt>.21||sub<=0||sub>.004)mexErrMsgIdAndTxt("fleet:step","Invalid integration step.");
    int steps=(int)std::ceil(dt/sub-1e-9);double h=steps?dt/steps:0;Echo d;
    for(int i=0;i<steps&&d.valid;i++){auto a=deriv(x,p,d);State mid;for(int j=0;j<18;j++)mid[j]=x[j]+.5*h*a[j];
        auto b=deriv(mid,p,d);if(!d.valid)break;for(int j=0;j<18;j++)x[j]+=h*b[j];project(x);}
    auto dx=deriv(x,p,d);const double off=4.-p.lr,proxy=-1.05*x[14]/.5585053606381855;
    std::array<double,8> obs={x[0]+off*std::cos(x[2]),x[1]+off*std::sin(x[2]),x[2],x[3],x[4]+off*x[5],x[5],x[3]-proxy,x[3]+proxy};
    std::array<double,6> diag={p.mass,p.cmd,x[14],x[15],d.valid,p.lr};
    out[0]=col(x);out[1]=col(obs);out[2]=col(diag);if(n==4)out[3]=col(dx);
}
