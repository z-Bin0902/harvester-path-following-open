// Planar tracked chassis with two speed servos, belt inertia and four ground contacts.
#include "mex.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
namespace {
using State=std::array<double,10>;
using Diag=std::array<double,10>;
using Navigation=std::array<double,8>;
constexpr double g=9.81;
double sat(double x,double limit){return std::clamp(x,-limit,limit);}
struct Vehicle {
    double mass,inertia,gauge,length,cg,header,beltMass,peak,gain,tauL,tauR,sx,sy,rightScale;
    explicit Vehicle(const double* a):mass(a[0]),inertia(a[1]),gauge(a[2]),length(a[3]),cg(a[4]),
        header(a[5]),beltMass(a[6]),peak(a[7]),gain(a[8]),tauL(a[9]),tauR(a[10]),sx(a[11]),sy(a[12]),rightScale(a[13]){}
};
struct Field {double left,right,lateral,roll,gradeX,gradeY,payload,loadBias;};
Navigation sensors(const State& s,const Vehicle& p){
    return {s[0]+p.header*std::cos(s[2]),s[1]+p.header*std::sin(s[2]),s[2],
            s[3],s[4]+p.header*s[5],s[5],s[6],s[7]};
}
State derivative(const State& s,const double* command,const Vehicle& p,const Field& f,Diag* log){
    const double mass=p.mass+f.payload, iz=p.inertia+1.35*f.payload;
    const double c=std::cos(s[2]),sn=std::sin(s[2]),u=s[3],v=s[4],r=s[5];
    const double gravityN=mass*g/std::sqrt(1.+f.gradeX*f.gradeX+f.gradeY*f.gradeY);
    double fx=gravityN*(c*f.gradeX+sn*f.gradeY-f.roll*std::tanh(u/.22))-36.*u*std::abs(u);
    double fy=gravityN*(-sn*f.gradeX+c*f.gradeY),moment=0.,largest=0.;
    const double lever=.28*p.length, shift=p.cg+.16*f.payload/mass;
    const double frontWeight=.5+shift/(2.*lever);
    State ds{u*c-v*sn,u*sn+v*c,r,0.,0.,0.,0.,0.,0.,0.};
    for(int side=0;side<2;side++){
        const double y=(side==0?.5:-.5)*p.gauge;
        const double sideWeight=.5+(side==0?f.loadBias:-f.loadBias);
        const double slip=s[6+side]-(u-r*y),mu=side==0?f.left:f.right;
        double reaction=0.,sideForce=0.;
        for(int end=0;end<2;end++){
            const double x=(end==0?lever:-lever)-shift;
            const double normal=gravityN*sideWeight*(end==0?frontWeight:1.-frontWeight);
            const double tx=std::tanh(slip/p.sx),ty=-std::tanh((v+r*x)/p.sy);
            const double norm=std::hypot(tx,ty),factor=1./std::max(1.,norm);
            const double px=normal*mu*tx*factor,py=normal*f.lateral*ty*factor;
            largest=std::max(largest,norm*factor);
            fx+=px;fy+=py;moment+=x*py-y*px;reaction+=px;sideForce+=py;
        }
        const double scale=side==0?1.:p.rightScale;
        const double forceSet=sat(p.gain*scale*(command[side]-s[6+side]),p.peak*scale);
        ds[8+side]=(forceSet-s[8+side])/(side==0?p.tauL:p.tauR);
        ds[6+side]=(s[8+side]-reaction-55.*s[6+side])/p.beltMass;
        if(log){(*log)[side]=slip;(*log)[2+side]=reaction;(*log)[4+side]=sideForce;}
    }
    ds[3]=fx/mass+r*v;ds[4]=fy/mass-r*u;ds[5]=moment/iz;
    if(log){(*log)[6]=largest;(*log)[7]=mass;(*log)[8]=command[0];(*log)[9]=command[1];}
    return ds;
}
void vectorArg(const mxArray* a,size_t n){
    if(!mxIsDouble(a)||mxIsComplex(a)||mxGetNumberOfElements(a)!=n)
        mexErrMsgIdAndTxt("dualtrack:shape","Unexpected plant input shape.");
    const double* p=mxGetPr(a);
    for(size_t i=0;i<n;i++)if(!std::isfinite(p[i]))mexErrMsgIdAndTxt("dualtrack:finite","Nonfinite input.");
}
template<size_t N> mxArray* column(const std::array<double,N>& a){
    auto* v=mxCreateDoubleMatrix(N,1,mxREAL);std::copy(a.begin(),a.end(),mxGetPr(v));return v;
}
}
extern "C" void mexFunction(int nlhs,mxArray* out[],int nrhs,const mxArray* in[]){
    if(nrhs!=6||nlhs<1||nlhs>4)mexErrMsgIdAndTxt("dualtrack:interface","Provide state, two track speeds, field, vehicle, tick and maximum solver step.");
    const size_t n[]={10,2,8,14,1,1};for(int i=0;i<6;i++)vectorArg(in[i],n[i]);
    State s;std::copy_n(mxGetPr(in[0]),10,s.begin());
    const double* u=mxGetPr(in[1]);const double* f=mxGetPr(in[2]);Vehicle p(mxGetPr(in[3]));
    Field soil{f[0],f[1],f[2],f[3],f[4],f[5],f[6],f[7]};
    const double dt=mxGetScalar(in[4]), hmax=mxGetScalar(in[5]);
    if(dt<0.||dt>1.||hmax<.0001||hmax>.02||soil.left<=0.||soil.right<=0.||soil.lateral<=0.||
       soil.roll<0.||soil.payload<0.||std::abs(soil.loadBias)>=.45||p.mass<=0.||p.inertia<=0.||
       p.gauge<=0.||p.length<=0.||p.beltMass<=0.||p.peak<=0.||p.gain<=0.||p.tauL<=0.||
       p.tauR<=0.||p.sx<=0.||p.sy<=0.||p.rightScale<=0.||std::abs(p.cg+.16*soil.payload/(p.mass+soil.payload))>=.28*p.length)
        mexErrMsgIdAndTxt("dualtrack:physical","Plant configuration outside its physical or numerical domain.");
    const int steps=static_cast<int>(std::ceil(dt/hmax-1e-11));
    const double h=steps?dt/steps:0.;
    double* fine=nullptr;
    if(nlhs==4){out[3]=mxCreateDoubleMatrix(3,steps,mxREAL);fine=mxGetPr(out[3]);}
    for(int i=0;i<steps;i++){
        const auto k1=derivative(s,u,p,soil,nullptr);State mid;
        for(size_t j=0;j<s.size();j++)mid[j]=s[j]+.5*h*k1[j];
        const auto k2=derivative(mid,u,p,soil,nullptr);
        for(size_t j=0;j<s.size();j++)s[j]+=h*k2[j];
        if(fine){const auto nav=sensors(s,p);std::copy_n(nav.begin(),3,fine+3*i);}
    }
    out[0]=column(s);
    if(nlhs>=2)out[1]=column(sensors(s,p));
    if(nlhs>=3){Diag diag{};derivative(s,u,p,soil,&diag);out[2]=column(diag);}
}
