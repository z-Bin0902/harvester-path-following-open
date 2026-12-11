// The original 28-step constrained search with an optional learned terminal cost.
// Only public observations, past commands, and reference curvatures enter here.
#include "mex.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace {
constexpr int H=28, N=5, terms=16;
constexpr double dt=.2, limit=1.05, step=.105, discount=.985;
using Plan=std::array<double,H>;
using Basis=std::array<double,terms>;
double bound(double x,double low,double high){ return std::clamp(x,low,high); }

Basis basis(double e,double h,double r,double lateral,double speed,double curvature,double preview){
    const double de=speed*std::sin(h)+lateral*std::cos(h);
    std::array<double,N> x={e/.35,de/.45,(r-speed*curvature)/.4,
                            curvature/.20,(preview-curvature)/.20};
    for(double& a:x) a=bound(a,-3.,3.);
    Basis f{}; int k=0;
    for(int i=0;i<N;i++) for(int j=i;j<N;j++)
        f[k++]=(i==j?1.:2.)*x[i]*x[j];
    f[k]=1.; return f;
}
struct Planner {
    const double *c,*state,*k,*weights,*precision;
    double speed,multiplier,margin,tailPreview;
    const double *futureSpeed;
    void feasible(Plan& u) const {
        double previous=state[5];
        for(double& a:u){ a=bound(bound(a,previous-step,previous+step),-limit,limit);previous=a; }
    }
    double value(const Plan& cmd,double* terminal=nullptr) const {
        double e=state[0],h=state[1],r=state[2],v=state[3],d=state[4],prev=state[5],loss=0.,gamma=1.;
        for(int t=0;t<H;t++){
            const double vx=futureSpeed?bound(futureSpeed[t],.3,3.4):speed;
            const double phi[6]={r,v,d,cmd[t],prev,1.};
            double n[3]={r,v,d};
            for(int j=0;j<3;j++) for(int i=0;i<6;i++) n[j]+=c[j*6+i]*phi[i];
            n[0]=bound(n[0],-1.5,1.5);n[1]=bound(n[1],-2.5,2.5);n[2]=bound(n[2],-2.,2.);
            double vm=.5*(v+n[1]),sd=(vx*std::cos(h)-vm*std::sin(h))/std::max(.4,1.-k[t]*e);
            double dh=dt*(.5*(r+n[0])-k[t]*sd),de=vx*std::sin(h+.5*dh)+vm*std::cos(h+.5*dh);
            e+=dt*de;h+=dh;
            double du=(cmd[t]-prev)*(.5585053606/limit);
            loss+=gamma*(25.*(1.+2.*std::min(1.,k[t]*k[t]/.0324))*e*e+.18*h*h+2.*de*de+10.*du*du);
            gamma*=.985;r=n[0];v=n[1];d=n[2];prev=cmd[t];
        }
        double tail=0.;
        if(multiplier!=0.){
            const auto f=basis(e,h,r,v,futureSpeed?futureSpeed[H-1]:speed,k[H-1],tailPreview);
            for(int j=0;j<terms;j++) tail+=f[j]*weights[j];
            tail*=gamma*multiplier;
        }
        if(terminal) *terminal=tail;
        return loss+tail;
    }
    double information(double action) const {
        const double x[6]={state[2],state[3],state[4],action,state[5],1.};
        double variance=0.;
        for(int i=0;i<6;i++) for(int j=0;j<6;j++) variance+=x[i]*precision[6*j+i]*x[j];
        return std::log1p(std::max(0.,variance));
    }
};
void check(const mxArray* x,size_t n){
    if(!mxIsDouble(x)||mxIsComplex(x)||mxGetNumberOfElements(x)!=n)
        mexErrMsgIdAndTxt("valueTrack:shape","Unexpected argument type or dimensions.");
}
}

extern "C" void mexFunction(int nlhs,mxArray* out[],int nrhs,const mxArray* in[]){
    if(nrhs==1 && nlhs==1){
        check(in[0],7);const double* a=mxGetPr(in[0]);
        const auto f=basis(a[0],a[1],a[2],a[3],a[4],a[5],a[6]);
        out[0]=mxCreateDoubleMatrix(terms,1,mxREAL);std::copy(f.begin(),f.end(),mxGetPr(out[0]));return;
    }
    if((nrhs!=8 && nrhs!=9) || nlhs!=2) mexErrMsgIdAndTxt("valueTrack:arguments","Expected 8 planner inputs, optional 28 speeds and 2 outputs.");
    const size_t lengths[]={18,6,H,1,H,terms,36,3};
    for(int i=0;i<8;i++) check(in[i],lengths[i]);
    if(nrhs==9)check(in[8],H);
    const double* options=mxGetPr(in[7]);
    Planner model{mxGetPr(in[0]),mxGetPr(in[1]),mxGetPr(in[2]),mxGetPr(in[5]),mxGetPr(in[6]),
                  bound(mxGetScalar(in[3]),.3,3.4),options[0],options[1],options[2],nrhs==9?mxGetPr(in[8]):nullptr};
    Plan best;std::copy_n(mxGetPr(in[4]),H,best.begin());model.feasible(best);
    double value=model.value(best);
    auto consider=[&](Plan trial){
        model.feasible(trial);double score=model.value(trial);
        if(score<value){best=trial;value=score;}
    };
    for(double u:{-.8,-.3,0.,.3,.8}){Plan candidate;candidate.fill(u);consider(candidate);}
    for(double magnitude:{.30,.12,.05,.02}){
        for(int block:{7,2,1}) for(int i=0;i<H;i+=block){
            const Plan center=best;
            for(double sign:{-1.,1.}){
                Plan trial=center;
                for(int j=i;j<std::min(i+block,H);j++)trial[j]+=sign*magnitude;
                consider(trial);
            }
        }
    }
    const Plan nominal=best;
    const double nominalCost=value;
    double informationGain=0.,extraCost=0.;
    if(model.margin>0.){
        const double baseInfo=model.information(nominal[0]);
        for(double offset:{-.08,-.04,-.02,.02,.04,.08}){
            Plan trial=nominal;
            for(int t=0;t<4;t++)trial[t]+=offset*(1.-t/4.);
            model.feasible(trial);
            const double gain=model.information(trial[0])-baseInfo;
            if(gain<=std::max(.003,informationGain))continue;
            const double extra=model.value(trial)-nominalCost;
            if(extra<=model.margin){best=trial;informationGain=gain;extraCost=extra;}
        }
    }
    double terminal=0.;value=model.value(best,&terminal);
    out[0]=mxCreateDoubleMatrix(H,1,mxREAL);std::copy(best.begin(),best.end(),mxGetPr(out[0]));
    out[1]=mxCreateDoubleMatrix(6,1,mxREAL);double* log=mxGetPr(out[1]);
    log[0]=value;log[1]=terminal;log[2]=nominal[0];log[3]=best[0];log[4]=informationGain;log[5]=extraCost;
}
