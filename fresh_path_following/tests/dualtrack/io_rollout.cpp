// A finite-history input/output learner's planner. No vehicle or terrain parameter enters.
#include "mex.h"
#include <array>
#include <algorithm>
#include <cmath>
namespace {
constexpr int H=28;using Plan=std::array<double,H>;
constexpr double dt=.2,limit=1.05,step=.105;
double clamp(double x,double a,double b){return std::clamp(x,a,b);}
struct Predictor{
    const double *c,*state,*k;
    double speed;
    void fitBounds(Plan& u) const{
        double prev=state[5];for(auto& next:u){next=clamp(clamp(next,prev-step,prev+step),-limit,limit);prev=next;}
    }
    double value(const Plan& cmd) const{
        double e=state[0],h=state[1],r=state[2],v=state[3],d=state[4],prev=state[5],loss=0.,gamma=1.;
        for(int t=0;t<H;t++){
            const double phi[6]={r,v,d,cmd[t],prev,1.};
            double n[3]={r,v,d};
            for(int j=0;j<3;j++)for(int i=0;i<6;i++)n[j]+=c[j*6+i]*phi[i];
            n[0]=clamp(n[0],-1.5,1.5);n[1]=clamp(n[1],-2.5,2.5);n[2]=clamp(n[2],-2.,2.);
            double vm=.5*(v+n[1]),sd=(speed*std::cos(h)-vm*std::sin(h))/std::max(.4,1.-k[t]*e);
            double dh=dt*(.5*(r+n[0])-k[t]*sd),de=speed*std::sin(h+.5*dh)+vm*std::cos(h+.5*dh);
            e+=dt*de;h+=dh;
            double du=(cmd[t]-prev)*(.5585053606/limit);
            loss+=gamma*(25.*(1.+2.*std::min(1.,k[t]*k[t]/.0324))*e*e+.18*h*h+2.*de*de+10.*du*du);
            gamma*=.985;r=n[0];v=n[1];d=n[2];prev=cmd[t];
        }
        return loss;
    }
};
}
extern "C" void mexFunction(int nlhs,mxArray* out[],int nrhs,const mxArray* in[]){
    if(nrhs!=5||nlhs!=2)mexErrMsgIdAndTxt("dualtrack:planner","Expected 5 inputs and 2 outputs.");
    const size_t lengths[]={18,6,H,1,H};
    for(int i=0;i<5;i++){
        if(!mxIsDouble(in[i])||mxIsComplex(in[i])||mxGetNumberOfElements(in[i])!=lengths[i])
            mexErrMsgIdAndTxt("dualtrack:plannerShape","Unexpected input shape.");
    }
    Predictor model{mxGetPr(in[0]),mxGetPr(in[1]),mxGetPr(in[2]),clamp(mxGetScalar(in[3]),.3,3.4)};
    Plan best;std::copy_n(mxGetPr(in[4]),H,best.begin());model.fitBounds(best);
    double v=model.value(best);
    auto consider=[&](Plan trial){
        model.fitBounds(trial);double score=model.value(trial);if(score<v){best=trial;v=score;}
    };
    for(double u:{-.8,-.3,0.,.3,.8}){Plan candidate;candidate.fill(u);consider(candidate);}
    for(double magnitude:{.30,.12,.05,.02}){
        for(int block:{7,2,1})for(int i=0;i<H;i+=block){
            const Plan center=best;
            for(double sign:{-1.,1.}){Plan trial=center;for(int j=i;j<std::min(i+block,H);j++)trial[j]+=sign*magnitude;consider(trial);}
        }
    }
    out[0]=mxCreateDoubleMatrix(H,1,mxREAL);std::copy(best.begin(),best.end(),mxGetPr(out[0]));out[1]=mxCreateDoubleScalar(v);
}
