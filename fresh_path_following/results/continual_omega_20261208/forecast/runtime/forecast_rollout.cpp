// Bounded model-based policy. Every simulated action obeys both steering limits.
#include "mex.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <random>

namespace {
constexpr int H=28, batch=64, elite=8, rounds=3;
using Plan=std::array<double,H>;
using Bank=std::array<std::array<Plan,batch>,rounds>;
double clamp(double x,double lo,double hi) {return std::max(lo,std::min(hi,x));}
const Bank& innovations() {
    static const Bank value=[] {
        Bank samples{}; std::mt19937 generator(342091); std::normal_distribution<double> normal;
        for(auto& round:samples) for(auto& seq:round) {
            double last=normal(generator);
            for(auto& x:seq) {x=.65*last+.7599342077*normal(generator); last=x;}
        }
        return samples;
    }();
    return value;
}
struct Model {
    const double *x,*body,*spec,*preview;
    double b,m,velocity,spacing;
    int np;
    double curvature(double station) const {
        double q=clamp(station/spacing,0.,np-1.);
        int left=static_cast<int>(q);
        return preview[left]+(q-left)*(preview[std::min(left+1,np-1)]-preview[left]);
    }
    double cost(const Plan& seq) const {
        const double dt=spec[0], bound=spec[1], step=spec[2],gamma=spec[3];
        double e=x[0],h=x[1],delta=x[2],old=x[3],u=x[4],s=0.,value=0.,weight=1.;
        for(int j=0;j<H;j++) {
            const double nextU=clamp(u+step*seq[j],-bound,bound);
            const double du=nextU-u;
            const double change=clamp(b*(nextU-delta)+m*(delta-old),-step,step);
            const double nextDelta=delta+change, midTan=std::tan((delta+nextDelta)*.5);
            const double rate=change/dt;
            const double yaw=velocity*(body[0]*midTan+body[1]*rate+body[2]);
            const double lat=velocity*(body[3]*midTan+body[4]*rate+body[5]);
            const double k=curvature(s+dt*velocity*.5);
            const double sd=(velocity*std::cos(h)-lat*std::sin(h))/std::max(.45,1.-k*e);
            const double dh=dt*(yaw-k*sd), hm=h+.5*dh;
            const double de=velocity*std::sin(hm)+lat*std::cos(hm);
            e+=dt*de; h+=dh; s+=dt*sd;
            value+=weight*(spec[4]*e*e+spec[5]*h*h+spec[6]*de*de+spec[7]*du*du);
            weight*=gamma; old=delta; delta=nextDelta; u=nextU;
        }
        return value;
    }
};
template<class Dynamics> void improve(const Dynamics& model,const Plan& warm,Plan& best,double& baseline,double& score) {
    best=warm; baseline=model.cost(best);score=baseline;
    auto tryPlan=[&](const Plan& p) {double v=model.cost(p);if(v<score){score=v;best=p;}return v;};
    Plan zero{};tryPlan(zero);
    if(std::abs(model.body[0])>.08) {
        for(int lead:{2,5,8}) {
            Plan ff{};double u=model.x[4];
            for(int j=0;j<H;j++) {
                double k=model.curvature((j+lead)*model.velocity*model.spec[0]);
                double target=std::atan((k-model.body[2])/model.body[0]);
                ff[j]=clamp((target-u)/model.spec[2],-1.,1.);
                u=clamp(u+ff[j]*model.spec[2],-model.spec[1],model.spec[1]);
            }
            tryPlan(ff);
        }
    }
    Plan mean=best, spread;spread.fill(.95);
    std::array<Plan,batch> samples;std::array<double,batch> costs;std::array<int,batch> rank;
    const Bank& noise=innovations();
    for(int r=0;r<rounds;r++) {
        samples[0]=mean;samples[1]=best;
        for(int i=2;i<batch;i++) for(int j=0;j<H;j++)
            samples[i][j]=clamp(mean[j]+spread[j]*noise[r][i][j],-1.,1.);
        for(int i=0;i<batch;i++) costs[i]=tryPlan(samples[i]);
        std::iota(rank.begin(),rank.end(),0);
        std::partial_sort(rank.begin(),rank.begin()+elite,rank.end(),
            [&](int a,int b){return costs[a]<costs[b];});
        for(int j=0;j<H;j++) {
            double sum=0.,sq=0.;
            for(int i=0;i<elite;i++){double x=samples[rank[i]][j];sum+=x;sq+=x*x;}
            mean[j]=sum/elite;spread[j]=std::max(.065,std::sqrt(std::max(0.,sq/elite-mean[j]*mean[j])));
        }
        tryPlan(mean);
    }
    // Refine the feasible sequence locally, starting with the controls issued soonest.
    for(double size:{.23,.075,.025}) {
        for(int j=0;j<H;j++) {
            Plan next=best;double initial=next[j];
            for(double sign:{-1.,1.}){next[j]=clamp(initial+sign*size,-1.,1.);tryPlan(next);}
        }
    }
}
} // namespace

// Included after the shared bounded-sequence optimizer in the isolated forecast MEX.
namespace {
struct ForecastModel : Model {
    const double *speeds,*ax;
    double arcWeight,uncertainty;
    double scenario(const Plan& seq, double sign) const {
        const double dt=spec[0],limit=spec[1],step=spec[2];
        double e=x[0],h=x[1],delta=x[2],old=x[3],u=x[4];
        double station=0.,total=0.,weight=1.;
        for(int j=0;j<H;j++) {
            const double v=clamp(speeds[j]+sign*uncertainty*std::min(1.,(j+.5)/9.),.5,3.5);
            const double next=clamp(u+step*seq[j],-limit,limit);
            const double diff=clamp(ax[0]*(next-delta)+ax[1]*(delta-old)+ax[2]*(u-next),-step,step);
            const double mid=std::tan(delta+.5*diff),rate=diff/dt;
            const double yaw=v*(body[0]*mid+body[1]*rate+body[2]);
            const double lat=v*(body[3]*mid+body[4]*rate+body[5]);
            const double k=curvature(station+.5*dt*v);
            const double sd=(v*std::cos(h)-lat*std::sin(h))/std::max(.45,1-k*e);
            const double dh=dt*(yaw-k*sd), hm=h+.5*dh;
            const double de=v*std::sin(hm)+lat*std::cos(hm);
            e+=dt*de;h+=dh;station+=dt*sd;
            const double curvatureWeight=1.+arcWeight*std::min(1.,k*k/(.18*.18));
            total+=weight*(spec[4]*curvatureWeight*e*e+spec[5]*h*h+spec[6]*de*de+spec[7]*(next-u)*(next-u));
            weight*=spec[3];old=delta;delta+=diff;u=next;
        }
        return total;
    }
    double cost(const Plan& seq) const {
        if(uncertainty==0.) return scenario(seq,0.);
        const double low=scenario(seq,-1.), high=scenario(seq,1.);
        return .25*(low+high)+.5*std::max(low,high);
    }
};
}

extern "C" void mexFunction(int nlhs,mxArray *out[],int nrhs,const mxArray *in[]) {
    if(nrhs!=9||nlhs!=2) mexErrMsgIdAndTxt("Omega:ForecastInterface","Expected nine arrays and two outputs.");
    size_t sizes[9]={5,6,3,8,1,H,0,H,2};
    for(int i=0;i<9;i++) if(!mxIsDouble(in[i])||mxIsComplex(in[i])||(i!=6&&mxGetNumberOfElements(in[i])!=sizes[i]))
        mexErrMsgIdAndTxt("Omega:ForecastInput","Unexpected planner argument.");
    const int np=static_cast<int>(mxGetNumberOfElements(in[6]));if(np<2)mexErrMsgIdAndTxt("Omega:Preview","Incomplete preview.");
    const double *x=mxGetPr(in[0]),*body=mxGetPr(in[1]),*ax=mxGetPr(in[2]),*spec=mxGetPr(in[3]),*opt=mxGetPr(in[8]);
    const double v=clamp(mxGetScalar(in[4]),.4,4.);
    ForecastModel model{{x,body,spec,mxGetPr(in[6]),ax[0],ax[1],v,v*spec[0],np},mxGetPr(in[7]),ax,opt[0],opt[1]};
    Plan warm,best;std::copy_n(mxGetPr(in[5]),H,warm.begin());double initial,cost;
    improve(model,warm,best,initial,cost);
    out[0]=mxCreateDoubleMatrix(H,1,mxREAL);std::copy(best.begin(),best.end(),mxGetPr(out[0]));
    out[1]=mxCreateDoubleMatrix(1,2,mxREAL);mxGetPr(out[1])[0]=initial;mxGetPr(out[1])[1]=cost;
}
