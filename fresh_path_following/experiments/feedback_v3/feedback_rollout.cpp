// Local affine tracking model, feedback lookahead, and ex-post common-command replay.
// x = [header offset, heading error, yaw rate, header lateral speed,
//      measured belt half-difference, last actual command, 1].
// Units m, rad, s. Each action is the half-difference in m/s.
#include "mex.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace {
constexpr int D=7, H=16, C=16;
constexpr double dt=.2, bound=1.05, step=.105;
using Row=std::array<double,D>;
using Matrix=std::array<Row,D>;
using std::clamp;
const double* input(const mxArray* a,size_t size){
    if(!mxIsDouble(a)||mxIsSparse(a)||mxIsComplex(a)||mxGetNumberOfElements(a)!=size)
        mexErrMsgIdAndTxt("feedback:shape","Invalid real matrix or length.");
    const double* x=mxGetPr(a);
    for(size_t i=0;i<size;i++) if(!std::isfinite(x[i]))
        mexErrMsgIdAndTxt("feedback:finite","Nonfinite input.");
    return x;
}
double dot(const Row& u,const Row& v){
    double r=0;for(int i=0;i<D;i++) r+=u[i]*v[i];return r;
}
double feasible(double u,double last){
    return clamp(clamp(u,last-step,last+step),-bound,bound);
}
struct Model {
    const double* f;
    // Dynamics of a sample, affine in (x,u) during the backward pass.
    Row advance(const Row& x,double u,double speed,double curve,bool linear)const{
        const double phi[]={x[2],x[3],x[4],u,x[5],x[6]};
        Row y=x;
        for(int k=0;k<3;k++)for(int i=0;i<6;i++)y[2+k]+=f[6*k+i]*phi[i];
        if(!linear){
            y[2]=clamp(y[2],-1.5,1.5);y[3]=clamp(y[3],-2.5,2.5);y[4]=clamp(y[4],-2.,2.);
        }
        double lat=.5*(x[3]+y[3]);
        double progress=linear ? speed*x[6] : (speed*std::cos(x[1])-lat*std::sin(x[1]))/std::max(.4,1.-curve*x[0]);
        double dh=dt*(.5*(x[2]+y[2])-curve*progress);
        double h=x[1]+.5*dh;
        y[0]+=dt*(linear ? speed*h+lat : speed*std::sin(h)+lat*std::cos(h));
        y[1]+=dh;y[5]=u;
        return y;
    }
};
struct Regulator {
    Row gain[H]{};
    double curvature=0;
    // A finite-horizon tracking law calculated once per hypothesis & real tick.
    // Penalize the same lateral errors, offset rate and control increments as
    // value_forecast_plan. The affine coordinate carries the curvature preview.
    Regulator(Model model,const double* k,const double* v,int n){
        Matrix p{};
        for(int t=n-1;t>=0;t--){
            double curve=.5*(k[2*t]+k[2*t+1]);
            std::array<Row,D+1> cols{};
            for(int j=0;j<=D;j++){
                Row basis{};if(j<D)basis[j]=1;
                cols[j]=model.advance(basis,j==D?1.:0.,v[t],curve,true);
            }
            double q=25*(1+2*std::min(1.,curve*curve/.0324));
            double g[D+1][D+1]{};
            for(int i=0;i<=D;i++){
                Row z{};auto& l=cols[i];
                for(int a=0;a<D;a++)z[a]=.985*dot(p[a],l);
                z[0]+=q*l[0];z[1]+=.18*l[1];
                double di=(l[0]-(i==0))/dt,ui=(i==D)-(i==5);
                for(int j=i;j<=D;j++){
                    auto& r=cols[j];
                    double dj=(r[0]-(j==0))/dt,uj=(j==D)-(j==5);
                    g[i][j]=g[j][i]=dot(z,r)+2*di*dj+10*std::pow(.5585053606/bound,2)*ui*uj;
                }
            }
            double den=g[D][D];
            if(!std::isfinite(den)||den<=0)mexErrMsgIdAndTxt("feedback:riccati","Nonpositive control Hessian.");
            for(int i=0;i<D;i++){
                gain[t][i]=-g[i][D]/den;
                for(int j=0;j<D;j++)p[i][j]=g[i][j]-g[i][D]*g[D][j]/den;
            }
            if(t==0)curvature=den;
        }
    }
};
}
// Inputs: state, two 6x3 increment models, 2xn curvature, speed, nxb plan,
// [mode, weight of first model]. Mode 0 holds the sequences (also for replay),
// 1 changes only continuation, 2 additionally considers direct commands.
// Output channels: e,h,r,lat,d,u for each model, first input and two costs.
extern "C" void mexFunction(int nlhs,mxArray* out[],int nrhs,const mxArray* in[]){
    if(nrhs!=6||nlhs!=1)mexErrMsgIdAndTxt("feedback:args","Expected six inputs and one output.");
    const int n=static_cast<int>(mxGetM(in[4])),b=static_cast<int>(mxGetN(in[4]));
    if(n<1||n>H||b<1||b>C)mexErrMsgIdAndTxt("feedback:size","Invalid horizon or plan count.");
    Row x{};std::copy_n(input(in[0],D),D,x.begin());
    auto f=input(in[1],36),k=input(in[2],2*n),v=input(in[3],n),plan=input(in[4],n*b),opt=input(in[5],2);
    const double w=opt[1];
    if(opt[0]<0||opt[0]>2||opt[0]!=std::floor(opt[0])||w<0||w>1||std::abs(x[5])>bound+1e-10||x[6]!=1)
        mexErrMsgIdAndTxt("feedback:option","Invalid lookahead options or initial state.");
    int mode=int(opt[0]);
    if(mode==2 && b!=11)mexErrMsgIdAndTxt("feedback:count","Wide search needs nine plans plus two proposals.");
    const int count=b+4*(mode==2);
    const mwSize dims[]={15,mwSize(n),mwSize(count)};
    out[0]=mxCreateNumericArray(3,dims,mxDOUBLE_CLASS,mxREAL);double* y=mxGetPr(out[0]);
    Model models[]={{f},{f+18}};
    Regulator a(models[0],k,v,mode?n:0),r(models[1],k,v,mode?n:0);
    double extra[]={feasible(x[5]-step,x[5]),feasible(x[5]+step,x[5]),x[5],x[5]};
    if(mode==2){
        double ca=w*a.curvature,cr=(1-w)*r.curvature;
        extra[3]=feasible((ca*dot(a.gain[0],x)+cr*dot(r.gain[0],x))/(ca+cr),x[5]);
    }
    for(int i=0;i<count;i++){
        double first=i<b?plan[i*n]:extra[i-b];
        if(std::abs(first-feasible(first,x[5]))>1e-9)mexErrMsgIdAndTxt("feedback:bounds","First action infeasible.");
        for(int h=0;h<2;h++){
            Row z=x;
            double sum=0,loss=0;
            for(int t=0;t<n;t++){
                double u=t==0?first:mode?feasible(dot((h?r:a).gain[t],z),z[5]):plan[i*n+t];
                double c=.5*(k[2*t]+k[2*t+1]);
                Row next=models[h].advance(z,u,v[t],c,false);
                double de=(next[0]-z[0])/dt,du=(u-z[5])*.5585053606/bound;
                sum+=next[0]*next[0];
                loss+=std::pow(.985,t)*(25*(1+2*std::min(1.,c*c/.0324))*next[0]*next[0]+.18*next[1]*next[1]+2*de*de+10*du*du);
                z=next;
                double* ys=y+(i*n+t)*15;
                std::copy_n(z.begin(),6,ys+6*h);ys[12]=first;
                double ke=k[2*t+1];
                double deficit=std::max(0.,double((ke>0)-(ke<0))*(v[t]*ke-z[2]));
                double J=sum/(t+1)+.25*z[0]*z[0]+std::pow(.5*v[t]*deficit,2);
                // Same V2 objective and optional full tracking objective.
                ys[13]+=(h?1-w:w)*J;
                ys[14]+=(h?1-w:w)*loss;
            }
        }
    }
}
