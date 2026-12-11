// Bounded single shooting for the four-state joint MHE. Column-major MATLAB interface.
#include "mex.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
namespace {
using Vec=std::vector<double>;
struct Local { double x[4]{}, j[4][10]{}; };
struct Evaluation { Vec x,r,j; double cost=0, violation=0; };
void require(bool ok,const char* msg){if(!ok)mexErrMsgIdAndTxt("adaptive_shared:mhe", "%s",msg);}
const double* values(const mxArray* a,int len){
    require(mxIsDouble(a)&&!mxIsComplex(a)&&!mxIsSparse(a)&&int(mxGetNumberOfElements(a))==len,"Invalid real dense input dimensions.");
    const double* data=mxGetPr(a);
    for(int i=0;i<len;++i)require(std::isfinite(data[i]),"Nonfinite joint MHE input.");
    return data;
}
void output(mxArray*& a,const double* data,int rows,int cols){
    a=mxCreateDoubleMatrix(rows,cols,mxREAL);std::copy_n(data,rows*cols,mxGetPr(a));
}
// p = Ts, lf, lr, lc, minimum speed, minimum Frenet denominator, four nominal
// gains, four measurement deviations, two process deviations, four state limits.
Local rhs(const Local& z,const double* gain,const double* w,double d,double v,double k,const double* p,bool gradients){
    const double e=z.x[0],h=z.x[1],vy=z.x[2],r=z.x[3],c=std::cos(h),s=std::sin(h),cd=std::cos(d);
    const double vc=vy+p[3]*r,den=std::max(p[5],1-k*e),num=v*c-vc*s;
    const double front=vy+p[1]*r,rear=vy-p[2]*r,af=std::atan2(front,v),ar=std::atan2(rear,v)-d;
    Local a;a.x[0]=v*s+vc*c;a.x[1]=r-k*num/den;
    a.x[2]=gain[0]*af+gain[1]*ar*cd-v*r+w[0];a.x[3]=gain[2]*af-gain[3]*ar*cd+w[1];
    if(!gradients)return a;
    const double gf=v/(v*v+front*front),gr=v/(v*v+rear*rear);
    const double A[4][4]={{0,num,c,p[3]*c},
        {-k*k*num*(1-k*e>p[5])/(den*den),k*a.x[0]/den,k*s/den,1+k*p[3]*s/den},
        {0,0,gain[0]*gf+gain[1]*gr*cd,gain[0]*gf*p[1]-gain[1]*gr*p[2]*cd-v},
        {0,0,gain[2]*gf-gain[3]*gr*cd,gain[2]*gf*p[1]+gain[3]*gr*p[2]*cd}};
    for(int i=0;i<4;++i)for(int j=0;j<10;++j)
        for(int b=0;b<4;++b)a.j[i][j]+=A[i][b]*z.j[b][j];
    a.j[2][4]+=af*std::abs(p[6]);a.j[2][5]+=ar*cd*std::abs(p[7]);
    a.j[3][6]+=af*std::abs(p[8]);a.j[3][7]-=ar*cd*std::abs(p[9]);
    a.j[2][8]+=1;a.j[3][9]+=1;
    return a;
}
void axpy(Local& target,const Local& k,double scale,bool gradients){
    for(int i=0;i<4;++i){
        target.x[i]+=scale*k.x[i];
        if(gradients)for(int j=0;j<10;++j)target.j[i][j]+=scale*k.j[i][j];
    }
}
Local interval(const double* x,const double* rho,const double* w,const double* u,const double* curvature,int sub,const double* p,bool grad){
    Local state;double gain[4];for(int i=0;i<4;++i){state.x[i]=x[i];state.j[i][i]=1;gain[i]=p[6+i]+std::abs(p[6+i])*rho[i];}
    const double dt=p[0]/sub;
    for(int l=0;l<sub;++l){
        Local previous{},advance{};const double f[4]={0,.5,.5,1};
        for(int a=0;a<4;++a){
            Local stage=state;if(a)axpy(stage,previous,dt*f[a],grad);
            const double q=(l+f[a])/sub,d=u[0]+q*(u[2]-u[0]),v=std::max(p[4],u[1]+q*(u[3]-u[1]));
            previous=rhs(stage,gain,w,d,v,curvature[4*l+a],p,grad);
            axpy(advance,previous,(a==1||a==2)?2:1,grad);
        }
        axpy(state,advance,dt/6,grad);
    }return state;
}
struct Problem {
    int n,nz,nr,sub;const double *y,*u,*kap,*mu,*white,*p,*bounds;
    Evaluation eval(const Vec& z,bool derivatives) const {
        Evaluation a;a.x.resize(4*(n+1));a.r.assign(nr,0.);if(derivatives)a.j.assign(nr*nz,0.);
        std::copy_n(z.data(),4,a.x.data());Vec D(4*nz,0.);
        for(int i=0;i<4;++i)D[i*nz+i]=1;
        for(int i=0;i<8;++i)for(int c=0;c<8;++c){
            double w=white[i+8*c];a.r[i]+=w*(z[c]-mu[c]);if(derivatives)a.j[i*nz+c]=w;
        }
        for(int tick=0;tick<=n;++tick){
            const double* x=a.x.data()+4*tick;
            for(int i=0;i<4;++i){
                int row=8+4*tick+i;double d=x[i]-y[4*tick+i];
                if(i==1)d=std::atan2(std::sin(d),std::cos(d));
                a.r[row]=d/p[10+i];a.violation=std::max(a.violation,std::abs(x[i])-p[16+i]);
                if(derivatives)for(int j=0;j<nz;++j)a.j[row*nz+j]=D[i*nz+j]/p[10+i];
            }
            if(tick==n)break;
            Local q=interval(x,z.data()+4,z.data()+8+2*tick,u+2*tick,kap+4*sub*tick,sub,p,derivatives);
            std::copy_n(q.x,4,a.x.data()+4*(tick+1));
            if(derivatives){
                Vec next(4*nz,0.);
                for(int i=0;i<4;++i){
                    for(int b=0;b<4;++b)for(int j=0;j<8+2*tick;++j)next[i*nz+j]+=q.j[i][b]*D[b*nz+j];
                    for(int j=0;j<4;++j)next[i*nz+4+j]+=q.j[i][4+j];
                    for(int j=0;j<2;++j)next[i*nz+8+2*tick+j]=q.j[i][8+j];
                }D.swap(next);
            }
            for(int j=0;j<2;++j){
                int row=8+4*(n+1)+2*tick+j, c=8+2*tick+j;
                a.r[row]=z[c]/p[14+j];if(derivatives)a.j[row*nz+c]=1/p[14+j];
            }
        }
        for(double r:a.r)a.cost+=r*r;
        return a;
    }
};
// Positive definite restricted Gauss-Newton system, with stable diagonal damping.
Vec direction(const Evaluation& a,const Vec& z,const Problem& p,double damping){
    int n=p.nz;Vec gram(n*n,0),b(n,0);
    for(int i=0;i<p.nr;++i){
        const double* row=a.j.data()+i*n;
        for(int j=0;j<n;++j){b[j]-=row[j]*a.r[i];for(int k=0;k<=j;++k)gram[j*n+k]+=row[j]*row[k];}
    }
    for(int j=0;j<n;++j)gram[j*n+j]+=damping*(1+gram[j*n+j]);
    for(int j=0;j<n;++j){
        if((z[j]<=p.bounds[j]+1e-12&&b[j]<0)||(z[j]>=p.bounds[n+j]-1e-12&&b[j]>0)){
            for(int k=0;k<n;++k)gram[std::max(k,j)*n+std::min(k,j)]=0;
            gram[j*n+j]=1;b[j]=0;
        }
    }
    for(int j=0;j<n;++j){
        for(int k=0;k<=j;++k){double v=gram[j*n+k];for(int m=0;m<k;++m)v-=gram[j*n+m]*gram[k*n+m];
            gram[j*n+k]=j==k?std::sqrt(std::max(v,1e-15)):v/gram[k*n+k];}
        for(int k=0;k<j;++k)b[j]-=gram[j*n+k]*b[k];b[j]/=gram[j*n+j];
    }
    for(int j=n-1;j>=0;--j){for(int k=j+1;k<n;++k)b[j]-=gram[k*n+j]*b[k];b[j]/=gram[j*n+j];}
    return b;
}
}
extern "C" void mexFunction(int nl,mxArray* out[],int na,const mxArray* in[]){
    if(na==7&&mxIsChar(in[0])){
        char mode[10];mxGetString(in[0],mode,sizeof(mode));require(std::string(mode)=="step"&&(nl==1||nl==2),"Use step with 1-2 outputs.");
        int sk=int(mxGetNumberOfElements(in[5]));require(sk>=4&&sk<=160&&sk%4==0,"Invalid RK4 grid.");
        Local a=interval(values(in[1],4),values(in[2],4),values(in[3],2),values(in[4],4),values(in[5],sk),sk/4,values(in[6],20),nl==2);
        output(out[0],a.x,4,1);if(nl==2){double J[40];for(int i=0;i<4;++i)for(int j=0;j<10;++j)J[i+4*j]=a.j[i][j];output(out[1],J,4,10);}return;
    }
    require(na==9&&nl>=3&&nl<=5,"Expected Y, U, curvature stages, prior mean, whitening, seed, physics, bounds, iterations.");
    int n=int(mxGetN(in[0]))-1,sk=int(mxGetM(in[2]));require(n>=1&&n<=10&&sk>=4&&sk<=160&&sk%4==0,"Invalid window or stage count.");
    int nz=8+2*n,nr=8+4*(n+1)+2*n;
    Problem p{n,nz,nr,sk/4,values(in[0],4*(n+1)),values(in[1],2*(n+1)),values(in[2],sk*n),values(in[3],8),values(in[4],64),values(in[6],20),values(in[7],2*nz)};
    auto seed=values(in[5],nz);Vec z(seed,seed+nz);for(int j=0;j<nz;++j){require(p.bounds[j]<=p.bounds[nz+j],"Reversed MHE bounds.");z[j]=std::clamp(z[j],p.bounds[j],p.bounds[nz+j]);}
    double imax=*values(in[8],1);require(imax>=0&&imax<=80&&imax==std::floor(imax),"Invalid iteration budget.");
    auto a=p.eval(z,true);double damping=1e-5;int it=0;
    for(;it<imax;++it){
        auto d=direction(a,z,p,damping);bool accepted=false;double change=0,improvement=0;
        for(double scale=1.;scale>=1./128;scale*=.5){
            Vec v=z;change=0;for(int j=0;j<nz;++j){v[j]=std::clamp(z[j]+scale*d[j],p.bounds[j],p.bounds[nz+j]);change=std::max(change,std::abs(v[j]-z[j]));}
            auto trial=p.eval(v,false);
            if(trial.violation<=std::max(1e-7,a.violation*.95)&&std::isfinite(trial.cost)&&trial.cost<=a.cost){
                improvement=a.cost-trial.cost;z.swap(v);a=p.eval(z,true);accepted=true;break;
            }
        }
        if(accepted){damping=std::max(1e-9,damping*.25);if(change<1e-8||improvement<1e-9*(1+a.cost)){++it;break;}}
        else{damping*=10;if(damping>1e4)break;}
    }
    output(out[0],z.data(),nz,1);output(out[1],a.x.data(),4,n+1);
    double stats[]={a.cost,double(it),a.violation};output(out[2],stats,3,1);
    if(nl>=4){Vec J(nr*nz);for(int i=0;i<nr;++i)for(int j=0;j<nz;++j)J[i+nr*j]=a.j[i*nz+j];output(out[3],J.data(),nr,nz);}
    if(nl==5)output(out[4],a.r.data(),nr,1);
}
