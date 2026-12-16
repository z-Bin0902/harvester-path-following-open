#pragma once
#include "api.hpp"
// Only the public path, Nav and the last transmitted Command cross this boundary.
template<int N>using Vec=std::array<double,N>;
template<int N>using Mat=std::array<Vec<N>,N>;
template<int N>Vec<N> solve(Mat<N> a,Vec<N> b){
    for(int i=0;i<N;i++){
        assert(a[i][i]>0);
        for(int j=i+1;j<N;j++){
            double f=a[j][i]/a[i][i];b[j]-=f*b[i];
            for(int k=i+1;k<N;k++)a[j][k]-=f*a[i][k];
        }
    }
    for(int i=N-1;i>=0;i--){
        for(int j=i+1;j<N;j++)b[i]-=a[i][j]*b[j];
        b[i]/=a[i][i];
    }
    return b;
}
constexpr int taps=11,D=taps+1,F=2*D,N=14;
struct Response {
    Mat<F> g{};Vec<F> b{},C{};
    Mat<D> gf{};Vec<D> bf{},fast{};
    std::array<Vec<F>,D> cross{};
    Vec<D> prior{};
    double y2=0,yv=0,lever=0;
    int n=0;
    Response(bool wheel){
        double sum=0;
        for(int k=0;k<taps;k++){
            double t=std::max(0.,(.5+k)*dt-(wheel?.22:.12));
            sum+=prior[k]=t*exp(-t/(wheel?.52:.23));
        }
        for(int k=0;k<taps;k++)prior[k]*=(wheel?.255:.85)/sum;
        lever=wheel?1.05:2.14;
        for(int i=0;i<F;i++){g[i][i]=(i==taps||i==F-1)?10:((i<D)?.075:.70);if(i<D)b[i]=g[i][i]*prior[i];}
        for(int i=0;i<D;i++)C[i]=prior[i];
    }
    // Context is the measured speed at issue time, not the speed after the response.
    static double context(double v){return clip((v-1.1)/.8,-1.25,1.25);}
    Vec<D> query(double v)const{
        Vec<D> ans{};for(int i=0;i<D;i++)ans[i]=C[i]+context(v)*C[i+D]+fast[i];
        return ans;
    }
    void update(Vec<taps> hist,double v,double yaw,double lateral,bool aligned){
        Vec<F> phi{};v=std::max(.25,v);
        for(int i=0;i<taps;i++)phi[i]=v*hist[i];
        phi[taps]=1;
        for(int i=0;i<D;i++)phi[i+D]=context(v)*phi[i];
        for(int i=0;i<F;i++){
            b[i]+=phi[i]*yaw;
            for(int j=0;j<F;j++)g[i][j]+=phi[i]*phi[j];
        }
        for(int i=0;i<D;i++){
            bf[i]=.91*bf[i]+phi[i]*yaw;
            for(int j=0;j<F;j++)cross[i][j]=.91*cross[i][j]+phi[i]*phi[j];
        }
        if((++n)%5==0)C=solve<F>(g,b);
        auto rhs=bf;
        for(int i=0;i<D;i++){
            for(int j=0;j<D;j++){
                gf[i][j]=cross[i][j];
                rhs[i]-=cross[i][j]*C[j]+(aligned?cross[i][j+D]:cross[i][j]*context(v))*C[j+D];
            }
            gf[i][i]+=i==taps?5.:.42;
        }
        fast=solve<D>(gf,rhs);
        y2=.99*y2+yaw*yaw;yv=.99*yv+lateral*yaw;
        if(y2>.02)lever=clip((yv+.12*lever)/(y2+.12),.6,4.2);
    }
};
struct Value {
    // Nonnegative diagonal quadratic terminal cost, fitted from 12-step
    // returns with a delayed bootstrap and a slowly moving target.
    Vec<2> w{},target{},b{};Mat<2>g{};std::deque<Vec<2>> ring;std::deque<double> costs;int n=0;
    void step(double e,double h,double actionChange){
        Vec<2> now{e*e,h*h};
        if(!ring.empty())costs.push_back(ring.back()[0]+.32*ring.back()[1]+.055*actionChange*actionChange);
        if(ring.size()==12){
            auto f=ring.front();double y=target[0]*now[0]+target[1]*now[1];
            for(int j=11;j>=0;j--)y=costs[j]+.975*y;
            for(int i=0;i<2;i++){
                b[i]=.999*b[i]+f[i]*y;
                for(int j=0;j<2;j++)g[i][j]=.999*g[i][j]+f[i]*f[j];
            }
            if(++n%10==0){auto m=g;m[0][0]+=.02;m[1][1]+=.02;w=solve<2>(m,b);
                for(int i=0;i<2;i++){w[i]=clip(w[i],0.,20.);target[i]=.9*target[i]+.1*w[i];}}
            costs.pop_front();ring.pop_front();
        }
        ring.push_back(now);
    }
};
#include "drive.hpp"
struct Policy {
    Longitudinal longitudinal;
    double trim=0,score=0,nextV=0;Vec<N> trajectory{};
    bool wheel;std::string mode;
    double a1=0,a2=0,a3=0,a4=0,a5=0,a6=0,integralST=0;
    void configure(double A,double B,double C,double D0,double E,double G){
        a1=A;a2=B;a3=C;a4=D0;a5=E;a6=G;
    }
    int cursor=0,k=0;Nav prev{};Response model;Value critic;Vec<taps> hist{};
    double ideal=0,oldE=0,vint=.36,rate=0,lat=0,pred=0,e=0,h=0,dc=0,speedRef=0;
    Policy(bool w,std::string m):wheel(w),mode(m),model(w){}
    // Receding horizon local projection. Variables are signed on-time
    // fractions, or normalized cabin wheel positions. Only the first move is sent.
    double choose(const Path& path,Ref f,const Vec<N>& speeds,const Vec<D>& coeff){
        double progress=0,baseCost=0;
        Mat<N> H{};Vec<N> b{},de{},dh{};double e0=e,h0=h;
        double l=model.lever;const double ratePenalty=wheel?.27:.085;
        auto cost=[&](const Vec<N>& row,double y,double weight,int n){
            for(int i=0;i<=n;i++){
                b[i]-=weight*y*row[i];
                for(int j=0;j<=n;j++)H[i][j]+=weight*row[i]*row[j];
            }
        };
        for(int i=0;i<N;i++){
            double v=speeds[i],r=coeff[taps];
            for(int j=i+1;j<taps;j++)r+=v*coeff[j]*hist[j-i-1];
            double kap=path.at(f.s+progress+.5*dt*v).k;progress+=dt*v;double dr=r-v*kap;
            e0+=dt*(v*(h0+.5*dt*dr)+l*r);h0+=dt*dr;
            for(int j=0;j<=i;j++){
                double a=i-j<taps?v*coeff[i-j]:0;
                de[j]+=dt*(v*(dh[j]+.5*dt*a)+l*a);dh[j]+=dt*a;
            }
            double yh=h0+l*kap;
            baseCost+=e0*e0+.32*yh*yh+(i==N-1?critic.w[0]*e0*e0+critic.w[1]*yh*yh:0.);
            cost(de,e0,1+(i==N-1?critic.w[0]:0.),i);cost(dh,yh,.32+(i==N-1?critic.w[1]:0.),i);
            H[i][i]+=.002+ratePenalty;
            if(i==0)b[0]+=ratePenalty*hist[0];
            else{H[i-1][i-1]+=ratePenalty;H[i-1][i]-=ratePenalty;H[i][i-1]-=ratePenalty;}
        }
        // Cholesky-free symmetric elimination. Enforce feasible first action in Wire.
        auto plan=solve<N>(H,b);
        if(!wheel){
            for(double& q:plan)q=clip(q,-1.,1.);
            // Bounded future pulses. Only the first is issued and rounded to hardware ticks.
            for(int pass=0;pass<5;pass++)for(int s=0;s<N;s++){
                int i=pass%2?N-s-1:s;
                double resid=b[i];
                for(int j=0;j<N;j++)resid-=H[i][j]*plan[j];
                plan[i]=clip(plan[i]+resid/H[i][i],-1.,1.);
            }
            trajectory=plan;
            score=baseCost+ratePenalty*hist[0]*hist[0];
            for(int i=0;i<N;i++){
                score-=2*b[i]*plan[i];
                for(int j=0;j<N;j++)score+=plan[i]*H[i][j]*plan[j];
            }
            return plan[0];
        }
        // Optimize steering-wheel increments jointly inside the achievable
        // envelope. Increments are limited to the common interface slew.
        double cap=60./720;
        Vec<N> y{};
        Mat<N> G{};
        for(int i=N-1;i>=0;i--){
            y[i]=b[i]+(i+1<N?y[i+1]:0.);
            for(int j=N-1;j>=0;j--)G[i][j]=H[i][j]+(j+1<N?G[i][j+1]:0.)+(i+1<N?G[i+1][j]:0.)-(i+1<N&&j+1<N?G[i+1][j+1]:0.);
        }
        Vec<N> delta{},pos{};
        double last=hist[0];
        for(int i=0;i<N;i++){
            y[i]-=G[i][0]*hist[0];
            pos[i]=clip(clip(plan[i],last-cap,last+cap),-1,1);
            delta[i]=pos[i]-last;last=pos[i];
        }
        for(int pass=0;pass<16;pass++)for(int m=0;m<N;m++){
            int i=pass%2?N-m-1:m;
            double grad=y[i],lo=-cap-delta[i],hi=cap-delta[i];
            for(int j=0;j<N;j++)grad-=G[i][j]*delta[j];
            for(int j=i;j<N;j++){lo=std::max(lo,-1-pos[j]);hi=std::min(hi,1-pos[j]);}
            double step=clip(grad/G[i][i],std::min(0.,lo),std::max(0.,hi));
            for(int j=i;j<N;j++)pos[j]+=step;
            delta[i]+=step;
        }
        return pos[0];
    }
    Command decide(const Path& path,Nav nav,Command sent,Wire& wire,double ref){
        auto f=path.project(nav,cursor,e);h=wrap(nav.psi-f.h);
        double v=clip(nav.v,.22,3.6);
        bool joint=mode=="colearn"||mode=="cofreeze"||mode=="comodel"||mode=="conow"||mode=="costatic";
        bool geometric=mode=="pursuit"||mode=="valvepd"||mode=="twist";
        bool learn= !geometric && mode!="fixed" && mode!="costatic" && ((mode!="freeze" && mode!="cofreeze") || k<=300);
        if(k){
            for(int j=taps-1;j>0;j--)hist[j]=hist[j-1];
            hist[0]=sent.signedInput(wheel);
            rate=wrap(nav.psi-prev.psi)/dt;
            double a=prev.psi+.5*dt*rate;
            lat=((nav.y-prev.y)*cos(a)-(nav.x-prev.x)*sin(a))/dt;
            if(!wheel)longitudinal.observe(prev.v,nav.v,sent,learn);
            if(learn)model.update(hist,prev.v,rate,lat,mode!="currentcontext"&&mode!="conow");
        }
        if(learn&&mode!="response"&&mode!="comodel")critic.step(e,h+f.k*model.lever,hist[0]-hist[1]);
        auto coeff=model.query(v);dc=0;
        for(int j=0;j<taps;j++)dc+=coeff[j];
        if(mode=="pursuit"){
            auto goal=path.at(f.s+std::max(a1,a2*v));
            double x=goal.x-nav.x,y=goal.y-nav.y;
            double curve=2*(y*cos(nav.psi)-x*sin(nav.psi))/std::max(1.,x*x+y*y);
            ideal=curve/a3;
        }else if(mode=="valvepd"){
            // Structural analogue of the unilateral-braking straight-row approach.
            // The curved-row curvature term and numeric gains are local choices.
            bool inside=e>=-.03&&e<=.05;
            double lc=(inside&&abs(h)>2*rad)?0:e;
            double feedback=-a1*lc-a2*h-a3*(rate-v*f.k);
            ideal=f.k/a5+(feedback+a4*(rate-v*f.k)*(-1.)/std::max(.4,v))/std::max(.45,v);
            if(inside&&abs(h)<=2*rad&&abs(f.k)<1e-6)ideal=0;
        }
        if(mode=="twist"){
            // Super-twisting law, Agriculture 16(15) 1589 Eq. (32), lambda_theta=1.
            // Nearest normal projection, local conversion of yaw request into signed on-time.
            double ex=(nav.x-f.x)*cos(f.h)+(nav.y-f.y)*sin(f.h);
            double slide=a1*e+h,sign=clip(slide/a5,-1,1),yawRef=ref*f.k;
            double correction=-a1*(ref*sin(h)-yawRef*ex)-a2*slide-a3*sqrt(abs(slide))*sign+integralST;
            integralST-=dt*a4*sign;
            ideal=(yawRef+correction)/(std::max(.4,v)*a6);
        }
        speedRef=ref;
        const double err=speedRef-nav.v;
        vint=clip(vint+.034*err,.05,.92);
        Vec<N> vv{};vv.fill(v);
        if(!geometric)ideal=choose(path,f,vv,coeff);
        trim=0.;nextV=v;
        if(joint&&!wheel){
            auto guess=trajectory;double best=1e40;
            // One common tracking objective, with loss of path progress and
            // current displacement included. Use the same approach at every station.
            for(double offset:{0.,-.035,.035,-.07,.07}){
                auto speed=longitudinal.forecast(v,sent.current,vint,offset,ref,guess);
                double u=choose(path,f,speed,coeff),loss=score+1.25*offset*offset;
                double distance=0;
                for(double s:speed){loss+=.11*(s-ref)*(s-ref);distance+=dt*(s-ref);}
                loss+=.22*distance*distance;
                if(loss<best){best=loss;trim=offset;ideal=u;nextV=speed[0];}
            }
        }
        auto action=wire.send(ideal,vint+.135*err+trim);
        pred=coeff[taps]+coeff[0]*v*action.signedInput(wheel);
        for(int j=1;j<taps;j++)pred+=coeff[j]*v*hist[j-1];
        oldE=e;prev=nav;k++;
        return action;
    }
};
