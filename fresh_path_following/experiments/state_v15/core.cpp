#include "core.hpp"
// This translation unit only knows the navigation contract. No chassis or hydraulic header.
static Kernel insert(Kernel a,double u){
    for(int i=L-1;i>0;--i)a[i]=a[i-1];
    a[0]=u;return a;
}
Response::Response(){
    // A low-order prior with unit steady-state gain, plus a small dictionary
    // shared by all runs. A fitted DC offset absorbs slow unmodelled turn bias.
    for(int j=0;j<D-1;j++){
        const double center[]={.16,.43,.77,1.13,1.61,2.28};
        double c=center[j],s=.13+.15*c,sum=0;
        for(int i=0;i<L;i++){
            double z=((i+.5)*dt-c)/s;
            sum+=basis[j][i]=std::exp(-z*z*.5);
        }
        for(auto& b:basis[j])b/=sum;
    }
    weights=prior={.03,.24,.35,.26,.11,.01,0};
}
Vec<D> Response::features(const Kernel& a)const{
    Vec<D> f{};
    for(int j=0;j<D-1;j++)for(int k=0;k<L;k++)f[j]+=basis[j][k]*a[k];
    f[D-1]=1;return f;
}
Kernel Response::impulse()const{
    Kernel r{};
    for(int j=0;j<D-1;j++)for(int k=0;k<L;k++)r[k]+=weights[j]*basis[j][k];
    return r;
}
static Vec<8> acceleration(const Kernel& a,const Kernel& u,double v){
    return {1.,v,u[0]-v,u[1]-v,u[2]-v,abs(a[0]),abs(a[1]),abs(a[2])};
}
void Response::observe(const Kernel& a,const Kernel& u,double v,double next,double yaw,double lateral){
    auto f=features(a);auto g=acceleration(a,u,v);++n;
    for(int j=0;j<D;j++){
        rhs[j]=.991*rhs[j]+f[j]*yaw;
        for(int i=0;i<D;i++)info[j][i]=.991*info[j][i]+f[j]*f[i];
    }
    auto M=info;auto b=rhs;
    for(int i=0;i<D;i++){
        double ridge=i==D-1?24.:.052;
        M[i][i]+=ridge;b[i]+=ridge*prior[i];
    }
    weights=solve<D>(M,b);
    y2=.985*y2+yaw*yaw;yv=.985*yv+yaw*lateral;
    arm=clip((yv+.16*1.65)/(y2+.16),.6,3.2);
    for(int j=0;j<8;j++){
        speedRhs[j]=.978*speedRhs[j]+g[j]*(next-v);
        for(int i=0;i<8;i++)speedInfo[j][i]=.978*speedInfo[j][i]+g[j]*g[i];
    }
    auto A=speedInfo;auto c=speedRhs;
    for(int i=0;i<8;i++)A[i][i]+=.10;
    c[3]+=.10*.18;
    speedCoef=solve<8>(A,c);
}
double Response::predictSpeed(const Kernel& a,const Kernel& u,double v)const{
    if(!n)return v+.18*(u[1]-v);
    auto f=acceleration(a,u,v);double dv=0;
    for(int i=0;i<8;i++)dv+=f[i]*speedCoef[i];
    return clip(v+clip(dv,-.45,.45),.15,3.5);
}
Core::Core(std::string variant,double speedGoal):mode(variant),cruise(speedGoal){speed.fill(cruise);}
double Core::plan(const Path& path,Ref f,const Response& model,double v,double goal){
    // Linearized header kinematics. Optimize future yaw requests with a
    // smoothness cost and a reachable first move. Speed feedback is common.
    constexpr int N=Look;
    auto imp=model.impulse();
    dc=0;for(double w:imp)dc+=w;
    arm=model.arm;
    Mat<N> H{};Vec<N> b{},de{},dh{};
    double e=err,h=heading,s=f.s;
    auto cost=[&](const Vec<N>& row,double y,double weight,int n){
        for(int i=0;i<=n;i++){
            b[i]-=weight*y*row[i];
            for(int j=0;j<=n;j++)H[i][j]+=weight*row[i]*row[j];
        }
    };
    double smooth=6.;
    for(int i=0;i<N;i++){
        double vel=goal+(v-goal)*std::exp(-.22*(i+.5));
        double yaw=model.weights[D-1];
        for(int j=i+1;j<L;j++)yaw+=imp[j]*hist[j-i-1];
        double k=path.at(s+.5*dt*vel).k;s+=vel*dt;
        double delta=yaw-vel*k;
        e+=dt*(vel*(h+.5*dt*delta)+arm*yaw);h+=delta*dt;
        for(int j=0;j<=i;j++){
            double g=i-j<L?imp[i-j]:0.;
            de[j]+=dt*(vel*(dh[j]+.5*dt*g)+arm*g);dh[j]+=dt*g;
        }
        double terminal=i==N-1&&enabled?.55:0;
        cost(de,e,1+terminal*value.w[0],i);
        cost(dh,h+arm*k,.44+terminal*value.w[1],i);
        H[i][i]+=smooth+.024;
        if(i==0)b[i]+=smooth*hist[0];
        else{H[i-1][i-1]+=smooth;H[i-1][i]-=smooth;H[i][i-1]-=smooth;}
    }
    // Work in increments so the future sequence, not just the first
    // move, respects a shared turn-rate and curvature envelope.
    constexpr double slew=.048;
    double lim=.415;
    Mat<N> G{};Vec<N> rhs{},pos{},du{};
    for(int i=N-1;i>=0;i--){
        rhs[i]=b[i]+(i+1<N?rhs[i+1]:0.);
        for(int j=N-1;j>=0;j--)G[i][j]=H[i][j]+(j+1<N?G[i][j+1]:0.)+(i+1<N?G[i+1][j]:0.)-(i+1<N&&j+1<N?G[i+1][j+1]:0.);
    }
    auto u=solve<N>(H,b);double last=hist[0];
    for(int i=0;i<N;i++){
        rhs[i]-=G[i][0]*hist[0];
        pos[i]=clip(clip(u[i],last-slew,last+slew),-lim,lim);
        du[i]=pos[i]-last;last=pos[i];
    }
    for(int pass=0;pass<16;pass++)for(int k=0;k<N;k++){
        int i=pass%2?N-1-k:k;
        double grad=rhs[i],lo=-slew-du[i],hi=slew-du[i];
        for(int j=0;j<N;j++)grad-=G[i][j]*du[j];
        for(int j=i;j<N;j++){lo=std::max(lo,-lim-pos[j]);hi=std::min(hi,lim-pos[j]);}
        double step=clip(grad/G[i][i],std::min(0.,lo),std::max(0.,hi));
        du[i]+=step;
        for(int j=i;j<N;j++)pos[j]+=step;
    }
    anchor=pos;return pos[0];
}
Target Core::decide(const Path& path,Nav n,Target sent,bool deliver){
    auto f=path.project(n,cursor,err);
    heading=wrap(n.psi-f.h);
    bool moving=mode=="window";
    bool hidden=mode=="state"||mode=="gate4"||mode=="freeze"||mode=="novalue";
    bool gated=(hidden&&mode!="gate4")||mode=="adaptive";
    bool update=mode!="fixed"&&(mode!="freeze"||tick<=300);
    enabled=mode!="fixed"&&(moving||gated||tick>=20);
    if(tick){
        hist=insert(hist,sent.omega);speed=insert(speed,sent.v);
        double a=wrap(n.psi-prev.psi);
        rate=a/dt;
        double ang=prev.psi+.5*a;
        double lateral=((n.y-prev.y)*std::cos(ang)-(n.x-prev.x)*std::sin(ang))/dt;
        if(gated&&update)rel.step(hist,base,fit,rate);
        if(hidden){
            bank.step({prev.v,n.v,rate,lastRate,sent.v,sent.omega},lastSent,update);
        }
        if(moving){
            estimator.step(fit,base,hist,speed,rate,n.v,prev.v,lateral);
            heading+=estimator.dh;
        }else if(update)fit.observe(hist,speed,prev.v,n.v,rate,lateral);
    }
    lastRate=rate;lastSent=deliver;
    auto m=enabled?fit:base;
    if(update&&!moving&&mode!="novalue")value.step(err,heading+fit.arm*f.k,hist[0]-hist[1]);
    // Common speed governor penalizes losing path progress and large deviations.
    double v=clip(moving&&tick?.7*n.v+.3*estimator.vhat:n.v,.22,3.5);
    risk=std::min(.40,.30*abs(err)+.28*abs(heading+m.arm*f.k));
    // Kinematic preview. Limit the requested yaw acceleration v^2 * dk/ds.
    // Use a rolling envelope with one common longitudinal acceleration budget.
    double cap=cruise;
    for(int i=0;i<=22;i++){
        double ds=i*.28,where=f.s+ds;
        double curve=abs(path.at(where).k);
        double slope=abs(path.at(where+.70).k-path.at(std::max(0.,where-.70)).k)/1.4;
        double limit=std::min(.238/std::max(.01,curve),std::sqrt(.068/std::max(.01,slope)));
        cap=std::min(cap,std::sqrt(limit*limit+.42*std::max(0.,ds-v*.98)));
    }
    double goal=std::max(.68,cap*(1.-risk));
    integral=clip(integral+.056*(goal-v),-.58,.78);
    auto predV=m.predictSpeed(hist,speed,v);
    double drive=goal+integral+.28*(goal-v)+.40*(v-predV);
    drive=clip(clip(drive,.55,2.65),sent.v-.125,sent.v+.125);
    double turn=plan(path,f,m,v,goal);
    weight=enabled?1:0;
    if(hidden||gated){
        if(gated){
            weight=rel.combine(fit,anchor,hist);
            for(int i=0;i<D;i++)m.weights[i]=base.weights[i]+weight*(fit.weights[i]-base.weights[i]);
            turn=plan(path,f,m,v,goal);
        }
        if(hidden&&enabled)turn=replan(path,f,v,drive,goal,gated?rel.excite/(.01+rel.excite):1.);
        else warm=anchor;
    }
    planned={drive,turn};
    Target issued=deliver?planned:sent;
    auto a=insert(hist,issued.omega),u=insert(speed,issued.v);
    auto imp=m.impulse();pred=m.weights[D-1];
    for(int j=0;j<L;j++)pred+=imp[j]*a[j];
    predSpeed=m.predictSpeed(a,u,v);
    if(hidden&&enabled&&bank.trust>0){
        auto z=bank.main.start;bank.main.forecast(z,issued,deliver);
        pred+=(z.r-pred)*bank.trust;predSpeed+=(z.v-predSpeed)*bank.trust;
    }
    prev=n;tick++;
    return issued;
}
