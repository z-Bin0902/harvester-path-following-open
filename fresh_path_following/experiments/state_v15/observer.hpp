#pragma once
// Moving-horizon output-error estimation. Eliminate intermediate states
// analytically, then fit initial heading/speed, yaw gain and two biases.
// Horizon = 20 observations of pose/speed changes. No field information.
struct Window {
    struct Row{double r,v,u,lateral;Vec<D> input;};
    std::deque<Row> data;
    double dh=0,vhat=0,prev0=0;
    int count=0;
    void step(Response& model,const Response& prior,const Kernel& hist,const Kernel& speed,
              double r,double v,double prev,double lateral){
        if(data.empty())prev0=prev;
        data.push_back({r,v,speed[1],lateral,prior.features(hist)});
        if(data.size()>20){prev0=data.front().v;data.pop_front();}
        // Unwrapped angles relative to first measurement. The arrival
        // penalty regularizes the lag coefficients to the prior and the
        // last accepted fit. The bias is allowed to vary faster.
        constexpr int N=D+1;
        double ang=0,z=0,d=1;Vec<N> row{};row[D]=1;
        Mat<N> A{};Vec<N>B{};A[D][D]=1;
        for(int j=0;j<D;j++){
            A[j][j]=j==D-1?380.:.65;
            B[j]=A[j][j]*(.985*model.weights[j]+.015*prior.weights[j]);
        }
        Mat<2> C{};Vec<2>F{};
        C[0][0]=1;F[0]=prev0;C[1][1]=4.;
        double y2=0,yv=0;
        for(const auto& a:data){
            ang+=a.r*dt;
            y2+=a.r*a.r;yv+=a.r*a.lateral;
            Vec<N> tang{};
            for(int j=0;j<D;j++)tang[j]=a.input[j];
            sample<N>(A,B,tang,a.r,2.);
            for(int j=0;j<D;j++)row[j]+=dt*a.input[j];
            sample<N>(A,B,row,ang,1.);
            d*=.82;z=.82*z+.18*a.u;
            sample<2>(C,F,{d,1.-d},a.v-z,1.);
        }
        reflect<N>(A);reflect<2>(C);
        auto g=solve<N>(A,B);auto f=solve<2>(C,F);
        double lever=(.8*model.arm+yv)/(.8+y2);
        model=prior;model.n=++count;model.arm=clip(lever,.6,3.2);
        dh=g[D]-ang;
        for(int j=0;j<D;j++){model.weights[j]=g[j];dh+=row[j]*g[j];}
        dh=.25*clip(dh,-.04,.04);
        vhat=d*f[0]+z+(1.-d)*f[1];
        model.speedCoef[0]=.18*f[1];model.speedCoef[3]=.18;
    }
};
struct Reliability {
    // Score successive predictions before assimilating each new reading.
    double sumErr=0,adv=0,excite=0,weight=0,coverage=0,variance=0;
    void step(const Kernel& a,const Response& base,const Response& fit,double r){
        auto init=base.impulse(),h=fit.impulse();
        double p=0,y=fit.weights[D-1];
        for(int i=0;i<L;i++){p+=a[i]*init[i];y+=a[i]*h[i];}
        sumErr=.982*sumErr+(p-r)*(p-r);
        adv=.982*adv+(p-r)*(p-r)-(y-r)*(y-r);
        excite=.989*excite+a[0]*a[0];
    }
    double combine(const Response& fit,const Vec<Look>& anchor,const Kernel& history){
        auto M=fit.info;
        for(int i=0;i<D;i++)M[i][i]+=i==D-1?24.:.052;
        auto q=history;variance=0;
        for(int k=0;k<10;k++){
            for(int i=L-1;i>0;i--)q[i]=q[i-1];
            q[0]=anchor[k];if(k!=4&&k!=9)continue;
            auto x=fit.features(q);auto t=solve<D>(M,x);
            for(int i=0;i<D;i++)variance+=.5*x[i]*t[i];
        }
        coverage=1/(1+variance);
        double evidence=clip(.9+adv/(sumErr+.004),0.,1.);
        weight=excite/(excite+.01)*evidence*coverage;
        return weight;
    }
};
