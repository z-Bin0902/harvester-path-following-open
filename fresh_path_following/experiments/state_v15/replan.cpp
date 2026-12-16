#include "core.hpp"
// Evaluate feasible, slew limited commands using closed-loop measurements
// for initialization and open-loop state predictions for each candidate.
double Core::replan(const Path& path,Ref f,double v,double drive,double goal,double blend){
    auto eff=bank.trust*blend;
    if(eff<1e-6){warm=anchor;return anchor[0];}
    constexpr int N=16;
    double second=.5*std::exp(-std::max(0.,bank.gap)/.07);
    double best=1e40;
    Vec<Look> optimal=anchor,shifted=warm;
    for(int i=0;i<Look-1;i++)shifted[i]=warm[i+1];
    auto roll=[&](const Dynamics& model,const Vec<Look>& w){
        auto m=model.start;double e=err,h=heading,s=f.s,db=0,cost=0,last=hist[0];
        for(int j=0;j<N;j++){
            double before=m.v;
            model.forecast(m,{drive,w[j]});
            double vel=.5*(before+m.v);
            double vs=clip((vel*std::cos(h)-arm*m.r*std::sin(h))/std::max(.5,1-e*path.at(s).k),0.,3.5);
            double k=path.at(s+.5*dt*vs).k;s+=dt*vs;
            double delta=m.r-vs*k;
            e+=dt*(vel*std::sin(h+.5*dt*delta)+arm*m.r*std::cos(h+.5*dt*delta));h+=dt*delta;
            db=h+arm*k;
            double du=w[j]-last;last=w[j];
            cost+=e*e+.46*db*db+.55*du*du+.008*w[j]*w[j]+.009*(goal-vel)*(goal-vel);
        }
        return cost+(1+.55*value.w[0])*e*e+(.3+.55*value.w[1])*db*db;
    };
    auto offer=[&](Vec<Look> w){
        double last=hist[0],dev=0;
        for(int j=0;j<Look;j++){
            w[j]=last=clip(clip(w[j],last-.048,last+.048),-.415,.415);
            dev+=(w[j]-anchor[j])*(w[j]-anchor[j]);
        }
        double a=roll(bank.main,w),b=second>.001?roll(bank.other,w):a;
        double z=eff*(a+(b-a)*second)+(.003+(1-eff)*.5)*dev;
        if(z<best){best=z;optimal=w;}
    };
    offer(anchor);offer(shifted);offer({});
    // Non-smooth response makes gradients alone insufficient. Optimize
    // structured perturbations around a shifted plan and a physical plan.
    for(int round=0;round<3;round++){
        auto center=round==0?anchor:optimal;
        for(double d:{-.13,-.055,-.02,.02,.055,.13})for(int r=0;r<3;r++){
            auto w=center;
            for(int i=0;i<N;i++)w[i]+=d*(r==0?(i<4):r==1?(i<3?1:i<8?-1:0):(i<8));
            offer(w);
        }
    }
    // Some dynamics make short reversals controllable while a sustained
    // input would overshoot. Permit a paired change on a flat segment.
    for(double d:{-.11,-.045,.045,.11})for(int k:{1,2,3,5,7}){
        Vec<Look> x{};
        for(int j=0;j<N;j++)x[j]=j<k?d:j<2*k?-d:0;
        offer(x);
    }
    warm=optimal;
    (void)v;
    return warm[0];
}
