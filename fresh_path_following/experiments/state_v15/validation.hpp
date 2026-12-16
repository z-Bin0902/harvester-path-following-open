#pragma once
// Predictions are initialized at t from theta(t). Each is propagated only
// with subsequent actual upper requests. No parameter inside the prediction
// is refit using the following 10 observations. Outcome at t+10 affects
// planning no earlier than t+10.
struct ForecastCheck {
    struct Trial {
        Nav first{};
        Dynamics a,b;
        double p=0,ratio=0,arm=0;
        Kernel h{},u{};
        Response smooth;
        struct Motion {
            double x=0,y=0,h=0,v=0;
            void add(double rate,double speed,double arm){
                double ang=h+.5*dt*rate,mean=.5*(v+speed);
                x+=dt*(mean*std::cos(ang)-arm*rate*std::sin(ang));
                y+=dt*(mean*std::sin(ang)+arm*rate*std::cos(ang));
                v=speed;h+=dt*rate;
            }
        } f,l,r;
        int age=0;
        void push(Target t,bool deliver){
            age++;
            for(int j=L-1;j>0;j--){h[j]=h[j-1];u[j]=u[j-1];}
            h[0]=t.omega;u[0]=t.v;
            auto k=smooth.impulse();double yaw=smooth.weights[D-1];
            for(int j=0;j<L;j++)yaw+=k[j]*h[j];
            f.add(yaw,smooth.predictSpeed(h,u,f.v),arm);
            a.forecast(a.start,t,deliver);b.forecast(b.start,t,deliver);
            l.add(a.start.r,a.start.v,arm);r.add(b.start.r,b.start.v,arm);
        }
        double score(Nav n)const{
            double dx=n.x-first.x,dy=n.y-first.y,c=std::cos(first.psi),s=std::sin(first.psi);
            auto sq=[](double x){return x*x;};
            auto loss=[&](Motion z){
                return sq(z.x-dx*c-dy*s)+sq(z.y+dx*s-dy*c)
                     +sq(arm*wrap(z.h-n.psi+first.psi))+.25*sq(z.v-n.v);
            };
            // Penalize the probability-weighted error of the multiple
            // hypotheses considered by the planner, including disagreement.
            double z=loss(f),w=loss(l)*(1-p)+loss(r)*p;
            return (z-w)/(z+w+.0025);
        }
    };
    std::deque<Trial> queue;
    double n=0,avg=0,sum2=0,lower=0,permission=0;
    void step(Nav nav,const Bank& bank,const Response& model,Kernel h,Kernel u,Target sent,bool deliver){
        n*=.992;avg*=.992;sum2*=.992;
        for(auto& t:queue)t.push(sent,deliver);
        if(!queue.empty()&&queue.front().age==10){
            double x=queue.front().score(nav);queue.pop_front();
            n++;avg+=x;sum2+=x*x;
        }
        // Discounts overlap by a factor of ten. This is a conservative
        // score, not a confidence interval for independent observations.
        double mean=avg/(n+1);
        lower=mean-std::sqrt((std::max(0.,sum2/(n+1)-mean*mean)+.04)*10/(n+1));
        permission=lower>0?1.:0.;
        if(bank.trust>0){
            Trial t;
            t.first=nav;t.a=bank.main;t.b=bank.other;t.p=.5*std::exp(-std::max(0.,bank.gap)/.07);
            t.arm=model.arm;t.h=h;t.u=u;t.smooth=model;
            t.f.v=t.l.v=t.r.v=nav.v;
            queue.push_back(t);
        }
    }
};
