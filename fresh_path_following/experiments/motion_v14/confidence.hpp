#pragma once
// Prequential combination of two yaw forecasts. At cycle k only predictions
// made BEFORE their outcomes are scored. Accumulate several interval lengths
// to avoid mistaking a good mean response for a good timing prediction.
struct Confidence {
    struct Error {double gap,innovation;};
    std::deque<Error> window;
    double x2=0,xy=0,weight=0;
    void observe(double measured,const Kernel& history,const Response& prior,const Response& learned){
        auto a=prior.impulse(),b=learned.impulse();
        double fixed=prior.weights[D-1],fit=learned.weights[D-1];
        for(int i=0;i<L;i++){fixed+=a[i]*history[i];fit+=b[i]*history[i];}
        window.push_front({fit-fixed,measured-fixed});
        if(window.size()>10)window.pop_back();
        x2*=.978;xy*=.978;
        double x=0,y=0;int n=0;
        for(auto p:window){
            n++;x+=p.gap;y+=p.innovation;
            if(n==1||n==5||n==10){
                x2+=x*x/n;xy+=x*y/n;
            }
        }
        weight=clip(xy/(x2+.001),0.,1.);
    }
    Response combine(const Response& prior,const Response& learned)const{
        auto out=learned;
        for(int j=0;j<D;j++)out.weights[j]=prior.weights[j]+weight*(learned.weights[j]-prior.weights[j]);
        return out;
    }
};
