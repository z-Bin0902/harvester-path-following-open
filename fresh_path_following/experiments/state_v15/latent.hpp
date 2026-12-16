#pragma once
// Only navigation and upper requests enter this file. An encoder is a
// hypothesis about memory in a joint motion response, never a sensor.
struct Encoder {
    double quantum=0,release=0,phase=0;
    double push(double w,bool sent,double prev){
        if(!sent)return prev;
        if(release>0)return abs(w)>=quantum?(w>0?1:-1):abs(w)<release?0:prev;
        phase+=dt*w;
        double sign=phase>=quantum/2?1:phase<=-quantum/2?-1:0;
        phase-=sign*quantum;
        return sign;
    }
};
constexpr int Back=112,Tap=7;
struct Datum {double v,vr,r,pr,u,w;};
struct Cell {
    Encoder enc;
    std::array<signed char,Back+Tap> log{};
    Vec<4> match{};
    double score=0;
    void push(int k,double w,bool sent,double dr,double loss,bool update){
        auto at=[&](int j){return double(log[(k+Back+Tap-j)%(Back+Tap)]);};
        log[k%(Back+Tap)]=(signed char)enc.push(w,sent,at(1));
        if(!update)return;
        // Discriminative score of an impulse against no impulse. Scan a
        // broad delay range. Positive speed loss can corroborate a turn.
        score=-1e8;
        for(int j=0;j<4;j++){
            double a=at(j),b=at(j+1),c=at(j+2);
            double y=.06*a+.19*b+.06*c,z=.32*abs(a)+.24*abs(b);
            match[j]=.997*match[j]+(2*dr-y)*y+.22*(2*loss-z)*z;
            score=std::max(score,match[j]);
        }
    }
};
struct Memory {
    Encoder enc;
    Vec<Tap> ev{};
    double r=0,v=0;
};
struct Dynamics {
    Vec<Tap+1> yaw{};
    Vec<Tap+4> vel{};
    Memory start;
    void forecast(Memory& m,Target u,bool deliver=true)const{
        auto& a=m.ev;
        double e=m.enc.push(u.omega,deliver,a[0]);
        for(int j=Tap-1;j>0;j--)a[j]=a[j-1];
        a[0]=e;
        double r=yaw[Tap]*m.r;
        double dv=vel[Tap]+m.v*vel[Tap+1]+u.v*vel[Tap+2]+vel[Tap+3]*abs(u.omega);
        for(int j=0;j<Tap;j++){r+=a[j]*yaw[j];dv+=abs(a[j])*vel[j];}
        m.r=clip(r,-1.2,1.2);m.v=clip(m.v+clip(dv,-.85,.85),.04,3.5);
    }
};
template<int N> void sample(Mat<N>& a,Vec<N>& b,const Vec<N>& x,double y,double weight){
    for(int i=0;i<N;i++)if(x[i]!=0){
        b[i]+=weight*x[i]*y;
        for(int j=i;j<N;j++)a[i][j]+=weight*x[i]*x[j];
    }
}
template<int N> void reflect(Mat<N>& a){
    for(int i=0;i<N;i++)for(int j=0;j<i;j++)a[i][j]=a[j][i];
}
struct Bank {
    std::vector<Cell> cells;
    std::array<Datum,Back> data{};
    int k=0,best=0,runner=0,visits=0;
    double trust=0,gap=0,energy=0;
    Dynamics main,other;
    Bank(){
        // Broad fixed grids in requested radians and radians/s. No access
        // to the true scale, delay, converter, channel or ground state.
        for(int j=100;j<=360;j++)cells.push_back({{j*.001}});
        for(int j=3;j<=31;j++)for(double r:{.40,.65,.90})cells.push_back({{j*.01,j*.01*r}});
    }
    void estimate(Dynamics& m,int id,bool update){
        auto& c=cells[id];auto& state=m.start;
        auto ev=[&](int j){return double(c.log[(k+Back+Tap-j)%(Back+Tap)]);};
        for(int j=0;j<Tap;j++)state.ev[j]=ev(j);
        state.enc=c.enc;
        state.v=data[k%Back].vr;state.r=data[k%Back].r;
        if(!update)return;
        constexpr int A=Tap+1,B=Tap+4;
        Mat<A> a{};Vec<A> b{};Mat<B> d{};Vec<B> g{};
        for(int j=0;j<Tap;j++){
            // Recursive prior preserves impulse knowledge through quiet spans.
            a[j][j]=.45;d[j][j]=.65;
            b[j]=.45*.999*m.yaw[j];g[j]=.65*.999*m.vel[j];
        }
        a[Tap][Tap]=.28;b[Tap]=.28*.58;
        for(int j=Tap;j<B;j++)d[j][j]=.68;
        g[Tap+1]=-.68*.22;g[Tap+2]=.68*.22;
        double wt=1;
        for(int i=0;i<std::min(Back,k);i++,wt*=.976){
            auto& v=data[(k+Back-i)%Back];
            Vec<A> x{};Vec<B> z{};
            for(int j=0;j<Tap;j++){x[j]=ev(i+j);z[j]=abs(x[j]);}
            x[Tap]=v.pr;z[Tap]=1;z[Tap+1]=v.v;z[Tap+2]=v.u;z[Tap+3]=abs(v.w);
            sample<A>(a,b,x,v.r,wt);sample<B>(d,g,z,v.vr-v.v,wt);
        }
        reflect<A>(a);reflect<B>(d);m.yaw=solve<A>(a,b);m.vel=solve<B>(d,g);
        m.yaw[Tap]=clip(m.yaw[Tap],0.,.91);m.vel[Tap+1]=clip(m.vel[Tap+1],-.9,-.07);
    }
    void step(Datum obs,bool sent,bool update){
        k++;data[k%Back]=obs;
        double dr=obs.r-.58*obs.pr,loss=obs.v-obs.vr;
        if(update)energy=.997*energy+dr*dr+.22*loss*loss;
        int i=0;
        for(auto& c:cells){
            c.push(k,obs.w,sent,dr,loss,update);
            if(update&&c.score>cells[best].score)best=i;
            i++;
        }
        if(update){
            double score=cells[best].score;
            trust=clip((score-.065)/(.11+.16*energy),0.,1.);
            // Second plausible mode, spaced apart when posterior is diffuse.
            runner=best;double top=-1e10;
            for(int j=0;j<int(cells.size());j++)if(j!=best){
                double q=cells[j].score+.012*std::min(1.,abs(j-best)/7.);
                if(q>top){top=q;runner=j;}
            }
            gap=score-cells[runner].score;
            if(trust>0)visits++;
        }
        if(trust>0){estimate(main,best,update);estimate(other,runner,update);}
    }
};
