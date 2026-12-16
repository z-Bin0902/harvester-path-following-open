// Include after the vector/matrix helpers in policy.hpp. Identifies acceleration
// from issued current and brake impulses, with no belt or pressure sensors.
struct Longitudinal {
    static constexpr int L=5,K=3+2*L;
    Vec<L> amps{},pulse{};
    Mat<K> g{};Vec<K>b{},w{};double dv=0;
    int n=0;
    static Vec<K> features(double v,double dv,const Vec<L>& ii,const Vec<L>& pp){
        Vec<K> x{1.,v,dv};
        for(int j=0;j<L;j++){x[3+j]=ii[j];x[L+3+j]=pp[j];}return x;
    }
    static void insert(Vec<L>& h,double x){
        for(int j=L-1;j>0;j--)h[j]=h[j-1];
        h[0]=x;
    }
    void observe(double v,double next,Command c,bool learn){
        insert(amps,c.current);insert(pulse,abs(c.signedInput(false)));
        auto x=features(v,dv,amps,pulse);dv=next-v;
        if(!learn)return;
        for(int i=0;i<K;i++){
            b[i]=.975*b[i]+x[i]*dv;
            for(int j=0;j<K;j++)g[i][j]=.975*g[i][j]+x[i]*x[j];
        }
        if(++n%3==0){
            Mat<K> a=g;
            for(int j=0;j<K;j++)a[j][j]+=(j<2?.004:.035);
            w=solve<K>(a,b);
        }
    }
    Vec<N> forecast(double v,double current,double integ,double bias,double ref,const Vec<N>& turn)const{
        auto ii=amps,pp=pulse;double change=dv,base=v;Vec<N> rv{};
        for(int j=0;j<N;j++){
            if(j)integ=clip(integ+.034*(ref-v),.05,.92);
            current=clip(clip(integ+.135*(ref-v)+bias*exp(-.26*j),0,1),current-.075,current+.075);
            insert(ii,current);insert(pp,abs(clip(turn[j],-1.,1.)));
            auto x=features(v,change,ii,pp);double vdot=0;
            for(int i=0;i<K;i++)vdot+=x[i]*w[i];
            change=clip(vdot,-.38,.38);
            double vn=clip(v+change,.23,3.1);
            double a=std::min(1.,n/45.)*exp(-.055*j);
            rv[j]=a*(v+vn)/2+(1-a)*(ref+(base-ref)*exp(-.25*j));
            v=vn;
        }return rv;
    }
};
