#pragma once
#include "public.hpp"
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
