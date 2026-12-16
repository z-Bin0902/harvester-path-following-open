#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <cassert>
#include <string>
#include <vector>
using std::abs;
constexpr double dt=.2,rad=M_PI/180.;
inline double clip(double x,double a,double b){return std::clamp(x,a,b);}
inline double wrap(double a){return std::remainder(a,2*M_PI);}
struct Nav {double x,y,psi,v;}; // header, body heading and measured forward speed only
struct Ref {double s,x,y,h,k;};
struct Target {double v,omega;}; // requested m/s and rad/s. Positive yaw turns left.
struct Path {
    std::vector<Ref> v;
    double length()const{return v.back().s;}
    Ref at(double s)const{
        if(s>=length())return v.back();
        double z=clip(s/.04,0.,double(v.size()-1)-1e-8);
        int i=int(z);const auto &a=v[i],&b=v[i+1];double t=clip((s-a.s)/(b.s-a.s),0,1);
        return {s,a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),a.h+t*(b.h-a.h),a.k+t*(b.k-a.k)};
    }
    Ref project(Nav n,int& cursor,double& err)const{
        double d=1e30,s=0;int j=cursor;
        for(int i=std::max(0,cursor-18);i<std::min(int(v.size()-1),cursor+95);i++){
            const auto &a=v[i],&b=v[i+1];double x=n.x-a.x,y=n.y-a.y,dx=b.x-a.x,dy=b.y-a.y;
            double q=clip((x*dx+y*dy)/(dx*dx+dy*dy),0,1);
            double h=(x-q*dx)*(x-q*dx)+(y-q*dy)*(y-q*dy);
            if(h<d){d=h;j=i;s=a.s+q*(b.s-a.s);}
        }
        cursor=j;auto f=at(s);err=(n.y-f.y)*std::cos(f.h)-(n.x-f.x)*std::sin(f.h);
        return f;
    }
};
