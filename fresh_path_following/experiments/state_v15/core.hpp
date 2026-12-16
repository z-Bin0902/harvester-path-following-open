#pragma once
#include "math.hpp"
constexpr int L=14,D=7,Look=21;
using Kernel=Vec<L>;
struct Response {
    std::array<Kernel,D-1> basis{};
    Vec<D> prior{},weights{};
    Mat<D> info{};
    Vec<D> rhs{};
    double y2=0,yv=0,arm=1.65;
    Mat<8> speedInfo{};Vec<8> speedRhs{},speedCoef{};
    int n=0;
    Response();
    Vec<D> features(const Kernel&)const;
    Kernel impulse()const;
    void observe(const Kernel&,const Kernel&,double,double,double,double);
    double predictSpeed(const Kernel&,const Kernel&,double)const;
};
#include "latent.hpp"
#include "observer.hpp"
struct Core {
    Bank bank;
    Window estimator;
    Reliability rel;
    double lastRate=0,weight=0;
    bool lastSent=true;
    Vec<Look> anchor{},warm{};
    double replan(const Path&,Ref,double,double,double,double);
    std::string mode;
    int tick=0,cursor=0;
    Response fit,base;
    Value value;
    Nav prev{};
    Kernel hist{},speed{};
    double integral=0,cruise,err=0,heading=0,rate=0,pred=0,predSpeed=0,dc=0,arm=0,risk=0;
    Target planned{};
    bool enabled=false;
    explicit Core(std::string variant,double speedGoal);
    Target decide(const Path&, Nav, Target sent,bool deliver);
    double plan(const Path&,Ref,const Response&,double v,double goal);
};
