#pragma once
#include <algorithm>
#include <cmath>
#include "Weights.h"

namespace R27 {
constexpr int low=1458, high=1482, neutral=1470, base=1466, gap=7;
inline double clip(double x,double l,double h){return std::max(l,std::min(h,x));}
inline double predict(double e,double v,double j){
  const double inputs[]={e,v,j};
  double z[3];
  for(int i=0;i<3;i++) z[i]=(inputs[i]-mean[i])/scale[i];
  double out=0;
  for(int k=0;k<8;k++){
    double a=0;
    for(int i=0;i<3;i++) a+=z[i]*w1[i][k];
    out+=std::max(0.,a+b1[k])*w2[k];
  }
  return out+b2;
}
inline int decision(double effort){return int(clip(base+effort,low,high)+.5);}
inline double position(double raw){
  const double r[]={65.5,106,139,169,181.5,190,205};
  const double x[]={50,75,100,125,135,150,175};
  raw=clip(raw,r[0],r[6]);
  for(int i=1;i<7;i++) if(raw<=r[i])
    return x[i-1]+(raw-r[i-1])*(x[i]-x[i-1])/(r[i]-r[i-1]);
  return 175;
}
struct Controller {
  double x=0,v=0,j=0,remaining=0,returnTime=0;
  int raw1=0,raw2=0,last=0,requested=0,count=0,pulse=neutral;
  bool hold=false;

  void reset(int raw){
    *this=Controller{};
    raw1=raw2=raw;
    x=position(raw);
  }
  int step(int raw,double dt){
    const int filtered=raw+raw1+raw2-std::min(raw,std::min(raw1,raw2))-std::max(raw,std::max(raw1,raw2));
    raw2=raw1;
    raw1=raw;
    dt=clip(dt,.015,.15);
    const double dx=dt/(.030+dt)*(position(filtered)-x);
    x+=dx;
    v+=dt/(.125+dt)*(dx/dt-v);
    const double e=125-x;
    const double damping=.5+.5*clip((std::abs(v)-10)/12,0,1);
    const double horizon=std::max(0.,.23-.13*damping/.33);
    const double candidate=clip(j+e*dt,-24,24);
    const double trial=.33*(e-horizon*v)-.13*damping*v+.012*candidate;
    if(!((e>0 && trial>high-base)||(e<0 && trial<low-base))) j=candidate;
    const double effort=predict(e,v,j);
    if(!std::isfinite(effort)) return 0;
    return compensate(decision(effort),e,dt);
  }
  int compensate(int target,double e,double dt){
    const int dir=(target>base)-(target<base);
    hold=std::abs(e)<=(hold?5:3) && std::abs(v)<=(hold?12:8);
    if(hold){
      remaining=returnTime=0;
      last=requested=count=0;
      return pulse=neutral;
    }
    if(remaining>0){
      remaining=std::max(0.,remaining-dt);
      if(remaining>0){
        if(!(std::abs(e)<=10 && std::abs(v)>=15 && dir==-last && dir*v<0)){
          requested=count=0;
          return pulse;
        }
        if(!confirm(dir))return pulse;
        remaining=0;
      }
    }
    if(!dir){
      requested=count=0;
      if(pulse>neutral) returnTime=.20;
      if(returnTime>0){
        returnTime=std::max(0.,returnTime-dt);
        return pulse=neutral-2;
      }
      return pulse=neutral;
    }
    const int span=dir>0?high-base:base-low;
    const double offset=4.+(std::abs(target-base)-1.)/(span-1)*(12-4);
    int desired=neutral+dir*int(offset+.5);
    if(dir!=last || dir*(pulse-neutral)<=0){
      if(count<2 && !confirm(dir))return pulse;
      const int takeup=pulse+dir*gap;
      desired=dir>0?std::max(desired,takeup):std::min(desired,takeup);
      remaining=.27;
    }
    last=dir;
    requested=count=0;
    returnTime=0;
    return pulse=int(clip(desired,low,high));
  }
  bool confirm(int dir){
    if(requested!=dir){requested=dir;count=0;}
    return ++count>=2;
  }
};
}
