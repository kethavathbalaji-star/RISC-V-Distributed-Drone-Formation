#include "formation_final/control.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
int main() {
  using namespace formation;
  Vec3 L{0,0,2}, off{-2,1.5,0}, v{0.5,0,0};
  auto aligned=control(L+off,v,L,v,off,0.9,0.12,1.5);
  assert(std::abs(aligned.x-0.5)<1e-12 && std::abs(aligned.y)<1e-12);
  auto stationary=control(L+off,{},L,{},off,0.9,0.12,1.5);
  assert(stationary.norm()<1e-12);
  auto wrong=control({-4,3,2},{},L,{},off,0.9,0.12,1.5);
  assert(wrong.x>0 && wrong.y<0 && wrong.norm()<=1.5+1e-12);
  // Ideal sampled kinematic model, not Gazebo evidence.
  Vec3 p{-4,3,2}, pv{};
  double worst=0;
  for(int i=0;i<340;++i) {
    double t=i*0.1;
    Vec3 lp{0.5*std::clamp(t-6.0,0.0,20.0),0,2};
    Vec3 lv{t>=6.0 && t<26.0?0.5:0.0,0,0};
    double error=(lp+off-p).norm();
    if(t>=7.5 && t<=25.0) worst=std::max(worst,error);
    pv=control(p,pv,lp,lv,off,0.9,0.12,1.5);
    p=p+pv*0.1;
  }
  assert(worst<0.4);
  assert((Vec3{10,0,2}+off-p).norm()<0.1);
  std::cout<<"PASS: controller math and ideal kinematic test (not Gazebo)\n";
}
