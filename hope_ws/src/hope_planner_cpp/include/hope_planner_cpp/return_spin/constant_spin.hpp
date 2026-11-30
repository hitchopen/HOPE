#pragma once
#include "rotation_filter.hpp"
namespace rotation_track {
// Use short relative rotations to unwrap a long clean arc. Verify its entire trajectory back on SO(3).
class ConstantSpin {
 public:
  void reset(){history_.clear();}
  std::pair<bool,V> update(double t,const Q& q){
    while(!history_.empty() && t-history_.front().t>.075)history_.pop_front();
    history_.push_back({t,q});
    if(history_.size()<8 || t-history_.front().t<.055)return {false,V::Zero()};
    V total=V::Zero();double span=t-history_.front().t;
    for(size_t j=1;j<history_.size();j++){
      double dt=history_[j].t-history_[j-1].t;if(dt<.001 || dt>.012)return {false,V::Zero()};
      V step=log_rotation(history_[j].q*history_[j-1].q.conjugate());
      if(step.norm()>260*dt)return {false,V::Zero()};
      total+=step;
    }
    V rate=total/span;
    if(rate.norm()<6.28 || rate.norm()>252.)return {false,V::Zero()};
    double square_error=0;
    for(const auto& s:history_){
      auto predicted=exp_rotation(rate*(s.t-history_.front().t))*history_.front().q;
      double error=log_rotation(s.q*predicted.conjugate()).norm();
      if(error>.15)return {false,V::Zero()};
      square_error+=error*error;
    }
    return {square_error/history_.size()<.005625,rate};
  }
 private:
  struct Pose{double t;Q q;};std::deque<Pose> history_;
};
}
