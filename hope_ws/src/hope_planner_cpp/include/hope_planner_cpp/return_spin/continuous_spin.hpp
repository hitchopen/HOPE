#pragma once
#include "constant_spin.hpp"
#include "fusion_parameters.hpp"
#include "hope_planner_cpp/spin_estimator.hpp"
#include <array>

namespace rotation_track {
struct ContinuousSpin {
  std::array<double,26> diagnostics{};
  V omega=V::Zero();
  bool use_estimate=false;
};
class ContinuousSpinTracker {
 public:
  ContinuousSpinTracker():baseline_(config()) {}
  ContinuousSpin update(const hope_planner_cpp::BallSample& sample){
    ContinuousSpin result;
    const double t=sample.source_time_s,dt=t-last_;
    const V& position=sample.position;
    if(!std::isfinite(t) || !position.allFinite())return result;
    const bool restart=dt>.035 || dt<=0;
    bool impact=false;
    if(!restart){
      V before=velocity_;velocity_+=(1-std::exp(-dt/.012))*((position-previous_)/dt-velocity_);
      const bool on_table=position.x()>=-.035 && position.x()<=2.775 &&
          position.y()>=-1.56 && position.y()<=.035 && position.z()>-.03;
      if(on_table && velocity_.z()<-.35 && position.z()<.12)descending_=true;
      if(on_table && descending_ && velocity_.z()>.35 && position.z()<.11){impact=true;descending_=false;}
      if(position.z()>.15)descending_=false;
      const bool near_end=position.x()<.62 || position.x()>2.12;
      const bool near_net=std::abs(position.x()-1.37)<.09 && position.z()<.198 &&
          position.z()>-.03 && position.y()>-1.70 && position.y()<.175;
      if((near_end || near_net) && before.x()*velocity_.x()<0 &&
         std::abs((position-previous_).x()/dt)>1.2)impact=true;
      if(near_net && std::abs(before.x())>1.0 && std::abs(velocity_.x())<.72*std::abs(before.x()) &&
         (before-velocity_).norm()>1.1)impact=true;
    }else{velocity_.setZero();descending_=false;}
    previous_=position;last_=t;
    if(restart||impact){clean_.reset();for(auto& f:bank_)f.reset();baseline_.reset();}
    baseline_.push(sample);
    const auto raw=baseline_.estimate();
    auto& d=result.diagnostics;
    for(int k=0;k<3;k++)d[k]=raw.omega_rad_s[k];
    d[3]=raw.valid && raw.coherence>=.4;d[4]=raw.coherence;d[5]=restart||impact;
    if(!sample.orientation_valid || !sample.orientation.coeffs().allFinite() || sample.orientation.norm()<.5){
      clean_.reset();for(auto& f:bank_)f.reset();
      return result;
    }
    const Q q=sample.orientation.normalized();
    for(int j=0;j<3;j++){
      auto observed=bank_[j].push(t,q);
      int col=7+j*5;
      for(int k=0;k<3;k++)d[col+k]=observed.omega[k];
      d[col+3]=observed.innovation;d[col+4]=observed.evidence;d[6]=observed.age;
    }
    result.use_estimate=d[6]>=.055 && d[15]<innovation_limit && d[16]>=evidence_floor;
    auto [verified,rate]=clean_.update(t,q);
    d[25]=verified;for(int k=0;k<3;k++)d[22+k]=rate[k];
    if(verified){result.use_estimate=true;result.omega=rate;return result;}
    if(!result.use_estimate){if(d[3])result.omega=raw.omega_rad_s;return result;}
    const double coherence=std::clamp(d[4],0.,1.);
    for(int k=0;k<3;k++){
      const auto& weights=k==2?vertical_weights:horizontal_weights;
      const std::array<double,7> input={d[k]*d[3],d[k]*(1-d[3]),d[7+k],d[12+k],d[17+k],d[12+k]*coherence,d[k]*coherence};
      for(int j=0;j<7;j++)result.omega[k]+=weights[j]*input[j];
    }
    return result;
  }
 private:
  static hope_planner_cpp::SpinEstimatorConfig config(){hope_planner_cpp::SpinEstimatorConfig c;c.window_s=.18;return c;}
  ConstantSpin clean_;
  std::array<Filter,3> bank_={Filter(.018),Filter(.04),Filter(.085)};
  hope_planner_cpp::SpinEstimator baseline_;
  double last_=-1e12;
  bool descending_=false;
  V previous_=V::Zero(),velocity_=V::Zero();
};
}
