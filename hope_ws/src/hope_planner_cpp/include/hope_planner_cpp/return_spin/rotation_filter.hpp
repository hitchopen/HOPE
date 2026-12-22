#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>

namespace rotation_track {
using V = Eigen::Vector3d;
using Q = Eigen::Quaterniond;
inline V log_rotation(Q q) {
  q.normalize();
  if (q.w()<0) q.coeffs() *= -1;
  const double n=q.vec().norm();
  if(n<1e-10) return 2*q.vec();
  return q.vec()*(2*std::atan2(n,q.w())/n);
}
inline Q exp_rotation(const V& r) {
  double a=r.norm();
  if(a<1e-10) return Q(1,r.x()/2,r.y()/2,r.z()/2).normalized();
  return Q(Eigen::AngleAxisd(a,r/a));
}
struct Estimate {
  V omega=V::Zero();
  Q orientation=Q::Identity();
  double age=0, innovation=0, speed_change=0, evidence=0;
};
class Filter {
 public:
  explicit Filter(double tau):tau_(tau){}
  void reset(){started_=false;history_.clear();miss_=0;}
  Estimate push(double t,const Q& sample) {
    if(!started_ || t-last_>.035 || t<last_) {
      value_=Estimate{};value_.orientation=sample;began_=last_=t;started_=true;miss_=0;history_.clear();return value_;
    }
    double dt=t-last_; if(dt<1e-6)return value_;
    last_=t;value_.age=t-began_;
    Q prior=exp_rotation(value_.omega*dt)*value_.orientation;
    V delta=log_rotation(sample*prior.conjugate());
    double uncertainty=delta.norm();double mix=1-std::exp(-dt/.05);
    value_.innovation+=mix*(uncertainty-value_.innovation);
    if(uncertainty>1.6 && ++miss_>=2) {
      value_.orientation=sample;history_.clear();miss_=0;
    } else {
      if(uncertainty<=1.6)miss_=0;
      V bounded=delta*std::min(1.,.65/std::max(1e-8,uncertainty));
      double alpha=1-std::exp(-2*dt/tau_);
      V change=bounded*((1-std::exp(-dt/tau_))*(1-std::exp(-dt/tau_))/dt);
      if(uncertainty<=1.6)value_.omega+=change;
      double speed=value_.omega.norm();if(speed>300)value_.omega*=300/speed;
      value_.speed_change+=mix*(change.norm()/dt-value_.speed_change);
      value_.orientation=(exp_rotation(alpha*bounded)*prior).normalized();
    }
    // Reliability is measured prequentially: forecasts stored earlier are scored only once their endpoint arrives.
    while(!history_.empty() && t-history_.front().t>=.033) {
      auto f=history_.front();history_.pop_front();double d=t-f.t;
      if(d>.045)continue;
      double stat=log_rotation(sample*f.pose.conjugate()).norm();
      double err=log_rotation(sample*(exp_rotation(d*f.omega)*f.pose).conjugate()).norm();
      value_.evidence+=mix*(std::clamp(stat-err,-1.5,1.5)-value_.evidence);
    }
    history_.push_back({t,sample,value_.omega});return value_;
  }
 private:
  struct Forecast{double t;Q pose;V omega;};
  double tau_,began_=0,last_=0;bool started_=false;int miss_=0;Estimate value_;std::deque<Forecast> history_;
};
} // namespace rotation_track
