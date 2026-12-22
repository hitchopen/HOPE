#pragma once
#include "hope_planner_cpp/future_contact_predictor.hpp"
#include "hope_planner_cpp/racket_target_planner.hpp"
#include <algorithm>
#include <array>
namespace rotation_track {
// Inputs are same-exposure states. The native scheduler still owns strike time and position.
inline hope_planner_cpp::StrikeTarget adapt_return_spin(
    const hope_planner_cpp::StrikeTarget& scheduled,
    const hope_planner_cpp::StrikeTarget& tracked,
    double exposure_s, bool tracker_accepted) {
  using namespace hope_planner_cpp;
  if(!scheduled.valid || !std::isfinite(exposure_s))return scheduled;
  StrikeTarget result=scheduled;
  if(tracker_accepted && tracked.valid)result.ball_spin_rad_s=tracked.ball_spin_rad_s;
  const Vec3& p=result.ball_position;const Vec3& v=result.ball_velocity;const Vec3 w=result.ball_spin_rad_s;
  const double lead=result.strike_source_time_s-exposure_s;
  constexpr double tau=6.2831853071795864769;
  const std::array<double,11> features={p.y(),p.z(),v.x(),v.y(),v.z(),w.x()/tau,w.y()/tau,w.z()/tau,v.norm(),std::clamp(lead,0.,.85),double(tracker_accepted)};
  constexpr std::array<double,11> center={-0.85093682280544602, 0.24935907384608555, -3.537438868179112, -0.22074524150672575, 0.022322297750969822, 0.38802265019379795, -8.0990832809660915, 0.54851775722271012, 3.8437206689551511, 0.21288515664511218, 0.8729946524064196};
  constexpr std::array<double,11> scale={0.26306252879885872, 0.1523713165275882, 1.1961214001111178, 0.600172083362011, 1.4862584486791184, 2.0547694508991072, 7.602259700696286, 2.9173687601304223, 1.3373066295718892, 0.12467183421028473, 0.3329789622126535};
  constexpr double weights[12][3]={
    {-1.0634055739147654, 67.675717689398411, -0.15207401119773567},
    {0.97350789526825943, 3.0730391663599748, -0.51342958774042058},
    {0.28671544238993002, -1.5738057189023023, -1.2353403596461583},
    {0.60681693152813665, -9.1164227815116661, 1.69092089392422},
    {2.7222526817662676, 1.0766313501410616, -1.8430797095402378},
    {-1.4181236579467205, 5.9518859472926824, -2.5562031429837937},
    {-9.4501443456744632, 6.3025028773322243, -3.4198634361219606},
    {0.25923347001257491, -39.266845568140141, -0.18123090061661457},
    {2.3962321166070191, -7.0816252112087499, -8.2929498873517584},
    {1.2241749387003587, -11.427822764909314, 0.16099796960947968},
    {-0.068459567728413356, 3.1442825551085818, 0.29081547760336374},
    {0.68130244622348068, -1.14557404426807, 0.46400868104056175}
  };
  const double amount=!tracker_accepted?1.:lead<=.09?0:lead<=.23?0.5:1;
  Vec3 correction(weights[0]);
  for(int i=0;i<11;i++)correction+=std::clamp((features[i]-center[i])/scale[i],-4.,4.)*Vec3(weights[i+1]);
  result.ball_spin_rad_s+=amount*correction;
  return result;
}
}
