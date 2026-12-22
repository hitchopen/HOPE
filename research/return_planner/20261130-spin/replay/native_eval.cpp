#include "hope_planner_cpp/return_physics_yaml.hpp"
#include "hope_planner_cpp/racket_target_planner.hpp"
#include "hope_planner_cpp/trajectory_predictor.hpp"
#include <iostream>
#include <iomanip>
using namespace hope_planner_cpp;
void get(Vec3& v){std::cin>>v[0]>>v[1]>>v[2];}
int main(int argc,char**argv){
  BallPhysics bp;PlannerConfig pc;load_return_physics_yaml(argv[1],bp,pc);load_ball_profile_yaml(argv[2],bp);
  std::cout<<std::setprecision(14);std::string mode=argv[3];int id;
  if(mode=="flight"){
    pc.max_predict_time_s=1.4;pc.integrate_dt_s=.002;
    std::cin>>bp.drag_k>>bp.magnus_k>>bp.restitution_v>>bp.table_tangential_gain>>bp.table_friction_cap_mu;
    TrajectoryPredictor traj(bp,pc,{});
    while(std::cin>>id){BallState b;b.valid=true;b.source_time_s=0;Vec3 spin;get(b.position);get(b.velocity);get(spin);
      auto s=traj.predict_with_spin(b,0.,spin,SpinPhysicsMode::kVenueGripBounceAndMagnus);
      std::cout<<id<<' '<<s.valid<<' '<<s.strike_source_time_s<<' '<<s.ball_position.transpose()<<' '<<s.ball_velocity.transpose()<<' '<<s.ball_spin_rad_s.transpose()<<' '<<s.predicted_bounces<<'\n';}
  }else{
    double g1,g2;std::cin>>g1>>g2;PlannerConfig physical=pc;physical.restitution_exp_g1=g1;physical.restitution_exp_g2=g2;
    RacketTargetPlanner solver(bp,pc,{}), real(bp,physical,{});
    while(std::cin>>id){StrikeTarget p,s;p.valid=s.valid=true;p.strike_source_time_s=s.strike_source_time_s=1;double sec,scale;int logged;Vec3 cmd;
      for(auto k:{&p,&s}){get(k->ball_position);get(k->ball_velocity);get(k->ball_spin_rad_s);}
      std::cin>>sec>>scale>>logged;get(cmd);
      Vec3 aim=pc.target_land;
      if(mode=="aim"){double x,y;std::cin>>x>>y;aim.x()+=x;aim.y()+=y;}
      auto ref=real.plan(s,pc.target_land,sec);auto plan=(mode=="calibrated"?real:solver).plan(p,aim,sec);
      Vec3 v=logged?cmd:Vec3(scale*plan.velocity);auto r=real.evaluate_return(s,v);
      bool clear=r.valid && r.net_crossed && r.net_position.z()>=.1825 && r.net_position.y()>=-1.525 && r.net_position.y()<=0;
      std::cout<<id<<' '<<(logged||plan.valid)<<' '<<ref.valid<<' '<<r.valid<<' '<<clear<<' '<<r.bounce_position.transpose()<<' '<<v.transpose()<<' '<<ref.velocity.transpose()<<'\n';}
  }
}
