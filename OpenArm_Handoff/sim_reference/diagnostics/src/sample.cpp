// Uses installed JTC sample() and MIT pack functions in memory only.
// No ROS context, CAN socket, hardware plugin, node, action or publisher.
#include <joint_trajectory_controller/trajectory.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <iostream>
#include <iomanip>
#include <cmath>
using namespace joint_trajectory_controller;
using namespace openarm::damiao_motor;
using Point=trajectory_msgs::msg::JointTrajectoryPoint;
using Path=trajectory_msgs::msg::JointTrajectory;
using Method=interpolation_methods::InterpolationMethod;
int main(){
  int n,mode;
  if(!(std::cin>>n>>mode)||n<2)return 2;
  double kp[7],kd[7];
  for(double &x:kp)std::cin>>x;
  for(double &x:kd)std::cin>>x;
  auto path=std::make_shared<Path>();
  for(int i=0;i<n;i++){
    Point p;
    int64_t dt;std::cin>>dt;
    p.time_from_start=rclcpp::Duration::from_nanoseconds(dt);
    p.positions.resize(7);p.velocities.resize(7);
    for(auto &v:p.positions)std::cin>>v;
    for(auto &v:p.velocities)std::cin>>v;
    path->points.push_back(p);
  }
  if(!std::cin)return 3;
  auto method=mode?Method::VARIABLE_DEGREE_SPLINE:Method::NONE;
  const rclcpp::Time start(1,0,RCL_ROS_TIME);
  Trajectory tr(start,path->points.front(),path);
  TrajectoryPointConstIter a,b;
  int64_t ns;
  std::cout<<std::setprecision(16);
  while(std::cin>>ns){
    const auto t=start+rclcpp::Duration::from_nanoseconds(ns);
    Point ref,out;
    if(!tr.sample(t,method,ref,a,b)||
       !tr.sample(t+rclcpp::Duration::from_nanoseconds(10000000),method,out,a,b,false))return 4;
    std::cout<<ns;
    for(auto v:ref.positions)std::cout<<' '<<v;
    for(auto v:out.positions)std::cout<<' '<<v;
    for(auto v:out.velocities)std::cout<<' '<<v;
    for(int j=0;j<7;j++){
      Motor m(j<2?MotorType::DM8009:j<4?MotorType::DM4340:MotorType::DM4310,j+1,j+17);
      auto p=CanPacketEncoder::create_mit_control_command(m,{kp[j],kd[j],out.positions.at(j),0.,0.}).data;
      std::cout<<' '<<((p.at(0)<<8)|p.at(1));
    }
    std::cout<<'\n';
  }
}
