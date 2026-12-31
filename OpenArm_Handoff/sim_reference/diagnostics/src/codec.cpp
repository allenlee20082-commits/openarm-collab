// Offline known-vector tests against libopenarm_can, no device/socket.
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <iostream>
#include <iomanip>
using namespace openarm::damiao_motor;
int main(){
  for(int j=1;j<=7;j++){
    Motor m(j<=2?MotorType::DM8009:j<=4?MotorType::DM4340:MotorType::DM4310,j,16+j);
    for(int s=-1;s<=1;s++){
      const double kp[]={70,70,70,60,10,10,10},kd[]={2.75,2.5,2,2,.7,.6,.5};
      auto bytes=CanPacketEncoder::create_mit_control_command(
          m,{kp[j-1],kd[j-1],s*100.,s*100.,s*100.}).data;
      std::cout<<std::dec<<j<<" "<<s<<" ";
      for(auto x:bytes)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<int(x);
      std::cout<<"\n";
    }
  }
}
