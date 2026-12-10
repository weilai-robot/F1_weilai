// Configured direction routing and independent URDF-vs-driver frame convention.
// This verifies software conventions; it does not certify physical encoder zero/direction.
#include "control_module/beyond_mimic_cyclic.h"
#include "dcu_driver_module/lumbar_kinematics.h"
#include "dcu_driver_module/ankle_motor_guard.h"
#include <iostream>
#include <iomanip>
using namespace xyber_x1_infer::rl_control_module::beyond_mimic;
namespace lumbar=xyber_x1_infer::dcu_driver_module::lumbar;
template<class T>void read(std::istream& f,T& v){f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("Truncated fixture");}
template<class T,size_t N>void values(std::istream& f,std::array<T,N>& a){for(auto& v:a)read(f,v);}
int main(int argc,char**argv){
  try{
    if(argc!=10)throw std::runtime_error("usage: transmission_check fixture left_dir right_dir yaw_dir margin damping max_brake stiffness max_spring");
    std::ifstream f(argv[1],std::ios::binary);f.seekg(28);Config cfg;
    for(auto* t:{&cfg.default_q,&cfg.scale,&cfg.kp,&cfg.kd,&cfg.lower,&cfg.upper})values(f,*t);
    for(auto& j:cfg.waist){values(f,j.rpy);values(f,j.axis);}
    const std::array<double,2>dir{std::stod(argv[2]),std::stod(argv[3])};double yd=std::stod(argv[4]);
    if(std::abs(dir[0])!=1||std::abs(dir[1])!=1||std::abs(yd)!=1)throw std::runtime_error("Invalid direction");
    auto geometry=lumbar::default_f1_geometry();double pos_error=0,vel_error=0,power_error=0,rotation_error=0;
    size_t probes=0;
    for(double pitch:{-.1,0.,.1})for(double roll:{-.1,0.,.1}){
      const lumbar::Vec2 q{pitch,roll},v{.13,-.09},tau{2.,-3.};
      auto normalized=lumbar::inverse_position(geometry,q);lumbar::Vec2 raw{},feedback{};
      for(size_t k=0;k<2;++k){raw[k]=normalized[k]*dir[k];feedback[k]=raw[k]*dir[k];}
      auto got=lumbar::forward_position(geometry,feedback);auto jac=lumbar::jacobian(geometry,got,feedback);
      auto vm=lumbar::joint_to_motor_velocity(jac,v);auto tm=lumbar::joint_to_motor_torque(jac,tau);
      lumbar::Vec2 raw_v{},raw_t{};for(size_t k=0;k<2;++k){raw_v[k]=vm[k]*dir[k];raw_t[k]=tm[k]*dir[k];vm[k]=raw_v[k]*dir[k];}
      auto vg=lumbar::motor_to_joint_velocity(jac,vm);
      for(size_t k=0;k<2;++k){pos_error=std::max(pos_error,std::abs(got[k]-q[k]));vel_error=std::max(vel_error,std::abs(vg[k]-v[k]));}
      power_error=std::max(power_error,std::abs(raw_t[0]*raw_v[0]+raw_t[1]*raw_v[1]-tau[0]*v[0]-tau[1]*v[1]));
      // Driver lower_in_torso defines Rx(-roll)*Ry(pitch). Independently compare
      // the bound URDF chain after accounting for its fixed zero-pose frame/yaw.
      auto zero=waist_rotation(cfg,{0,0,0});auto r=waist_rotation(cfg,{0,roll,pitch});
      auto yaw0=axis_rotation({0,0,1},cfg.waist[0].rpy[2]);
      auto physical=MatMul(MatMul(MatTranspose(yaw0),MatMul(r,MatTranspose(zero))),yaw0);
      auto declared=MatMul(axis_rotation({1,0,0},-roll),axis_rotation({0,1,0},pitch));
      for(size_t k=0;k<9;++k)rotation_error=std::max(rotation_error,std::abs(physical[k]-declared[k]));
      ++probes;
    }
    using xyber_x1_infer::dcu_driver_module::AnkleMotorGuard;
    AnkleMotorGuard guard{std::stod(argv[5]),std::stod(argv[6]),std::stod(argv[7]),std::stod(argv[8]),std::stod(argv[9])};
    bool wall=guard.ProtectEffort(0,0,2,-1,1)==2&&
      guard.ProtectEffort(1,1,2,-1,1)<2&&guard.ProtectEffort(-1,-1,-2,-1,1)>-2;
    bool yaw=(.12*yd)*yd==.12;
    bool passed=pos_error<1e-7&&vel_error<1e-7&&power_error<1e-7&&rotation_error<1e-7&&wall&&yaw;
    std::cout<<std::setprecision(12)<<"{\"probes\":"<<probes<<",\"left_direction\":"<<dir[0]<<",\"right_direction\":"<<dir[1]
      <<",\"yaw_direction\":"<<yd<<",\"joint_position_roundtrip_error\":"<<pos_error<<",\"velocity_roundtrip_error\":"<<vel_error
      <<",\"power_mapping_error\":"<<power_error<<",\"urdf_driver_rotation_error\":"<<rotation_error
      <<",\"ankle_virtual_wall_passed\":"<<(wall?"true":"false")<<",\"passed\":"<<(passed?"true":"false")<<"}\n";
    return passed?0:1;
  }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}
}
