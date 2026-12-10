#pragma once
// F1 adaptation of G1 beyondmimic/cyclic.h; BMGCYC1, dynamic F1 body count.
// Header-only kernel shared by the hardware controller and offline parity test.
#include "control_module/beyond_mimic_math.h"
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace xyber_x1_infer::rl_control_module::beyond_mimic {
constexpr size_t J=29, H=4, P=154, O=616;
using Joints=std::array<float,J>;
using Observation=std::array<float,O>;
struct Reference { Joints q{},dq{}; Vec4d anchor{1,0,0,0}; };

class CyclicGait {
 public:
  CyclicGait(const std::string& path,size_t anchor):anchor_(anchor) {
    std::ifstream f(path,std::ios::binary|std::ios::ate);
    if(!f)throw std::runtime_error("Cannot open BM gait");
    auto bytes=f.tellg();f.seekg(0);char magic[8];f.read(magic,8);
    uint32_t joints=0,count=0;read(f,frames_);read(f,joints);read(f,bodies_);read(f,count);
    read(f,dt_);read(f,fps_);read(f,nominal_);read(f,acceleration_);
    for(auto& a:limits_)for(auto& v:a)read(f,v);
    const uint16_t endian=1;
    record_=2*J+7*bodies_;
    if(*reinterpret_cast<const char*>(&endian)!=1||std::memcmp(magic,"BMGCYC1\0",8)||
       joints!=J||frames_<2||frames_>1000000||bodies_==0||bodies_>256||anchor_>=bodies_||
       count<2||count>frames_||!std::isfinite(dt_)||std::abs(dt_-.02f)>1e-6f||
       !std::isfinite(fps_)||std::abs(fps_*dt_-1)>1e-5f||!std::isfinite(nominal_)||nominal_<=0||
       !std::isfinite(acceleration_)||acceleration_<=0||
       bytes!=static_cast<std::streamoff>(64+count*4+uint64_t(frames_)*record_*4))
      throw std::runtime_error("Invalid F1 BMGCYC1 header/length");
    for(const auto& a:limits_)if(!std::isfinite(a[0])||!std::isfinite(a[1])||a[0]>a[1])
      throw std::runtime_error("Invalid command limits");
    if(limits_[0][0]!=0||limits_[0][1]<=0||limits_[1][0]!=0||limits_[1][1]!=0||
       limits_[2][0]!=0||limits_[2][1]!=0)throw std::runtime_error("Only forward BM is supported");
    supports_.resize(count);for(auto& v:supports_)read(f,v);
    if(!std::is_sorted(supports_.begin(),supports_.end())||supports_.back()>=frames_||
       std::adjacent_find(supports_.begin(),supports_.end())!=supports_.end())
      throw std::runtime_error("Invalid support frames");
    data_.resize(size_t(frames_)*record_);f.read(reinterpret_cast<char*>(data_.data()),data_.size()*4);
    if(!f)throw std::runtime_error("Truncated gait");
    for(float v:data_)if(!std::isfinite(v))throw std::runtime_error("Nonfinite gait");
    for(size_t t=0;t<frames_;++t)for(size_t b=0;b<bodies_;++b){
      const float* q=&data_[t*record_+2*J+3*bodies_+4*b];
      double n=0;for(size_t i=0;i<4;++i)n+=q[i]*q[i];
      if(std::abs(n-1)>.02)throw std::runtime_error("Invalid reference quaternion");
    }
    reset(0);
  }
  void reset(size_t support){
    if(support>=supports_.size())throw std::runtime_error("Unknown support index");
    phase_=float(supports_[support]);rate_=remaining_=0;was_go_=false;
    target_phase_=phase_;cycles_=target_cycle_=0;bounded_=0;
  }
  void request(float vx,bool enabled){
    if(!std::isfinite(vx))throw std::runtime_error("Nonfinite speed");
    bounded_=enabled?std::clamp(vx,limits_[0][0],limits_[0][1]):0;
  }
  void step(){
    const float target=bounded_/nominal_;const bool go=target>0;
    if(was_go_&&!go){
      const float earliest=phase_+rate_*rate_*fps_/(2*acceleration_)+rate_*fps_*dt_;
      auto offset=static_cast<int64_t>(std::floor(earliest/frames_));
      const float local=earliest-float(offset*frames_);
      auto it=std::lower_bound(supports_.begin(),supports_.end(),local);
      if(it==supports_.end()){++offset;it=supports_.begin();}
      target_phase_=float(*it);target_cycle_=cycles_+offset;
      remaining_=float(offset*frames_)+target_phase_-phase_;
    }
    const float advancing=rate_+std::clamp(target-rate_,-acceleration_*dt_,acceleration_*dt_);
    const float cap=std::sqrt(2*acceleration_*std::max(0.f,remaining_)/fps_);
    float next_rate=go?advancing:std::min(rate_,cap);
    float advance=(rate_+next_rate)*.5f*dt_*fps_;
    if(!go)advance=std::min(advance,remaining_);
    const float next=phase_+advance;
    const auto wraps=static_cast<int64_t>(std::floor(next/frames_));
    phase_=next-float(wraps*frames_);cycles_+=wraps;
    if(!go)remaining_=std::max(0.f,remaining_-advance);
    if(!go&&remaining_<=1e-5f){phase_=target_phase_;cycles_=target_cycle_;next_rate=0;}
    rate_=next_rate;was_go_=go;
  }
  Reference reference()const{
    auto lo=static_cast<size_t>(phase_),hi=(lo+1)%frames_;float a=phase_-float(lo);
    const float* l=&data_[lo*record_],*r=&data_[hi*record_];Reference out;
    for(size_t i=0;i<J;++i){out.q[i]=l[i]+(r[i]-l[i])*a;out.dq[i]=(l[J+i]+(r[J+i]-l[J+i])*a)*rate_;}
    const size_t k=2*J+3*bodies_+4*anchor_;
    out.anchor=QuatSlerp({l[k],l[k+1],l[k+2],l[k+3]},{r[k],r[k+1],r[k+2],r[k+3]},a);
    return out;
  }
  float phase()const{return phase_;}float rate()const{return rate_;}
  float max_speed()const{return limits_[0][1];}float dt()const{return dt_;}
 private:
  template<class T>static void read(std::ifstream& f,T& v){f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("Truncated header");}
  uint32_t frames_=0,bodies_=0;size_t anchor_=0,record_=0;
  float dt_=0,fps_=0,nominal_=0,acceleration_=0,phase_=0,rate_=0,remaining_=0,target_phase_=0,bounded_=0;
  int64_t cycles_=0,target_cycle_=0;bool was_go_=false;
  std::array<std::array<float,2>,3> limits_{};std::vector<uint32_t>supports_;std::vector<float>data_;
};

struct Config {
  struct WaistJoint{Vec3d rpy{},axis{0,0,1};};
  std::array<WaistJoint,3>waist{};
  Joints default_q{},scale{},kp{},kd{},lower{},upper{};
  void validate()const{
    for(size_t i=0;i<J;++i)if(!std::isfinite(default_q[i])||!std::isfinite(scale[i])||scale[i]<=0||
       !std::isfinite(kp[i])||kp[i]<=0||!std::isfinite(kd[i])||kd[i]<0||
       !std::isfinite(lower[i])||!std::isfinite(upper[i])||lower[i]>=upper[i])
      throw std::runtime_error("Invalid BM control table");
  }
};
inline Mat3d axis_rotation(const Vec3d& axis,double angle){
  double n=std::sqrt(axis[0]*axis[0]+axis[1]*axis[1]+axis[2]*axis[2]);
  if(!std::isfinite(n)||n<1e-9)throw std::runtime_error("Invalid waist axis");
  double s=std::sin(angle*.5)/n;return QuatToMat({std::cos(angle*.5),axis[0]*s,axis[1]*s,axis[2]*s});
}
inline Mat3d waist_rotation(const Config& cfg,const Vec3d& angles,Vec3d* relative_w=nullptr,const Vec3d& velocities={}){
  Mat3d r{1,0,0,0,1,0,0,0,1};if(relative_w)*relative_w={0,0,0};
  for(size_t i=0;i<3;++i){
    const auto& v=cfg.waist[i];
    auto origin=MatMul(MatMul(axis_rotation({0,0,1},v.rpy[2]),axis_rotation({0,1,0},v.rpy[1])),axis_rotation({1,0,0},v.rpy[0]));
    r=MatMul(r,origin);
    if(relative_w){auto a=MatVecMul(r,v.axis);for(size_t k=0;k<3;++k)(*relative_w)[k]+=a[k]*velocities[i];}
    r=MatMul(r,axis_rotation(v.axis,angles[i]));
  }
  return r;
}
// body DCU follows PartyMimic's zero-pose/base-aligned torso convention. The
// trained lumbar_pitch_link has a fixed URDF rotation; never identify them.
inline void torso_sensor_to_anchor(const Config& cfg,Vec4d& orientation,Vec3d& gyro){
  const auto zero=waist_rotation(cfg,{0,0,0});
  orientation=MatToQuat(MatMul(QuatToMat(orientation),zero));
  gyro=MatVecMul(MatTranspose(zero),gyro);
}
inline void pelvis_from_anchor(const Config& cfg,const Vec4d& anchor,const Vec3d& gyro,
                               const Vec3d& angles,const Vec3d& velocities,Vec4d& pelvis,Vec3d& pelvis_w){
  Vec3d relative{};const auto r=waist_rotation(cfg,angles,&relative,velocities);
  pelvis=MatToQuat(MatMul(QuatToMat(anchor),MatTranspose(r)));
  pelvis_w=MatVecMul(r,gyro);for(size_t k=0;k<3;++k)pelvis_w[k]-=relative[k];
}
struct Snapshot {Joints q{},dq{};Vec4d torso{1,0,0,0};Vec3d pelvis_w{};};
inline float max_joint_error(const Joints& q,const Joints& target){
  float error=0;
  for(size_t i=0;i<J;++i){
    if(!std::isfinite(q[i])||!std::isfinite(target[i]))return std::numeric_limits<float>::infinity();
    error=std::max(error,std::abs(q[i]-target[i]));
  }
  return error;
}
struct Actuation{std::array<double,J>position{},effort{},kp{},kd{};};
inline Actuation commands(const Config& cfg,const Joints& target,const Joints& q,const Joints& dq,
                          const std::array<bool,J>& ankle,int fault=0){
  Actuation out;
  for(size_t i=0;i<J;++i){
    if(fault==2)continue; // measured lumbar limit: zero all29 torque/PD gains
    if(fault){if(ankle[i])out.effort[i]=-double(cfg.kd[i])*dq[i];else{out.position[i]=q[i];out.kd[i]=cfg.kd[i];}continue;}
    if(ankle[i])out.effort[i]=double(cfg.kp[i])*(double(target[i])-q[i])-double(cfg.kd[i])*dq[i];
    else{out.position[i]=target[i];out.kp[i]=cfg.kp[i];out.kd[i]=cfg.kd[i];}
  }
  return out;
}
inline void reorder_joints(const std::vector<std::string>& expected,const std::vector<std::string>& received,
                           const std::vector<double>& pos,const std::vector<double>& vel,Joints& q,Joints& dq){
  if(expected.size()!=J||received.size()!=pos.size()||received.size()!=vel.size())
    throw std::runtime_error("Invalid named joint message lengths");
  std::set<std::string> unique(received.begin(),received.end());
  if(unique.size()!=received.size())throw std::runtime_error("Duplicate joint name");
  for(size_t i=0;i<J;++i){
    auto it=std::find(received.begin(),received.end(),expected[i]);
    if(it==received.end())throw std::runtime_error("Required joint is missing");
    size_t k=size_t(it-received.begin());
    if(!std::isfinite(pos[k])||!std::isfinite(vel[k]))throw std::runtime_error("Nonfinite joint feedback");
    q[i]=float(pos[k]);dq[i]=float(vel[k]);
  }
}
class PolicyCore {
 public:
  explicit PolicyCore(Config cfg):cfg_(cfg){cfg_.validate();reset();}
  void reset(){initialized_=false;last_.fill(0);target_=cfg_.default_q;}
  Observation observe(const Snapshot& s,const Reference& ref){
    double norm=0;for(double x:s.torso){if(!std::isfinite(x))throw std::runtime_error("Invalid torso IMU");norm+=x*x;}
    if(std::abs(norm-1)>.1)throw std::runtime_error("Invalid torso quaternion norm");
    for(size_t i=0;i<J;++i)if(!std::isfinite(s.q[i])||!std::isfinite(s.dq[i]))throw std::runtime_error("Invalid joint state");
    for(double v:s.pelvis_w)if(!std::isfinite(v))throw std::runtime_error("Invalid pelvis gyro");
    if(!initialized_)yaw_align_=YawQuat(YawFromQuat(ref.anchor)-YawFromQuat(s.torso));
    const auto aligned=QuatMul(yaw_align_,s.torso);
    const auto relative=MatMul(MatTranspose(QuatToMat(aligned)),QuatToMat(ref.anchor));
    std::array<float,P> frame{};size_t n=0;
    for(float v:ref.q)frame[n++]=v;for(float v:ref.dq)frame[n++]=v;
    for(size_t r=0;r<3;++r)for(size_t c=0;c<2;++c)frame[n++]=float(relative[r*3+c]);
    for(double v:s.pelvis_w)frame[n++]=float(v);
    for(size_t i=0;i<J;++i)frame[n++]=s.q[i]-cfg_.default_q[i];
    for(float v:s.dq)frame[n++]=v;for(float v:last_)frame[n++]=v;
    if(!initialized_){for(auto& f:history_)f=frame;initialized_=true;}
    else{for(size_t i=1;i<H;++i)history_[i-1]=history_[i];history_[H-1]=frame;}
    Observation out{};size_t begin=0,k=0;
    for(size_t dim:{58u,6u,3u,29u,29u,29u}){
      for(size_t h=0;h<H;++h)for(size_t i=0;i<dim;++i)out[k++]=history_[h][begin+i];begin+=dim;
    }
    return out;
  }
  Joints accept(const Joints& action){
    Joints target{};
    for(size_t i=0;i<J;++i){
      if(!std::isfinite(action[i]))throw std::runtime_error("Nonfinite actor output");
      target[i]=std::clamp(cfg_.default_q[i]+cfg_.scale[i]*action[i],cfg_.lower[i],cfg_.upper[i]);
    }
    last_=action;target_=target;return target;
  }
  const Joints& target()const{return target_;}const Joints& action()const{return last_;}
 private:
  Config cfg_;bool initialized_=false;Vec4d yaw_align_{1,0,0,0};Joints last_{},target_{};
  std::array<std::array<float,P>,H>history_{};
};
} // namespace xyber_x1_infer::rl_control_module::beyond_mimic
