// Hardware-free test of the actual shared deployment observation/inference kernel.
#ifdef _WIN32
#define NOMINMAX
#define ORT_API_MANUAL_INIT
#include <windows.h>
#endif
#include "control_module/beyond_mimic_policy.h"
#include "control_module/beyond_mimic_sha256.h"
#include <iostream>
#include <iomanip>
using namespace xyber_x1_infer::rl_control_module::beyond_mimic;
template<class T>void read(std::istream& f,T& v){f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("Truncated fixture");}
template<class T,size_t N>void values(std::istream& f,std::array<T,N>& a){for(auto& v:a)read(f,v);}
template<class A,class B>double error(const A& a,const B& b){
  double e=0;for(size_t i=0;i<a.size();++i)e=std::max(e,std::abs(double(a[i])-double(b[i])));return e;
}
int main(int argc,char**argv){
  try{
    if(argc<6)throw std::runtime_error("usage: offline_check fixture.bin gait.bin policy.onnx deploy_support replay_support [onnxruntime.dll]");
#ifdef _WIN32
    if(argc<7)throw std::runtime_error("Windows test requires ORT DLL path");
    HMODULE dll=LoadLibraryA(argv[6]);if(!dll)throw std::runtime_error("Cannot load ORT DLL");
    using GetApi=const OrtApiBase*(ORT_API_CALL*)();
    auto get=reinterpret_cast<GetApi>(GetProcAddress(dll,"OrtGetApiBase"));
    if(!get)throw std::runtime_error("Missing OrtGetApiBase");Ort::InitApi(get()->GetApi(ORT_API_VERSION));
#endif
    std::ifstream f(argv[1],std::ios::binary);char magic[8];f.read(magic,8);
    if(std::memcmp(magic,"BMFIX1\0\0",8))throw std::runtime_error("Invalid fixture");
    uint32_t rows=0,anchor=0;read(f,rows);read(f,anchor);std::array<uint32_t,3>lumbar{};values(f,lumbar);
    Config cfg;for(auto* table:{&cfg.default_q,&cfg.scale,&cfg.kp,&cfg.kd,&cfg.lower,&cfg.upper})values(f,*table);
    for(auto& joint:cfg.waist){values(f,joint.rpy);values(f,joint.axis);}
    std::vector<std::string>names;for(size_t i=0;i<J;++i){uint16_t n;read(f,n);std::string s(n,' ');f.read(s.data(),n);names.push_back(s);}
    auto reversed=names;std::reverse(reversed.begin(),reversed.end());
    std::array<bool,J>ankle{};for(size_t i=0;i<J;++i)ankle[i]=names[i].find("_ankle_")!=std::string::npos;
    CyclicGait gait(argv[2],anchor);PolicyCore core(cfg);OnnxPolicy policy(argv[3]);
    const auto deploy_support=std::stoul(argv[4]);
    gait.reset(deploy_support);
    const auto entry_frame=gait.phase();
    const auto preparation=gait.reference().q;
    gait.request(0,false);gait.step();
    bool entry_guard=gait.phase()==entry_frame&&gait.rate()==0&&
        max_joint_error(preparation,gait.reference().q)==0;
    // Exercise each joint so a partial-body preparation pose cannot pass unnoticed.
    for(size_t i=0;i<J;++i){
      auto inside=preparation,outside=preparation,invalid=preparation;
      inside[i]+=.24f;outside[i]+=.26f;invalid[i]=std::numeric_limits<float>::quiet_NaN();
      entry_guard=entry_guard&&max_joint_error(inside,preparation)<=.25f&&
        max_joint_error(outside,preparation)>.25f&&max_joint_error(invalid,preparation)>.25f;
    }
    const auto gait_sha=sha256_file(argv[2]),policy_sha=sha256_file(argv[3]);
    gait.reset(std::stoul(argv[5]));
    double obs_error=0,raw_error=0,target_error=0,gyro_error=0,reference_error=0,clock_error=0,actuation_error=0;
    bool fault_zero=true;
    for(uint32_t row=0;row<rows;++row){
      Snapshot s;Vec3d torso_w;values(f,s.torso);values(f,torso_w);Joints input_q,input_dq;
      values(f,input_q);values(f,input_dq);Reference expected_ref;values(f,expected_ref.q);values(f,expected_ref.dq);values(f,expected_ref.anchor);
      Vec3d expected_w;values(f,expected_w);Observation expected_obs;values(f,expected_obs);
      Joints expected_raw,expected_target;values(f,expected_raw);values(f,expected_target);
      std::array<float,4>command;values(f,command);
      std::vector<double>q(input_q.rbegin(),input_q.rend()),dq(input_dq.rbegin(),input_dq.rend());
      reorder_joints(names,reversed,q,dq,s.q,s.dq); // deliberately permuted /joint_states order
      Vec4d pelvis;
      // Also exercise the real-DCU zero-pose/base-aligned coordinate conversion.
      auto zero=waist_rotation(cfg,{0,0,0});
      s.torso=MatToQuat(MatMul(QuatToMat(s.torso),MatTranspose(zero)));
      torso_w=MatVecMul(zero,torso_w);torso_sensor_to_anchor(cfg,s.torso,torso_w);
      pelvis_from_anchor(cfg,s.torso,torso_w,{s.q[lumbar[0]],s.q[lumbar[1]],s.q[lumbar[2]]},
        {s.dq[lumbar[0]],s.dq[lumbar[1]],s.dq[lumbar[2]]},pelvis,s.pelvis_w);
      gyro_error=std::max(gyro_error,error(s.pelvis_w,expected_w));
      gait.request(command[0],command[1]>0);
      const auto ref=gait.reference();reference_error=std::max({reference_error,error(ref.q,expected_ref.q),error(ref.dq,expected_ref.dq),
        error(QuatToMat(ref.anchor),QuatToMat(expected_ref.anchor))});
      clock_error=std::max({clock_error,std::abs(double(gait.phase())-command[2]),std::abs(double(gait.rate())-command[3])});
      auto obs=core.observe(s,ref);obs_error=std::max(obs_error,error(obs,expected_obs));
      const auto raw=policy.run(obs);raw_error=std::max(raw_error,error(raw,expected_raw));
      const auto target=core.accept(raw);target_error=std::max(target_error,error(target,expected_target));
      const auto output=commands(cfg,target,s.q,s.dq,ankle),zero_command=commands(cfg,target,s.q,s.dq,ankle,2);
      for(size_t i=0;i<J;++i){
        double tau=double(cfg.kp[i])*(double(expected_target[i])-s.q[i])-double(cfg.kd[i])*s.dq[i];
        if(ankle[i]){actuation_error=std::max(actuation_error,std::abs(output.effort[i]-tau));if(output.kp[i]!=0||output.kd[i]!=0)fault_zero=false;}
        else if(output.effort[i]!=0||output.kp[i]!=cfg.kp[i]||output.kd[i]!=cfg.kd[i])fault_zero=false;
        if(zero_command.position[i]!=0||zero_command.effort[i]!=0||zero_command.kp[i]!=0||zero_command.kd[i]!=0)fault_zero=false;
      }
      gait.step();
    }
    // Reject incomplete/ambiguous messages, invalid support indices and nonfinite outputs.
    size_t rejects=0;Joints q{},dq{};
    auto duplicate=names;duplicate[0]=duplicate[1];
    try{reorder_joints(names,duplicate,std::vector<double>(J),std::vector<double>(J),q,dq);}catch(const std::exception&){++rejects;}
    try{gait.reset(999);}catch(const std::exception&){++rejects;}
    q.fill(0);q[0]=std::numeric_limits<float>::quiet_NaN();
    try{core.accept(q);}catch(const std::exception&){++rejects;}
    const bool passed=std::max({obs_error,raw_error,target_error,gyro_error,reference_error,clock_error,actuation_error})<1e-4&&rejects==3&&fault_zero&&entry_guard;
    std::cout<<std::setprecision(12)<<"{\"frames\":"<<rows<<",\"gait_sha256\":\""<<gait_sha
      <<"\",\"policy_sha256\":\""<<policy_sha<<"\",\"max_abs_observation_error\":"<<obs_error
      <<",\"max_abs_raw_action_error\":"<<raw_error<<",\"max_abs_target_error\":"<<target_error
      <<",\"max_abs_pelvis_gyro_error\":"<<gyro_error<<",\"max_abs_reference_error\":"<<reference_error
      <<",\"max_abs_clock_error\":"<<clock_error<<",\"malformed_inputs_rejected\":"<<rejects
      <<",\"max_abs_ankle_command_error\":"<<actuation_error<<",\"mixed_actuation_and_zero_torque_passed\":"<<(fault_zero?"true":"false")
      <<",\"initial_support_index\":"<<deploy_support
      <<",\"initial_support_frame\":"<<entry_frame
      <<",\"entry_guard_passed\":"<<(entry_guard?"true":"false")
      <<",\"threshold\":0.0001,\"passed\":"<<(passed?"true":"false")<<"}\n";
    return passed?0:1;
  }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}
}
