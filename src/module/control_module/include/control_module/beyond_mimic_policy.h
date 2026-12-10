#pragma once
#include "control_module/beyond_mimic_cyclic.h"
#include <onnxruntime/onnxruntime_cxx_api.h>
#include <filesystem>
#include <memory>

namespace xyber_x1_infer::rl_control_module::beyond_mimic {
class OnnxPolicy {
 public:
  explicit OnnxPolicy(const std::string& path):env_(ORT_LOGGING_LEVEL_WARNING,"F1BeyondMimic"){
    Ort::SessionOptions opts;opts.SetInterOpNumThreads(1);opts.SetIntraOpNumThreads(1);
    opts.AddConfigEntry("session.intra_op.allow_spinning","0");
    opts.AddConfigEntry("session.inter_op.allow_spinning","0");
    session_=std::make_unique<Ort::Session>(env_,std::filesystem::path(path).c_str(),opts);
    if(session_->GetInputCount()!=1||session_->GetOutputCount()!=1||
       session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape()!=std::vector<int64_t>{1,O}||
       session_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape()!=std::vector<int64_t>{1,J}||
       session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT||
       session_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
      throw std::runtime_error("BM ONNX requires float32[1,616] -> float32[1,29]");
    Ort::AllocatorWithDefaultOptions allocator;
    if(std::string(session_->GetInputNameAllocated(0,allocator).get())!="obs"||
       std::string(session_->GetOutputNameAllocated(0,allocator).get())!="actions")
      throw std::runtime_error("Unexpected ONNX tensor names");
  }
  Joints run(Observation& obs){
    for(float v:obs)if(!std::isfinite(v))throw std::runtime_error("Nonfinite ONNX input");
    auto mem=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);
    std::array<int64_t,2>shape{1,O};
    auto tensor=Ort::Value::CreateTensor<float>(mem,obs.data(),obs.size(),shape.data(),2);
    const char* inputs[]={"obs"};const char* outputs[]={"actions"};
    auto result=session_->Run(Ort::RunOptions{nullptr},inputs,&tensor,1,outputs,1);
    const float* p=result[0].GetTensorData<float>();Joints actions{};
    for(size_t i=0;i<J;++i){actions[i]=p[i];if(!std::isfinite(p[i]))throw std::runtime_error("Nonfinite ONNX output");}
    return actions;
  }
 private:Ort::Env env_;std::unique_ptr<Ort::Session>session_;
};
}
