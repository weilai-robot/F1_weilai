/*
 * @Date: 2026-08-13 16:39:00
 * @LastEditTime: 2026-10-08 11:00:00
 */

#include "internal/encos_slave.h"

#include <cstring>
#include <algorithm>

#include "internal/common_utils.h"
#include "internal/param_utils.h"

#define COM_TIME_UP_MS 1000

using namespace ethercat_manager;
using namespace std::chrono_literals;

namespace xyber {

EncosSlave::EncosSlave(std::string name, int32_t ecat_id)
    : SlaveBase(ecat_id, name) {
  LOG_DEBUG("EncosSlave %s id %u created.", name_.c_str(), id_);
  memset(&send_buf_, 0, sizeof(send_buf_));
  memset(&recv_buf_, 0, sizeof(recv_buf_));
  // Manual §1: control/query frames use standard 11-bit IDs (0x01~0x7FF).
  // can_ide stays a packet field for board-firmware layout compatibility.
  send_buf_.can_ide = 0;
  passage_slots_.fill(nullptr);
}

EncosSlave::~EncosSlave() {
  for (auto& it : actuator_map_) {
    delete it.second;
  }
}

bool EncosSlave::Init() {
  // Two supported board image layouts (decided from the reported PDO size):
  //  - HEADERLESS (v1.1.1 firmware): image = 6xMotor_Msg directly, exactly 84B.
  //  - HEADER (legacy firmware / vendor demo): image = 2B header + 6xMotor_Msg,
  //    size >= 86B; only the first sizeof(EncosSlavePacket) bytes are meaningful,
  //    the surplus is ignored (see Pull/Push below).
  // Anything else (e.g. a transient 85B from a config-read glitch) is rejected.
  if (send_size_ == kEncosImageHeaderless && recv_size_ == kEncosImageHeaderless) {
    image_layout_ = ImageLayout::kHeaderless;
    LOG_INFO("EncosSlave %s headerless image: send/recv 84B (6 slots, no header) - v1.1.1 layout.",
             name_.c_str());
  } else if (send_size_ >= kEncosImageHeaderMin && recv_size_ >= kEncosImageHeaderMin) {
    image_layout_ = ImageLayout::kHeader;
    LOG_INFO("EncosSlave %s header image: send %u recv %u (use %lu). Surplus bytes ignored.",
             name_.c_str(), send_size_, recv_size_, sizeof(EncosSlavePacket));
  } else {
    LOG_ERROR("EncosSlave %s unsupported image size: send %u recv %u (expect both == %u headerless "
              "or both >= %u header).",
              name_.c_str(), send_size_, recv_size_, kEncosImageHeaderless, kEncosImageHeaderMin);
    return false;
  }
  return true;
}

void EncosSlave::PullSendData(uint8_t* buf, uint16_t len) {
  std::lock_guard<std::mutex> lock(send_mtx_);
  const uint8_t* src = reinterpret_cast<const uint8_t*>(&send_buf_);
  uint16_t n = sizeof(EncosSlavePacket);
  if (image_layout_ == ImageLayout::kHeaderless) {
    // Image has no 2B header: motor slots start at image byte 0, struct byte 2.
    src = reinterpret_cast<const uint8_t*>(&send_buf_.motor[0]);
    n = kEncosImageHeaderless;
  }
  if (len < n) n = len;
  std::copy(src, src + n, buf);
}

void EncosSlave::PushRecvData(const uint8_t* buf, uint16_t len) {
  std::lock_guard<std::mutex> lock(recv_mtx_);
  // The v1.1.1 firmware delivers each newly-activated motor's responses to the
  // next free slot on its CAN port (activation order), NOT to the motor's own
  // slot (captured 2026-11-27: e.g. left_leg CAN1 id2 responses land in the
  // unused slot0). Demux by CAN id instead of mirroring positions: route every
  // received frame to the struct slot of the actuator whose motor_id matches,
  // making per-actuator feedback independent of the board's binding order.
  // Bound slots are cleared first so an empty image slot yields dlc==0 in the
  // struct (same observable semantics as the old positional mirror).
  for (const auto& kv : rx_id_map_) {
    memset(&recv_buf_.motor[kv.second], 0, sizeof(Motor_Msg));
  }
  const uint8_t* img = buf;
  if (image_layout_ == ImageLayout::kHeader) {
    img += 2;  // skip motor_num/can_ide header
  }
  for (uint16_t j = 0;
       j < kEncosMaxMotorNum && (j + 1) * sizeof(Motor_Msg) <= len; ++j) {
    Motor_Msg frame;
    memcpy(&frame, img + j * sizeof(Motor_Msg), sizeof(Motor_Msg));
    if (frame.dlc == 0) continue;
    auto it = rx_id_map_.find(frame.id);
    if (it == rx_id_map_.end()) continue;
    memcpy(&recv_buf_.motor[it->second], &frame, sizeof(Motor_Msg));
  }
}

void EncosSlave::OnDataSyncHook() {
  // The EtherCAT thread owns the RX image and calls this only after a valid cycle.
  for (const auto& frame : recv_buf_.motor) {
    if (frame.dlc == 0) continue;
    const auto ack = frame.data[0] >> 5;
    if ((ack == 1 && frame.dlc >= 6) || ((ack == 2 || ack == 3) && frame.dlc == 8)) {
      last_motor_feedback_.store(std::chrono::steady_clock::now().time_since_epoch().count(),
                                 std::memory_order_relaxed);
      return;
    }
  }
}

bool EncosSlave::HasMotorFeedbackSince(std::chrono::steady_clock::time_point since) const {
  const auto last = last_motor_feedback_.load(std::memory_order_relaxed);
  return last != 0 && last >= since.time_since_epoch().count();
}

void EncosSlave::OnStateChangeHook(NodeState next) {
  LOG_DEBUG("EncosSlave %s %d, state change: %s -> %s", name_.c_str(), id_,
            NodeStateStr(node_state_).c_str(), NodeStateStr(next).c_str());
}

void EncosSlave::UpdateMotorNum() {
  // motor_num is informational only (motor count): the board firmware scans
  // ALL 6 slots and skips idle ones (dlc==0) - it never uses motor_num as a
  // scan bound (the vendor demo master leaves it at 0 and motors still work).
  // Gapped layouts (e.g. CAN1 x2 + CAN2 x3, empty slot 2) are therefore fine
  // as long as unused slots stay zeroed, which send_buf_ guarantees.
  uint8_t count = 0;
  for (auto* actr : passage_slots_) {
    if (actr) ++count;
  }
  send_buf_.motor_num = count;
}

bool EncosSlave::RegisterActuator(Actuator* actr, const ActuatorAttachInfo& info) {
  if (!actr) {
    LOG_ERROR("EncosSlave %s RegisterActuator failed: null actuator.", name_.c_str());
    return false;
  }
  const uint8_t passage = GetParam<uint8_t>(info.params, "passage", 0);
  if (passage < 1 || passage > kEncosMaxMotorNum) {
    LOG_ERROR("EncosSlave %s RegisterActuator %s failed: invalid passage %u (expect 1~%u).",
              name_.c_str(), actr->GetName().c_str(), passage, kEncosMaxMotorNum);
    return false;
  }

  const uint8_t idx = passage - 1;
  if (passage_slots_[idx] != nullptr) {
    LOG_ERROR("EncosSlave %s RegisterActuator %s failed: passage %u already used by %s.",
              name_.c_str(), actr->GetName().c_str(), passage,
              passage_slots_[idx]->GetName().c_str());
    return false;
  }
  if (actuator_map_.find(actr->GetName()) != actuator_map_.end()) {
    LOG_ERROR("EncosSlave %s RegisterActuator failed: name %s already registered.", name_.c_str(),
              actr->GetName().c_str());
    return false;
  }

  // Soft check: CAN1 uses slots 1~3, CAN2 uses 4~6 (firmware auto-routes).
  uint8_t can_group_count = 0;
  const uint8_t begin = (passage <= kEncosCan1MotorNum) ? 0 : kEncosCan1MotorNum;
  const uint8_t end = begin + ((passage <= kEncosCan1MotorNum) ? kEncosCan1MotorNum : kEncosCan2MotorNum);
  for (uint8_t i = begin; i < end; ++i) {
    if (passage_slots_[i]) ++can_group_count;
  }
  if (can_group_count >= kEncosCan1MotorNum) {
    LOG_ERROR("EncosSlave %s RegisterActuator %s failed: CAN%u already has %u motors.", name_.c_str(),
              actr->GetName().c_str(), (passage <= kEncosCan1MotorNum) ? 1 : 2, can_group_count);
    return false;
  }

  actr->SetDataFiled(reinterpret_cast<uint8_t*>(&send_buf_.motor[idx]),
                     reinterpret_cast<uint8_t*>(&recv_buf_.motor[idx]));
  passage_slots_[idx] = actr;
  // v1.1.1 RX demux: remember this actuator's CAN id so PushRecvData can route
  // frames by id regardless of which slot the board binds them to. Same param
  // chain as the actuator factory (motor_id, can_id fallback).
  uint32_t rx_can_id = GetParam<uint32_t>(info.params, "motor_id", 0);
  if (rx_can_id == 0) rx_can_id = GetParam<uint32_t>(info.params, "can_id", 0);
  if (rx_can_id != 0) {
    rx_id_map_[rx_can_id] = idx;
  } else {
    LOG_ERROR("EncosSlave %s RegisterActuator %s: no motor_id/can_id param, "
              "RX demux disabled for it.",
              name_.c_str(), actr->GetName().c_str());
  }
  actuator_map_[actr->GetName()] = actr;
  UpdateMotorNum();

  // A gap below the highest passage (e.g. CAN1 x2 + CAN2 x3 -> empty slot 2)
  // is legal: idle slots stay dlc==0 (send_buf_ is zeroed and only registered
  // motors write) and the board skips them when scanning all 6 slots.
  for (uint8_t i = 0; i < idx; ++i) {
    if (passage_slots_[i] == nullptr) {
      LOG_WARN(
          "EncosSlave %s: passage gap detected (passage %u empty while %u is used); "
          "idle slot stays dlc==0 and is skipped by the board.",
          name_.c_str(), i + 1, passage);
      break;
    }
  }

  LOG_DEBUG("EncosSlave %s attach %s to passage %u (CAN%u).", name_.c_str(), actr->GetName().c_str(),
            passage, (passage <= kEncosCan1MotorNum) ? 1 : 2);
  return true;
}

Actuator* EncosSlave::GetActautor(const std::string& name) {
  auto it = actuator_map_.find(name);
  if (it != actuator_map_.end()) return it->second;
  return nullptr;
}

bool EncosSlave::EnableAllActuator() {
  for (const auto& [name, actr] : actuator_map_) {
    (void)actr;
    if (!EnableActuator(name)) return false;
  }
  return true;
}

bool EncosSlave::EnableActuator(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return false;

  {
    std::lock_guard<std::mutex> lock(send_mtx_);
    actr->RequestState(STATE_ENABLE);
  }

  ActautorState ret = STATE_DISABLE;
  for (size_t i = 0; i < COM_TIME_UP_MS / 10; i++) {
    std::this_thread::sleep_for(10ms);
    std::lock_guard<std::mutex> lock(recv_mtx_);
    ret = actr->GetPowerState();
    if (ret == STATE_ENABLE) break;
  }
  if (ret == STATE_ENABLE) {
    LOG_DEBUG("Encos actuator %s enable success.", name.c_str());
  } else {
    LOG_ERROR("Encos actuator %s enable failed (protocol may be unimplemented).", name.c_str());
  }
  return ret == STATE_ENABLE;
}

bool EncosSlave::DisableAllActuator() {
  for (const auto& [name, actr] : actuator_map_) {
    (void)actr;
    if (!DisableActuator(name)) return false;
  }
  return true;
}

bool EncosSlave::DisableActuator(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return false;

  {
    std::lock_guard<std::mutex> lock(send_mtx_);
    actr->RequestState(STATE_DISABLE);
  }

  ActautorState ret = STATE_ENABLE;
  for (size_t i = 0; i < COM_TIME_UP_MS / 10; i++) {
    std::this_thread::sleep_for(10ms);
    std::lock_guard<std::mutex> lock(recv_mtx_);
    ret = actr->GetPowerState();
    if (ret == STATE_DISABLE) break;
  }
  return ret == STATE_DISABLE;
}

void EncosSlave::ClearError(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->ClearError();
}

void EncosSlave::SetHomingPosition(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->SetHomingPosition();
}

void EncosSlave::SaveConfig(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->SaveConfig();
}

float EncosSlave::GetTempure(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return 0;
  std::lock_guard<std::mutex> lock(recv_mtx_);
  return actr->GetTempure();
}

std::string EncosSlave::GetErrorString(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return "";
  std::lock_guard<std::mutex> lock(recv_mtx_);
  return actr->GetErrorString();
}

ActautorState EncosSlave::GetPowerState(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return STATE_DISABLE;
  std::lock_guard<std::mutex> lock(recv_mtx_);
  return actr->GetPowerState();
}

bool EncosSlave::SetMode(const std::string& name, ActautorMode mode) {
  auto actr = GetActautor(name);
  if (!actr) return false;

  {
    std::lock_guard<std::mutex> lock(send_mtx_);
    actr->SetMode(mode);
  }
  for (size_t i = 0; i < COM_TIME_UP_MS / 10; i++) {
    std::this_thread::sleep_for(10ms);
    std::lock_guard<std::mutex> lock(recv_mtx_);
    if (actr->GetMode() == mode) return true;
  }
  return false;
}

ActautorMode EncosSlave::GetMode(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return MODE_CURRENT;
  std::lock_guard<std::mutex> lock(recv_mtx_);
  return actr->GetMode();
}

void EncosSlave::SetEffort(const std::string& name, float cur) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->SetEffort(cur);
}

float EncosSlave::GetEffort(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return 0;
  std::lock_guard<std::mutex> lock(recv_mtx_);
  return actr->GetEffort();
}

void EncosSlave::SetVelocity(const std::string& name, float vel) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->SetVelocity(vel);
}

float EncosSlave::GetVelocity(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return 0;
  std::lock_guard<std::mutex> lock(recv_mtx_);
  return actr->GetVelocity();
}

void EncosSlave::SetPosition(const std::string& name, float pos) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->SetPosition(pos);
}

float EncosSlave::GetPosition(const std::string& name) {
  auto actr = GetActautor(name);
  if (!actr) return 0;
  std::lock_guard<std::mutex> lock(recv_mtx_);
  return actr->GetPosition();
}

void EncosSlave::SetMitParam(const std::string& name, MitParam param) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->SetMitParam(param);
}

void EncosSlave::SetMitCmd(const std::string& name, float pos, float vel, float effort, float kp,
                         float kd) {
  auto actr = GetActautor(name);
  if (!actr) return;
  std::lock_guard<std::mutex> lock(send_mtx_);
  actr->SetMitCmd(pos, vel, effort, kp, kd);
}

}  // namespace xyber
