/*
 * @Date: 2026-08-13 14:10:06
 * @LastEditTime: 2026-10-08 11:00:00
 */

#pragma once

// cpp
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>
#include <unordered_map>

// projects
#include "common_type.h"
#include "internal/actuator_base.h"
#include "internal/slave_base.h"

namespace xyber {

static constexpr uint8_t kEncosMaxMotorNum = 6;
static constexpr uint8_t kEncosCan1MotorNum = 3;  // motor[0..2] -> CAN1
static constexpr uint8_t kEncosCan2MotorNum = 3;  // motor[3..5] -> CAN2

// Board PDO image layouts (captured 2026-11-27, see doc/ethercat_slave_info.md):
//  - HEADER    : legacy firmware / vendor demo. Image = 2B header (motor_num,
//                can_ide) + 6xMotor_Msg; size >= 86B, only the first 86B meaningful.
//  - HEADERLESS: v1.1.1 firmware. Image = 6xMotor_Msg directly, exactly 84B;
//                the 2B header is no longer mapped in 0x1600/0x1A00 (66 entries).
static constexpr uint16_t kEncosImageHeaderless = 84;  // exact size for HEADERLESS
static constexpr uint16_t kEncosImageHeaderMin = 86;   // minimum size for HEADER

enum class ImageLayout {
  kHeader,     // struct[0..85] <-> image[0..] 1:1 (header at image bytes 0-1)
  kHeaderless, // struct[2..85] (motor slots) <-> image[0..83]
};

#pragma pack(1)

struct Motor_Msg {
  uint32_t id;
  uint8_t rtr;
  uint8_t dlc;
  uint8_t data[8];
};

// PDO layout matches encos board firmware (86B).
// motor[0..2] auto-routed to CAN1, motor[3..5] to CAN2.
struct EncosSlavePacket {
  uint8_t motor_num;
  uint8_t can_ide;
  Motor_Msg motor[kEncosMaxMotorNum];
};

#pragma pack()

static_assert(sizeof(Motor_Msg) == 14, "Motor_Msg size mismatch");
static_assert(sizeof(EncosSlavePacket) == 86, "EncosSlavePacket size mismatch");

class EncosSlave : public SlaveBase {
 public:
  explicit EncosSlave(std::string name, int32_t ecat_id);
  virtual ~EncosSlave();

  /**
   * @param info.params["passage"] PDO slot in [1, 6] (0 / missing is rejected).
   *        1~3 -> CAN1, 4~6 -> CAN2 (board firmware auto-routes).
   */
  bool RegisterActuator(Actuator* actr, const ActuatorAttachInfo& info) override;
  Actuator* GetActautor(const std::string& name) override;
  bool HasMotorFeedbackSince(std::chrono::steady_clock::time_point since) const;

 public:  // Actuator Stuff
  bool EnableAllActuator() override;
  bool EnableActuator(const std::string& name) override;
  bool DisableAllActuator() override;
  bool DisableActuator(const std::string& name) override;
  void ClearError(const std::string& name) override;
  void SetHomingPosition(const std::string& name) override;
  void SaveConfig(const std::string& name) override;
  float GetTempure(const std::string& name) override;
  std::string GetErrorString(const std::string& name) override;
  ActautorState GetPowerState(const std::string& name) override;

  bool SetMode(const std::string& name, ActautorMode mode) override;
  ActautorMode GetMode(const std::string& name) override;

  void SetEffort(const std::string& name, float cur) override;
  float GetEffort(const std::string& name) override;
  void SetVelocity(const std::string& name, float vel) override;
  float GetVelocity(const std::string& name) override;
  void SetPosition(const std::string& name, float pos) override;
  float GetPosition(const std::string& name) override;

  void SetMitParam(const std::string& name, MitParam param) override;
  void SetMitCmd(const std::string& name, float pos, float vel, float effort, float kp,
                 float kd) override;

 private:
  virtual bool Init() override;
  void OnDataSyncHook() override;
  virtual void OnStateChangeHook(ethercat_manager::NodeState state) override;
  virtual uint8_t* GetSendBuf() override { return (uint8_t*)&send_buf_; }
  virtual uint8_t* GetRecvBuf() override { return (uint8_t*)&recv_buf_; }

  // Image layout depends on board firmware: HEADER copies struct[0..85] into the
  // first 86B of the image; HEADERLESS (v1.1.1, 84B) copies only the motor slots
  // struct[2..85] <-> image[0..83] (offset by the absent 2B header). Mode is
  // decided in Init() from the reported PDO size; see kEncosImage* constants.
  virtual void PullSendData(uint8_t* buf, uint16_t len) override;
  virtual void PushRecvData(const uint8_t* buf, uint16_t len) override;

  void UpdateMotorNum();

 private:
  std::unordered_map<std::string, Actuator*> actuator_map_;
  std::array<Actuator*, kEncosMaxMotorNum> passage_slots_{};  // index 0..5 <-> passage 1..6

  ImageLayout image_layout_ = ImageLayout::kHeader;
  // v1.1.1 RX demux: CAN id -> struct motor slot index. The board delivers each
  // newly-activated motor's responses to the next free slot on its CAN port
  // (activation order), so PushRecvData routes frames by id instead of position.
  std::unordered_map<uint32_t, uint8_t> rx_id_map_;
  EncosSlavePacket send_buf_;
  EncosSlavePacket recv_buf_;
  std::atomic<std::chrono::steady_clock::duration::rep> last_motor_feedback_{0};
};

}  // namespace xyber
