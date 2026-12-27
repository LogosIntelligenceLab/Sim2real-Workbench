#include "wbc/zmq_robot_io.hpp"

#include <zmq.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace wbc {
namespace {
void check(int result, const char* operation) {
  if (result != 0) throw std::runtime_error(std::string(operation) + ": " + zmq_strerror(zmq_errno()));
}

template <typename T> T read_at(const unsigned char* bytes, std::size_t offset) {
  T value;
  std::memcpy(&value, bytes + offset, sizeof(value));
  return value;
}

template <typename T> void append(std::vector<unsigned char>& bytes,
                                   std::size_t& offset, T value) {
  std::memcpy(bytes.data() + offset, &value, sizeof(value));
  offset += sizeof(value);
}

bool decode(const unsigned char* bytes, std::size_t size, const robot::common::JointPackets& packets,
            RobotState& state) {
  const auto count = state.joint_pos.size();
  if (size < 12 || read_at<std::uint32_t>(bytes, 0) != count) return false;
  const auto state_bytes=packets.state;
  const auto version=read_at<std::uint32_t>(bytes,8);
  if(!((version==1&&size==state_bytes)||(version==2&&size==state_bytes+3*sizeof(float))||
       (version==3&&size==state_bytes+6*sizeof(float))))return false;
  state.root_pos_w.reset();
  state.root_lin_vel_w.reset();
  state.tick = read_at<std::uint32_t>(bytes, 4);
  state.source_tick_valid = true;
  std::size_t offset = 12;
  for (float& value : state.root_quat_wxyz) {
    value = read_at<float>(bytes, offset); offset += sizeof(float);
  }
  for (float& value : state.base_ang_vel_b) {
    value = read_at<float>(bytes, offset); offset += sizeof(float);
  }
  for (float& value : state.joint_pos) {
    value = read_at<float>(bytes, offset); offset += sizeof(float);
  }
  for (float& value : state.joint_vel) {
    value = read_at<float>(bytes, offset); offset += sizeof(float);
  }
  // The simulator also sends one torque per joint. Core currently does
  // not consume them, but their presence is checked by the exact packet size.
  for (float value : state.root_quat_wxyz) if (!std::isfinite(value)) return false;
  for (float value : state.base_ang_vel_b) if (!std::isfinite(value)) return false;
  for (float value : state.joint_pos) if (!std::isfinite(value)) return false;
  for (float value : state.joint_vel) if (!std::isfinite(value)) return false;
  if(version>=2) {
    std::array<float,3> position{};
    for(std::size_t i=0;i<3;++i) {
      position[i]=read_at<float>(bytes,state_bytes+i*sizeof(float));
      if(!std::isfinite(position[i]))return false;
    }
    state.root_pos_w=position;
  }
  if(version==3) {
    std::array<float,3> velocity{};
    for(std::size_t i=0;i<3;++i) {
      velocity[i]=read_at<float>(bytes,state_bytes+(3+i)*sizeof(float));
      if(!std::isfinite(velocity[i]))return false;
    }
    state.root_lin_vel_w=velocity;
  }
  return true;
}
}  // namespace

ZmqRobotIO::ZmqRobotIO(const std::string& state_host, std::uint16_t state_port,
                       const std::string& command_bind, std::uint16_t command_port, std::size_t joint_count)
    : joint_count_(joint_count), packets_(joint_count),
      state_bytes_(packets_.max_state()), command_bytes_(packets_.max_command()) {
  candidate_.joint_pos.resize(joint_count_);
  candidate_.joint_vel.resize(joint_count_);
  try {
    context_ = zmq_ctx_new();
    if (!context_) throw std::runtime_error("ZMQ context: " + std::string(zmq_strerror(zmq_errno())));
    state_socket_ = zmq_socket(context_, ZMQ_SUB);
    command_socket_ = zmq_socket(context_, ZMQ_PUB);
    if (!state_socket_ || !command_socket_) throw std::runtime_error("ZMQ socket allocation failed");
    const int one = 1, zero = 0;
    check(zmq_setsockopt(state_socket_, ZMQ_SUBSCRIBE, "", 0), "state subscribe");
    check(zmq_setsockopt(state_socket_, ZMQ_CONFLATE, &one, sizeof(one)), "state conflate");
    check(zmq_setsockopt(state_socket_, ZMQ_LINGER, &zero, sizeof(zero)), "state linger");
    check(zmq_setsockopt(command_socket_, ZMQ_SNDHWM, &one, sizeof(one)), "command HWM");
    check(zmq_setsockopt(command_socket_, ZMQ_LINGER, &zero, sizeof(zero)), "command linger");
    check(zmq_connect(state_socket_, ("tcp://" + state_host + ":" + std::to_string(state_port)).c_str()), "state connect");
    check(zmq_bind(command_socket_, ("tcp://" + command_bind + ":" + std::to_string(command_port)).c_str()), "command bind");
  } catch (...) {
    if (state_socket_) zmq_close(state_socket_);
    if (command_socket_) zmq_close(command_socket_);
    if (context_) zmq_ctx_term(context_);
    throw;
  }
}

ZmqRobotIO::~ZmqRobotIO() {
  if (state_socket_) zmq_close(state_socket_);
  if (command_socket_) zmq_close(command_socket_);
  if (context_) zmq_ctx_term(context_);
}

std::optional<RobotState> ZmqRobotIO::read_state() {
  auto& bytes = state_bytes_;
  while (true) {
    const int size = zmq_recv(state_socket_, bytes.data(), bytes.size(), ZMQ_DONTWAIT);
    if (size < 0) {
      if (zmq_errno() == EAGAIN) break;
      throw std::runtime_error("ZMQ state receive: " + std::string(zmq_strerror(zmq_errno())));
    }
    // A truncated ZMQ receive still reports the sender's full byte count.
    const auto length = static_cast<std::size_t>(size);
    if (length <= bytes.size() && decode(bytes.data(), length, packets_, candidate_))
      latest_ = candidate_;
  }
  return latest_;
}

void ZmqRobotIO::write_command(const Command& command) {
  for(const auto* v:{&command.q_target,&command.dq_target,&command.tau_ff,&command.kp,&command.kd})
    if(v->size()!=joint_count_)throw std::invalid_argument("ZMQ command joint layout mismatch");
  auto& bytes = command_bytes_;
  std::size_t offset = 0;
  append(bytes, offset, static_cast<std::uint32_t>(joint_count_));
  for (const Joints* values : {&command.q_target, &command.dq_target,
                                &command.tau_ff, &command.kp, &command.kd}) {
    for (float value : *values) {
      if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite WBC command");
      append(bytes, offset, value);
    }
  }
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  append(bytes, offset, static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count()));
  append(bytes, offset, ++sequence_);
  const int sent = zmq_send(command_socket_, bytes.data(), offset, ZMQ_DONTWAIT);
  if (sent < 0 && zmq_errno() != EAGAIN) {
    throw std::runtime_error("ZMQ command send: " + std::string(zmq_strerror(zmq_errno())));
  }
}

}  // namespace wbc
