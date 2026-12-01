// Standalone read-only AimRT subscriber. stdout is the SSH display stream.
#include "aimrt_module_cpp_interface/core.h"
#include "robot_io/a3_layout_extra.hpp"
#include "core/aimrt_core.h"
#include "aimrt_module_ros2_interface/channel/ros2_channel.h"
#include "joint_msgs/msg/joint_state.hpp"
#include "robot_io/layouts.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <span>
#include <sstream>
#include <thread>
#include <unistd.h>
#include <poll.h>

using namespace std::chrono;
using JointState = joint_msgs::msg::JointState;
namespace {
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
struct Group {
  std::span<const std::string> names;
  std::array<double, 14> radians{};
  int64_t stamp = 0;
};

class Feedback {
 public:
  void subscribe(aimrt::channel::ChannelHandleRef channel) {
    const std::array<std::string,4> topics{"waist", "leg", "arm", "neck"};
    for (size_t i = 0; i < groups_.size(); ++i) {
      auto sub = channel.GetSubscriber("/body_drive/" + topics[i] + "_joint_state");
      if (!aimrt::channel::Subscribe<JointState>(sub, [this, i](const std::shared_ptr<const JointState>& msg) {
        if (msg) update(i, *msg);
      })) throw std::runtime_error("could not subscribe to " + topics[i]);
    }
  }

  void print_frame() {
    const auto now = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
    auto groups = snapshot();
    int64_t lo = groups.front().stamp, hi = lo;
    for (const auto& g : groups) {
      lo = std::min(lo, g.stamp);
      hi = std::max(hi, g.stamp);
    }
    if (hi-lo > 20000000 || now-lo > 150000000 || hi-now > 30000000 || lo <= last_) return;
    last_ = lo;
    std::ostringstream line;
    line << std::setprecision(17) << "{\"source\":\"body_drive\",\"sync_complete\":true,"
         << "\"source_timestamp_s\":" << lo / 1.e9 << ",\"source_timestamp_ns\":" << lo
         << ",\"group_skew_ms\":" << (hi-lo)/1.e6 << ",\"q\":{";
    bool first = true;
    for (const auto& g : groups) {
      for (size_t i=0; i<g.names.size(); ++i) {
        if (!first) line << ',';
        first=false;
        line << '"' << g.names[i] << "\":" << g.radians[i];
      }
    }
    std::cout << line.str() << "}}" << std::endl;
  }

 private:
  std::array<Group,4> snapshot() {
    std::lock_guard lock(mutex_);
    return groups_;
  }
  void update(size_t index, const JointState& msg) {
    std::lock_guard lock(mutex_);
    auto& group = groups_[index];
    if (msg.joints.size() != group.names.size()) return;
    const auto stamp = int64_t(msg.header.stamp.sec)*1000000000 + msg.header.stamp.nanosec;
    if (stamp <= group.stamp) return;
    std::array<double,14> values;
    unsigned mask = 0;
    for (const auto& joint : msg.joints) {
      const auto it = std::find(group.names.begin(), group.names.end(), joint.name);
      if (it == group.names.end() || !std::isfinite(joint.position)) return;
      const size_t slot = it-group.names.begin();
      if (mask & (1u<<slot)) return;
      mask |= 1u<<slot;
      values[slot] = joint.position;
    }
    std::copy_n(values.begin(),group.names.size(),group.radians.begin());
    group.stamp = stamp;
  }
  std::mutex mutex_;
  std::array<Group,4> groups_{{{robot_io::kA3WaistJointNames},{robot_io::kA3LegJointNames},
                               {robot_io::kA3ArmJointNames},{robot_io::kA3NeckJointNames}}};
  int64_t last_ = 0;
};
}

int main() {
  std::signal(SIGTERM, stop);
  std::signal(SIGINT, stop);
  std::signal(SIGHUP, stop);
  std::signal(SIGPIPE, stop);
  try {
    Feedback feedback;
    aimrt::runtime::core::AimRTCore core;
    aimrt::runtime::core::AimRTCore::Options options;
    options.cfg_file_path = "./feedback.yaml";
    core.Initialize(options);
    auto module = aimrt::CoreRef(core.GetModuleManager().CreateModule("HopeDisplayFeedback"));
    feedback.subscribe(module.GetChannelHandle());
    auto done = core.AsyncStart();
    // The SSH client holds stdin open. EOF also stops an idle reader with no feedback.
    pollfd input{STDIN_FILENO, POLLIN, 0};
    while (running && std::cout.good() && poll(&input,1,0)==0) {
      feedback.print_frame();
      std::this_thread::sleep_for(milliseconds(20));
    }
    core.Shutdown();
    done.get();
  } catch (const std::exception& e) {
    std::cerr << "display feedback: " << e.what() << '\n';
    return 1;
  }
}
