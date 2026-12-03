// Command gate: the only effective publisher to the drive plugin.
//
// Stop wins over navigation. While a stop is latched, or while the inputs the
// controller depends on are stale, the gate emits zero no matter what the
// goal controller requests. Clearing the stop cause does not re-enable
// motion: an explicit resume with a newer epoch is required.
//
// This is control logic exercised in simulation. It is not a safety function
// and makes no claim about a physical emergency stop.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace warehouse_robot
{

struct Twist2D
{
  double linear{0.0};   // m/s
  double angular{0.0};  // rad/s
};

enum class GateState { kEnabled, kLatched, kClearedPendingResume };

struct GateLimits
{
  double max_linear{1.0};        // m/s
  double max_angular{1.5};       // rad/s
  double max_linear_accel{1.0};  // m/s^2
  double max_linear_decel{1.0};  // m/s^2, used when stopping
  int64_t command_timeout_ns{300000000};  // stale command => zero
  int64_t odom_timeout_ns{500000000};     // stale odometry => zero
};

class CommandGate
{
public:
  explicit CommandGate(const GateLimits & limits = GateLimits()) : limits_(limits) {}

  // Latch. A repeated assert with an older epoch is ignored.
  void assert_stop(uint32_t epoch, const std::string & reason)
  {
    if (epoch < epoch_) {return;}
    epoch_ = epoch;
    reason_ = reason;
    state_ = GateState::kLatched;
  }

  // The cause is gone, but motion stays inhibited until resume().
  void clear_stop(uint32_t epoch)
  {
    if (epoch == epoch_ && state_ == GateState::kLatched) {
      state_ = GateState::kClearedPendingResume;
    }
  }

  // Returns false (and stays inhibited) unless the stop was cleared first,
  // the epoch matches and the robot is observed at rest.
  bool resume(uint32_t epoch, double measured_speed, double rest_tolerance = 0.02)
  {
    if (state_ != GateState::kClearedPendingResume || epoch != epoch_) {return false;}
    if (std::abs(measured_speed) >= rest_tolerance) {return false;}
    state_ = GateState::kEnabled;
    reason_.clear();
    return true;
  }

  void note_odometry(int64_t stamp_ns) {last_odom_ns_ = stamp_ns;}

  void request(const Twist2D & cmd, int64_t stamp_ns)
  {
    requested_ = cmd;
    last_request_ns_ = stamp_ns;
  }

  // Effective command for this control period.
  Twist2D output(int64_t now_ns, double dt_s)
  {
    Twist2D target{0.0, 0.0};
    const bool fresh_cmd = last_request_ns_ >= 0 &&
      now_ns - last_request_ns_ <= limits_.command_timeout_ns;
    const bool fresh_odom = last_odom_ns_ >= 0 &&
      now_ns - last_odom_ns_ <= limits_.odom_timeout_ns;
    inhibited_ = state_ != GateState::kEnabled || !fresh_cmd || !fresh_odom;
    if (!inhibited_) {
      target.linear = std::clamp(requested_.linear, -limits_.max_linear, limits_.max_linear);
      target.angular = std::clamp(requested_.angular, -limits_.max_angular, limits_.max_angular);
    }
    // Rate-limit the linear command; braking uses the stop deceleration.
    const double up = limits_.max_linear_accel * dt_s;
    const double down = limits_.max_linear_decel * dt_s;
    const double delta = target.linear - effective_.linear;
    const bool braking = std::abs(target.linear) < std::abs(effective_.linear);
    const double step = braking ? down : up;
    effective_.linear += std::clamp(delta, -step, step);
    effective_.angular = inhibited_ ? 0.0 : target.angular;
    return effective_;
  }

  GateState state() const {return state_;}
  bool inhibited() const {return inhibited_;}
  uint32_t epoch() const {return epoch_;}
  const std::string & reason() const {return reason_;}
  Twist2D requested() const {return requested_;}
  Twist2D effective() const {return effective_;}

private:
  GateLimits limits_;
  GateState state_{GateState::kEnabled};
  uint32_t epoch_{0};
  std::string reason_;
  Twist2D requested_;
  Twist2D effective_;
  int64_t last_request_ns_{-1};
  int64_t last_odom_ns_{-1};
  bool inhibited_{true};
};

}  // namespace warehouse_robot
