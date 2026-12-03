// Differential-drive kinematics and a minimal waypoint follower.
//
// The follower turns in place to face the waypoint, drives with a braking
// speed profile, and reports arrival only when position and measured speed
// are both inside tolerance. It also watches for lack of progress so a goal
// that cannot advance ends as a stall instead of running forever.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "warehouse_robot/command_gate.hpp"

namespace warehouse_robot
{

inline double wrap_angle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

struct WheelSpeeds
{
  double right{0.0};  // rad/s
  double left{0.0};   // rad/s
};

// Ideal no-slip model: v = r (wR + wL) / 2, w = r (wR - wL) / b.
inline WheelSpeeds inverse_kinematics(double v, double w, double wheel_radius, double track_width)
{
  return {(v + track_width * w / 2.0) / wheel_radius, (v - track_width * w / 2.0) / wheel_radius};
}

inline Twist2D forward_kinematics(const WheelSpeeds & s, double wheel_radius, double track_width)
{
  return {wheel_radius * (s.right + s.left) / 2.0, wheel_radius * (s.right - s.left) / track_width};
}

// d = v t_r + v^2 / (2 a): a worked model for the simulated robot only.
inline double stopping_distance(double v, double reaction_s, double decel)
{
  return v * reaction_s + v * v / (2.0 * decel);
}

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct FollowerParams
{
  double max_linear{1.0};          // m/s
  double max_angular{1.5};         // rad/s
  double decel{1.0};               // m/s^2
  double heading_gain{2.5};        // rad/s per rad
  double align_tolerance{0.08};    // rad: turn in place above this
  double position_tolerance{0.05}; // m
  double rest_speed{0.02};         // m/s
  double rest_yaw_rate{0.05};      // rad/s
  double stall_distance{0.05};     // m of progress required ...
  double stall_yaw{0.05};          // ... or rad of rotation ...
  int64_t stall_window_ns{3000000000};  // ... within this window
};

enum class FollowStatus { kIdle, kActive, kSucceeded, kStalled };

class WaypointFollower
{
public:
  explicit WaypointFollower(const FollowerParams & p = FollowerParams()) : p_(p) {}

  void set_goal(double x, double y, int64_t now_ns)
  {
    gx_ = x;
    gy_ = y;
    status_ = FollowStatus::kActive;
    progress_ns_ = now_ns;
    have_progress_pose_ = false;
  }

  void cancel() {status_ = FollowStatus::kIdle;}

  FollowStatus status() const {return status_;}
  double distance_remaining() const {return remaining_;}

  // `motion_allowed` is false while the gate inhibits motion, so a latched
  // stop is not misread as a stall.
  Twist2D update(const Pose2D & pose, double speed, double yaw_rate, int64_t now_ns,
    bool motion_allowed = true)
  {
    if (status_ != FollowStatus::kActive) {return {0.0, 0.0};}
    const double dx = gx_ - pose.x;
    const double dy = gy_ - pose.y;
    remaining_ = std::hypot(dx, dy);

    if (remaining_ <= p_.position_tolerance) {
      if (std::abs(speed) < p_.rest_speed && std::abs(yaw_rate) < p_.rest_yaw_rate) {
        status_ = FollowStatus::kSucceeded;
      }
      return {0.0, 0.0};
    }

    if (!motion_allowed || !have_progress_pose_) {
      mark_progress(pose, now_ns);
    } else if (std::hypot(pose.x - px_, pose.y - py_) > p_.stall_distance ||
      std::abs(wrap_angle(pose.yaw - pyaw_)) > p_.stall_yaw)
    {
      mark_progress(pose, now_ns);
    } else if (now_ns - progress_ns_ > p_.stall_window_ns) {
      status_ = FollowStatus::kStalled;
      return {0.0, 0.0};
    }

    const double error = wrap_angle(std::atan2(dy, dx) - pose.yaw);
    Twist2D cmd;
    cmd.angular = std::clamp(p_.heading_gain * error, -p_.max_angular, p_.max_angular);
    if (std::abs(error) > p_.align_tolerance) {
      cmd.linear = 0.0;  // pure rotation first
    } else {
      cmd.linear = std::min(p_.max_linear, std::sqrt(2.0 * p_.decel * remaining_));
    }
    return cmd;
  }

private:
  void mark_progress(const Pose2D & pose, int64_t now_ns)
  {
    px_ = pose.x;
    py_ = pose.y;
    pyaw_ = pose.yaw;
    progress_ns_ = now_ns;
    have_progress_pose_ = true;
  }

  FollowerParams p_;
  FollowStatus status_{FollowStatus::kIdle};
  double gx_{0.0}, gy_{0.0}, remaining_{0.0};
  double px_{0.0}, py_{0.0}, pyaw_{0.0};
  int64_t progress_ns_{0};
  bool have_progress_pose_{false};
};

}  // namespace warehouse_robot
