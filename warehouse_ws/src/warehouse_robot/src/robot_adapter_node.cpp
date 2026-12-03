// Robot navigation adapter.
//
// Serves the NavigateEdge action for one robot, follows the waypoint using
// odometry, and publishes velocity through the command gate. It is the only
// publisher on the robot's cmd_vel topic, so stop arbitration happens in one
// place. Stop state is obeyed locally: the gate does not wait for the
// orchestrator to finish cancelling a goal.
//
// NOTE: written against ROS 2 Jazzy APIs; it has not been built in the
// environment where this repository was authored (no ROS installation there).
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "warehouse_interfaces/action/navigate_edge.hpp"
#include "warehouse_interfaces/msg/stop_state.hpp"
#include "warehouse_robot/command_gate.hpp"
#include "warehouse_robot/waypoint_follower.hpp"

namespace warehouse_robot
{

class RobotAdapter : public rclcpp::Node
{
public:
  using NavigateEdge = warehouse_interfaces::action::NavigateEdge;
  using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateEdge>;
  using StopState = warehouse_interfaces::msg::StopState;

  RobotAdapter()
  : Node("robot_adapter")
  {
    robot_id_ = declare_parameter<std::string>("robot_id", "r1");
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0);
    GateLimits limits;
    limits.max_linear = declare_parameter<double>("max_speed_mps", 1.0);
    limits.max_angular = declare_parameter<double>("max_yaw_rate_rps", 1.5);
    limits.max_linear_accel = declare_parameter<double>("accel_mps2", 1.0);
    limits.max_linear_decel = declare_parameter<double>("decel_mps2", 1.0);
    gate_ = CommandGate(limits);
    FollowerParams params;
    params.max_linear = limits.max_linear;
    params.max_angular = limits.max_angular;
    params.decel = limits.max_linear_decel;
    params.position_tolerance = declare_parameter<double>("position_tolerance_m", 0.05);
    follower_ = WaypointFollower(params);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", rclcpp::QoS(1));
    // Sensor-style QoS: bounded history, tolerate drops, never build a backlog.
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(),
      std::bind(&RobotAdapter::on_odom, this, std::placeholders::_1));
    // Latest stop state is latched for late joiners; epoch guards freshness.
    stop_sub_ = create_subscription<StopState>(
      "/warehouse/stop_state", rclcpp::QoS(10).reliable().transient_local(),
      std::bind(&RobotAdapter::on_stop, this, std::placeholders::_1));

    server_ = rclcpp_action::create_server<NavigateEdge>(
      this, "navigate_edge",
      std::bind(&RobotAdapter::on_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&RobotAdapter::on_cancel, this, std::placeholders::_1),
      std::bind(&RobotAdapter::on_accepted, this, std::placeholders::_1));

    const auto period = rclcpp::Duration::from_seconds(1.0 / control_rate_hz_);
    // Node clock: follows /clock when use_sim_time is true.
    timer_ = rclcpp::create_timer(
      this, get_clock(), period, std::bind(&RobotAdapter::control, this));
  }

private:
  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & q = msg->pose.pose.orientation;
    pose_.x = msg->pose.pose.position.x;
    pose_.y = msg->pose.pose.position.y;
    pose_.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    speed_ = msg->twist.twist.linear.x;
    yaw_rate_ = msg->twist.twist.angular.z;
    have_odom_ = true;
    gate_.note_odometry(rclcpp::Time(msg->header.stamp).nanoseconds());
  }

  void on_stop(const StopState::SharedPtr msg)
  {
    if (msg->scope != "all" && msg->scope != robot_id_) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (msg->state == StopState::LATCHED) {
      gate_.assert_stop(msg->stop_epoch, msg->reason);
    } else if (msg->state == StopState::CLEARED_PENDING_RESUME) {
      gate_.clear_stop(msg->stop_epoch);
    } else if (msg->state == StopState::CLEAR) {
      if (!gate_.resume(msg->stop_epoch, speed_) && gate_.state() != GateState::kEnabled) {
        RCLCPP_WARN(get_logger(), "resume for stop epoch %u refused", msg->stop_epoch);
      }
    }
  }

  rclcpp_action::GoalResponse on_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateEdge::Goal> goal)
  {
    if (!std::isfinite(goal->x_m) || !std::isfinite(goal->y_m)) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_odom_) {return rclcpp_action::GoalResponse::REJECT;}
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse on_cancel(const std::shared_ptr<GoalHandle>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void on_accepted(const std::shared_ptr<GoalHandle> handle)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_) {
      finish(NavigateEdge::Result::ABORTED, "PREEMPTED");
    }
    active_ = handle;
    const auto goal = handle->get_goal();
    follower_.set_goal(goal->x_m, goal->y_m, now().nanoseconds());
  }

  // Must be called with mutex_ held.
  void finish(uint8_t status, const std::string & reason)
  {
    if (!active_) {return;}
    auto result = std::make_shared<NavigateEdge::Result>();
    const auto goal = active_->get_goal();
    result->status = status;
    result->reason = reason;
    result->goal_id = goal->goal_id;
    result->generation = goal->generation;
    result->run_epoch = goal->run_epoch;
    if (status == NavigateEdge::Result::SUCCEEDED) {
      active_->succeed(result);
    } else if (status == NavigateEdge::Result::CANCELED) {
      active_->canceled(result);
    } else {
      active_->abort(result);
    }
    active_.reset();
    follower_.cancel();
  }

  void control()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t now_ns = now().nanoseconds();
    Twist2D request{0.0, 0.0};
    if (active_) {
      if (active_->is_canceling()) {
        // Report cancellation only once the robot is observed at rest.
        if (std::abs(speed_) < 0.02 && std::abs(yaw_rate_) < 0.05) {
          finish(NavigateEdge::Result::CANCELED, "CANCEL_REQUESTED");
        }
      } else {
        request = follower_.update(pose_, speed_, yaw_rate_, now_ns, !gate_.inhibited());
        if (follower_.status() == FollowStatus::kSucceeded) {
          finish(NavigateEdge::Result::SUCCEEDED, "");
        } else if (follower_.status() == FollowStatus::kStalled) {
          finish(NavigateEdge::Result::ABORTED, "STALLED");
        } else {
          auto feedback = std::make_shared<NavigateEdge::Feedback>();
          feedback->distance_remaining_m = follower_.distance_remaining();
          feedback->speed_mps = speed_;
          active_->publish_feedback(feedback);
        }
      }
    }
    gate_.request(request, now_ns);
    const Twist2D out = gate_.output(now_ns, 1.0 / control_rate_hz_);
    geometry_msgs::msg::Twist msg;
    msg.linear.x = out.linear;
    msg.angular.z = out.angular;
    cmd_pub_->publish(msg);
  }

  std::string robot_id_;
  double control_rate_hz_{50.0};
  std::mutex mutex_;
  CommandGate gate_;
  WaypointFollower follower_;
  Pose2D pose_;
  double speed_{0.0};
  double yaw_rate_{0.0};
  bool have_odom_{false};
  std::shared_ptr<GoalHandle> active_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<StopState>::SharedPtr stop_sub_;
  rclcpp_action::Server<NavigateEdge>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace warehouse_robot

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<warehouse_robot::RobotAdapter>());
  rclcpp::shutdown();
  return 0;
}
