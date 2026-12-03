// Tests for the ROS-free robot core. Builds with gtest under ament, or as a
// plain executable with -DWAREHOUSE_STANDALONE (no dependencies).
#include <cmath>
#include <cstdint>

#include "warehouse_robot/command_gate.hpp"
#include "warehouse_robot/waypoint_follower.hpp"

#ifdef WAREHOUSE_STANDALONE
#include <cstdio>
#include <functional>
#include <vector>
static int g_failures = 0;
struct Case { const char * name; std::function<void()> body; };
static std::vector<Case> & cases() {static std::vector<Case> c; return c;}
struct Reg { Reg(const char * n, std::function<void()> b) {cases().push_back({n, b});} };
#define TEST(suite, name) \
  static void suite##_##name(); \
  static Reg reg_##suite##_##name(#suite "." #name, suite##_##name); \
  static void suite##_##name()
#define EXPECT_TRUE(c) \
  do {if (!(c)) {++g_failures; std::printf("  FAIL %s:%d %s\n", __FILE__, __LINE__, #c);}} while (0)
#define EXPECT_FALSE(c) EXPECT_TRUE(!(c))
#define EXPECT_NEAR(a, b, tol) EXPECT_TRUE(std::abs((a) - (b)) <= (tol))
#define EXPECT_EQ(a, b) EXPECT_TRUE((a) == (b))
#else
#include <gtest/gtest.h>
#endif

using namespace warehouse_robot;  // NOLINT

static const int64_t kMs = 1000000;

TEST(Kinematics, WheelSpeedsFromReferenceExample)
{
  // r = 0.10 m, b = 0.50 m, v = 0.60 m/s, w = 0.40 rad/s -> 7 and 5 rad/s
  const WheelSpeeds s = inverse_kinematics(0.60, 0.40, 0.10, 0.50);
  EXPECT_NEAR(s.right, 7.0, 1e-9);
  EXPECT_NEAR(s.left, 5.0, 1e-9);
  const Twist2D t = forward_kinematics(s, 0.10, 0.50);
  EXPECT_NEAR(t.linear, 0.60, 1e-9);
  EXPECT_NEAR(t.angular, 0.40, 1e-9);
}

TEST(Kinematics, StoppingDistanceAndAngleWrap)
{
  EXPECT_NEAR(stopping_distance(1.0, 0.20, 0.50), 1.20, 1e-9);
  EXPECT_NEAR(wrap_angle(3.5 * M_PI), -0.5 * M_PI, 1e-9);
  EXPECT_NEAR(wrap_angle(-M_PI - 0.1), M_PI - 0.1, 1e-9);
}

TEST(Gate, StopWinsOverNavigation)
{
  CommandGate gate;
  int64_t now = 0;
  for (int i = 0; i < 20; ++i) {  // ramp to cruise
    now += 100 * kMs;
    gate.note_odometry(now);
    gate.request({1.0, 0.2}, now);
    gate.output(now, 0.1);
  }
  EXPECT_NEAR(gate.effective().linear, 1.0, 1e-9);
  gate.assert_stop(1, "TEST");
  double travelled = 0.0;
  for (int i = 0; i < 20; ++i) {  // controller keeps asking for motion
    now += 100 * kMs;
    gate.note_odometry(now);
    gate.request({1.0, 0.2}, now);
    const Twist2D out = gate.output(now, 0.1);
    travelled += out.linear * 0.1;
    EXPECT_NEAR(out.angular, 0.0, 1e-12);
  }
  EXPECT_TRUE(gate.inhibited());
  EXPECT_NEAR(gate.effective().linear, 0.0, 1e-9);
  EXPECT_NEAR(gate.requested().linear, 1.0, 1e-9);  // requested and effective differ
  EXPECT_TRUE(travelled < stopping_distance(1.0, 0.0, 1.0) + 0.05);
}

TEST(Gate, ClearDoesNotResume)
{
  CommandGate gate;
  gate.assert_stop(3, "TEST");
  EXPECT_FALSE(gate.resume(3, 0.0));           // cause still active
  gate.clear_stop(2);                          // stale epoch: ignored
  EXPECT_TRUE(gate.state() == GateState::kLatched);
  gate.clear_stop(3);
  EXPECT_TRUE(gate.state() == GateState::kClearedPendingResume);
  gate.note_odometry(100 * kMs);
  gate.request({1.0, 0.0}, 100 * kMs);
  EXPECT_NEAR(gate.output(100 * kMs, 0.1).linear, 0.0, 1e-12);  // still inhibited
  EXPECT_FALSE(gate.resume(2, 0.0));           // wrong epoch
  EXPECT_FALSE(gate.resume(3, 0.4));           // robot not at rest
  EXPECT_TRUE(gate.resume(3, 0.0));
  EXPECT_TRUE(gate.output(100 * kMs, 0.1).linear > 0.0);
}

TEST(Gate, OlderAssertIsIgnoredAndNewerRelatches)
{
  CommandGate gate;
  gate.assert_stop(5, "A");
  gate.clear_stop(5);
  EXPECT_TRUE(gate.resume(5, 0.0));
  gate.assert_stop(4, "late message from before");
  EXPECT_TRUE(gate.state() == GateState::kEnabled);
  gate.assert_stop(6, "B");
  EXPECT_TRUE(gate.state() == GateState::kLatched);
  EXPECT_EQ(gate.epoch(), 6u);
}

TEST(Gate, StaleInputsMeanZero)
{
  CommandGate gate;
  gate.note_odometry(0);
  gate.request({0.5, 0.0}, 0);
  EXPECT_TRUE(gate.output(100 * kMs, 0.1).linear > 0.0);
  // command stream stops: expire it instead of replaying the last value
  gate.note_odometry(900 * kMs);
  Twist2D out{};
  for (int i = 0; i < 10; ++i) {out = gate.output(900 * kMs, 0.1);}
  EXPECT_NEAR(out.linear, 0.0, 1e-9);
  // commands are fresh but odometry is not
  gate.request({0.5, 0.0}, 2000 * kMs);
  for (int i = 0; i < 10; ++i) {out = gate.output(2000 * kMs, 0.1);}
  EXPECT_NEAR(out.linear, 0.0, 1e-9);
  EXPECT_TRUE(gate.inhibited());
}

TEST(Gate, ClampsToLimits)
{
  GateLimits limits;
  limits.max_linear = 0.5;
  limits.max_angular = 0.3;
  limits.max_linear_accel = 100.0;
  CommandGate gate(limits);
  gate.note_odometry(0);
  gate.request({9.0, -9.0}, 0);
  const Twist2D out = gate.output(0, 0.1);
  EXPECT_NEAR(out.linear, 0.5, 1e-9);
  EXPECT_NEAR(out.angular, -0.3, 1e-9);
}

// Integrate the follower against an ideal unicycle.
static FollowStatus drive(WaypointFollower & f, Pose2D & pose, double seconds,
  bool blocked = false, double * peak = nullptr)
{
  const double dt = 0.02;
  double v = 0.0, w = 0.0;
  int64_t now = 0;
  for (int i = 0; i < static_cast<int>(seconds / dt); ++i) {
    now += static_cast<int64_t>(dt * 1e9);
    const Twist2D cmd = f.update(pose, v, w, now);
    if (f.status() != FollowStatus::kActive) {break;}
    const double target = blocked ? 0.0 : cmd.linear;
    v += std::max(-1.0 * dt, std::min(1.0 * dt, target - v));
    w = blocked ? 0.0 : cmd.angular;
    pose.yaw = wrap_angle(pose.yaw + w * dt);
    pose.x += v * std::cos(pose.yaw) * dt;
    pose.y += v * std::sin(pose.yaw) * dt;
    if (peak && v > *peak) {*peak = v;}
  }
  return f.status();
}

TEST(Follower, TurnsThenDrivesAndSettles)
{
  WaypointFollower f;
  Pose2D pose{0.0, 0.0, 0.0};
  f.set_goal(0.0, 3.0, 0);  // straight "north": needs a 90 degree turn first
  const Twist2D first = f.update(pose, 0.0, 0.0, 1);
  EXPECT_NEAR(first.linear, 0.0, 1e-12);
  EXPECT_TRUE(first.angular > 0.0);
  double peak = 0.0;
  EXPECT_TRUE(drive(f, pose, 30.0, false, &peak) == FollowStatus::kSucceeded);
  EXPECT_NEAR(pose.x, 0.0, 0.06);
  EXPECT_NEAR(pose.y, 3.0, 0.06);
  EXPECT_TRUE(peak <= 1.0 + 1e-9);
}

TEST(Follower, NoArrivalWhileStillMoving)
{
  WaypointFollower f;
  f.set_goal(1.0, 0.0, 0);
  const Pose2D at_goal{1.0, 0.0, 0.0};
  f.update(at_goal, 0.4, 0.0, 1);  // inside position tolerance but moving
  EXPECT_TRUE(f.status() == FollowStatus::kActive);
  f.update(at_goal, 0.0, 0.0, 2);
  EXPECT_TRUE(f.status() == FollowStatus::kSucceeded);
}

TEST(Follower, DetectsStallButNotWhileGated)
{
  WaypointFollower f;
  Pose2D pose{0.0, 0.0, 0.0};
  f.set_goal(5.0, 0.0, 0);
  EXPECT_TRUE(drive(f, pose, 10.0, true) == FollowStatus::kStalled);

  WaypointFollower g;
  g.set_goal(5.0, 0.0, 0);
  int64_t now = 0;
  for (int i = 0; i < 500; ++i) {  // 10 s with motion inhibited by the gate
    now += 20 * kMs;
    g.update(pose, 0.0, 0.0, now, false);
  }
  EXPECT_TRUE(g.status() == FollowStatus::kActive);
}

#ifdef WAREHOUSE_STANDALONE
int main()
{
  for (const Case & c : cases()) {
    const int before = g_failures;
    c.body();
    std::printf("%s %s\n", g_failures == before ? "ok  " : "FAIL", c.name);
  }
  std::printf("%zu tests, %d failed checks\n", cases().size(), g_failures);
  return g_failures == 0 ? 0 : 1;
}
#endif
