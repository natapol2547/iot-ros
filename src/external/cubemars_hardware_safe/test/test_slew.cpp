// Unit tests of the position target slew (include/cubemars_hardware_safe/slew.hpp). The
// end-to-end tests in iot_robot_drivers/test/test_cubemars_hardware_safe.py check the
// same limits on the CAN frames the plugin sends.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "cubemars_hardware_safe/slew.hpp"

using cubemars_hardware_safe::kBrakingShare;
using cubemars_hardware_safe::slew_to_stop;
using cubemars_hardware_safe::slew_toward;
using cubemars_hardware_safe::SlewState;

namespace
{
// The gizmo's limits: URDF velocity limit and max_acceleration in iot_robot.urdf.xacro
constexpr double kVelocity = 0.6;
constexpr double kAcceleration = 3.0;
// 50 Hz controller manager
constexpr double kDt = 0.02;
// Room for rounding in comparisons that are exact in real arithmetic. Whether the
// compiler fuses a multiply and an add (FMA, the default for GCC on aarch64) changes the
// last bit of some results, so no assertion relies on it
constexpr double kEps = 1e-9;

// Time a continuous trapezoidal (or, for short moves, triangular) profile needs that
// accelerates at the limit and brakes at kBrakingShare of it, as slew_toward plans
double trapezoid_time(double distance)
{
  const double braking = kBrakingShare * kAcceleration;
  const double ramps = kVelocity * kVelocity / (2.0 * kAcceleration) +
    kVelocity * kVelocity / (2.0 * braking);
  if (distance >= ramps) {
    return distance / kVelocity + kVelocity / (2.0 * kAcceleration) + kVelocity /
           (2.0 * braking);
  }
  const double peak = std::sqrt(2.0 * distance * kAcceleration * braking /
      (kAcceleration + braking));
  return peak / kAcceleration + peak / braking;
}

// Overshoot of a move from state to a goal that stands still, with the period of each
// call from dt_of(call). Fails the test if a limit is broken or the target does not
// settle on the goal at rest; returns how far it passed the goal (0 if it never did).
template<typename Period>
double overshoot_of_move(SlewState state, double goal, Period dt_of)
{
  const double direction = goal > state.position ? 1.0 : -1.0;
  double overshoot = 0.0;
  for (int call = 0; call < 1000; ++call) {
    const double dt = dt_of(call);
    const SlewState next = slew_toward(state, goal, kVelocity, kAcceleration, dt);
    EXPECT_LE(std::abs(next.velocity), kVelocity + kEps) << "call " << call;
    EXPECT_LE(std::abs(next.velocity - state.velocity), kAcceleration * dt + kEps)
      << "call " << call;
    overshoot = std::max(overshoot, (next.position - goal) * direction);
    state = next;
    if (state.position == goal && state.velocity == 0.0) {
      return overshoot;
    }
  }
  ADD_FAILURE() << "did not settle on " << goal;
  return overshoot;
}

// Steps from state until it lands on goal; fails the test after max_steps
int steps_to_goal(SlewState & state, double goal, int max_steps = 1000)
{
  for (int step = 1; step <= max_steps; ++step) {
    state = slew_toward(state, goal, kVelocity, kAcceleration, kDt);
    if (state.position == goal) {
      return step;
    }
  }
  ADD_FAILURE() << "did not reach " << goal << " within " << max_steps << " steps";
  return max_steps;
}
}  // namespace

TEST(SlewToward, VelocityOnlyEqualsTheOriginalStepRule)
{
  // The rule the plugin used before the acceleration limit existed
  std::mt19937 random(7);
  std::uniform_real_distribution<double> goals(-1.0, 1.0);
  std::uniform_real_distribution<double> periods(0.001, 0.05);
  for (const double acceleration : {0.0, -1.0}) {
    SlewState state{0.3, 0.0};
    double position = 0.3;
    double goal = 0.0;
    for (int i = 0; i < 5000; ++i) {
      if (i % 37 == 0) {
        goal = goals(random);
      }
      const double dt = periods(random);
      const double limit = kVelocity * dt;
      const double step = std::clamp(goal - position, -limit, limit);
      position += step;
      state = slew_toward(state, goal, kVelocity, acceleration, dt);
      ASSERT_EQ(state.position, position) << "call " << i;
      ASSERT_EQ(state.velocity, step / dt) << "call " << i;
    }
  }
}

TEST(SlewToward, KeepsBothLimitsOverRandomGoals)
{
  std::mt19937 random(11);
  std::uniform_real_distribution<double> goals(-1.0, 1.0);
  std::uniform_int_distribution<int> holds(1, 60);
  std::uniform_real_distribution<double> periods(0.005, 0.05);
  for (const bool late_cycles : {false, true}) {
    SlewState state{0.0, 0.0};
    double goal = 0.0;
    int hold = 0;
    for (int i = 0; i < 100000; ++i) {
      if (--hold <= 0) {
        goal = goals(random);
        hold = holds(random);
      }
      const double dt = late_cycles ? periods(random) : kDt;
      const SlewState next = slew_toward(state, goal, kVelocity, kAcceleration, dt);
      ASSERT_LE(std::abs(next.velocity), kVelocity + kEps) << "call " << i;
      ASSERT_LE(std::abs(next.velocity - state.velocity), kAcceleration * dt + kEps)
        << "call " << i;
      // The velocity is that of the step, so the limits hold for the positions sent
      ASSERT_NEAR((next.position - state.position) / dt, next.velocity, kEps) << "call " << i;
      state = next;
    }
  }
}

TEST(SlewToward, ReachesAGoalFromRestWithoutOvershootInTrapezoidalTime)
{
  for (const double goal : {0.785398, -0.5, 0.3, 0.05, -0.001}) {
    SlewState state{0.0, 0.0};
    double previous = 0.0;
    int steps = 0;
    while (state.position != goal && steps < 1000) {
      state = slew_toward(state, goal, kVelocity, kAcceleration, kDt);
      ++steps;
      // Every step heads for the goal and none passes it
      ASSERT_GE((state.position - previous) * goal, 0.0) << "goal " << goal;
      ASSERT_LE(std::abs(state.position), std::abs(goal) + kEps) << "goal " << goal;
      previous = state.position;
    }
    ASSERT_EQ(state.position, goal);
    EXPECT_NEAR(steps * kDt, trapezoid_time(std::abs(goal)), 2.0 * kDt) << "goal " << goal;
  }

  // The first steps from rest grow by a * dt^2 each, up to the velocity limit
  SlewState state{0.0, 0.0};
  for (int step = 1; step <= 15; ++step) {
    const double before = state.position;
    state = slew_toward(state, 1.0, kVelocity, kAcceleration, kDt);
    const double expected = std::min(step * kAcceleration * kDt, kVelocity) * kDt;
    EXPECT_NEAR(state.position - before, expected, kEps) << "step " << step;
  }
}

TEST(SlewToward, DeceleratesThroughZeroWhenTheGoalReverses)
{
  SlewState state{0.0, 0.0};
  for (int i = 0; i < 40; ++i) {
    state = slew_toward(state, 1.0, kVelocity, kAcceleration, kDt);
  }
  ASSERT_DOUBLE_EQ(state.velocity, kVelocity);
  const double reversed_at = state.position;

  std::vector<double> velocities{state.velocity};
  double furthest = state.position;
  while (state.velocity > -kVelocity + kEps) {
    state = slew_toward(state, -1.0, kVelocity, kAcceleration, kDt);
    velocities.push_back(state.velocity);
    furthest = std::max(furthest, state.position);
    ASSERT_LT(velocities.size(), 100u);
  }
  // Down by exactly a * dt every step: 0.6, 0.54, ..., 0, ..., -0.6 rad/s
  for (std::size_t i = 1; i < velocities.size(); ++i) {
    EXPECT_NEAR(velocities[i - 1] - velocities[i], kAcceleration * kDt, kEps) << "step " << i;
  }
  EXPECT_EQ(velocities.size(), 21u);
  // It went on forward while braking, by v^2 / (2 a) less the discrete steps
  EXPECT_NEAR(furthest - reversed_at, kVelocity * kVelocity / (2.0 * kAcceleration),
    kVelocity * kDt);

  steps_to_goal(state, -1.0);
  EXPECT_EQ(state.position, -1.0);
}

TEST(SlewToward, OvershootsAGoalThatJumpsTooCloseAheadAndComesBack)
{
  SlewState state{0.0, 0.0};
  for (int i = 0; i < 40; ++i) {
    state = slew_toward(state, 1.0, kVelocity, kAcceleration, kDt);
  }
  const double goal = state.position + 0.001;
  double furthest = state.position;
  for (int i = 0; i < 200 && !(state.position == goal && state.velocity == 0.0); ++i) {
    const SlewState next = slew_toward(state, goal, kVelocity, kAcceleration, kDt);
    ASSERT_LE(std::abs(next.velocity - state.velocity), kAcceleration * kDt + kEps);
    furthest = std::max(furthest, next.position);
    state = next;
  }
  EXPECT_GT(furthest, goal + 0.01);
  EXPECT_EQ(state.position, goal);
  EXPECT_EQ(state.velocity, 0.0);
}

TEST(SlewToward, SettlesOnTheGoalWithVelocityExactlyZero)
{
  for (const double goal : {0.7, -0.2, 1e-4}) {
    SlewState state{0.1, 0.0};
    steps_to_goal(state, goal);
    // The landing step is slower than the braking share of a * dt, so the next call stops
    // even if its period is a little shorter
    EXPECT_LE(std::abs(state.velocity), kBrakingShare * kAcceleration * kDt);
    for (int i = 0; i < 50; ++i) {
      state = slew_toward(state, goal, kVelocity, kAcceleration, kDt);
      ASSERT_EQ(state.position, goal) << "call " << i;
      ASSERT_EQ(state.velocity, 0.0) << "call " << i;
    }
  }
}

TEST(SlewToward, NeverPassesAStillGoalAtAConstantPeriod)
{
  std::mt19937 random(3);
  std::uniform_real_distribution<double> goals(-1.5, 1.5);
  for (const double dt : {0.005, 0.02, 0.033, 0.05}) {
    for (int i = 0; i < 2000; ++i) {
      const double goal = goals(random);
      ASSERT_LE(overshoot_of_move({0.0, 0.0}, goal, [dt](int) {return dt;}), kEps)
        << "goal " << goal << ", dt " << dt;
    }
  }
}

TEST(SlewToward, AbsorbsASlightlyLongerOrShorterCycle)
{
  // The controller manager passes the measured period, so the dt of consecutive calls
  // differs. One cycle 10 % off, anywhere in the move, stays within the braking headroom
  for (const double odd : {0.022, 0.021, 0.019, 0.018}) {
    for (int at = 0; at < 60; ++at) {
      const auto dt_of = [odd, at](int call) {return call == at ? odd : kDt;};
      ASSERT_LE(overshoot_of_move({0.0, 0.0}, 0.5, dt_of), kEps)
        << "a " << odd << " s cycle at call " << at;
    }
  }
}

TEST(SlewToward, PassesAStillGoalByLittleAfterAFarLongerCycle)
{
  // A cycle 2.5 times as long as the others late in the braking leaves the target above
  // the curve by more than the headroom. It then passes the goal by a fraction of a degree
  // and comes back, within both limits, to settle on the goal at rest
  double worst = 0.0;
  for (int at = 0; at < 60; ++at) {
    const auto dt_of = [at](int call) {return call == at ? 0.05 : kDt;};
    worst = std::max(worst, overshoot_of_move({0.0, 0.0}, 0.5, dt_of));
  }
  EXPECT_LT(worst, 0.005);
}

TEST(SlewToward, ZeroDtChangesNothing)
{
  const SlewState state{0.25, -0.4};
  for (const double dt : {0.0, -0.02}) {
    for (const double acceleration : {0.0, kAcceleration}) {
      const SlewState next = slew_toward(state, 1.0, kVelocity, acceleration, dt);
      EXPECT_EQ(next.position, state.position);
      EXPECT_EQ(next.velocity, state.velocity);
      const SlewState stopped = slew_to_stop(state, acceleration, dt);
      EXPECT_EQ(stopped.position, state.position);
      EXPECT_EQ(stopped.velocity, state.velocity);
    }
  }
}

TEST(SlewToStop, BrakesAtTheAccelerationLimit)
{
  SlewState state{0.0, kVelocity};
  double previous = state.velocity;
  int steps = 0;
  while (state.velocity != 0.0 && steps < 100) {
    state = slew_to_stop(state, kAcceleration, kDt);
    EXPECT_NEAR(previous - state.velocity, std::min(previous, kAcceleration * kDt), kEps);
    previous = state.velocity;
    ++steps;
  }
  // 0.6 / (3 * 0.02) = 10 steps, plus one for a rounding remainder
  EXPECT_GE(steps, 10);
  EXPECT_LE(steps, 11);
  const double stopped_at = state.position;
  EXPECT_NEAR(stopped_at, kVelocity * kVelocity / (2.0 * kAcceleration), kVelocity * kDt);
  state = slew_to_stop(state, kAcceleration, kDt);
  EXPECT_EQ(state.position, stopped_at);
  EXPECT_EQ(state.velocity, 0.0);

  // Without an acceleration limit it stops where it is
  const SlewState held = slew_to_stop({0.3, kVelocity}, 0.0, kDt);
  EXPECT_EQ(held.position, 0.3);
  EXPECT_EQ(held.velocity, 0.0);
}
