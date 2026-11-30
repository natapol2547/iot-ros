// Velocity- and acceleration-limited slew of a position target, for cubemars_hardware_safe.
//
// Servo position mode 4, which the upstream plugin sends for position commands, runs to
// each target at the motor's full speed and acceleration. The plugin therefore moves the
// target itself, a little every control cycle, so that the motor only ever follows a
// smooth path. A velocity limit alone still starts, stops and reverses the target within
// one cycle: at 50 Hz a reversal at 0.6 rad/s asks the motor for 60 rad/s^2, and its
// position loop pushes as hard as it can to follow. With an acceleration limit the target
// speeds up, brakes into the goal and turns round gradually.
//
// Pure functions of the previous target state, so they can be tested without hardware
// (test/test_slew.cpp).

#ifndef CUBEMARS_HARDWARE_SAFE__SLEW_HPP_
#define CUBEMARS_HARDWARE_SAFE__SLEW_HPP_

#include <algorithm>
#include <cmath>

namespace cubemars_hardware_safe
{
// A position target and the velocity of its last step (the position change divided by
// the step's dt). Keeping the step velocity, rather than a velocity at the end of the
// step, makes the limits hold for exactly what the motor receives: consecutive position
// targets.
struct SlewState
{
  double position;
  double velocity;
};

// Share of max_acceleration that slew_toward plans its braking with. The rest is headroom
// for a target that lies slightly above the braking curve. The controller manager passes
// the measured period, and a cycle longer than the one before leaves the target a little
// faster than the curve allows at its new distance; rounding can do the same by a few ulp.
// With braking planned at the full limit, such a target could only follow the curve from
// above, pass the goal and come back. With the headroom it gets back onto the curve within
// a cycle or a few, and still lands on the goal. The cost is a braking phase about 10 %
// longer than the limit itself would need.
constexpr double kBrakingShare = 0.9;

// Highest speed at which a step may still head for a goal `distance` away, when the
// velocity may change by at most max_acceleration * dt per step of dt and the target must
// stop exactly on the goal. Requires distance >= 0, max_acceleration > 0 and dt > 0.
//
// The continuous braking curve sqrt(2 a d) is too fast for discrete steps: close to the
// goal its step overshoots, and stopping on the goal instead takes a velocity change of up
// to 2 a dt in one step. Counted in steps: from a speed of m (in units of a * dt), braking
// takes the speeds m - 1, m - 2, ... and covers D(m) = sum of max(0, m - j) over j >= 1
// (in units of a * dt^2). A step at speed m from a distance E may still stop in time if
// E - m >= D(m), that is E >= (n + 1) (m - n / 2) with n = floor(m). Solved for m: n is
// the largest integer with n (n + 1) / 2 <= E, and m = E / (n + 1) + n / 2. Below one
// unit (n = 0) the speed is exactly distance / dt, a step that lands on the goal. At a
// constant dt, braking along this curve gives the speeds m, m - 1, m - 2, ..., and so
// also ends with such a landing step. The curve only holds for the dt it was computed
// with, which is why slew_toward plans it with kBrakingShare of the limit.
inline double braking_speed(double distance, double max_acceleration, double dt)
{
  const double units = distance / (max_acceleration * dt * dt);
  double n = std::floor((std::sqrt(8.0 * units + 1.0) - 1.0) / 2.0);
  // The square root may round across an integer boundary
  if (n * (n + 1.0) / 2.0 > units) {
    n -= 1.0;
  } else if ((n + 1.0) * (n + 2.0) / 2.0 <= units) {
    n += 1.0;
  }
  return max_acceleration * dt * (units / (n + 1.0) + n / 2.0);
}

// One step of dt from state towards goal, with |velocity| <= max_velocity and, when
// max_acceleration > 0, a velocity change of at most max_acceleration * dt per call.
//
// dt <= 0 returns the state unchanged. max_acceleration <= 0 is a velocity limit only:
// the position moves by at most max_velocity * dt towards the goal, at once and in either
// direction, and the velocity is that step divided by dt.
//
// With an acceleration limit the target accelerates towards the goal, brakes along
// braking_speed (planned with kBrakingShare of the limit) and lands exactly on the goal,
// where it then stays with velocity 0. Neither a constant period nor the usual jitter of
// a few percent makes it overshoot a goal that stands still. A goal that moves behind the
// target makes it decelerate through zero and come back. A goal that moves so close ahead
// that the target cannot stop in time is overshot and then approached from the other side:
// stopping on it at once would be exactly the unlimited deceleration this limit exists to
// prevent. A single cycle far longer than the ones before it, late in the braking, has the
// same effect on a small scale: the target passes the goal by a fraction of a degree.
inline SlewState slew_toward(
  SlewState state, double goal, double max_velocity, double max_acceleration, double dt)
{
  if (!(dt > 0.0)) {
    return state;
  }
  const double error = goal - state.position;
  if (!(max_acceleration > 0.0)) {
    const double limit = max_velocity * dt;
    const double step = std::clamp(error, -limit, limit);
    return {state.position + step, step / dt};
  }

  const double change = max_acceleration * dt;
  const double braking_change = kBrakingShare * change;
  // Land on the goal in this step whenever the acceleration limit allows it and the next
  // step can stop there: setting the goal exactly leaves no rounding remainder, so the
  // next call finds the target at rest on it. This is the last step of every approach
  // along the braking curve, and it also catches a target that arrives a little off the
  // curve, or from rest close to the goal. The landing speed stays within the braking
  // share of the limit, so that the stop still fits if the next cycle is a little shorter
  const double landing = error / dt;
  if (std::abs(landing) <= std::min(braking_change, max_velocity) &&
    std::abs(landing - state.velocity) <= change)
  {
    return {goal, landing};
  }
  const double braking = braking_speed(std::abs(error), kBrakingShare * max_acceleration, dt);
  const double wanted = std::copysign(std::min(max_velocity, braking), error);
  double velocity = std::clamp(wanted, state.velocity - change, state.velocity + change);
  velocity = std::clamp(velocity, -max_velocity, max_velocity);
  return {state.position + velocity * dt, velocity};
}

// One step of dt that brings the target to a stop as fast as max_acceleration allows, for
// when there is no goal. Without an acceleration limit (max_acceleration <= 0) the target
// stops at once. dt <= 0 returns the state unchanged.
inline SlewState slew_to_stop(SlewState state, double max_acceleration, double dt)
{
  if (!(dt > 0.0)) {
    return state;
  }
  if (!(max_acceleration > 0.0)) {
    return {state.position, 0.0};
  }
  const double change = max_acceleration * dt;
  const double velocity = state.velocity - std::clamp(state.velocity, -change, change);
  return {state.position + velocity * dt, velocity};
}

}  // namespace cubemars_hardware_safe

#endif  // CUBEMARS_HARDWARE_SAFE__SLEW_HPP_
