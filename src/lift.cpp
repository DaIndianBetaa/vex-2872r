#include "main.h"
#include "lift.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

namespace {

pros::MotorGroup lift_motors({8, -9});
pros::Rotation lift_sensor(11);
std::atomic<int> target_centidegrees{0};

constexpr double kJogLeadDeg = 20.0;
constexpr double kToleranceDeg = 3.0;
constexpr double kMaxPower = 45.0;

void lift_task() {
  ez::PID liftPID{0.45, 0.0, 0.0, 0.0, "Lift"};

  while (true) {
    const auto position = lift_sensor.get_position();

    if (position == PROS_ERR || pros::competition::is_disabled()) {
      lift_motors.brake();
    } else {
      const double angle = position / 100.0;
      const double target = get_lift_target();
      liftPID.target_set(target);

      const int power = static_cast<int>(
          std::clamp(liftPID.compute(angle), -kMaxPower, kMaxPower));

      const bool at_limit =
          (power < 0 && angle <= LIFT_MIN_DEG) ||
          (power > 0 && angle >= LIFT_MAX_DEG);

      if (at_limit || std::abs(target - angle) <= kToleranceDeg || power == 0) {
        lift_motors.brake();
      } else {
        lift_motors.move(power);
      }
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
}  // namespace

void lift_init() {
  // Start with the lift at its physical resting position.
  // Uncomment if raising the lift makes the sensor position decrease.
  // lift_sensor.set_reversed(true);

  lift_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  if (lift_sensor.reset_position() == PROS_ERR) return;

  static pros::Task lift_control_task(lift_task);
}

void set_lift(double target_deg) {
  const double clamped = std::clamp(target_deg, LIFT_MIN_DEG, LIFT_MAX_DEG);
  target_centidegrees.store(static_cast<int>(std::lround(clamped * 100.0)));
}

double get_lift_target() {
  return target_centidegrees.load() / 100.0;
}

void lift_wait() {
  const auto start = pros::millis();

  while (!pros::competition::is_disabled() && pros::millis() - start < 1500) {
    const auto position = lift_sensor.get_position();
    if (position == PROS_ERR ||
        std::abs(get_lift_target() - position / 100.0) <= kToleranceDeg) {
      return;
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}

void lift_opcontrol() {
  static bool was_jogging = false;
  const bool up = master.get_digital(DIGITAL_L1);
  const bool down = master.get_digital(DIGITAL_L2);
  const bool jogging = up != down;

  const auto position = lift_sensor.get_position();
  if (position == PROS_ERR) return;

  const double angle = position / 100.0;
  if (jogging) {
    set_lift(angle + (up ? kJogLeadDeg : -kJogLeadDeg));
  } else if (was_jogging) {
    set_lift(angle);
  }

  was_jogging = jogging;
}

void lift_intake_preset() {
  set_lift(LIFT_INTAKE_DEG);
}