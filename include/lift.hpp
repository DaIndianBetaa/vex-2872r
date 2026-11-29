#pragma once

// Rotation sensor angles relative to the lift's position at startup.
constexpr double LIFT_MIN_DEG = 0.0;
constexpr double LIFT_MAX_DEG = 180.0;  // Set to your measured upper limit.
constexpr double LIFT_INTAKE_DEG = 15.0; // Starting value. Tune on the robot.

void lift_init();
void set_lift(double target_deg);
double get_lift_target();
void lift_wait();
void lift_opcontrol();
void lift_intake_preset();