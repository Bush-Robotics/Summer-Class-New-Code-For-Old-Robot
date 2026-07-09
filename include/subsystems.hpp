#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

inline pros::adi::DigitalOut top_thing ('A');
inline pros::adi::DigitalOut match_loader ('B');
inline pros::adi::DigitalOut lever ('C');
inline pros::adi::DigitalOut hood ('H');

inline pros::Motor intake (-11, pros::MotorGearset::blue);
inline pros::Motor ball_shooter (20, pros::MotorGearset::red, pros::MotorEncoderUnits::degrees);

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');