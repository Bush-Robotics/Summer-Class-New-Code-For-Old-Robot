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

const uint8_t LEFT_SENSOR_PORT = 1;
const uint8_t RIGHT_SENSOR_PORT = 2;
const uint8_t FRONT_SENSOR_PORT = 3;
const uint8_t BACK_SENSOR_PORT = 4;

inline pros::Distance left_sensor (LEFT_SENSOR_PORT);
inline pros::Distance right_sensor (RIGHT_SENSOR_PORT);
inline pros::Distance front_sensor (FRONT_SENSOR_PORT);
inline pros::Distance back_sensor (BACK_SENSOR_PORT);

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');