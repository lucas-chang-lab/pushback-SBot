#include "main.h"

extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
// ---- Subsystems ----
extern pros::MotorGroup storingIntake;
extern pros::Motor scoringIntake;
extern pros::Motor upperStoring;
extern pros::Motor lowerStoring;
extern pros::adi::DigitalOut descore;
extern pros::adi::DigitalOut loader;
extern pros::adi::DigitalOut storer;
extern pros::adi::DigitalOut parker;
extern pros::adi::DigitalOut middle;
extern pros::adi::DigitalOut midDescore;

extern pros::Imu imu;
extern pros::Distance distance_front;
extern pros::Distance distance_left;
extern pros::Optical backop;
extern pros::Optical frontop;
extern pros::Optical mid;

extern lemlib::Chassis chassis;