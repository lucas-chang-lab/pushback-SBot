#include "main.h"
#include "lemlib/api.hpp"
#include "autons.hpp"
#include "globals.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/distance.hpp"

pros::MotorGroup storingIntake({10, -2}, pros::MotorGearset::blue);
pros::Motor scoringIntake(-1, pros::MotorGearset::blue);
pros::Motor upperStoring(10, pros::MotorGearset::blue);
pros::Motor lowerStoring(-2, pros::MotorGearset::blue);
pros::adi::DigitalOut loader('C');
pros::adi::DigitalOut middle('A');
pros::adi::DigitalOut midDescore('D');

pros::adi::DigitalOut parker('F');
pros::adi::DigitalOut storer('B');
pros::adi::DigitalOut descore('E');

pros::MotorGroup leftMotors({-11, 12, -13}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({-18, 19, 20}, pros::MotorGearset::blue);

// ----- SENSORS -----

pros::Rotation horizontal_encoder(4);

// Inertial Sensor on port 10
pros::Imu imu(9);
pros::Distance distance_front(4);
pros::Distance distance_left(5);
pros::Optical backop(7);
pros::Optical frontop(14);
pros::Optical mid(15);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
pros::Rotation horizontalEnc(-4);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_325, -2.325);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              10, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              450, // drivetrain rpm is 360
                              8 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(8.2, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            35, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(2.12, // proportional gain (kP)
                                             0.082, // integral gain (kI)
                                             12, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            nullptr, // &horizontal, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);