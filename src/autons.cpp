#include "lemlib/asset.hpp"
#include "lemlib/timer.hpp"
#include "main.h"
#include "lemlib/api.hpp"
#include "globals.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/motors.h"
#include <cmath>

namespace {
pros::Task* wiggleTask = nullptr;
int perWiggleTime = 200;
double lastX, lastY;
bool midstuck = false;
void score3rdStage(bool state, int waitTime);
void score2ndStage(bool state, int waitTIme);
void score2ndStage2(bool state, int waitTime);
void store2nd(bool state, int waitTime);
void score1stStage(bool state, int waitTime);
void storing(bool state, int waitTime);
void store1st(bool state, int waitTime);
void middleToggle(bool state, int waitTime);
void storerToggle(bool state, int waitTime);
void loaderToggle(bool state, int waitTime);
void descoreToggle(bool state, int waitTime);
void wiggle(bool state, int waitTime);
void savePose();
void setLastPose();
bool opticalBlock(int hue);
bool opticalIsBlue(int hue);
double mmToInches(double mm);
void reverse(bool state, int waitTime);
void antiJam();
void stuck(bool state);
bool isScoring2ndStage = false;
} // namespace

void LEFT_MIDDLE() {
    chassis.setPose(0, 0, -14);
    loaderToggle(true, 170);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 1500, {.maxSpeed = 100, .earlyExitRange = 0.2});
    chassis.turnToPoint(7.7, 36.7, 800, {.forwards = false});
    score2ndStage2(true, 1450);
    chassis.moveToPose(7.7, 36.7, -131.3, 2000, {.forwards = false, .earlyExitRange = 0.2});
    pros::delay(2400);
    chassis.moveToPoint(-30.2, 2.2, 2600, {.maxSpeed = 100, .earlyExitRange = 0.2}, false);
    chassis.turnToHeading(180, 600, {}, false);
    storing(true, 0);
    chassis.moveToPoint(-30.2, -22, 950, {.maxSpeed = 50});
    chassis.waitUntilDone();
    chassis.moveToPoint(-30.2, 26, 2000, {.forwards = false, .maxSpeed = 65});
    score3rdStage(true, 1300);
    pros::delay(2100);
    descoreToggle(false, 0);
    chassis.moveToPoint(-30.2, 12, 1000);
    loaderToggle(false, 0);
    score3rdStage(false, 0);
    chassis.moveToPose(-17.9, 43.9, 180, 1600, {.forwards = false, .lead = 0.63, .earlyExitRange = 0.3}, false);
    // leftMotors.move(124);
    // rightMotors.move(0);
    // pros::delay(1000);
    // leftMotors.move(0);
    // rightMotors.move(0);
    leftMotors.set_brake_mode(pros::MotorBrake::hold);
    rightMotors.set_brake_mode(pros::MotorBrake::hold);
    leftMotors.brake();
    rightMotors.brake();

    // chassis.moveToPoint(-32.2, 24, 2000, {.forwards = false, .maxSpeed = 65});
    // chassis.moveToPoint(-32.2, 13, 2000, {.maxSpeed = 80});
    // chassis.moveToPoint(-32.2, 28, 2000, {.forwards = false, .maxSpeed = 100});
}

void LEFT_LONG() {
    chassis.setPose(0, 0, -14);
    loaderToggle(true, 150);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 1200, {.maxSpeed = 100, .earlyExitRange = 0.2});
    chassis.turnToPoint(-29.3, 13, 650, {.forwards = false, .earlyExitRange = 0.2});
    chassis.moveToPoint(-29.3, 13, 1200, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1});
    chassis.turnToPoint(-29.3, 36, 750, {.forwards = false, .maxSpeed = 80});
    score3rdStage(true, 1450);
    chassis.moveToPoint(-29.3, 36, 1000, {.forwards = false, .maxSpeed = 70}, false);
    pros::delay(600);
    storing(true, 300);
    chassis.moveToPoint(-29.3, -22, 1580, {.maxSpeed = 55}, false);
    chassis.moveToPoint(-29.3, 8, 1000, {.forwards = false, .maxSpeed = 60}, false);
    chassis.turnToPoint(9, 46, 650, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.2}, false);
    // reverse(true, 1780);
    score2ndStage2(true, 800);
    chassis.moveToPoint(9, 46, 2200, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.2}, false);
    pros::delay(1700);
    loaderToggle(false, 0);
    chassis.moveToPoint(-16.65, 18, 1200, {.maxSpeed = 100}, false);
    chassis.turnToHeading(180, 700);
    descoreToggle(false, 0);
    score2ndStage2(false, 300);
    chassis.moveToPoint(-17, 48, 2800, {.forwards = false}, false);
    leftMotors.set_brake_mode(pros::MotorBrake::hold);
    rightMotors.set_brake_mode(pros::MotorBrake::hold);
    leftMotors.brake();
    rightMotors.brake();
}

void LEFT_ONLY_LONG() {
    chassis.setPose(0, 0, -14);
    loaderToggle(true, 180);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 1500, {.maxSpeed = 100, .earlyExitRange = 0.2});
    chassis.turnToPoint(-29.3, 8, 650, {.forwards = false, .earlyExitRange = 0.2});
    chassis.moveToPoint(-29.3, 8, 2000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1});
    chassis.turnToPoint(-29.3, -19.5, 650, {.maxSpeed = 80}, false);
    chassis.moveToPoint(-29.3, -19.5, 880, {.maxSpeed = 45}, false);
    chassis.moveToPoint(-29.3, 36, 900, {.forwards = false, .maxSpeed = 80}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 0);
    pros::delay(1100);

    score3rdStage(false, 0);
    // descore
    chassis.moveToPoint(-30, 20, 1500);
    descoreToggle(false, 0);
    chassis.moveToPose(-17.2, 48, 180, 3600, {.forwards = false, .lead = 0.62, .earlyExitRange = 0.3}, false);
    // leftMotors.move(124);
    // rightMotors.move(0);
    // pros::delay(1000);
    // leftMotors.move(0);
    // rightMotors.move(0);
    leftMotors.set_brake_mode(pros::MotorBrake::hold);
    rightMotors.set_brake_mode(pros::MotorBrake::hold);
    leftMotors.brake();
    rightMotors.brake();
}

void LEFT_ONLY_LONG_SHORT() {
    chassis.setPose(0, 0, -14);
    descoreToggle(false, 0);
    loaderToggle(true, 180);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 800, {.maxSpeed = 100, .earlyExitRange = 0.2});
    chassis.turnToPoint(-30, 15, 450, {.forwards = false, .earlyExitRange = 0.2});
    chassis.moveToPoint(-30, 15, 900, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1});
    chassis.turnToHeading(180, 600);
    loaderToggle(false, 1350);
    score3rdStage(true, 1350);
    chassis.moveToPoint(-30, 36, 980, {.forwards = false}, false);
    pros::delay(500);
    score3rdStage(false, 0);
    chassis.moveToPoint(-30, 20, 1000);
    chassis.moveToPose(-16.2, 48, 180, 3600, {.forwards = false, .lead = 0.64, .earlyExitRange = 0.3}, false);
    leftMotors.move(124);
    rightMotors.move(0);
    pros::delay(1000);
    leftMotors.move(0);
    rightMotors.move(0);
    leftMotors.set_brake_mode(pros::MotorBrake::hold);
    rightMotors.set_brake_mode(pros::MotorBrake::hold);
    leftMotors.brake();
    rightMotors.brake();
}

void RIGHT_MIDDLE() {
    chassis.setPose(0, 0, 14);
    loaderToggle(true, 200);
    lowerStoring.move_voltage(12000);
    chassis.moveToPoint(6.3, 28.7, 1500, {.earlyExitRange = 3});
    loaderToggle(false, 1000);
    chassis.turnToPoint(-1.3, 35.1, 800);
    chassis.moveToPoint(-1.3, 35.1, 2100, {}, false);
    score1stStage(true, 0);
    pros::delay(1200);
    storing(true, 0);
    chassis.moveToPoint(33.5, 4, 1800, {.forwards = false, .maxSpeed = 110, .earlyExitRange = 0.3});
    chassis.turnToHeading(180, 650);
    loaderToggle(true, 200);
    chassis.moveToPoint(36.3, -24, 1000, {.maxSpeed = 50});
    chassis.moveToPoint(36.3, 24.8, 1400, {.forwards = false, .maxSpeed = 75});
    score3rdStage(true, 1050);
    pros::delay(1950);
    loaderToggle(false, 0);
    score3rdStage(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPoint(38, 6, 1000, {.earlyExitRange = 0.3});
    chassis.moveToPose(47.9, 39.5, 180, 3000, {.forwards = false, .lead = 0.66, .earlyExitRange = 0.3}, false);
    // leftMotors.move(124);
    // rightMotors.move(0);
    // pros::delay(200);
    // leftMotors.move(0);
    // rightMotors.move(0);
    leftMotors.set_brake_mode(pros::MotorBrake::hold);
    rightMotors.set_brake_mode(pros::MotorBrake::hold);
    leftMotors.brake();
    rightMotors.brake();
}

void RIGHT_ONLY_LONG() {
    chassis.setPose(0, 0, 14);
    loaderToggle(true, 200);
    storing(true, 0);
    chassis.moveToPoint(6.8, 28.7, 1500, {.earlyExitRange = 3});
    chassis.turnToPoint(33, 5, 900, {.forwards = false, .minSpeed = 20, .earlyExitRange = 0.3});
    chassis.moveToPoint(33, 5, 2000, {.forwards = false, .maxSpeed = 110});
    loaderToggle(true, 0);
    chassis.turnToPoint(35.5, -20, 700, {}, false);
    // loader
    chassis.moveToPoint(35.5, -20, 1100, {.maxSpeed = 50}, false);
    chassis.moveToPoint(35.5, 36, 1300, {.forwards = false, .maxSpeed = 70}, false);
    score3rdStage(true, 0);
    pros::delay(1100);
    chassis.moveToPoint(36.5, 10, 1500, {.earlyExitRange = 0.3});
    score3rdStage(false, 0);
    loaderToggle(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPose(47.5, 40.5, 178, 3500, {.forwards = false, .lead = 0.64, .earlyExitRange = 0.3}, false);
    // leftMotors.move(124);
    // rightMotors.move(0);
    // pros::delay(200);
    // leftMotors.move(0);
    // rightMotors.move(0);
    leftMotors.set_brake_mode(pros::MotorBrake::hold);
    rightMotors.set_brake_mode(pros::MotorBrake::hold);
    leftMotors.brake();
    rightMotors.brake();
}

void RIGHT_ONLY_LONG_SHORT() {
    chassis.setPose(0, 0, 14);
    descoreToggle(false, 0);
    loaderToggle(true, 280);
    storing(true, 0);
    chassis.moveToPoint(6.8, 28.7, 800, {.earlyExitRange = 3});
    chassis.turnToPoint(32.5, 10, 650, {.forwards = false}, false);
    loaderToggle(false, 1200);
    chassis.moveToPoint(32.5, 10, 900, {.forwards = false, .maxSpeed = 100});
    chassis.turnToPoint(32.5, 36, 650, {.forwards = false}, false);
    score3rdStage(true, 700);
    chassis.moveToPoint(32.5, 36, 990, {.forwards = false, .maxSpeed = 70}, false);
    pros::delay(600);
    chassis.moveToPoint(31.5, 13, 1000, {}, false);
    score3rdStage(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPose(44.4, 47.5, 180, 2500, {.forwards = false, .lead = 0.7}, false);
    // leftMotors.move(124);
    // rightMotors.move(0);
    // pros::delay(200);
    // leftMotors.move(0);
    // rightMotors.move(0);
    leftMotors.set_brake_mode(pros::MotorBrake::hold);
    rightMotors.set_brake_mode(pros::MotorBrake::hold);
    leftMotors.brake();
    rightMotors.brake();
}

void AWP_PUSH() {
    // grab teammate ball
    chassis.setPose(0, 0, -90);
    storerToggle(true, 0);
    storing(true, 0);
    chassis.moveToPoint(-15, 0, 400, {.maxSpeed = 90, .earlyExitRange = 1});

    storerToggle(true, 0);
    storing(true, 0);

    // first loader
    chassis.moveToPoint(40, 0, 1300, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 0.3});
    loaderToggle(true, 800);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(42.1, -33, 180, 950,
                       {.horizontalDrift = 4, .maxSpeed = 40, .minSpeed = 20, .earlyExitRange = 0.2});

    // score long
    chassis.moveToPose(42.1, 31, 180, 1100, {.forwards = false, .horizontalDrift = 4, .earlyExitRange = 0.3}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 1100);
    pros::delay(950);

    // middle ball 1
    chassis.moveToPoint(42.1, 12, 700, {.maxSpeed = 100, .earlyExitRange = 1});
    storing(true, 0);
    store2nd(true, 300);
    chassis.moveToPose(20, 21.5, -70, 1000, {.lead = 0.2, .maxSpeed = 90, .minSpeed = 45, .earlyExitRange = 0.3});

    // middle ball 2
    chassis.moveToPose(-28, 23.5, -90, 1400, {.lead = 0.4, .maxSpeed = 90, .earlyExitRange = 0.3});
    loaderToggle(true, 690);

    // score middle
    chassis.turnToPoint(-14.3, 36.5, 400, {.forwards = false}, false);
    score2ndStage(true, 0);
    chassis.moveToPose(-14.3, 36.5, -133, 1700, {.forwards = false, .horizontalDrift = 4, .lead = 0.2, .maxSpeed = 127},
                       false);
    pros::delay(1100);
    middleToggle(false, 0);
    storingIntake.move_voltage(0);
    scoringIntake.move_voltage(-12000);

    // second loader
    chassis.moveToPoint(-53.7, 2, 1400, {.maxSpeed = 90, .earlyExitRange = 0.3}, false);
    loaderToggle(true, 0);
    storing(true, 0);
    chassis.turnToHeading(180, 600, {.minSpeed = 20});
    chassis.moveToPose(-53.7, -43, 180, 1100,
                       {.horizontalDrift = 4, .maxSpeed = 50, .minSpeed = 25, .earlyExitRange = 0.2}, false);

    // score long again
    score3rdStage(true, 1000);
    chassis.moveToPoint(-53.7, 30, 1500, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.3});
    pros::delay(2000);
}

void AWP_NOPUSH() {
    // grab teammate ball
    chassis.setPose(0, 0, -90);
    storerToggle(true, 0);
    storing(true, 0);
    loaderToggle(true, 0);

    // first loader
    chassis.moveToPoint(41, 0, 1300, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 0.3});
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(44, -33, 180, 950, {.horizontalDrift = 4, .maxSpeed = 55, .minSpeed = 30, .earlyExitRange = 0.2},
                       false);

    // score long
    chassis.moveToPose(44, 31, 180, 1100, {.forwards = false, .horizontalDrift = 4, .earlyExitRange = 0.3}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 1100);
    pros::delay(950);

    // middle ball 1
    chassis.moveToPoint(44, 9, 700, {.maxSpeed = 100, .earlyExitRange = 1});
    storing(true, 0);
    store2nd(true, 300);
    chassis.moveToPose(20, 20.8, -71, 1000, {.lead = 0.2, .maxSpeed = 90, .minSpeed = 45, .earlyExitRange = 0.3});

    // middle ball 2
    chassis.moveToPose(-28, 22.3, -93, 1400, {.lead = 0.4, .maxSpeed = 90, .earlyExitRange = 0.3});
    loaderToggle(true, 690);

    // score middle
    chassis.turnToPoint(-14.3, 34, 400, {.forwards = false}, false);
    score2ndStage(true, 0);
    chassis.moveToPose(-14.3, 34, -133, 1700, {.forwards = false, .horizontalDrift = 4, .lead = 0.2, .maxSpeed = 127},
                       false);
    pros::delay(1100);
    middleToggle(false, 0);
    storingIntake.move_voltage(0);
    scoringIntake.move_voltage(-12000);

    // second loader
    chassis.moveToPoint(-52.5, 2, 1400, {.maxSpeed = 90, .earlyExitRange = 0.3}, false);
    loaderToggle(true, 0);
    storing(true, 0);
    chassis.turnToHeading(180, 600, {.minSpeed = 20});
    chassis.moveToPose(-52.5, -43, 180, 1050,
                       {.horizontalDrift = 4, .maxSpeed = 50, .minSpeed = 30, .earlyExitRange = 0.2}, false);

    // score long again
    score3rdStage(true, 1000);
    chassis.moveToPoint(-52.5, 30, 1500, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.3});
    pros::delay(2000);
}

ASSET(testing_txt);

void SKILLS() {
    // middle
    // antiJam();

    chassis.setPose(0, 0, -14);
    storing(true, 0);
    chassis.moveToPoint(-4, 27.5, 1000, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToPoint(8.4, 37.4, 700, {.forwards = false, .minSpeed = 20});
    chassis.moveToPose(8.4, 37.4, -131.3, 1200, {.forwards = false, .earlyExitRange = 0.2});
    isScoring2ndStage = true;
    score2ndStage(true, 420);
    pros::delay(2050);
    // stuck(true);

    // first loader
    chassis.moveToPoint(-31.8, 2.2, 1400, {.maxSpeed = 100, .earlyExitRange = 0.2});
    loaderToggle(true, 200);
    chassis.turnToHeading(180, 600, {}, false);
    storing(true, 300);
    chassis.moveToPoint(-31.8, -22, 700, {.maxSpeed = 50});
    isScoring2ndStage = false;
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(40);
    rightMotors.move(40);
    pros::delay(1400);
    setLastPose();

    // move opposite
    chassis.moveToPoint(-31.8, -3, 1200, {.forwards = false}, false);
    loaderToggle(false, 0);
    chassis.turnToPoint(-44.5, 6, 600, {.maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-44.5, 6, 900, {.maxSpeed = 50, .minSpeed = 8, .earlyExitRange = 1});
    // chassis.turnToHeading(180, 800, {.minSpeed = 25});
    chassis.turnToPoint(-44.5, 82, 500, {}, false);
    storing(false, 0);
    chassis.moveToPoint(-44.5, 82, 2000, {.minSpeed = 25, .earlyExitRange = 2.0}, false);
    chassis.turnToHeading(0, 800, {}, false);
    chassis.waitUntilDone();
    chassis.setPose(0 + mmToInches(distance_left.get()), 82, chassis.getPose().theta);
    chassis.turnToPoint(0 + mmToInches(430), 86, 500, {});

    // score long
    chassis.moveToPoint(0 + mmToInches(430), 86, 900, {});
    chassis.turnToHeading(0, 650);
    chassis.moveToPoint(0 + mmToInches(430), 60, 1000, {.forwards = false, .maxSpeed = 60}, false);
    score3rdStage(true, 0);
    loaderToggle(true, 0);
    pros::delay(1500);
    storing(true, 300);
    chassis.moveToPoint(0 + mmToInches(430), 120, 1000, {.maxSpeed = 50}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1600);
    setLastPose();
    chassis.moveToPoint(0 + mmToInches(420), 57, 1500, {.forwards = false, .maxSpeed = 75}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 0);
    pros::delay(1500);

    // clear zone
    chassis.moveToPoint(0 + mmToInches(910), 120, 1400, {.maxSpeed = 80, .earlyExitRange = 5});
    chassis.turnToHeading(75, 800, {}, false);
    storing(true, 0);
    rightMotors.move(73);
    leftMotors.move(66);
    pros::delay(960);
    // rightMotors.move(0);
    // leftMotors.move(0);
    // pros::delay(45);
    rightMotors.move(76);
    leftMotors.move(71);
    pros::delay(2000);
    rightMotors.move_voltage(0);
    leftMotors.move_voltage(0);
    // pros::delay(80);
    chassis.turnToHeading(100, 600, {.minSpeed = 30, .earlyExitRange = 3}, false);
    rightMotors.move(-40);
    leftMotors.move(-25);
    pros::delay(1900);
    chassis.turnToHeading(90, 600, {.minSpeed = 35, .earlyExitRange = 1}, false);

    chassis.setPose(0, 0 - mmToInches(distance_left.get()), chassis.getPose().theta);
    storing(false, 0);
    // middle again
    chassis.turnToPoint(8.2, -37.5, 650, {.minSpeed = 20, .earlyExitRange = 5});
    store2nd(true, 0);
    chassis.moveToPoint(8.2, -37.5, 1000, {.maxSpeed = 80, .earlyExitRange = 1});
    chassis.moveToPoint(6, -44.5, 1000);
    // stuck(false);
    chassis.turnToPoint(-1.9, -51.1, 900, {.forwards = false, .maxSpeed = 100});
    loaderToggle(true, 0);
    chassis.moveToPoint(-1.9, -51.1, 1200, {.forwards = false});
    // y was -51.1

    loaderToggle(true, 0);
    isScoring2ndStage = true;
    score2ndStage(true, 10);
    pros::delay(3300);
    loaderToggle(false, 0);
    middleToggle(false, 10);
    storingIntake.move_voltage(0);
    scoringIntake.move_voltage(-12000);
    // stuck(true);
    loaderToggle(false, 500);
    // middleToggle(false, 0);
    // scoringIntake.move_voltage(-12000);
    // third loader
    chassis.moveToPoint(36.5, -17, 1400, {.maxSpeed = 100, .earlyExitRange = 2}, false);
    chassis.turnToHeading(0, 800);
    isScoring2ndStage = false;
    storing(true, 100);
    loaderToggle(true, 0);
    chassis.moveToPoint(38, 15, 1200, {.maxSpeed = 55}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1400);
    setLastPose();

    // move opposite
    chassis.moveToPoint(38, -10, 1000, {.forwards = false, .maxSpeed = 80, .minSpeed = 20, .earlyExitRange = 1}, false);
    loaderToggle(false, 0);
    chassis.turnToPoint(50.5, -17, 600, {.maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(50.5, -17, 900, {.maxSpeed = 50, .minSpeed = 8, .earlyExitRange = 1});
    chassis.turnToPoint(50.5, -91, 1000);
    chassis.moveToPoint(50.5, -91, 2000, {.minSpeed = 25, .earlyExitRange = 1}, false);
    chassis.turnToHeading(180, 800, {}, false);
    // chassis.setPose()
    chassis.waitUntilDone();
    chassis.setPose(0 - mmToInches(distance_left.get()), -88, chassis.getPose().theta);
    chassis.turnToPoint(0 - mmToInches(400), -91, 1000);
    chassis.moveToPoint(0 - mmToInches(400), -91, 1200, {.earlyExitRange = 1});

    // score long
    chassis.turnToHeading(180, 760, {.earlyExitRange = 3});
    chassis.moveToPoint(0 - mmToInches(400), -70, 1200, {.forwards = false, .maxSpeed = 70, .earlyExitRange = 1},
                        false);
    score3rdStage(true, 0);
    loaderToggle(true, 0);
    pros::delay(1500);
    score3rdStage(false, 0);
    storing(true, 0);
    chassis.moveToPoint(0 - mmToInches(400), -120, 1400, {.maxSpeed = 55}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1200);
    setLastPose();
    chassis.moveToPoint(0 - mmToInches(400), -70, 1200, {.forwards = false, .maxSpeed = 70}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 300);
    pros::delay(1500);

    // clear zone again
    chassis.moveToPoint(0 - mmToInches(1300), -150, 1400, {.maxSpeed = 80, .earlyExitRange = 5});
    chassis.turnToHeading(-105, 800, {.earlyExitRange = 5}, false);
    score1stStage(true, 0);
    // while (imu.get_pitch() > -0.15) {
    // //while (distance_front.get_distance() == false || distance_front.get_distance() > 2000) {
    //         rightMotors.move(75);
    //         leftMotors.move(65);
    // }
    rightMotors.move(74);
    leftMotors.move(70);

    pros::delay(1000);
    rightMotors.move(0);
    leftMotors.move(0);
    pros::delay(65);
    rightMotors.move(69);
    leftMotors.move(65);
    pros::delay(150);
    rightMotors.move(0);
    leftMotors.move(0);
}

void TEST() {
    chassis.setPose(0, 0, -14);
    storing(true, 0);

    chassis.moveToPoint(-7, 27.5, 1000, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToPoint(8.4, 37.4, 700, {.forwards = false, .minSpeed = 20});
    chassis.moveToPose(8.4, 37.4, -131.3, 1200, {.forwards = false, .earlyExitRange = 0.2}, false);
    isScoring2ndStage = true;
    loaderToggle(true, 0);
    pros::delay(3000);
    loaderToggle(false, 0);
    // stuck(true);

    // first loader
    chassis.moveToPoint(-31.8, 2.2, 1400, {.maxSpeed = 100, .earlyExitRange = 0.2});
    loaderToggle(true, 200);
    chassis.turnToHeading(180, 600, {}, false);
    storing(true, 300);
    chassis.moveToPoint(-31.8, -22, 700, {.maxSpeed = 50});
    isScoring2ndStage = false;
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(40);
    rightMotors.move(40);
    pros::delay(1400);
    setLastPose();

    // move opposite
    chassis.moveToPoint(-31.8, -3, 1200, {.forwards = false}, false);
    loaderToggle(false, 0);
    chassis.turnToPoint(-44.5, 6, 600, {.maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-44.5, 6, 900, {.maxSpeed = 50, .minSpeed = 8, .earlyExitRange = 1});
    // chassis.turnToHeading(180, 800, {.minSpeed = 25});
    chassis.turnToPoint(-44.5, 82, 500, {}, false);
    storing(false, 0);
    chassis.moveToPoint(-44.5, 82, 2000, {.minSpeed = 25, .earlyExitRange = 2.0}, false);
    chassis.turnToHeading(0, 800, {}, false);
    chassis.waitUntilDone();
    chassis.setPose(0 + mmToInches(distance_left.get()), 82, chassis.getPose().theta);
    chassis.turnToPoint(0 + mmToInches(430), 86, 500, {});

    // score long
    chassis.moveToPoint(0 + mmToInches(430), 86, 900, {});
    chassis.turnToHeading(0, 650);
    chassis.moveToPoint(0 + mmToInches(430), 60, 1000, {.forwards = false, .maxSpeed = 60}, false);
    score3rdStage(true, 0);
    loaderToggle(true, 0);
    pros::delay(1500);
    storing(true, 300);
    chassis.moveToPoint(0 + mmToInches(430), 120, 1000, {.maxSpeed = 50}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1600);
    setLastPose();
    chassis.moveToPoint(0 + mmToInches(420), 57, 1500, {.forwards = false, .maxSpeed = 75}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 0);
    pros::delay(1500);

    chassis.moveToPoint(0 + mmToInches(420), 80, 1500, {.maxSpeed = 75}, false);
    chassis.turnToHeading(90, 800, {});
    chassis.moveToPose(0 + mmToInches(420) + 72, 80, 90, 2000, {.maxSpeed = 70, .earlyExitRange = 1}, false);
    pros::delay(1000);
    double yy = 0 - mmToInches(distance_left.get());
    chassis.setPose(0 - mmToInches(distance_front.get()), yy, chassis.getPose().theta);

    chassis.moveToPoint(0 - mmToInches(410), yy, 1400, {.maxSpeed = 90, .earlyExitRange = 2}, false);
    chassis.turnToHeading(0, 800);
    storing(true, 100);
    loaderToggle(true, 0);
    chassis.moveToPoint(0 - mmToInches(410), 15, 1200, {.maxSpeed = 55}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1400);
    setLastPose();

    // move opposite
    chassis.moveToPoint(0 - mmToInches(400), -10, 1000,
                        {.forwards = false, .maxSpeed = 80, .minSpeed = 20, .earlyExitRange = 1}, false);
    loaderToggle(false, 0);
    chassis.turnToPoint(0 - mmToInches(400) + 12.5, -17, 600, {.maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(0 - mmToInches(400) + 12.5, -17, 900, {.maxSpeed = 50, .minSpeed = 8, .earlyExitRange = 1});
    chassis.turnToPoint(0 - mmToInches(400) + 12.5, -91, 1000);
    chassis.moveToPoint(0 - mmToInches(400) + 12.5, -91, 2000, {.minSpeed = 25, .earlyExitRange = 1}, false);
    chassis.turnToHeading(180, 800, {}, false);
    // chassis.setPose()
    chassis.waitUntilDone();
    chassis.setPose(0 - mmToInches(distance_left.get()), -88, chassis.getPose().theta);
    chassis.turnToPoint(0 - mmToInches(400), -91, 1000);
    chassis.moveToPoint(0 - mmToInches(400), -91, 1200, {.earlyExitRange = 1});

    // score long
    chassis.turnToHeading(180, 760, {.earlyExitRange = 3});
    chassis.moveToPoint(0 - mmToInches(400), -70, 1200, {.forwards = false, .maxSpeed = 70, .earlyExitRange = 1},
                        false);
    score3rdStage(true, 0);
    loaderToggle(true, 0);
    pros::delay(1500);
    score3rdStage(false, 0);
    storing(true, 0);
    chassis.moveToPoint(0 - mmToInches(400), -120, 1400, {.maxSpeed = 55}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1200);
    setLastPose();
    chassis.moveToPoint(0 - mmToInches(400), -70, 1200, {.forwards = false, .maxSpeed = 70}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 300);
    pros::delay(1500);

    // clear zone again
    chassis.moveToPoint(0 - mmToInches(1300), -150, 1400, {.maxSpeed = 80, .earlyExitRange = 5});
    chassis.turnToHeading(-105, 800, {.earlyExitRange = 5}, false);
    score1stStage(true, 0);
    // while (imu.get_pitch() > -0.15) {
    // //while (distance_front.get_distance() == false || distance_front.get_distance() > 2000) {
    //         rightMotors.move(75);
    //         leftMotors.move(65);
    // }
    rightMotors.move(74);
    leftMotors.move(70);

    pros::delay(1000);
    rightMotors.move(0);
    leftMotors.move(0);
    pros::delay(65);
    rightMotors.move(69);
    leftMotors.move(65);
    pros::delay(150);
    rightMotors.move(0);
    leftMotors.move(0);
}

namespace {
void score3rdStage(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        middleToggle(false, 0);
        storerToggle(true, 0);
        upperStoring.move_voltage(state ? 12000 : 0);
        lowerStoring.move_voltage(state ? 12000 : 0);
        scoringIntake.move_voltage(state ? 12000 : 0);
    });
}

void reverse(bool state, int waitTime) {
    pros::delay(waitTime);
    while (((backop.get_proximity() > 200 && opticalBlock(backop.get_hue())) ||
            ((frontop.get_proximity() > 200) && opticalBlock(frontop.get_hue()))) &&
           isScoring2ndStage) {
        scoringIntake.move_voltage(-10000);
        // storingIntake.move_voltage(-12000);
        upperStoring.move_voltage(-10000);
        lowerStoring.move_voltage(-12000);

        pros::delay(10);
    }

    pros::delay(90);
}

void score2ndStage(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        reverse(true, 0);
        middleToggle(true, 0);
        if (state) storerToggle(true, 0);
        pros::delay(50);
        storingIntake.move_voltage(state ? 0 : 0);
        scoringIntake.move_voltage(state ? 0 : 0);
        pros::delay(50);
        lowerStoring.move_voltage(state ? 10000 : 0);
        upperStoring.move_voltage(state ? 6000 : 0);
        scoringIntake.move_voltage(state ? -2500 : 0);
        pros::delay(300);
        lowerStoring.move_voltage(state ? 10000 : 0);
        upperStoring.move_voltage(state ? 7000 : 0);
        scoringIntake.move_voltage(state ? -3500 : 0);
        pros::delay(400);
        lowerStoring.move_voltage(state ? 10000 : 0);
        upperStoring.move_voltage(state ? 6000 : 0);
        scoringIntake.move_voltage(state ? -3500 : 0);
    });
}

void score2ndStage2(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        reverse(true, 0);
        pros::delay(10);
        middleToggle(true, 0);
        if (state) storerToggle(true, 0);
        pros::delay(50);
        storingIntake.move_voltage(state ? 9000 : 0);
        scoringIntake.move_voltage(state ? -6000 : 0);
        pros::delay(500);
        scoringIntake.move_voltage(state ? -7000 : 0);
    });
}

void store2nd(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        if (state) storerToggle(false, 0);

        upperStoring.move(state ? 1000 : 0);
        lowerStoring.move(state ? 12000 : 0);
        scoringIntake.move(state ? 0 : 0);
    });
}

void score1stStage(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        storingIntake.move_voltage(state ? -10000 : 0);
        scoringIntake.move_voltage(state ? -10000 : 0);
    });
}

void storing(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        middleToggle(false, 0);
        storerToggle(false, 0);
        storingIntake.move_voltage(state ? 12000 : 0);
        scoringIntake.move_voltage(state ? 2000 : 0);
    });
}

void store1st(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        storerToggle(true, 0);
        middleToggle(false, 0);
        storingIntake.move_voltage(state ? 6000 : 0);
        scoringIntake.move_voltage(state ? 6000 : 0);
    });
}

void middleToggle(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        middle.set_value(state ? true : false);
    });
}

void stuck(bool state) {
    pros::Task([=] {
        if (state) {
            while (mid.get_proximity() > 200 && opticalBlock(mid.get_hue())) { scoringIntake.move_voltage(-12000); }
        }
        storing(true, 0);
    });
}

void storerToggle(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        storer.set_value(state ? true : false);
    });
}

void loaderToggle(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        loader.set_value(state ? true : false);
    });
}

void descoreToggle(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        descore.set_value(state ? true : false);
    });
}

void wiggle(bool state, int waitTime) {
    if (!state) {
        pros::Task([=] {
            pros::delay(waitTime);
            setLastPose();
            if (wiggleTask) {
                wiggleTask->remove(); // stops the task
                delete wiggleTask;
                wiggleTask = nullptr;
            }
            leftMotors.move_voltage(0);
            rightMotors.move_voltage(0);
            return;
        });
    }

    // start
    if (wiggleTask == nullptr) {
        wiggleTask = new pros::Task([=] {
            pros::delay(waitTime);
            savePose();
            int count = 0;
            while (true) {
                leftMotors.move_voltage(count % 2 == 0 ? 5500 : -4500);
                rightMotors.move_voltage(count % 2 == 1 ? 5500 : -4500);
                pros::delay(perWiggleTime);
                count++;
            }
        });
    }
}

void savePose() {
    lastX = chassis.getPose().x;
    lastY = chassis.getPose().y;
}

bool opticalBlock(int hue) {
    bool isRed = (hue >= 0 && hue <= 20) || (hue >= 340 && hue <= 360);
    bool isBlue = (hue >= 155 && hue <= 240);
    return isRed || isBlue;
}

bool opticalIsBlue(int hue) {
    bool isBlue = (hue >= 155 && hue <= 240);
    return isBlue;
}

void setLastPose() { chassis.setPose(lastX, lastY, chassis.getPose().theta); }

double mmToInches(double mm) { return mm / 25.4; }

void antiJam() {
    pros::Task([=] {
        while (true) {
            printf("IMU pitch: %.2f\n", imu.get_pitch());
            while ((mid.get_proximity() > 200 && opticalBlock(mid.get_hue()))) {
                scoringIntake.move_voltage(-12000);
                midstuck = true;

                pros::delay(5);
            }
            midstuck = false;
            pros::delay(1);
        }
    });
}

} // namespace