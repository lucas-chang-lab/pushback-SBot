#include "lemlib/asset.hpp"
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
double mmToInches(double mm);
void reverse(bool state, int waitTime);
void antiJam();
} // namespace

void LEFT_MIDDLE() {
    chassis.setPose(0, 0, -14);
    loaderToggle(true, 400);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 1500, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToPoint(7.3, 37.1, 800, {.forwards = false, .minSpeed = 20});
    chassis.moveToPose(7.3, 37.1, -131.3, 2000, {.forwards = false, .earlyExitRange = 0.2});
    score2ndStage2(true, 600);
    pros::delay(2500);
    middleToggle(false, 0);
    storingIntake.move_voltage(0);
    scoringIntake.move_voltage(-12000);
    chassis.moveToPoint(-31.5, 2.2, 2600, {.maxSpeed = 100, .earlyExitRange = 0.2});
    chassis.turnToHeading(180, 600, {}, false);
    storing(true, 10);
    chassis.moveToPoint(-31.5, -22, 1030, {.maxSpeed = 50});
    chassis.waitUntilDone();
    chassis.moveToPoint(-31.5, 26, 2000, {.forwards = false, .maxSpeed = 65});
    score3rdStage(true, 1400);
    pros::delay(2100);
    descoreToggle(false, 0);
    chassis.moveToPoint(-31.5, 12, 1500);
    score3rdStage(false, 0);
    chassis.moveToPose(-16.8, 43.9, 180, 1600, {.forwards = false, .lead = 0.62, .earlyExitRange = 0.3}, false);
    leftMotors.move(100);
    rightMotors.move(-60);
    pros::delay(220);
    leftMotors.move(0);
    rightMotors.move(0);
    loaderToggle(true, 0);

    // chassis.moveToPoint(-32.2, 24, 2000, {.forwards = false, .maxSpeed = 65});
    // chassis.moveToPoint(-32.2, 13, 2000, {.maxSpeed = 80});
    // chassis.moveToPoint(-32.2, 28, 2000, {.forwards = false, .maxSpeed = 100});
}

void LEFT_LONG() {
    chassis.setPose(0, 0, -14);
    loaderToggle(true, 300);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 1400, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToPoint(-27.8, 13, 700, {.forwards = false, .earlyExitRange = 0.2});
    chassis.moveToPoint(-27.8, 13, 1800, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1});
    chassis.turnToPoint(-27.8, 36, 900, {.forwards = false});
    chassis.moveToPoint(-27.8, 36, 1000, {.forwards = false, .maxSpeed = 80}, false);
    score3rdStage(true, 10);
    pros::delay(900);
    storing(true, 300);
    chassis.moveToPoint(-27.8, -20, 1600, {.maxSpeed = 50}, false);
    chassis.moveToPoint(-27.8, 8, 1200, {.forwards = false, .maxSpeed = 60}, false);
    chassis.turnToPoint(9.2, 43.2, 800, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.2}, false);
    // reverse(true, 1780);
    chassis.moveToPoint(9.2, 43.2, 2200, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.2}, false);
    score2ndStage2(true, 300);
    pros::delay(3000);
    loaderToggle(false, 0);
    chassis.moveToPoint(-16, 18, 1200, {.maxSpeed = 80}, false);
    chassis.turnToHeading(180, 700);
    descoreToggle(false, 0);
    score2ndStage2(false, 300);
    chassis.moveToPoint(-17, 45, 4000, {.forwards = false}, false);
    leftMotors.move(100);
    rightMotors.move(10);
    pros::delay(150);
    leftMotors.move(0);
    rightMotors.move(0);
    loaderToggle(true, 0);
}

void LEFT_ONLY_LONG() {
    chassis.setPose(0, 0, -14);
    loaderToggle(true, 300);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 1500, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToPoint(-28, 8, 700, {.forwards = false, .earlyExitRange = 0.2});
    chassis.moveToPoint(-28, 8, 2000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1});
    chassis.turnToPoint(-28, -20, 700, {.maxSpeed = 80}, false);
    chassis.moveToPoint(-28, -20, 1000, {.maxSpeed = 50}, false);
    chassis.moveToPoint(-28, 36, 900, {.forwards = false, .maxSpeed = 80}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 0);
    pros::delay(1100);

    score3rdStage(false, 0);
    // descore
    chassis.moveToPoint(-28, 20, 1500);
    descoreToggle(false, 0);
    chassis.moveToPose(-17.2, 48, 180, 5500, {.forwards = false, .lead = 0.62, .earlyExitRange = 0.3}, false);
    leftMotors.move(100);
    rightMotors.move(10);
    pros::delay(150);
    leftMotors.move(0);
    rightMotors.move(0);
}

void LEFT_ONLY_LONG_SHORT() {
    chassis.setPose(0, 0, -14);
    descoreToggle(false, 0);
    loaderToggle(true, 300);
    storing(true, 0);
    chassis.moveToPoint(-5.65, 27.5, 800, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToPoint(-28.6, 15, 450, {.forwards = false, .earlyExitRange = 0.2});
    chassis.moveToPoint(-28.6, 15, 900, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1});
    chassis.turnToHeading(180, 600);
    loaderToggle(false, 1350);
    score3rdStage(true, 1350);
    chassis.moveToPoint(-28.6, 36, 1000, {.forwards = false, .maxSpeed = 80}, false);
    pros::delay(500);
    score3rdStage(false, 0);
    chassis.moveToPoint(-28.6, 20, 1500);
    chassis.moveToPose(-16, 48, 180, 4000, {.forwards = false, .lead = 0.63, .earlyExitRange = 0.3}, false);
    leftMotors.move(100);
    rightMotors.move(-60);
    pros::delay(220);
    leftMotors.move(0);
    rightMotors.move(0);
    loaderToggle(true, 0);
}

void RIGHT_MIDDLE() {
    chassis.setPose(0, 0, 14);
    loaderToggle(true, 200);
    lowerStoring.move_voltage(12000);
    chassis.moveToPoint(6.2, 28.7, 1500, {.earlyExitRange = 3});
    loaderToggle(false, 1000);
    chassis.turnToPoint(-1.8, 35.65, 800);
    chassis.moveToPoint(-1.8, 35.65, 2000);
    score1stStage(true, 700);
    pros::delay(2500);
    storing(true, 0);
    chassis.moveToPoint(32, 4, 2000, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 3});
    chassis.turnToHeading(180, 800);
    loaderToggle(true, 200);
    chassis.moveToPoint(34.35, -22, 800, {.maxSpeed = 80});
    chassis.moveToPoint(34.35, 22, 2000, {.forwards = false, .maxSpeed = 80});
    score3rdStage(true, 1000);
    pros::delay(3000);
    loaderToggle(false, 0);
    score3rdStage(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPoint(34.35, 4, 1500, {.earlyExitRange = 0.3});
    chassis.moveToPose(45.3, 35, 180, 4000, {.forwards = false, .lead = 0.62, .earlyExitRange = 0.3}, false);
    leftMotors.move(110);
    rightMotors.move(5);
    pros::delay(200);
    leftMotors.move(20);
    rightMotors.move(20);
    loaderToggle(true, 0);
}

void RIGHT_LONG() {
    chassis.setPose(0, 0, 14);
    loaderToggle(true, 200);
    storing(true, 0);
    chassis.moveToPoint(6.2, 28.7, 1500, {.earlyExitRange = 3});
    loaderToggle(false, 1000);
    chassis.turnToPoint(32.5, 8, 650, {.forwards = false});
    chassis.moveToPoint(32.5, 8, 1500, {.forwards = false});
    chassis.turnToPoint(32.5, 36, 700, {.forwards = false}, false);
    score3rdStage(true, 1000);
    chassis.moveToPoint(32.5, 36, 1200, {.forwards = false, .maxSpeed = 70}, false);
    loaderToggle(true, 0);
    pros::delay(400);
    storing(true, 100);
    chassis.moveToPoint(32.5, -30, 1500, {.maxSpeed = 67}, false);
    chassis.moveToPoint(32.5, 7, 1000, {.forwards = false, .maxSpeed = 70}, false);
    loaderToggle(false, 0);
    chassis.turnToPoint(4.1, 28.1, 550, {.maxSpeed = 90}, false);
    score1stStage(true, 450);
    chassis.moveToPoint(4.3, 27, 1300, {.maxSpeed = 90}, false);
    pros::delay(2000);
    chassis.moveToPoint(22.5, 19, 2000, {.forwards = false});
    score1stStage(false, 0);
    descore.set_value(false);
    chassis.turnToHeading(14, 700);
    chassis.moveToPoint(23, 30, 2000);

    leftMotors.move(-100);
    rightMotors.move(0);
    pros::delay(150);
    leftMotors.move(-20);
    rightMotors.move(-20);
    pros::delay(1000);
    rightMotors.move(0);
    leftMotors.move(0);
}

void RIGHT_ONLY_LONG() {
    chassis.setPose(0, 0, 14);
    loaderToggle(true, 200);
    storing(true, 0);
    chassis.moveToPoint(6.8, 28.7, 1500, {.earlyExitRange = 3});
    chassis.turnToPoint(31, 10, 900, {.forwards = false, .minSpeed = 20, .earlyExitRange = 0.3});
    chassis.moveToPoint(31, 10, 2000, {.forwards = false, .maxSpeed = 90});
    loaderToggle(true, 0);
    chassis.turnToPoint(33, -20, 700, {}, false);
    // loader
    chassis.moveToPoint(33, -20, 1100, {.maxSpeed = 50}, false);
    chassis.moveToPoint(33, 36, 1300, {.forwards = false, .maxSpeed = 70}, false);
    score3rdStage(true, 0);
    pros::delay(1100);
    chassis.moveToPoint(33, 4, 1500, {.earlyExitRange = 0.3});
    score3rdStage(false, 0);
    loaderToggle(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPose(44.8, 40.5, 180, 4000, {.forwards = false, .lead = 0.6, .earlyExitRange = 0.3}, false);
    leftMotors.move(110);
    rightMotors.move(5);
    pros::delay(200);
    leftMotors.move(20);
    rightMotors.move(20);
    loaderToggle(true, 0);
    pros::delay(1000);
    rightMotors.move(0);
    leftMotors.move(0);
}

void RIGHT_ONLY_LONG_SHORT() {
    chassis.setPose(0, 0, 14);
    descoreToggle(false, 0);
    loaderToggle(true, 280);
    storing(true, 0);
    chassis.moveToPoint(6.8, 28.7, 800, {.earlyExitRange = 3});
    loaderToggle(false, 1200);
    chassis.turnToPoint(31.8, 10, 700, {.forwards = false});
    chassis.moveToPoint(31.8, 10, 900, {.forwards = false, .maxSpeed = 90});
    chassis.turnToPoint(31.8, 36, 700, {.forwards = false}, false);
    chassis.moveToPoint(31.8, 36, 1150, {.forwards = false, .maxSpeed = 90}, false);
    score3rdStage(true, 0);
    pros::delay(600);
    chassis.moveToPoint(31.8, 13, 1000, {});
    score3rdStage(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPose(41.5, 47.5, 180, 2500, {.forwards = false, .lead = 0.6}, false);
    leftMotors.move(110);
    rightMotors.move(5);
    pros::delay(200);
    leftMotors.move(20);
    rightMotors.move(20);
    pros::delay(1000);
    rightMotors.move(0);
    leftMotors.move(0);
}

void AWP_PUSH() {
    // grab teammate ball
    chassis.setPose(0, 0, -90);
    storerToggle(true, 0);
    storing(true, 0);
    chassis.moveToPoint(-15, 0, 400, {.maxSpeed = 90, .earlyExitRange = 1});

    // first loader
    chassis.moveToPoint(38, 0, 1300, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 0.3});
    loaderToggle(true, 800);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(41.55, -33, 180, 940,
                       {.horizontalDrift = 4, .maxSpeed = 40, .minSpeed = 20, .earlyExitRange = 0.2});

    // score long
    chassis.moveToPose(41.45, 24, 180, 1000,
                       {.forwards = false, .horizontalDrift = 4, .maxSpeed = 100, .earlyExitRange = 0.3}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 1100);
    pros::delay(930);
    score3rdStage(false, 400);

    // middle ball 1
    chassis.moveToPoint(40.6, 15, 700, {.maxSpeed = 100, .earlyExitRange = 1});
    store2nd(true, 300);
    chassis.moveToPose(20, 21.5, -70, 1000, {.lead = 0.2, .maxSpeed = 90, .minSpeed = 45, .earlyExitRange = 0.3});

    // middle ball 2
    chassis.moveToPose(-28, 23.5, -90, 1400, {.lead = 0.4, .maxSpeed = 90, .earlyExitRange = 0.3});
    loaderToggle(true, 690);

    // score middle
    chassis.turnToPoint(-14.3, 38.1, 400, {.forwards = false}, false);
    score2ndStage(true, 100);
    chassis.moveToPose(-14.3, 38.1, -133, 1700,
                       {.forwards = false, .horizontalDrift = 4, .lead = 0.2, .maxSpeed = 127, .minSpeed = 10}, false);
    pros::delay(1100);
    middleToggle(false, 0);
    storingIntake.move_voltage(0);
    scoringIntake.move_voltage(-12000);

    // second loader
    chassis.moveToPoint(-54, 2, 1400, {.maxSpeed = 90, .earlyExitRange = 0.3}, false);
    loaderToggle(true, 0);
    storing(true, 0);
    chassis.turnToHeading(180, 600, {.minSpeed = 20});
    chassis.moveToPose(-54, -42.5, 180, 1100,
                       {.horizontalDrift = 4, .maxSpeed = 40, .minSpeed = 25, .earlyExitRange = 0.2}, false);

    // score long again
    score3rdStage(true, 1000);
    chassis.moveToPoint(-54, 30, 1500, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.3});
    pros::delay(2000);
}

void AWP_NOPUSH() {
    // grab teammate ball
    chassis.setPose(0, 0, -90);
    storerToggle(true, 0);
    storing(true, 0);

    // first loader
    chassis.moveToPoint(38, 0, 1300, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 0.3});
    loaderToggle(true, 800);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(41.55, -33, 180, 940,
                       {.horizontalDrift = 4, .maxSpeed = 40, .minSpeed = 20, .earlyExitRange = 0.2});

    // score long
    chassis.moveToPose(41.45, 24, 180, 1000,
                       {.forwards = false, .horizontalDrift = 4, .maxSpeed = 100, .earlyExitRange = 0.3}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 1100);
    pros::delay(930);
    score3rdStage(false, 300);

    // middle ball 1
    chassis.moveToPoint(40.6, 15, 700, {.maxSpeed = 100, .earlyExitRange = 1});
    store2nd(true, 300);
    chassis.moveToPose(20, 21.5, -70, 1000, {.lead = 0.2, .maxSpeed = 90, .minSpeed = 45, .earlyExitRange = 0.3});

    // middle ball 2
    chassis.moveToPose(-28, 23.5, -90, 1400, {.lead = 0.4, .maxSpeed = 90, .earlyExitRange = 0.3});
    loaderToggle(true, 650);

    // score middle
    chassis.turnToPoint(-14.3, 38.1, 400, {.forwards = false}, false);
    score2ndStage(true, 100);
    chassis.moveToPose(-14.3, 38.1, -133, 1700,
                       {.forwards = false, .horizontalDrift = 4, .lead = 0.2, .maxSpeed = 127, .minSpeed = 10}, false);
    pros::delay(1100);
    middleToggle(false, 0);
    storingIntake.move_voltage(0);
    scoringIntake.move_voltage(-12000);

    // second loader
    chassis.moveToPoint(-54, 2, 1400, {.maxSpeed = 90, .earlyExitRange = 0.3}, false);
    loaderToggle(true, 0);
    storing(true, 0);
    chassis.turnToHeading(180, 600, {.minSpeed = 20});
    chassis.moveToPose(-54, -42.5, 180, 1100,
                       {.horizontalDrift = 4, .maxSpeed = 40, .minSpeed = 25, .earlyExitRange = 0.2}, false);

    // score long again
    score3rdStage(true, 1000);
    chassis.moveToPoint(-54, 30, 1500, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.3});
    pros::delay(2000);
}

ASSET(testing_txt);

void SKILLS() {
    // middle
    // antiJam();

    chassis.setPose(0, 0, -14);
    storing(true, 0);
    chassis.moveToPoint(-4, 27.5, 1500, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToPoint(8.05, 36.63, 800, {.forwards = false, .minSpeed = 20});
    chassis.moveToPose(8.05, 36.63, -131.3, 2000, {.forwards = false, .earlyExitRange = 0.2});
    score2ndStage(true, 500);
    pros::delay(2000);

    // first loader
    middleToggle(false, 0);
    scoringIntake.move_voltage(-12000);
    chassis.moveToPoint(-31.8, 2.2, 2600, {.maxSpeed = 100, .earlyExitRange = 0.2});
    loaderToggle(true, 200);
    chassis.turnToHeading(180, 600);
    storing(true, 300);
    chassis.moveToPoint(-31.8, -22, 700, {.maxSpeed = 50});
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(40);
    rightMotors.move(40);
    pros::delay(1400);
    setLastPose();

    // move opposite
    chassis.moveToPoint(-31.8, -3, 1200, {.forwards = false}, false);
    loaderToggle(false, 0);
    chassis.turnToPoint(-44, 6, 600, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-44, 6, 1000, {.minSpeed = 20, .earlyExitRange = 2});
    // chassis.turnToHeading(180, 800, {.minSpeed = 25});
    chassis.turnToPoint(-44, 85, 500, {}, false);
    storing(false, 0);
    chassis.moveToPose(-44, 85, 0, 3000, {}, false);
    chassis.setPose(0 + mmToInches(distance_left.get()), chassis.getPose().y, chassis.getPose().theta);
    chassis.turnToPoint(0 + mmToInches(440), 86, 500, {.forwards = false});

    // score long
    chassis.moveToPoint(0 + mmToInches(440), 85, 900, {.forwards = false});
    chassis.turnToHeading(0, 650);
    chassis.moveToPoint(0 + mmToInches(440), 60, 1100, {.forwards = false, .maxSpeed = 60}, false);
    score3rdStage(true, 0);
    loaderToggle(true, 0);
    pros::delay(1500);
    storing(true, 300);
    chassis.moveToPoint(0 + mmToInches(440), 120, 1400, {.maxSpeed = 50}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(40);
    rightMotors.move(40);
    pros::delay(1500);
    setLastPose();
    chassis.moveToPoint(0 + mmToInches(440), 60, 1200, {.forwards = false, .maxSpeed = 75}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 0);
    pros::delay(1500);

    // clear zone
    chassis.moveToPoint(0 + mmToInches(850), 120, 1300, {.maxSpeed = 80, .earlyExitRange = 5});
    chassis.turnToHeading(75, 800, {}, false);
    storing(true, 0);
    while (imu.get_pitch() > -0.15) {
        rightMotors.move(75);
        leftMotors.move(65);
    }
    pros::delay(50);
    rightMotors.move(0);
    leftMotors.move(0);
    pros::delay(200);
    rightMotors.move(70);
    leftMotors.move(60);
    pros::delay(2300);
    loaderToggle(false, 400);
    rightMotors.move_voltage(0);
    leftMotors.move_voltage(0);
    pros::delay(80);
    chassis.turnToHeading(100, 600, {.minSpeed = 30, .earlyExitRange = 3}, false);
    rightMotors.move(-40);
    leftMotors.move(-25);
    pros::delay(1800);
    chassis.turnToHeading(90, 600, {.minSpeed = 35, .earlyExitRange = 1}, false);
    chassis.setPose(0, 0 - mmToInches(distance_left.get()), chassis.getPose().theta);

    // middle again
    chassis.turnToPoint(8.5, -37, 650, {.minSpeed = 20, .earlyExitRange = 5});
    store2nd(true, 0);
    chassis.moveToPoint(8.5, -37, 1500, {.maxSpeed = 80, .earlyExitRange = 1});
    chassis.moveToPoint(6, -44.5, 1500);
    chassis.turnToPoint(-1.9, -51.2, 900, {.forwards = false, .maxSpeed = 100});
    loaderToggle(true, 0);
    chassis.moveToPoint(-1.9, -51.2, 1200, {.forwards = false});
    score2ndStage(true, 800);
    pros::delay(3500);
    loaderToggle(false, 0);
    // middleToggle(false, 0);
    // scoringIntake.move_voltage(-12000);

    // third loader
    chassis.moveToPoint(38, -15, 1400, {.maxSpeed = 100, .earlyExitRange = 2}, false);
    chassis.turnToHeading(0, 800);
    storing(true, 0);
    loaderToggle(true, 0);
    chassis.moveToPoint(38, 15, 1200, {.maxSpeed = 50}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(40);
    rightMotors.move(40);
    pros::delay(1400);
    setLastPose();

    // move opposite
    chassis.moveToPoint(38, -10, 1200, {.forwards = false, .maxSpeed = 80, .minSpeed = 20, .earlyExitRange = 1},false);
    loaderToggle(false, 0);
    chassis.turnToPoint(51, -17, 800, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(51, -17, 1200, {.minSpeed = 20, .earlyExitRange = 2});
    chassis.turnToHeading(180, 800);
    chassis.moveToPose(51, -100, 180, 2000, {.maxSpeed = 110, .earlyExitRange = 1}, false);
    // chassis.setPose()
    chassis.setPose(0 - mmToInches(distance_left.get()), -100, chassis.getPose().theta);
    chassis.turnToHeading(90, 800, {.earlyExitRange = 3});
    chassis.moveToPoint(0 - mmToInches(415), -100, 1200, {.forwards = false, .earlyExitRange = 1});

    // score long
    chassis.turnToHeading(180, 800, {.earlyExitRange = 3});
    chassis.moveToPoint(0 - mmToInches(415), -75, 1200, {.forwards = false, .maxSpeed = 70, .earlyExitRange = 1},
                        false);
    score3rdStage(true, 0);
    loaderToggle(true, 0);
    pros::delay(1500);
    score3rdStage(false, 0);
    storing(true, 0);
    chassis.moveToPoint(0 - mmToInches(415), -120, 1400, {.maxSpeed = 55}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(40);
    rightMotors.move(40);
    pros::delay(1200);
    setLastPose();
    chassis.moveToPoint(0 - mmToInches(415), -75, 1200, {.forwards = false, .maxSpeed = 70}, false);
    score3rdStage(true, 0);
    loaderToggle(false, 500);
    pros::delay(1500);

    // clear zone again
    chassis.moveToPoint(0 - mmToInches(900), -150, 1400, {.maxSpeed = 80, .earlyExitRange = 5});
    chassis.turnToHeading(-105, 800, {.earlyExitRange = 5}, false);
    storing(true, 10);
    score3rdStage(true, 0);
    while (imu.get_pitch() > -0.15) {
        rightMotors.move(75);
        leftMotors.move(65);
    }
    pros::delay(50);
    rightMotors.move(0);
    leftMotors.move(0);
    pros::delay(100);
    rightMotors.move(70);
    leftMotors.move(60);
    pros::delay(850);
       rightMotors.move(0);
    leftMotors.move(0);
}

void TEST() {
    chassis.setPose(0, 0, 0);
    storing(true, 0);
    pros::delay(3000);
    score2ndStage(true, 0);
    // reverse(true,0);
    // chassis.moveToWallDistance(300, 0, 4000, {.forwards = true, .maxSpeed = 80});
}

namespace {
void score3rdStage(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        while (storingIntake.get_torque() > 1000000) {
            upperStoring.move_voltage(state ? -12000 : 0);
            lowerStoring.move_voltage(state ? -12000 : 0);
            scoringIntake.move_voltage(state ? -12000 : 0);
            pros::delay(100);
        }
        middleToggle(false, 0);
        storerToggle(true, 0);
        upperStoring.move_voltage(state ? 12000 : 0);
        lowerStoring.move_voltage(state ? 12000 : 0);
        scoringIntake.move_voltage(state ? 12000 : 0);
    });
}

void reverse(bool state, int waitTime) {
    pros::delay(waitTime);
    while ((backop.get_proximity() > 200 && opticalBlock(backop.get_hue())) ||
           ((frontop.get_proximity() > 200) && opticalBlock(frontop.get_hue()))) {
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
        lowerStoring.move_voltage(state ? 6000 : 0);
        upperStoring.move_voltage(state ? 7500 : 0);
        scoringIntake.move_voltage(state ? -3000 : 0);
        pros::delay(300);
        storingIntake.move_voltage(state ? 7800 : 0);
        scoringIntake.move_voltage(state ? -5200 : 0);
        pros::delay(500);
        storingIntake.move_voltage(state ? 6000 : 0);
        scoringIntake.move_voltage(state ? -3000 : 0);
    });
}

void score2ndStage2(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        reverse(true, 0);
        middleToggle(true, 0);
        if (state) storerToggle(true, 0);
        pros::delay(50);
        storingIntake.move_voltage(state ? 8000 : 0);
        scoringIntake.move_voltage(state ? -4000 : 0);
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
        storingIntake.move_voltage(state ? -6000 : 0);
        scoringIntake.move_voltage(state ? -12000 : 0);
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
} // namespace control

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