#include "lemlib/asset.hpp"
#include "main.h"
#include "lemlib/api.hpp"
#include "globals.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/motors.h"

namespace {
pros::Task* wiggleTask = nullptr;
int perWiggleTime = 200;
double lastX, lastY;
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
} // namespace

void QUAL_LEFT() {
    chassis.setPose(0, 0, -14);
    loaderToggle(true, 700);
    store2nd(true, 800);
    chassis.moveToPoint(-5.7, 28, 1500, {.maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToHeading(-131.3, 600, {.minSpeed = 20}, false);
    store2nd(false, 200);
    chassis.moveToPose(7.9, 37, -131.3, 2000, {.forwards = false, .earlyExitRange = 0.2});
    score2ndStage2(true, 900);
    pros::delay(1100);
    storing(true, 0);
    pros::delay(100);
    chassis.moveToPoint(-31, 2.2, 2600, {.maxSpeed = 100, .earlyExitRange = 0.2});
    chassis.turnToHeading(180, 600);
    chassis.moveToPoint(-32, -22, 1400, {.maxSpeed = 50});
    chassis.waitUntilDone();
    chassis.moveToPoint(-32.2, 24, 2000, {.forwards = false, .maxSpeed = 65});
    score3rdStage(true, 1400);
    pros::delay(2100);
    loaderToggle(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPoint(-32.2, 24, 2000, {.forwards = false, .maxSpeed = 65});
    chassis.moveToPoint(-32.2, 13, 2000, {.maxSpeed = 80});
    chassis.moveToPoint(-32.2, 28, 2000, {.forwards = false, .maxSpeed = 100});
}

void QUAL_RIGHT() {
    chassis.setPose(0, 0, 14);
    loaderToggle(true, 800);
    storing(true, 800);
    chassis.moveToPose(6.0, 28.5, 14, 1500, {.earlyExitRange = 3});
    loaderToggle(false, 1500);
    chassis.turnToHeading(-49, 800, {.minSpeed = 20});
    chassis.moveToPose(-2.9, 35.4, -49, 2000, {});
    score1stStage(true, 600);
    pros::delay(1400);
    storing(true, 0);
    chassis.moveToPoint(32, 4, 2000, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 3});
    chassis.turnToHeading(180, 800);
    loaderToggle(true, 200);
    chassis.moveToPose(35, -22, 180, 1000, {});
    pros::delay(1800);
    chassis.moveToPose(35, 22, 180, 2000, {.forwards = false});
    loaderToggle(false, 0);
    score3rdStage(true, 1000);
    pros::delay(3000);
    score3rdStage(false, 0);
    chassis.moveToPose(35, 3, 180, 1500, {.lead = 0.6, .earlyExitRange = 3});
    chassis.moveToPose(44, 42, 178, 4000, {.forwards = false, .lead = 0.4, .maxSpeed = 60, .earlyExitRange = 2});
}

void AWP() {
    chassis.setPose(0, 0, -90);
    storerToggle(true, 0);
    storing(true, 0);
    // chassis.moveToPoint(-15, 0, 600, {});
    // pros::delay(100);
    // chassis.moveToPoint(-5, 0, 300, {});
    chassis.moveToPoint(38.5, 0, 1300, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 0.3});
    loaderToggle(true, 800);
    chassis.turnToHeading(180, 600);
    chassis.moveToPose(41.5, -30, 180, 1360,
                       {.horizontalDrift = 4, .maxSpeed = 40, .minSpeed = 20, .earlyExitRange = 0.2});
    chassis.moveToPose(42, 24, 180, 1500,
                       {.forwards = false, .horizontalDrift = 4, .maxSpeed = 100, .earlyExitRange = 0.3});
    score3rdStage(true, 1000);
    loaderToggle(false, 1100);
    pros::delay(1800);
    score3rdStage(false, 0);
    store2nd(true, 300);
    chassis.moveToPose(20, 18, -70, 1040, {.lead = 0.2, .maxSpeed = 90, .minSpeed = 45, .earlyExitRange = 0.3});
    loaderToggle(true, 900);
    chassis.moveToPose(-28, 23.5, -90, 1400, {.lead = 0.4, .maxSpeed = 90, .earlyExitRange = 0.3});
    loaderToggle(false, 500);
    loaderToggle(true, 1180);
    chassis.turnToHeading(-133, 400);
    // score1stStage(true, 350);
    // score1stStage(false, 400);
    chassis.moveToPose(-14.5, 38.5, -133, 1800,
                       {.forwards = false, .horizontalDrift = 4, .lead = 0.2, .maxSpeed = 127, .minSpeed = 10});
    scoringIntake.move_voltage(-12000);
    pros::delay(80);
    scoringIntake.move_voltage(0);
    score2ndStage2(true, 400);
    pros::delay(1700);
    storing(true, 0);
    chassis.moveToPoint(-55, 2, 1400, {.maxSpeed = 90, .earlyExitRange = 0.3});
    loaderToggle(true, 1000);
    chassis.turnToHeading(180, 600, {.minSpeed = 20});
    chassis.moveToPose(-52.5, -35, 180, 1460,
                       {.horizontalDrift = 4, .maxSpeed = 40, .minSpeed = 25, .earlyExitRange = 0.2});
    chassis.moveToPoint(-51, 30, 2000, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.3});
    score3rdStage(true, 1350);
    pros::delay(2000);
}

void ELIM_LEFT() {
    leftMotors.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    rightMotors.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    rightMotors.move_voltage(12000);
    leftMotors.move_voltage(12000);
    pros::delay(150);
    rightMotors.move_voltage(0);
    leftMotors.move_voltage(0);
}

void ELIM_RIGHT() {
    chassis.setPose(0, 0, 14);
    loaderToggle(true, 700);
    storing(true, 800);
    chassis.moveToPoint(6.0, 28.5, 1300, {.earlyExitRange = 0.2});
    // loaderToggle(false, 1500);
    chassis.turnToHeading(-37, 800, {.minSpeed = 20});
    chassis.moveToPoint(30, 2, 1650, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.2});
    chassis.turnToHeading(180, 800);
    chassis.moveToPoint(33, 22, 1100, {.forwards = false}, false);
    score3rdStage(true, 0);
    loaderToggle(true, 1650);
    pros::delay(1700);
    storing(true, 0);
    // chassis.moveToPoint(35, -22, 2000, {.maxSpeed = 127, .earlyExitRange = 3});
    // chassis.moveToPoint(32, 4, 2000, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 3});
    // chassis.turnToHeading(180, 800);
    chassis.moveToPoint(33, 0, 1100, {.minSpeed = 25});
    chassis.moveToPoint(33, -32, 1200, {.maxSpeed = 40, .earlyExitRange = 0.2});
    chassis.moveToPoint(33, 22, 2000, {.forwards = false, .maxSpeed = 80});
    score3rdStage(true, 1000);
    loaderToggle(false, 1500);
    pros::delay(2100);
    // score3rdStage(false, 0);
    descoreToggle(false, 0);
    chassis.moveToPoint(33, 13, 1000, {.maxSpeed = 60});
    chassis.moveToPoint(33, 28, 1000, {.forwards = false, .maxSpeed = 80, .minSpeed = 70});

    //     chassis.moveToPoint(33, 3, 2000, {.earlyExitRange = 0.2});
    //     chassis.turnToHeading(-140, 400, {.minSpeed = 20});
    //     chassis.moveToPoint(43.5, 18, 4000, {.forwards = false, .maxSpeed = 90, .earlyExitRange = 0.2});
    //     chassis.turnToHeading(180, 600);
    //     chassis.moveToPose(43.5, 35, 180, 4000, {.forwards = false, .maxSpeed = 80, .earlyExitRange = 0.2});
}

ASSET(testing_txt);

void SKILLS() {
    chassis.setPose(0, 0, -14);
    store2nd(true, 0);

    chassis.moveToPoint(-5, 19, 900, {.maxSpeed = 80, .earlyExitRange = 1}, false);
    store2nd(false, 150);
    chassis.moveToPoint(-6.5, 26.5, 1000);
    chassis.turnToPoint(6.25, 33, 700, {.forwards = false, .maxSpeed = 90});
    chassis.moveToPoint(6.25, 33, 1300, {.forwards = false}, false);
    // chassis.swingToHeading(-118, lemlib::DriveSide::LEFT, 700, {}, false);
    score2ndStage2(true, 5);
    scoringIntake.move_voltage(9000); 
    // loader
    pros::delay(2000);
    score3rdStage(true, 0);
    chassis.moveToPoint(-32, 2.2, 1400, {.maxSpeed = 100, .earlyExitRange = 1});
    chassis.turnToHeading(-180, 800, {});
    loaderToggle(true, 0);
    storing(true, 500);
    chassis.moveToPoint(-32, -22, 1200, {.maxSpeed = 50, .earlyExitRange = 1}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1400);
    setLastPose();
    chassis.moveToPoint(-32, 0, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 10, .earlyExitRange = 2});
    chassis.turnToPoint(-37.5, 10, 1200, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    loaderToggle(false, 0);
    chassis.moveToPoint(-37.5, 10, 1200, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.turnToHeading(180, 800, {.minSpeed = 25});
    chassis.moveToPoint(-37.5, 84, 5000, {.forwards = false, .maxSpeed = 110, .earlyExitRange = 1});
    chassis.turnToHeading(-90, 1000, {.minSpeed = 20, .earlyExitRange = 1});
    // score long
    chassis.moveToPoint(-26.7, 84, 2000, {.forwards = false});
    chassis.turnToHeading(0, 800);
    chassis.moveToPoint(-26.7, 70, 1200, {.forwards = false, .maxSpeed = 60}, false);
    //
    // scoringIntake.move_voltage(-10000);
    // pros::delay(300);
    //
    score3rdStage(true, 0);
    pros::delay(1500);
    loaderToggle(true, 0);
    storing(true, 0);
    chassis.moveToPoint(-26.7, 120, 1400, {.maxSpeed = 50}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1500);
    setLastPose();
    chassis.moveToPoint(-26.7, 70, 1200, {.forwards = false, .maxSpeed = 75}, false);
    //
    // scoringIntake.move_voltage(-10000);
    // pros::delay(300);
    //
    score3rdStage(true, 0);
    loaderToggle(false, 0);
    pros::delay(1500);
    // clear zone
    // chassis.moveToPoint(-32, 85, 1200, {.maxSpeed = 80}, false);
    // chassis.turnToPoint(-15, 115, 700, {.earlyExitRange = 5});
    chassis.moveToPoint(-7, 115, 1200, {.maxSpeed = 80, .earlyExitRange = 5});
    chassis.turnToHeading(86, 800, {}, false);
    storing(true, 0);
    // loaderToggle(true, 600);
    // descoreToggle(true, 0);
    while (imu.get_pitch() < 1.5) {
        rightMotors.move(100);
        leftMotors.move(80);
    }
    rightMotors.move(87);
    leftMotors.move(67);

    pros::delay(2100);

    loaderToggle(false, 400);
    descoreToggle(false, 0);
    rightMotors.move_voltage(0);
    leftMotors.move_voltage(0);
    pros::delay(100);
    chassis.turnToHeading(100, 800, {.minSpeed = 30, .earlyExitRange = 3}, false);
    rightMotors.move(-45);
    leftMotors.move(-30);
    pros::delay(1800);
    chassis.turnToHeading(90, 600, {.minSpeed = 35, .earlyExitRange = 1}, false);
    chassis.setPose(0, 0, chassis.getPose().theta);
    // middle again
    chassis.turnToPoint(8, -37, 800, {.minSpeed = 20, .earlyExitRange = 5});
    store2nd(true, 0);
    chassis.moveToPoint(8, -37, 1500, {.maxSpeed = 80, .earlyExitRange = 1});
    chassis.moveToPoint(6, -44.5, 1500);
    chassis.turnToPoint(-2.9, -48.68, 900, {.forwards = false, .maxSpeed = 100});
    chassis.moveToPoint(-2.9, -48.68, 1200, {.forwards = false}, false);
    scoringIntake.move(-12000);
    storingIntake.move(-12000);
    pros::delay(100);
    score2ndStage2(true, 0);
    scoringIntake.move_voltage(10000);
    pros::delay(3200);
    // third loader
    //
    scoringIntake.move_voltage(-10000);
    pros::delay(300);
    //
    score3rdStage(true, 0);
    chassis.moveToPoint(34, -15, 1400, {.maxSpeed = 100, .earlyExitRange = 2});
    chassis.turnToHeading(0, 800);
    storing(true, 0);
    loaderToggle(true, 0);
    chassis.moveToPoint(34, 15, 1200, {.maxSpeed = 50}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(35);
    rightMotors.move(35);
    pros::delay(1400);
    setLastPose();
    loaderToggle(false, 900);
    chassis.moveToPoint(34, -10, 1200, {.forwards = false, .maxSpeed = 80, .minSpeed = 20, .earlyExitRange = 1});
    chassis.turnToPoint(20, -18, 800, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(20, -18, 1200, {.minSpeed = 20, .earlyExitRange = 2});
    chassis.turnToHeading(180, 800);
    chassis.moveToPoint(20, -103, 1800, {.maxSpeed = 110, .earlyExitRange = 2});
    chassis.turnToHeading(90, 800, {.earlyExitRange = 3});
    chassis.moveToPoint(34.8, -103, 1200, {.earlyExitRange = 1});
    chassis.turnToHeading(180, 800, {.earlyExitRange = 3});
    chassis.moveToPoint(34.8, -80, 1200, {.forwards = false, .maxSpeed = 70, .earlyExitRange = 1}, false);
    //
    // scoringIntake.move_voltage(-10000);
    // pros::delay(300);
    //
    score3rdStage(true, 0);
    pros::delay(1500);
    score3rdStage(false, 0);
    storing(true, 0);
    loaderToggle(true, 0);
    chassis.moveToPoint(34.78, -120, 1400, {.maxSpeed = 50}, false);
    chassis.waitUntilDone();
    savePose();
    leftMotors.move(40);
    rightMotors.move(40);
    pros::delay(1200);
    setLastPose();
    chassis.moveToPoint(34.8, -80, 1200, {.forwards = false, .maxSpeed = 70}, false);
    //
    // scoringIntake.move_voltage(-10000);
    // pros::delay(200);
    //
    score3rdStage(true, 0);
    pros::delay(1000);
    loaderToggle(false, 0);
    chassis.moveToPoint(2, -150, 1200, {.maxSpeed = 80, .earlyExitRange = 5});
    chassis.turnToHeading(-105, 800, {.earlyExitRange = 5}, false);
    // descoreToggle(true, 0);
    score3rdStage(true, 0);
    // loaderToggle(true, 0);
    while (imu.get_pitch() < 1.5) {
        rightMotors.move(100);
        leftMotors.move(80);
    }
    rightMotors.move(75);
    leftMotors.move(55);

    pros::delay(1270);

    rightMotors.move(0);
    leftMotors.move(0);
}

void TEST() {
    // chassis.setPose(-66, 33, 180);
    // chassis.moveToPose(-66, 20, 180, 2500, {}, false);
    // score3rdStage(false, 0);
    // chassis.turnToHeading(130, 1000, {.minSpeed = 25});
    // chassis.moveToPose(-35, -3, 90, 2000, { .lead = 0.45, .minSpeed = 10, .earlyExitRange = 0.2});
    // chassis.swingToHeading(90,lemlib::DriveSide::LEFT,1000);
    // descoreToggle (true,100);
    // score1stStage(true, 10);
    // chassis.moveToPoint(60,-8,8000,{.maxSpeed = 110,.minSpeed =110});
    while (imu.get_pitch() < 1.5) {
        rightMotors.move(92);
        leftMotors.move(72);
    }
    rightMotors.move(80);
    leftMotors.move(60);

    pros::delay(2050);
}

namespace {
void score3rdStage(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        middleToggle(false, 0);
        storerToggle(false, 0);
        storingIntake.move_voltage(state ? 12000 : 0);
        scoringIntake.move_voltage(state ? 12000 : 0);
    });
}

void score2ndStage(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        middleToggle(true, 0);
        if (state) storerToggle(false, 0);
        pros::Task([=] {
            pros::delay(600);
            storerToggle(true, 0);
        });
        storingIntake.move_voltage(state ? 12000 : 0);
        scoringIntake.move_voltage(state ? 6000 : 0);
    });
}

void score2ndStage2(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        middleToggle(true, 0);
        if (state) storerToggle(true, 0);
        storingIntake.move_voltage(state ? 12000 : 0);
        scoringIntake.move_voltage(state ? 12000 : 0);
    });
}

void store2nd(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        if (state) storerToggle(true, 0);

        storingIntake.move(state ? 11000 : 0);
        scoringIntake.move(state ? -5000 : 0);
    });
}

void score1stStage(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        storingIntake.move_voltage(state ? -12000 : 0);
        scoringIntake.move_voltage(state ? -11000 : 0);
    });
}

void storing(bool state, int waitTime) {
    pros::Task([=] {
        pros::delay(waitTime);
        storerToggle(true, 0);
        middleToggle(false, 0);
        storingIntake.move_voltage(state ? 12000 : 0);
        scoringIntake.move_voltage(state ? 12000 : 0);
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

void setLastPose() { chassis.setPose(lastX, lastY, chassis.getPose().theta); }

} // namespace