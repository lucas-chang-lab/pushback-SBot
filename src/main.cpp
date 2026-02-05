#include "main.h"
#include "lemlib/api.hpp"
#include "autons.hpp"
#include "globals.hpp"
#include "lemlib/timer.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include <iostream>

pros::Controller controller(pros::E_CONTROLLER_MASTER);

namespace control {
void preauton();
void botDrive();
void intakeControl();
void setUpKeyBind();
void rumble();
bool opticalBlock(int hue);
} // namespace control

namespace autonSelecter {

static int lcd_buttons_rising(); // LCD rising-edge helper
static void screenTaskFn();
} // namespace autonSelecter

const char* AUTON_NAMES[] = {"LEFT_MIDDLE",  "LEFT_LONG",       "LEFT_ONLY_LONG",        "LEFT_ONLY_LONG_SHORT",
                             "RIGHT_MIDDLE", "RIGHT_ONLY_LONG", "RIGHT_ONLY_LONG_SHORT", "AWP_PUSH",
                             "AWP_NOPUSH",   "SKILLS"};
const int AUTON_COUNT = 10;
bool auton_started = false;
int current_auton = 4;
double auton_time = 0;

void initialize() {
    pros::lcd::initialize();
    chassis.calibrate();
    control::preauton();

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    // pros::Task screenTask([&]() {
    //     while (true) {
    //         // print robot location to the brain screen
    //         pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
    //         pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
    //         pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
    //         // pros::lcd::print(4, "auto idx = %d ", current_auton);
    //         // // pros::lcd::print(5, "auton time: %.2f ms", auton_time);
    //         // pros::lcd::print(5, "torque %f", upperStoring.get_torque());
    //         // pros::lcd::print(5, "auton time: %.2f ms", auton_time);
    //         // pros::lcd::print(6, "Distance: %d", distance_left.get());
    //         // pros::lcd::print(6, "Back Proximity: %d", backop.get_proximity());
    //         // pros::lcd::print(6, "LOWER: %f", lowerStoring.get_temperature());
    //         // pros::lcd::print(7, "UPPER: %f", upperStoring.get_temperature());
            
    //         pros::lcd::print(5, "IMU: %d", imu.get_pitch());

    //         // pros::lcd::print(7, "RightMotor Watt: %f", rightMotors.get_power()); // heading
    //         //  log position telemetry
    //         lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
    //         // delay to save resources
    //         pros::delay(50);
    //     }
    // });

    // static pros::Task screenTask([]() { autonSelecter::screenTaskFn(); }, "screenTask");

    pros::Task(
        []() {
            while (true) {
                controller.print(0, 0, "%s", AUTON_NAMES[current_auton]);
                pros::delay(100);
            }
        },
        "idleTask");
}

void disabled() {}

void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

void autonomous() {
    auton_started = true;
    auton_time = 0;
    uint32_t start = pros::millis();
    descore.set_value(1);
    switch (current_auton) {
        // switch to ELIMRIGHT and ELIMLEFT during elim
        case 0: LEFT_MIDDLE(); break;
        case 1: LEFT_LONG(); break;
        case 2: LEFT_ONLY_LONG(); break;
        case 3: LEFT_ONLY_LONG_SHORT(); break;
        case 4: RIGHT_MIDDLE(); break;
        case 5: RIGHT_ONLY_LONG(); break;
        case 6: RIGHT_ONLY_LONG_SHORT(); break;
        case 7: AWP_PUSH(); break;
        case 8: AWP_NOPUSH(); break;
        case 9: SKILLS(); break; // SKILLS();

        default: break;
    }
    auton_time = (pros::millis() - start) / 1000.0;
}

namespace autonSelecter {

static int prev_btns = 0;

static int lcd_buttons_rising() {
    int now = pros::lcd::read_buttons();
    int rising = now & (~prev_btns);
    prev_btns = now;
    return rising;
}

static void screenTaskFn() {
    while (true) {
        // Status / telemetry
        pros::lcd::print(0, "Auton: %s (%d/%d)", AUTON_NAMES[current_auton], current_auton + 1, AUTON_COUNT);
        if (!imu.is_calibrating()) pros::lcd::print(1, "Heading: %.5f deg", imu.get_heading());
        else pros::lcd::print(1, "Heading: (calibrating)");

        pros::lcd::print(6, "[L]/[R] Auton Select");
        pros::lcd::print(7, "[C] IMU reset");

        pros::lcd::print(3, "X: %f", chassis.getPose().x);
        pros::lcd::print(4, "Y: %f", chassis.getPose().y);
        pros::lcd::print(5, "Theta: %f", chassis.getPose().theta);
        if (rightMotors.get_brake_mode() == pros::MotorBrake::brake) {
            pros::lcd::print(6, "right brake");
        } else {
            pros::lcd::print(6, "right else");
        }
        if (leftMotors.get_brake_mode() == pros::MotorBrake::brake) {
            pros::lcd::print(7, "left brake");
        } else {
            pros::lcd::print(7, "left else");
        }
        lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());

        // --- THIS PART WAS UNREACHABLE BEFORE, NOW IT'S INSIDE THE LOOP ---
        if (!auton_started) {
            int rising = lcd_buttons_rising(); // read ONCE per loop

            // Change auton with left/right
            if (rising & LCD_BTN_LEFT) {
                // if you want LEFT to go backward:
                current_auton = (current_auton - 1 + AUTON_COUNT) % AUTON_COUNT;
            }
            if (rising & LCD_BTN_RIGHT) { current_auton = (current_auton + 1) % AUTON_COUNT; }

            // Center button: IMU reset
            if (rising & LCD_BTN_CENTER) {
                // pros::lcd::print(3, "IMU: Resetting...");
                // imu.reset();
                // while (imu.is_calibrating()) pros::delay(100);
                // imu.tare_heading();
                // pros::lcd::print(3, "IMU: Ready       ");
                // chassis.calibrate();
            }
        } else {
            // Still call to clear the rising edge even when locked
            (void)lcd_buttons_rising();
        }

        pros::delay(100); // loop delay
    }
}

} // namespace autonSelecter

double turnCurve = 4.9;
double forwardCurve = 3.8;
bool loader_on = false;
bool parker_on = false;
bool store_on = false; // close
bool descore_on = true;
bool midDescore_on = false;
bool isParking = false;
bool middle_on = false;
bool middle_fullSpeed = false;
bool midstuck = false;

void opcontrol() {
    control::preauton();
    control::rumble();
    RIGHT_ONLY_LONG();
    // controller
    // loop to continuously update motors
    control::preauton();
    control::rumble();
    descore.set_value(true);
    leftMotors.set_brake_mode(pros::MotorBrake::brake);
    rightMotors.set_brake_mode(pros::MotorBrake::brake);
    

    pros::Task([=] {
        while (true) {
            printf("IMU pitch: %.2f\n", imu.get_pitch());
            while ((mid.get_proximity() > 200 && control::opticalBlock(mid.get_hue())) && middle_on == false) {
                scoringIntake.move_voltage(-12000);
                midstuck = true;

                pros::delay(5);
            }
            midstuck = false;
            pros::delay(1);
            
        }
    });
    while (true) {
        control::botDrive();
        control::intakeControl();
        control::setUpKeyBind();

        pros::delay(10);
        // printf("IMU pitch: %.2f\n", imu.get_pitch());
        // printf("Right Torque: %.2f\n", rightMotors.get_torque());
        // printf("Left Torque: %.2f\n", leftMotors.get_torque());
    }
}

namespace control {
void preauton() {
    scoringIntake.set_brake_mode(pros::MotorBrake::coast);
    storingIntake.set_brake_mode(pros::MotorBrake::coast);
    leftMotors.set_brake_mode(pros::MotorBrake::brake);
    rightMotors.set_brake_mode(pros::MotorBrake::brake);

    loader.set_value(loader_on);
    // descore.set_value(descore_on);
    middle.set_value(middle_on);
    storer.set_value(store_on);
    parker.set_value(parker_on);
}

void botDrive() {
    // double a1_raw = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X); // turn
    // double a2_raw = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);  // forward
    // double a1 = a1_raw / 127.0 * 100.0;
    // double a2 = a2_raw / 127.0 * 100.0;
    // double curvea2 = (powf(M_E, -(forwardCurve / 10.0)) +
    //           powf(M_E, (fabs(a2) - 100.0) / 10.0) *
    //               (1 - powf(M_E, -(forwardCurve / 10.0)))) *
    //          a2;
    // double curvea1 = (powf(M_E, -(turnCurve / 10.0)) +
    //           powf(M_E, (fabs(a1) - 100.0) / 10.0) *
    //               (1 - powf(M_E, -(turnCurve / 10.0)))) *
    //          a1;
    // double driveL_pct = curvea1 + curvea2;
    // double driveR_pct = curvea2 - curvea1;
    // driveL_pct = std::clamp(driveL_pct, -100.0, 100.0);
    // driveR_pct = std::clamp(driveR_pct, -100.0, 100.0);
    // double driveL_cmd = driveL_pct * 1.27;
    // double driveR_cmd = driveR_pct * 1.27;
    // leftMotors.move(driveL_cmd);
    leftMotors.set_brake_mode(pros::MotorBrake::brake);
    rightMotors.set_brake_mode(pros::MotorBrake::brake);
    // rightMotors.move(driveR_cmd);
    int leftY = (controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y));
    int rightX = (controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)); // skill 0.87
    // skills is 0.87
    chassis.arcade(leftY, rightX, false, 0.475);
    // chassis.arcade(leftY * 0.87, rightX * 0.87, false, 0.5); // skill 0.87
    pros::delay(25);
}

void intakeControl() {
    bool r1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
    bool r2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);

    if (r1) {
        if (middle_on) {
            scoringIntake.move_voltage(-4000);
            storingIntake.move_voltage(-8000);
        } else {
            scoringIntake.move_voltage(-12000);
            storingIntake.move_voltage(-12000);  // normal -12000
            // upperStoring.move_voltage(-8000); // skill: upper -8000 , 
            // lowerStoring.move_voltage(-5700); // skill: lower -5700
        }
    } else if (r2) {
        if (middle_on) {
            scoringIntake.move_voltage(-12000);
            storingIntake.move_voltage(12000);
            // scoringIntake.move_voltage(-2100); //skill: -2100 // normal: -12000
            // storingIntake.move_voltage(7000); // skill: 7000. // normal: 12000
        } else if (isParking) {
            scoringIntake.move_voltage(6000); 
            storingIntake.move_voltage(6000); 
        } else if (!store_on && midstuck == false) {
            if (upperStoring.get_torque() > 0.58) { 
                lowerStoring.move_voltage(12000);
                upperStoring.move_voltage(0);
                scoringIntake.move_voltage(1000);
                pros::delay(100);
            } else {
                scoringIntake.move_voltage(2000);
                storingIntake.move_voltage(12000);
            }
        } else if (midstuck == false) {
            scoringIntake.move_voltage(12000); 
            storingIntake.move_voltage(12000); 
        } else {
            scoringIntake.move_voltage(0);
            storingIntake.move_voltage(0);
        }
    } else {
        scoringIntake.move_voltage(0);
        storingIntake.move_voltage(0);
    }
}

void setUpKeyBind() {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
        loader_on = !loader_on;
        if (loader_on) { store_on = false; }
        if (middle_on) { middle_on = false; }
        storer.set_value(store_on);
        middle.set_value(middle_on);
        loader.set_value(loader_on);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
        descore_on = !descore_on;
        descore.set_value(descore_on);
    }
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
    //     storer.set_value(false);
    //     scoringIntake.move_voltage(12000);
    //     storingIntake.move(12000);
    //     while (imu.get_pitch() > -0.15) {
    //         rightMotors.move(78);
    //         leftMotors.move(68);
    //     }
    //     pros::delay(50);
    //     rightMotors.move(0);
    //     leftMotors.move(0);
    //     pros::delay(200);
    //     rightMotors.move(70);
    //     leftMotors.move(60);
    //     pros::delay(2300);
    //     rightMotors.move_voltage(0);
    //     leftMotors.move_voltage(0);
    // }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
        middle_fullSpeed = false;

        if (!middle_on) {
            pros::Task([=] {
                lemlib::Timer astrodom(1000);
                while (((backop.get_proximity() > 200 && opticalBlock(backop.get_hue()))  ||
                       (frontop.get_proximity() > 200) && opticalBlock(frontop.get_hue())) && !astrodom.isDone()) {
                    scoringIntake.move_voltage(-12000);
                    storingIntake.move_voltage(-12000);
                    pros::delay(5);
                }
            });
        }
        pros::delay(50);
        middle_on = !middle_on;
        store_on = true;
        storer.set_value(store_on);
        middle.set_value(middle_on);
        scoringIntake.move_voltage(0);
        storingIntake.move_voltage(0);

        pros::delay(100);

    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        store_on = !store_on;
        middle_on = false;
        middle.set_value(middle_on);
        storer.set_value(store_on);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
        midDescore_on = !midDescore_on;
        midDescore.set_value(midDescore_on);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
        parker_on = !parker_on;
        parker.set_value(parker_on);
    }
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
    //     controller.rumble("-.-");
    //     isParking = !isParking;
    // }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) { middle_fullSpeed = !middle_fullSpeed; }
}

void rumble() {
    pros::Task([=] {
        while (true) {
            if ((!middle_on && store_on) || middle_on) {
                controller.rumble(".");
                pros::delay(300);
            } else {
                controller.rumble(" ");
                pros::delay(2000);
            }
            if (isParking) {
                controller.rumble("-");
                pros::delay(500);
            } else {
                controller.rumble(" ");
                pros::delay(2000);
            }
        }
    });
}

bool opticalBlock(int hue) {
    bool isRed = (hue >= 0 && hue <= 20) || (hue >= 340 && hue <= 360);
    bool isBlue = (hue >= 155 && hue <= 240);
    return isRed || isBlue;
} // namespace control
} // namespace control