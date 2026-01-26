#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"
#include "globals.hpp"

namespace Utility {
    double mmToInch(double mm);
}

void lemlib::Chassis::moveToWallDistance(float targetD, float targetHeadingDeg, int timeout, MoveToPointParams params,
                                         bool async) {
    
    params.earlyExitRange = fabs(params.earlyExitRange);
    this->requestMotionStart();
    if (!this->motionRunning) return;

    if (async) {
        pros::Task task([&]() { moveToWallDistance(targetD, targetHeadingDeg, timeout, params, false); });
        this->endMotion();
        pros::delay(10);
        return;
    }

    lateralPID.reset();
    lateralLargeExit.reset();
    lateralSmallExit.reset();
    angularPID.reset();

    Timer timer(timeout);
    bool close = false;
    float prevLateralOut = 0;
    float prevAngularOut = 0;

    targetD = Utility::mmToInch(targetD);
    float lastReading = Utility::mmToInch(distance_front.get());
    distTraveled = 0;

    while (!timer.isDone() &&
           ((!lateralSmallExit.getExit() && !lateralLargeExit.getExit()) || !close) &&
           this->motionRunning) {

        float raw = distance_front.get();
        if (raw <= 0) { pros::delay(10); continue; }
        float d = Utility::mmToInch(raw);

        distTraveled += fabs(d - lastReading);
        lastReading = d;

        float lateralError = d - targetD;

        
        if (fabs(lateralError) < 1.0 && close == false) { 
            close = true;
            params.maxSpeed = fmax(fabs(prevLateralOut), 60);
        }

        lateralSmallExit.update(lateralError);
        lateralLargeExit.update(lateralError);

        float lateralOut = lateralPID.update(lateralError);

        // float angularOut = 0;
        // if (!close) {
        //     const Pose pose = getPose(false, false);
        //     float angErr = angleError(pose.theta, targetHeadingDeg, false);
        //     angularOut = angularPID.update(angErr);
        // }
        const Pose pose = getPose(false, false);
        float angErr = angleError(pose.theta, targetHeadingDeg, false);

        if (fabs(angErr) < 1.0f) angErr = 0;

        float angularOut = angularPID.update(angErr);

        float maxTurn = close ? 15.0f : params.maxSpeed;  
        angularOut = std::clamp(angularOut, -maxTurn, maxTurn);

        // angularOut = std::clamp(angularOut, -params.maxSpeed, params.maxSpeed);
        angularOut = slew(angularOut, prevAngularOut, angularSettings.slew);

        lateralOut = std::clamp(lateralOut, -params.maxSpeed, params.maxSpeed);
        lateralOut = slew(lateralOut, prevLateralOut, lateralSettings.slew);

        if (lateralOut < fabs(params.minSpeed) && lateralOut > 0) lateralOut = fabs(params.minSpeed);
        if (-lateralOut < fabs(params.minSpeed) && lateralOut < 0) lateralOut = -fabs(params.minSpeed);

        prevAngularOut = angularOut;
        prevLateralOut = lateralOut;

        float leftPower  = lateralOut + angularOut;
        float rightPower = lateralOut - angularOut;
        const float ratio = std::max(std::fabs(leftPower), std::fabs(rightPower)) / params.maxSpeed;
        if (ratio > 1) { leftPower /= ratio; rightPower /= ratio; }

        drivetrain.leftMotors->move(leftPower);
        drivetrain.rightMotors->move(rightPower);

        pros::delay(10);
    }

    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    distTraveled = -1;
    this->endMotion();
}

namespace Utility {
    double mmToInch(double mm) { return mm / 25.4; }
}
