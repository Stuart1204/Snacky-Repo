#ifndef auton_functions_cpp
#define auton_functions_cpp


#include "globals.hpp"
#include "localization.hpp"
#include "elint.cpp"
#include "lemlib/pid.hpp"
#include "lemlib/pose.hpp"
#include "piston.cpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>


// Define a simple struct for goal coordinates
struct Point {int x; int y;};

// Array of all 9 goals on the Override field
const Point GOALS[9] = {
    {0, 0},           // Center Goal
    {-48, 24},        // Neutral Red 1
    {-48, -24},       // Red 1
    {-24, -48},       // Red 2
    {24, -48},        // Neutral Red 2
    {48, -24},        // Neutral Blue 1
    {48, 24},         // Blue 1
    {24, 48},         // Blue 2
    {-24, 48}         // Neutral Blue 2
};

inline void goalReset() {
    // --- PHYSICAL PARAMETERS ---
    const float GOAL_CENTER_TO_FACE = 2.805; // inches
    const float ROBOT_BACK_TO_CENTER = 5.0;   // inches

    const float TOTAL_OFFSET = GOAL_CENTER_TO_FACE + ROBOT_BACK_TO_CENTER;

    lemlib::Pose currentPose = chassis.getPose();

    Point closestGoal  = GOALS[0];
    float minDistance  = 9999.0f;

    for (int i = 0; i < 9; i++) {
        float dx   = currentPose.x - GOALS[i].x;
        float dy   = currentPose.y - GOALS[i].y;
        float dist = sqrtf(dx * dx + dy * dy);

        if (dist < minDistance) {
            minDistance = dist;
            closestGoal = GOALS[i];
        }
    }

    // -------------------------------------------------------
    // 3. Snap heading to nearest 45° and compute new pose
    // -------------------------------------------------------
    // LemLib: 0° = North (+Y), 90° = East (+X), clockwise positive

    float thetaRad = currentPose.theta*(M_PI/180.0f);

    float newX = closestGoal.x + TOTAL_OFFSET * sin(thetaRad);
    float newY = closestGoal.y + TOTAL_OFFSET * cos(thetaRad);

    
    // -------------------------------------------------------
    // 4. Reset odometry (keep theta from IMU, update X & Y)
    // -------------------------------------------------------
    printf("========== GOAL RESET ==========\n");
    printf("GoalX:        %d\n",   closestGoal.x);
    printf("GoalY:        %d\n",   closestGoal.y);
    printf("currX:        %.3f\n", currentPose.x);
    printf("currY:        %.3f\n", currentPose.y);
    printf("currTheta:    %.3f\n", currentPose.theta);
    printf("newX:         %.3f\n", newX);
    printf("newY:         %.3f\n", newY);
    printf("================================\n");

    localization.resetPose(newX, newY, currentPose.theta);
    controller.rumble(".");
}


inline void driveDistance(float targetDist, int maxSpeed) {
    const float TARGET_THRESHOLD = 0.25f;
    const int TIME_BEFORE_EXIT = 50;
    const int TIMEOUT = 2500;
    const int speedLimit = std::abs(maxSpeed);
    const int minSpeed = speedLimit < 10 ? speedLimit : 10;
    lemlib::PID linearPID{20, 0, 29, 0};
    bool inSettleZone = false;
    uint32_t settleStartTime = 0;
    const uint32_t startTime = pros::millis();
    const float startDistance = vertical_tracking_wheel.getDistanceTraveled();

    leftMotors.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    rightMotors.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);

    while(true) {
        const float currentDist = vertical_tracking_wheel.getDistanceTraveled() - startDistance;
        const float error = targetDist - currentDist;

        if (fabs(error) <= TARGET_THRESHOLD) {
            if (!inSettleZone) {
                settleStartTime = pros::millis();
                inSettleZone = true;
            }
            if (pros::millis() - settleStartTime >= TIME_BEFORE_EXIT) {
                break;
            }
            leftMotors.move(0);
            rightMotors.move(0);
            pros::delay(20);
            continue;
        }
        inSettleZone = false;

        if (pros::millis() - startTime > TIMEOUT) {
            break;
        }

        float targetSpeed = linearPID.update(error);
        if(targetSpeed > speedLimit) targetSpeed = speedLimit;
        if(targetSpeed < -speedLimit) targetSpeed = -speedLimit;
        if(targetSpeed < minSpeed && targetSpeed > 0) targetSpeed = minSpeed;
        if(targetSpeed > -minSpeed && targetSpeed < 0) targetSpeed = -minSpeed;

        leftMotors.move(targetSpeed);
        rightMotors.move(targetSpeed);
        pros::delay(20);
    }
    linearPID.reset();
    leftMotors.brake();
    rightMotors.brake();
}

inline bool readBackDistance(std::int32_t& distanceMM, float& distanceInches) {
    if (!backDistSensor.is_installed()) return false;

    distanceMM = backDistSensor.get_distance();
    if (distanceMM <= 0 || distanceMM >= 9999) return false;

    distanceInches = distanceMM * MM_TO_INCHES;
    return std::isfinite(distanceInches);
}

inline void goalScore(int x, int y) {
    
} 

inline bool seekPinStack(bool direction, float& detectedHeading, int scanSpeed = 50) {
    const int TIMEOUT = 1000;
    const float DISTANCE_THRESHOLD = 30.0f;
    const int REQUIRED_DETECTIONS = 2;
    int detections = 0;
    const uint32_t startTime = pros::millis();

    while (pros::millis() - startTime <= TIMEOUT) {
        if(direction) {
            rightMotors.move(-scanSpeed);
            leftMotors.move(0);
        } else {
            rightMotors.move(0);
            leftMotors.move(-scanSpeed);
        }

        std::int32_t distanceMM = 0;
        float distanceInches = 0.0f;
        if (readBackDistance(distanceMM, distanceInches) && distanceInches < DISTANCE_THRESHOLD) {
            detections++;
            if (detections >= REQUIRED_DETECTIONS) {
                detectedHeading = chassis.getPose().theta;
                leftMotors.move(0);
                rightMotors.move(0);
                return true;
            }
        } else {
            detections = 0;
        }
        pros::delay(20);
    }

    leftMotors.move(0);
    rightMotors.move(0);
    return false;
}

// auto grabs pin-stack
inline void autoAimPinStack(bool direction, float targetX, float targetY, float toleranceIn = 3.0f) {
    elint.setState(ElintState::MATCHLOAD);
    claw.setState(ClawState::GROUND);

    float detectedHeading = 0.0f;
    const bool detected = seekPinStack(direction, detectedHeading);

    std::int32_t distanceMM = -1;
    float currentDistance = -1.0f;
    float estimatedX = targetX;
    float estimatedY = targetY;
    float estimateError = -1.0f;
    bool useEstimate = false;

    if (detected && readBackDistance(distanceMM, currentDistance) && currentDistance < 30.0f) {
        const lemlib::Pose currentPose = chassis.getPose();
        const float headingRadians = currentPose.theta * DEG_TO_RAD;
        const float rearDistance = currentDistance + BACK_DIST_OFFSET;
        estimatedX = currentPose.x - rearDistance * sin(headingRadians) -
                     BACK_DIST_LEFT_OFFSET * cos(headingRadians);
        estimatedY = currentPose.y - rearDistance * cos(headingRadians) +
                     BACK_DIST_LEFT_OFFSET * sin(headingRadians);
        estimateError = std::hypot(estimatedX - targetX, estimatedY - targetY);
        useEstimate = estimateError <= toleranceIn;
    }

    const float approachX = useEstimate ? estimatedX : targetX;
    const float approachY = useEstimate ? estimatedY : targetY;
    printf("PIN STACK rawMM=%d distanceIn=%.3f estimate=(%.3f,%.3f) known=(%.3f,%.3f) errorIn=%.3f target=(%.3f,%.3f) source=%s\n",
           static_cast<int>(distanceMM), currentDistance, estimatedX, estimatedY, targetX, targetY,
           estimateError, approachX, approachY, useEstimate ? "sensor" : "known");

    chassis.moveToPoint(approachX, approachY, 1500,
                        {.forwards = false, .minSpeed = 5, .earlyExitRange = 5});
    while(chassis.isInMotion()) {
        std::int32_t clampDistanceMM = 0;
        float clampDistanceInches = 0.0f;
        if(readBackDistance(clampDistanceMM, clampDistanceInches) && clampDistanceMM <= 160) {
            claw.setState(ClawState::CLAMP);
            chassis.cancelMotion();
            pros::delay(300);
            break;
        }
        pros::delay(20);
    }
    claw.setState(ClawState::CLAMP);
}


inline void driveDistance(float targetDist) {
    driveDistance(targetDist, 127);
}

inline void goalJiggle(int targetHeading, int timeout) {
    int TIMEOUT = timeout; // milliseconds

    bool inSettleZone = false;
    uint32_t settleStartTime;
    uint32_t startTime = pros::millis();

    while (true) {
        lemlib::Pose pose = chassis.getPose();
        float newTheta = (int)pose.theta % 360;
        if(newTheta < 0) {
            newTheta += 360;
        }
        int error = targetHeading - newTheta;
        if(abs(error) > 5) {
            if(newTheta > targetHeading) {
                leftMotors.move(-127);
                rightMotors.move(30);
            } else {
                leftMotors.move(30);
                rightMotors.move(-127);
            }
        } else {
            if(newTheta > targetHeading) {
                leftMotors.move(-100);
                rightMotors.move(18);
            } else {
                leftMotors.move(18);
                rightMotors.move(-100);
            }
        }

        if(pros::millis() - startTime > TIMEOUT) {
            break;
        }


        pros::delay(20);
    }
    leftMotors.move(0);
    rightMotors.move(0);
}



inline lemlib::PID angularPID(4.0, 0.0, 17.0, 0, false);
inline lemlib::PID linearPID(7.5, 0.0, 26.0, 0, false);

inline void turnToHeading(float targetHeading, bool exitEarly) {
    float TARGET_THRESHOLD; // degrees
    int MIN_SPEED = 10;
    int TIME_BEFORE_EXIT = 100; // in milliseconds
    int TIMEOUT = 1000; // milliseconds

    if(exitEarly) {
        TARGET_THRESHOLD = 7.5;
    } else {
        TARGET_THRESHOLD = 2.5;
    }

    // Normalize target heading to [0, 360)
    targetHeading = fmod(fmod(targetHeading, 360.0) + 360.0, 360.0);

    float currentHeading = chassis.getPose().theta;
    currentHeading = fmod(fmod(currentHeading, 360.0) + 360.0, 360.0);

    float error = targetHeading - currentHeading;

    // Shortest path
    if (error > 180.0) error -= 360.0;
    else if (error < -180.0) error += 360.0;

    if(fabs(error) < 3) {
        TARGET_THRESHOLD = 2;
    } // more precise if robot is already close to error

    bool inSettleZone = false;
    uint32_t settleStartTime;
    uint32_t startTime = pros::millis();

    // while the robot is not at target heading and while the timer has time left on the clock
    while (true) {
        currentHeading = chassis.getPose().theta;
        currentHeading = fmod(fmod(currentHeading, 360.0) + 360.0, 360.0);
        error = targetHeading - currentHeading;
        
        // calculate shortest path
        if (error > 180.0) error -= 360.0;
        else if (error < -180.0) error += 360.0;
        
        // check to see if in settle zone
        if (fabs(error) <= TARGET_THRESHOLD) {
            if (!inSettleZone) {
                settleStartTime = pros::millis();
                inSettleZone = true;
            }
            
            // wait in the settle zone
            if (pros::millis() - settleStartTime >= TIME_BEFORE_EXIT) {
                break; // exit loop
            }
        } else {
            inSettleZone = false; // reset the timer if we leave the settle zone
        }
        
        // timeout (2 seconds)
        if (pros::millis() - startTime > TIMEOUT) {
            break;
        }
        
        // calculating motor power using PID
        float targetSpeed = angularPID.update(error);
        
        // moving motors
        if(fabs(targetSpeed) < MIN_SPEED) {
            targetSpeed *= 1.6;
        }
        leftMotors.move(targetSpeed);
        rightMotors.move(-targetSpeed);
        
        pros::delay(20);
    }
    
    // resetting things
    angularPID.reset();
    leftMotors.move(0);
    rightMotors.move(0);
}
// turns to a desired heading
inline void turnToHeading(float targetHeading) {
    turnToHeading(targetHeading, false);
}

// turns to a desired point. may be ran in conjunction with moveToPoint
inline void turnToPoint(float targetX, float targetY, bool direction) {
    lemlib::Pose currentPose = chassis.getPose();

    // find the heading from the atan function (returns trig-angle type style)
    float targetHeading = std::atan2(targetY - currentPose.y, targetX - currentPose.x) * (180.0 / M_PI);
    //printf("atan2 result: %f\n", targetHeading);

    //converting to navigation angle style
    targetHeading = fmod((450 - targetHeading), 360);
    //printf("After conversion: %f\n", targetHeading);

    // adjust heading for reverse situation
    if(direction == false) { // false = reverse
        targetHeading = fmod(targetHeading + 180.0, 360.0);
    }

    //printf("Final target heading: %f\n", targetHeading);
    // use turnToHeading to turn the robot
    turnToHeading(targetHeading, true);
}

inline void moveToPoint(float targetX, float targetY, bool direction, bool turnBeforeMoving, bool blendMovements, float maxSpeed) {
    if(turnBeforeMoving == true) {
        turnToPoint(targetX, targetY, direction);
    }
    if(blendMovements) {
        chassis.moveToPoint(targetX, targetY, 2500, {.forwards = direction, .maxSpeed = maxSpeed, .minSpeed = 30, .earlyExitRange = 5});
    } else {
        chassis.moveToPoint(targetX, targetY, 2500, {.forwards = direction, .maxSpeed = maxSpeed,});
    }
    chassis.waitUntilDone();
}

inline void moveToPoint(float targetX, float targetY, bool direction, bool turnBeforeMoving, bool blendMovements) {
    moveToPoint(targetX, targetY, direction, turnBeforeMoving, blendMovements, 127);
}

inline void moveToPoint(float targetX, float targetY, bool direction, bool turnBeforeMoving) {
    moveToPoint(targetX, targetY, direction, turnBeforeMoving, false);
}

inline void resetPos() {
    const float FIELD_WALL = 70.0; // inches
    const float ANGLE_TOLERANCE = 30.0; // degrees
    
    lemlib::Pose currentPose = chassis.getPose();
    
    // Normalize angle to -180 to 180 range
    float normalizedAngle = fmod(currentPose.theta + 180.0, 360.0) - 180.0;

    if(!frontDistSensor.is_installed()) {
        return;
    }

    float currentDistance;
    if(frontDistSensor.get() != 9999) {
        currentDistance = (frontDistSensor.get_distance() * MM_TO_INCHES) + FRONT_DIST_OFFSET; 

        // Determine which wall we're facing based on angle
        if (fabs(normalizedAngle) < ANGLE_TOLERANCE) {
            // Facing forward (0°)
            float offsetAngle = fabs(normalizedAngle);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(currentPose.x, FIELD_WALL - currentDistance, chassis.getPose().theta);
            // controller.rumble("-");
        } else if (fabs(normalizedAngle - 90) < ANGLE_TOLERANCE) {
            // Facing right (90°)
            float offsetAngle = fabs(normalizedAngle - 90);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(FIELD_WALL - currentDistance, currentPose.y, chassis.getPose().theta);
            // controller.rumble("-");
        } else if (fabs(normalizedAngle + 90) < ANGLE_TOLERANCE) {
            // Facing left (-90°)
            float offsetAngle = fabs(normalizedAngle + 90);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(-FIELD_WALL + currentDistance, currentPose.y, chassis.getPose().theta);
            //controller.rumble("-");
        } else if (fabs(fabs(normalizedAngle) - 180) < ANGLE_TOLERANCE) {
            // Facing backward (180° or -180°)
            float offsetAngle = fabs(fabs(normalizedAngle) - 180);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(currentPose.x, -FIELD_WALL + currentDistance, chassis.getPose().theta);
            //controller.rumble("-");
        }
    }
}

inline void turnWithSpeeds(int leftDriveSpeed, int rightDriveSpeed, float targetAngle) {
    uint32_t startTime = pros::millis();
    
    while(true) {
        float normalizedAngle = fmod(chassis.getPose().theta + 180.0, 360.0) - 180.0;
        float error = targetAngle - normalizedAngle;

        if (pros::millis() - startTime > 1200) {
            break;
        }

        leftMotors.move(leftDriveSpeed);
        rightMotors.move(rightDriveSpeed);

        if(fabs(error) < 2) {
            break;
        }
    }
    leftMotors.move(0);
    rightMotors.move(0);
}

inline void leftResetPos() {
    const float FIELD_WALL = 70.0; // inches
    const float ANGLE_TOLERANCE = 25.0; // degrees
    
    lemlib::Pose currentPose = chassis.getPose();
    
    // Normalize angle to -180 to 180 range
    float normalizedAngle = fmod(currentPose.theta + 180.0, 360.0) - 180.0;

    if(!leftDistSensor.is_installed()) {
        return;
    }

    float currentDistance;
    if(leftDistSensor.get() != 9999) {
       currentDistance = (leftDistSensor.get_distance() * MM_TO_INCHES) + LEFT_DIST_OFFSET; 

        // Determine which wall we're facing based on angle
        if (fabs(normalizedAngle - 90) < ANGLE_TOLERANCE) {
            // Facing right (90°)
            float offsetAngle = fabs(normalizedAngle - 90);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(currentPose.x, FIELD_WALL - currentDistance, chassis.getPose().theta);
            controller.rumble("-");
        } else if (fabs(fabs(normalizedAngle) - 180) < ANGLE_TOLERANCE) {
            // Facing right (90°)
            float offsetAngle = fabs(fabs(normalizedAngle) - 180);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(FIELD_WALL - currentDistance, currentPose.y, chassis.getPose().theta);
            controller.rumble("-");
        } else if (fabs(normalizedAngle) < ANGLE_TOLERANCE) {
            // Facing left (-90°)
            float offsetAngle = fabs(normalizedAngle);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(-FIELD_WALL + currentDistance, currentPose.y, chassis.getPose().theta);
            controller.rumble("-");
        } else if (fabs(normalizedAngle + 90) < ANGLE_TOLERANCE) {
            // Facing backward (180° or -180°)
            float offsetAngle = fabs(normalizedAngle + 90);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(currentPose.x, -FIELD_WALL + currentDistance, chassis.getPose().theta);
            controller.rumble("-");
        }
    }
}

inline void rightResetPos() {
    const float FIELD_WALL = 70.0; // inches
    const float ANGLE_TOLERANCE = 25.0; // degrees
    
    lemlib::Pose currentPose = chassis.getPose();
    
    // Normalize angle to -180 to 180 range
    float normalizedAngle = fmod(currentPose.theta + 180.0, 360.0) - 180.0;

    if(!rightDistSensor.is_installed()) {
        return;
    }

    float currentDistance;
    if(rightDistSensor.get() != 9999) {
       currentDistance = (rightDistSensor.get_distance() * MM_TO_INCHES) + RIGHT_DIST_OFFSET; 

        // Determine which wall we're facing based on angle
        if (fabs(normalizedAngle + 90) < ANGLE_TOLERANCE) {
            // Facing right (90°)
            float offsetAngle = fabs(normalizedAngle + 90);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(currentPose.x, FIELD_WALL - currentDistance, chassis.getPose().theta);
            controller.rumble("-");
        } else if (fabs(normalizedAngle) < ANGLE_TOLERANCE) {
            // Facing right (90°)
            float offsetAngle = fabs(normalizedAngle);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(FIELD_WALL - currentDistance, currentPose.y, chassis.getPose().theta);
            controller.rumble("-");
        } else if (fabs(fabs(normalizedAngle) - 180) < ANGLE_TOLERANCE) {
            // Facing left (-90°)
            float offsetAngle = fabs(fabs(normalizedAngle) - 180);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(-FIELD_WALL + currentDistance, currentPose.y, chassis.getPose().theta);
            controller.rumble("-");
        } else if (fabs(normalizedAngle - 90) < ANGLE_TOLERANCE) {
            // Facing backward (180° or -180°)
            float offsetAngle = fabs(normalizedAngle - 90);
            currentDistance *= cos(offsetAngle * DEG_TO_RAD);
            localization.resetPose(currentPose.x, -FIELD_WALL + currentDistance, chassis.getPose().theta);
            controller.rumble("-");
        }
    }
}



inline void driveToGoal(bool direction, int speed) {
    const float SPEED_THRESHOLD = 100; // out if 600
    const int MOTOR_SPEED = speed; // out of 127
    const int TIMEOUT = 1000;

    bool reachedTargetSpeed = false;
    uint32_t startTime = pros::millis();

    while(true) {
        float currentSpeed = fmin(leftMotors.get_actual_velocity(), rightMotors.get_actual_velocity());

        if(pros::millis() - startTime > 300) {
            reachedTargetSpeed = true;
        }

        if(fabs(currentSpeed) < SPEED_THRESHOLD && reachedTargetSpeed == true) {
            break;
        }

        if(direction) {
            leftMotors.move(MOTOR_SPEED);
            rightMotors.move(MOTOR_SPEED);
        } else {
            leftMotors.move(-MOTOR_SPEED);
            rightMotors.move(-MOTOR_SPEED);
        }

        if (pros::millis() - startTime > TIMEOUT) {
            break;
        }

        pros::delay(20);
    }
    if(direction) {
        leftMotors.move(10);
        rightMotors.move(10);
    } else {
       leftMotors.move(-10);
        rightMotors.move(-10); 
    }
}

inline void driveToGoal(bool direction) {
    driveToGoal(direction, 60);
}

inline void waitAtMatchload(int timeout) {
    const int TIMEOUT = timeout;

    uint32_t startTime = pros::millis();
    int counter = 0;
    bool direction = true;

    while(true) {
        if (pros::millis() - startTime > TIMEOUT) {
            break;
        }

        counter++;
        if(direction == true) {
            if(counter < 8) {
                leftMotors.move(55);
                rightMotors.move(55);
            } else {
                counter = 0;
                direction = false;
            }
        } else {
            if(counter < 2) {
                leftMotors.move(-15);
                rightMotors.move(-15);
            } else {
                counter = 0;
                direction = true;
            }
        }

        pros::delay(20);
    }
    leftMotors.move(0);
    rightMotors.move(0);
}

inline void moveDrive(int speed, int timeout) {
    leftMotors.move(speed);
    rightMotors.move(speed);
    pros::delay(timeout);
    leftMotors.move(0);
    rightMotors.move(0);
}

inline void driveToDistance(float distance) {
    float TARGET_THRESHOLD = 0.25; // inches
    int TIME_BEFORE_EXIT = 50; // in milliseconds
    int TIMEOUT = 1000; // milliseconds
    int maxSpeed = 60;
    int minSpeed = 5;

    bool inSettleZone = false;
    uint32_t settleStartTime;
    uint32_t startTime = pros::millis();

    int offsetDegrees = vertical_rotation.get_position();

    while(true) {
        float currentDistance = (frontDistSensor.get_distance() * MM_TO_INCHES) + FRONT_DIST_OFFSET; 
        float error = currentDistance - distance;

        // check to see if in settle zone
        if (fabs(error) <= TARGET_THRESHOLD) {
            if (!inSettleZone) {
                settleStartTime = pros::millis();
                inSettleZone = true;
            }
            
            // wait in the settle zone
            if (pros::millis() - settleStartTime >= TIME_BEFORE_EXIT) {
                break; // exit loop
            }
        } else {
            inSettleZone = false; // reset the timer if we leave the settle zone
        }

        if (pros::millis() - startTime > TIMEOUT) {
            break;
        }

        float targetSpeed = linearPID.update(error);

        if(targetSpeed > maxSpeed) targetSpeed = maxSpeed;
        if(targetSpeed < -maxSpeed) targetSpeed = -maxSpeed;
        
        if(targetSpeed < minSpeed && targetSpeed > 0) targetSpeed = minSpeed;
        if(targetSpeed > -minSpeed && targetSpeed < 0) targetSpeed = -minSpeed;

        leftMotors.move(targetSpeed);
        rightMotors.move(targetSpeed);

        pros::delay(20);
    }
    linearPID.reset();
    leftMotors.move(0);
    rightMotors.move(0);
}

inline void autoGroundPinstack () {
    while(chassis.isInMotion()) {
        if(backDistSensor.get_distance() < 120) {
            claw.setState(ClawState::CLAMP);
            chassis.cancelMotion();
            break;
        }
    }
    claw.setState(ClawState::CLAMP);
}


inline void autoPickupPinStack() {
    constexpr int TIMEOUT = 2000;
    constexpr int SPEED = -30;
    const uint32_t startTime = pros::millis();

    claw.setState(ClawState::GROUND);
    while(pros::millis() - startTime <= TIMEOUT) {
        if(backDistSensor.get() < 160) break;
        leftMotors.move(SPEED);
        rightMotors.move(SPEED);
        pros::delay(20);
    }

    claw.setState(ClawState::CLAMP);
    leftMotors.move(0);
    rightMotors.move(0);
}

inline void autoPickupPinStack(float x, float y) {
    constexpr float ROBOT_RADIUS = 8.0f;
    constexpr std::int32_t CLAMP_DISTANCE_MM = 130;
    constexpr int REQUIRED_DETECTIONS = 2;
    constexpr int APPROACH_TIMEOUT = 3000;
    constexpr int SETTLE_TIME = 1;
    constexpr float APPROACH_TOLERANCE = 0.9f;
    constexpr float HEADING_TOLERANCE = 3.0f;

    lemlib::PID approachLinearPID{8, 0, 20, 0};
    lemlib::PID approachAngularPID{5, 0, 12, 0};
    bool approachAligned = false;
    bool inSettleZone = false;
    uint32_t settleStartTime = 0;
    const uint32_t approachStartTime = pros::millis();

    elint.setState(ElintState::MATCHLOAD);
    claw.setState(ClawState::GROUND);
    while(pros::millis() - approachStartTime <= APPROACH_TIMEOUT) {
        const lemlib::Pose currentPose = chassis.getPose();
        const float deltaX = currentPose.x - x;
        const float deltaY = currentPose.y - y;
        const float distanceToStack = std::hypot(deltaX, deltaY);

        float radialX = 0.0f;
        float radialY = 0.0f;
        if(distanceToStack > 0.25f) {
            radialX = deltaX / distanceToStack;
            radialY = deltaY / distanceToStack;
        } else {
            const float headingRadians = currentPose.theta * DEG_TO_RAD;
            radialX = std::sin(headingRadians);
            radialY = std::cos(headingRadians);
        }

        const float approachX = x + ROBOT_RADIUS * radialX;
        const float approachY = y + ROBOT_RADIUS * radialY;
        const float approachDistance = std::hypot(approachX - currentPose.x, approachY - currentPose.y);
        const float targetHeading = std::atan2(radialX, radialY) * (180.0f / M_PI);
        float headingError = std::fmod(targetHeading - currentPose.theta, 360.0f);
        if(headingError > 180.0f) headingError -= 360.0f;
        if(headingError < -180.0f) headingError += 360.0f;

        if(approachDistance <= APPROACH_TOLERANCE && fabs(headingError) <= HEADING_TOLERANCE) {
            if(!inSettleZone) {
                settleStartTime = pros::millis();
                inSettleZone = true;
            }
            if(pros::millis() - settleStartTime >= SETTLE_TIME) {
                approachAligned = true;
                break;
            }
        } else {
            inSettleZone = false;
        }

        const float driveError = distanceToStack < ROBOT_RADIUS ? approachDistance : -approachDistance;
        float driveSpeed = approachLinearPID.update(driveError);
        float turnSpeed = approachAngularPID.update(headingError);

        if(driveSpeed > 70.0f) driveSpeed = 70.0f;
        if(driveSpeed < -70.0f) driveSpeed = -70.0f;
        if(turnSpeed > 55.0f) turnSpeed = 55.0f;
        if(turnSpeed < -55.0f) turnSpeed = -55.0f;

        if(fabs(headingError) > 45.0f || approachDistance <= APPROACH_TOLERANCE) {
            driveSpeed = 0.0f;
        } else {
            driveSpeed *= 1.0f - fabs(headingError) / 90.0f;
            if(driveSpeed > 0.0f && driveSpeed < 10.0f) driveSpeed = 10.0f;
            if(driveSpeed < 0.0f && driveSpeed > -10.0f) driveSpeed = -10.0f;
        }
        if(fabs(headingError) > HEADING_TOLERANCE && turnSpeed > 0.0f && turnSpeed < 7.0f) {
            turnSpeed = 7.0f;
        }
        if(fabs(headingError) > HEADING_TOLERANCE && turnSpeed < 0.0f && turnSpeed > -7.0f) {
            turnSpeed = -7.0f;
        }

        float leftSpeed = driveSpeed + turnSpeed;
        float rightSpeed = driveSpeed - turnSpeed;
        const float largestSpeed = std::max(fabs(leftSpeed), fabs(rightSpeed));
        if(largestSpeed > 90.0f) {
            leftSpeed *= 90.0f / largestSpeed;
            rightSpeed *= 90.0f / largestSpeed;
        }

        leftMotors.move(leftSpeed);
        rightMotors.move(rightSpeed);
        pros::delay(20);
    }

    approachLinearPID.reset();
    approachAngularPID.reset();
    leftMotors.move(0);
    rightMotors.move(0);
    if(!approachAligned) {
        printf("PIN STACK approach failed: position or heading did not settle\n");
        return;
    }

    chassis.moveToPoint(x, y, 2000,
                        {.forwards = false, .maxSpeed = 40, .minSpeed = 10, .earlyExitRange = 0.5});

    int detections = 0;
    while(true) {
        std::int32_t distanceMM = 0;
        float distanceInches = 0.0f;
        if(readBackDistance(distanceMM, distanceInches) && distanceMM < CLAMP_DISTANCE_MM) {
            detections++;
            if(detections >= REQUIRED_DETECTIONS) {
                chassis.cancelMotion();
                chassis.waitUntilDone();
                leftMotors.move(-20);
                rightMotors.move(-20);
                claw.setState(ClawState::CLAMP);
                pros::delay(200);
                leftMotors.brake();
                rightMotors.brake();
                return;
            }
        } else {
            detections = 0;
        }

        if(!chassis.isInMotion()) break;
        pros::delay(20);
    }

    chassis.waitUntilDone();
    leftMotors.brake();
    rightMotors.brake();
    printf("PIN STACK pickup failed: no valid reading below %d mm\n", static_cast<int>(CLAMP_DISTANCE_MM));
}


inline void skillsAquireAllianceMatchload() {
    moveToPoint(-48, -60, true, true);
    turnToHeading(90, true);
    claw.setState(ClawState::MATCHLOAD);
    // rightResetPos();

    moveToPoint(-59, -60, false, true, true);
    moveDrive(-45, 350);
    claw.setState(ClawState::CLAMP);
    pros::delay(100);
    moveDrive(30, 150);
    moveDrive(-30, 150);
    moveToPoint(-48, -60, true, false, true, 50);
}

inline void skillsgoToAllianceGoalFar(int heightLevel) {
    moveToPoint(-48, -60, true, false, true, 60);
    elint.setLiftHeight(ElintConfig::PIN_HEIGHTS[heightLevel]);
    moveToPoint(-28, -52, false, true, true);
    moveDrive(-40, 400);
    elint.setState(ElintState::SCORE);
    goalReset();
    pros::delay(350);
}
#endif


