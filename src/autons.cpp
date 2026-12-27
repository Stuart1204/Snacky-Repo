#include "globals.hpp"
#include "elint.cpp"
#include "lemlib/chassis/chassis.hpp"
#include "piston.cpp"
#include "auton_functions.cpp"
#include "pros/rtos.hpp"
#include <cstdint>

inline void skillsAuton() {
    chassis.setPose(-60.5, 0, -90);
    claw.setState(ClawState::CLAMP);
    pull.setState(false);
	pros::delay(200);
    elint.setLiftHeight(ElintConfig::PIN_0_ELEV);
	driveDistance(-5);
	pull.setState(true);
    
}


//
inline void SAWP() {
    chassis.setPose(-7, -61.75, 180);
    clawMotor.set_zero_position(-18 * 3);
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    wrist.setState(true);
    // pull.setState(true);
    elint.setLiftHeight(ElintConfig::PIN_0_ELEV);
    chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    chassis.waitUntilDone();
    pull.setState(false);
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
    goalReset();
    moveToPoint(-10, -57, true, false, true);
    turnToHeading(75, true);
    // chassis.swingToHeading(75, lemlib::DriveSide::LEFT, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    leftMotors.move(-80);
    rightMotors.move(-20);
    pros::delay(500);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    chassis.waitUntilDone();
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV);
    chassis.turnToPoint(-3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(-3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    chassis.turnToHeading(125, 1500, {.minSpeed = 30, .earlyExitRange = 20});
    chassis.waitUntilDone();
    moveDrive(-70, 200);
    moveDrive(-30, 300);
    // chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
    goalReset();

    // just scored the second pin

    moveToPoint(12, -54.5, true, false, true);
    turnToHeading(-75, true);
    leftMotors.move(-20);
    rightMotors.move(-80);
    pros::delay(500);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV + ElintConfig::ALLIANCE_OFFSET);
    chassis.turnToPoint(3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    chassis.turnToHeading(-125, 1500, {.minSpeed = 30, .earlyExitRange = 20});
    chassis.waitUntilDone();
    moveDrive(-70, 300);
    moveDrive(-30, 300);
    // chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
    goalReset();

    // just scored pinstack on neutral goal

    // claw.setState(ClawState::GROUND);
    // moveToPoint(-36, -12, true, false);

    moveToPoint(0, -48, true, false, true);
    claw.setState(ClawState::GROUND);
    chassis.turnToPoint(-19, -26, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.waitUntilDone();
    chassis.moveToPoint(-19, -26, 1000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 10});
    chassis.waitUntilDone();
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV + ElintConfig::ALLIANCE_OFFSET);
    chassis.moveToPoint(-42, 20.5, 900, {.forwards = false, .minSpeed = 60, .earlyExitRange = 10});
    chassis.waitUntilDone();
    moveDrive(-20, 150);
    elint.setState(ElintState::SCORE);
    pros::delay(300);
    goalReset();
    moveToPoint(-41, 3, true, false, true);
    claw.setState(ClawState::GROUND);
    chassis.turnToPoint(0, 0, 1500, {.forwards = false, .minSpeed = 70, .earlyExitRange = 20});
    chassis.moveToPoint(-28, 2, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.setState(ClawState::CLAMP);
    pros::delay(200);
    elint.setLiftHeight(16.5);
    releasePto = true;
    moveDrive(-100, 500);
    // elint.setState(ElintState::SCORE);
}

// doesnt score the red-blue pinstack at the end
inline void TAWP() {
    chassis.setPose(0, -61.75, 180);
    clawMotor.set_zero_position(-18 * 3);
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    pull.setState(true);
    elint.setLiftHeight(ElintConfig::PIN_0_ELEV);
    pros::delay(100);
    moveDrive(-60, 600);
    pull.setState(false);
    moveDrive(35, 250);
    moveToPoint(-18, -48, false, true, true);
    chassis.waitUntilDone();
    pull.setState(false);
    leftMotors.move(-50);
    rightMotors.move(-50);
    pros::delay(300);
    elint.setState(ElintState::SCORE);
    pros::delay(250);
    goalReset();

    moveToPoint(-9, -57, true, false, true);
    turnToHeading(75, true);
    // chassis.swingToHeading(75, lemlib::DriveSide::LEFT, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    leftMotors.move(-90);
    rightMotors.move(-25);
    pros::delay(650);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    chassis.waitUntilDone();
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV);
    chassis.turnToPoint(-3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(-3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    chassis.turnToHeading(115, 1500, {.minSpeed = 30, .earlyExitRange = 20});
    chassis.waitUntilDone();
    moveDrive(-70, 200);
    moveDrive(-30, 300);
    // chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
    goalReset();

    // just scored the second pin

    moveToPoint(13, -54.5, true, false, false);
    turnToHeading(-75, true);
    leftMotors.move(-25);
    rightMotors.move(-90);
    pros::delay(650);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV + ElintConfig::ALLIANCE_OFFSET);
    chassis.turnToPoint(3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    chassis.turnToHeading(-115, 1500, {.minSpeed = 30, .earlyExitRange = 20});
    chassis.waitUntilDone();
    moveDrive(-70, 300);
    moveDrive(-30, 300);
    // chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
    goalReset();

    // just scored pinstack on neutral goal

    // claw.setState(ClawState::GROUND);
    // moveToPoint(-36, -12, true, false);

    moveToPoint(0, -48, true, false, true);
    claw.setState(ClawState::GROUND);
    chassis.turnToPoint(-19, -26, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.waitUntilDone();
    chassis.moveToPoint(-19, -26, 1000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 10});
    chassis.waitUntilDone();
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV + ElintConfig::ALLIANCE_OFFSET);
    chassis.moveToPoint(-42, 20.5, 900, {.forwards = false, .minSpeed = 60, .earlyExitRange = 10});
    chassis.waitUntilDone();
    moveDrive(-20, 300);
    elint.setState(ElintState::SCORE);
    pros::delay(300);
    goalReset();
}

inline void tripleAllianceGoal() {

}

// 
inline void doubleWallMiddle() {
    chassis.setPose(0, -61.75, 180);
    clawMotor.set_zero_position(-18 * 3);
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    pull.setState(true);
    elint.setLiftHeight(ElintConfig::PIN_0_ELEV);
    pros::delay(160);
    moveDrive(-60, 600);
    pull.setState(false);
    moveDrive(35, 250);
    moveToPoint(-18, -48, false, true, true);
    chassis.waitUntilDone();
    pull.setState(false);
    leftMotors.move(-50);
    rightMotors.move(-50);
    pros::delay(300);
    elint.setState(ElintState::SCORE);
    pros::delay(250);
    goalReset();
    
    moveToPoint(-9, -57, true, false, true);
    turnToHeading(75, true);
    // chassis.swingToHeading(75, lemlib::DriveSide::LEFT, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    leftMotors.move(-90);
    rightMotors.move(-25);
    pros::delay(650);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    chassis.waitUntilDone();
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV);
    chassis.turnToPoint(-3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(-3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    chassis.turnToHeading(115, 1500, {.minSpeed = 30, .earlyExitRange = 20});
    chassis.waitUntilDone();
    moveDrive(-70, 200);
    moveDrive(-30, 300);
    // chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
    goalReset();

    // just scored the second pin

    moveToPoint(13, -54.5, true, false, false);
    turnToHeading(-75, true);
    leftMotors.move(-25);
    rightMotors.move(-90);
    pros::delay(650);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV + ElintConfig::ALLIANCE_OFFSET);
    chassis.turnToPoint(3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    chassis.turnToHeading(-115, 1500, {.minSpeed = 30, .earlyExitRange = 20});
    chassis.waitUntilDone();
    moveDrive(-70, 300);
    moveDrive(-30, 300);
    // chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
    goalReset();

    moveToPoint(0, -53, true, false, false);
    claw.setState(ClawState::GROUND);
    chassis.turnToPoint(.5, -24, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.waitUntilDone();
    chassis.moveToPoint(.5, -30, 1000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 10});
    autoPickupPinStack();
    pros::delay(300);
    elint.setLiftHeight(19);
    moveDrive(-60, 400);
    moveDrive(-30, 700);
    elint.setState(ElintState::SCORE);
}

inline void elimsDoubleWall() {
    chassis.setPose(0, -61.75, 180);
    clawMotor.set_zero_position(-18 * 3);
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    pull.setState(true);
    elint.setLiftHeight(ElintConfig::PIN_0_ELEV);
    pros::delay(160);
    moveDrive(-60, 600);
    pull.setState(false);
    moveDrive(35, 250);
    moveToPoint(-18, -48, false, true, true);
    chassis.waitUntilDone();
    pull.setState(false);
    leftMotors.move(-50);
    rightMotors.move(-50);
    pros::delay(300);
    elint.setState(ElintState::SCORE);
    pros::delay(250);
    goalReset();
    
    moveToPoint(-9, -57, true, false, true);
    turnToHeading(75, true);
    // chassis.swingToHeading(75, lemlib::DriveSide::LEFT, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    leftMotors.move(-90);
    rightMotors.move(-25);
    pros::delay(650);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    chassis.waitUntilDone();
    claw.setState(ClawState::CLAMP);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV);
    chassis.turnToPoint(-3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(-3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    chassis.turnToHeading(115, 1500, {.minSpeed = 30, .earlyExitRange = 20});
    chassis.waitUntilDone();
    moveDrive(-70, 200);
    moveDrive(-30, 300);
    // chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 13});
    leftMotors.move(-50);
    rightMotors.move(-50);
    elint.setState(ElintState::SCORE);
    pros::delay(400);
    goalReset();

    // just scored the second pin

    moveToPoint(13, -54.5, true, false, false);
    turnToHeading(-75, true);
    leftMotors.move(-25);
    rightMotors.move(-90);
    pros::delay(650);
    claw.setState(ClawState::CLAMP);
    pros::delay(300);
    elint.setState(ElintState::MOVETO);
    elint.setLiftHeight(ElintConfig::PIN_2_ELEV);
    chassis.turnToPoint(3, -58, 1500, {.minSpeed = 40, .earlyExitRange = 20});
    chassis.moveToPoint(3, -58, 1000, {.minSpeed = 40, .earlyExitRange = 5});
    moveToPoint(-18, -49, false, true, true);
    chassis.waitUntilDone();
    leftMotors.move(-50);
    rightMotors.move(-50);
    pros::delay(650);
    elint.setState(ElintState::SCORE);
    pros::delay(250);
    goalReset();
    moveToPoint(-9, -60.75, true, false);
    claw.setState(ClawState::GROUND);
    moveToPoint(-43, -60.75, false, true);
    turnToHeading(160);
}

inline void runSelectedAuton() {
    if(autonSelectionEnum == Selection::SKILLS) {
        skillsAuton();
        allianceColour = Object::RED;
    }
    if(startingSide == Selection::LEFT) {
        if(autonSelectionEnum == Selection::TEAMWORK_AWP) {
            TAWP();
        }
        if(autonSelectionEnum == Selection::ELIMS) {

        }
        if(autonSelectionEnum == Selection::QUALS) {

        }
        if(autonSelectionEnum == Selection::NOTHING) {

        }
    }
    if(startingSide == Selection::RIGHT) {
        if(autonSelectionEnum == Selection::TEAMWORK_AWP) {
            TAWP();
        }
        if(autonSelectionEnum == Selection::ELIMS) {
            tripleAllianceGoal();
        }
        if(autonSelectionEnum == Selection::QUALS) {
            doubleWallMiddle();
        }
        if(autonSelectionEnum == Selection::NOTHING) {

        } 
    }
}