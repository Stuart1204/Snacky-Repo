#include "globals.hpp"
#include "elint.cpp"
#include "lemlib/chassis/chassis.hpp"
#include "piston.cpp"
#include "auton_functions.cpp"
#include "pros/rtos.hpp"
#include <cstdint>

inline void skillsAuton() {
    chassis.setPose(-60.5, 0, -90);
    pull.setState(true);
    isAutoReset = true;
    isAutonSkills = true;
    moveToPoint(-48, 0, false, false, false);
    elint.setLiftHeight(ElintConfig::PIN_0_ELEV);
    moveToPoint(-48, -20, false, true, true);
    pull.setState(false);
    elint.setState(ElintState::SCORE);
    leftResetPos();
    goalReset();
    pros::delay(350);
   
    moveToPoint(-48, -10, true, false, true);
    moveToPoint(-24, -24, false, true);
    autoGroundPinstack();
    elint.setLiftHeight(ElintConfig::PIN_1_ELEV);

    moveToPoint(-42, -24, false, true, true);
    elint.setState(ElintState::SCORE);
    goalReset();
    pros::delay(350);

    moveToPoint(-24, -24, true, false, true);
    moveToPoint(-48, -48, false, true, false);
    autoGroundPinstack();
    elint.setLiftHeight(ElintConfig::PIN_2_ELEV);

    moveToPoint(-48, -30, false, true, false);
    elint.setState(ElintState::SCORE);
    goalReset();
    rightResetPos();
    pros::delay(350);
    skillsAquireAllianceMatchload();
    elint.setLiftHeight(ElintConfig::PIN_3_ELEV);
    moveToPoint(-48, -60, true, true, true);
    moveToPoint(-48, -28, false, true, true);
    elint.setState(ElintState::SCORE);
    goalReset();
    rightResetPos();
    pros::delay(350);

    moveToPoint(-48, -60, true, true);
    turnToHeading(90, true);
    rightResetPos();
    moveToPoint(-66, -60, false, true, false);
    elint.setLiftHeight(ElintConfig::MATCHLOAD_ELEV-2);
    autoGroundPinstack();

    moveToPoint(-48, -60, true, true, true);
    elint.setLiftHeight(ElintConfig::PIN_0_ELEV);
    moveToPoint(-28, -52, false, true, true);
    elint.setState(ElintState::SCORE);
    goalReset();
    rightResetPos();
    pros::delay(350);

    skillsAquireAllianceMatchload();
    skillsgoToAllianceGoalFar(1);

    skillsAquireAllianceMatchload();
    skillsgoToAllianceGoalFar(2);

    skillsAquireAllianceMatchload();
    skillsgoToAllianceGoalFar(3);

    skillsAquireAllianceMatchload();
    skillsgoToAllianceGoalFar(4);
    moveToPoint(-48, -60, true, true);
    turnToHeading(90, true);
    rightResetPos();
    moveToPoint(-66, -60, false, true, false);
    elint.setLiftHeight(ElintConfig::MATCHLOAD_ELEV-2);
    autoGroundPinstack();

    moveToPoint(0, -60, true, false, true);
    turnToHeading(180);
    pull.setState(true);
    moveDrive(100, 250);
    moveDrive(-127, 500);

    moveToPoint(-24, -24, false, false);
    turnToPoint(0, 0, false);
    elint.setLiftHeight(ElintConfig::PIN_3_ELEV);
    moveToPoint(-6, -6, false, false);
    elint.setState(ElintState::SCORE);
    goalReset();
    pros::delay(350);

    moveToPoint(-14, -3, true, false, true);
    moveToPoint(-12, 12, false, false, true);
    moveToPoint(0, 12, false,false, true);
    moveToPoint(24, 24, false, true, false);
    autoGroundPinstack();
    elint.setLiftHeight(ElintConfig::PIN_4_ELEV);
    moveToPoint(6, -6, false, false);
    elint.setState(ElintState::SCORE);
    goalReset();
    pros::delay(350);

    moveToPoint(24, 24, true, false, true);
    moveToPoint(48, 48, false, true, false);
    autoGroundPinstack();
    elint.setLiftHeight(ElintConfig::PIN_4_ELEV);
    moveToPoint(6, -6, false, true);
    elint.setState(ElintState::SCORE);
    pros::delay(350);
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