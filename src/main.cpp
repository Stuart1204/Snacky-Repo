#include "globals.hpp"
#include "autons.cpp"
#include "claw.cpp"
#include "elint.cpp"
#include "piston.cpp"
#include "pros/abstract_motor.hpp"
#include "pros/motors.h"
#include "controls.cpp"
#include "pros/rtos.hpp"
#include "pin_colour.hpp"
#include <algorithm>

void initialize()
{
	chassis.calibrate();
	elint.resetEncoders();
	// Runs the claw, elint, and turntable position controller.
	pros::Task elintTask([]
							{
		while (true) {
			claw.run();
			elint.run();
			pros::delay(40);
		} });

	allianceColour = AllianceColour::RED;
	startingSide = Selection::LEFT;
	autonSelectionEnum = Selection::ELIMS;
	// autonSelection();
	// clampSelection();
	claw.resetEncoders();
	elevatorRotation.reset_position();
	clawMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
}

void disabled() {
	if(releasePto) {
		elintPto.setState(true);
	}
}

void competition_initialize() {}

void autonomous()
{
	//SAWP();
	//clawMotor.set_zero_position(-18 * 3);
	// chassis.setPose(0,0,0);
	// claw.setState(ClawState::MATCHLOAD);
	// chassis.moveToPoint(0, -10, 1000, {.maxSpeed = 20});
	 skillsAuton();
	// claw.setState(ClawState::MATCHLOAD);
	//autoGroundPinstack();
	isAutonomous = true;
}


void opcontrol()
{
	isAutoReset = true;
	isAutonomous = false;
	// Clear the autonomous selector before drawing the opcontrol telemetry page.
	leftMotors.set_brake_mode(pros::MotorBrake::brake);
	rightMotors.set_brake_mode(pros::MotorBrake::brake);

	while (true)
	{
		subsystemControls();
		drivetrainControls();
		displayData();
		pros::delay(20);
	}
}