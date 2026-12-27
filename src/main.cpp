#include "globals.hpp"
#include "autons.cpp"
#include "claw.cpp"
#include "elint.cpp"
#include "piston.cpp"
#include "pros/abstract_motor.hpp"
#include "pros/motors.h"
#include "controls.cpp"
#include "pros/rtos.hpp"
#include <algorithm>

void initialize()
{
	chassis.calibrate();
	elint.resetEncoders();
	colourSort.set_led_pwm(100);
	// colourSort.set_integration_time(20);

	aiVision.reset();
	aiVision.enable_detection_types(pros::AivisionModeType::objects);


	// Runs the claw, elint, and turntable position controller.
	pros::Task elintTask([]
							{
		while (true) {
			claw.run();
			elint.run();
			pros::delay(40);
		} });

	allianceColour = Object::RED;
	startingSide = Selection::LEFT;
	autonSelectionEnum = Selection::ELIMS;
	// autonSelection();
	// clampSelection();
	elevatorRotation.reset_position();
	clawMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
	wrist.setState(true);
}

void disabled() {
	// if(releasePto) {
	// 	elintPto.setState(true);
	// }
}

void competition_initialize() {}

void autonomous()
{
	clawMotor.set_zero_position(-18 * 3);
	// skillsAuton();
	//SAWP()
	// TAWP();
	// doubleWallMiddle();
	// elimsDoubleWall();
	// runSelectedAuton();
	skillsAuton();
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