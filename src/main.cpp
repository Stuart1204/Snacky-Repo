#include "globals.hpp"
#include "autons.cpp"
#include "claw.cpp"
#include "elint.cpp"
#include "pros/abstract_motor.hpp"
#include "pros/motors.h"
#include "controls.cpp"
#include "pros/rtos.hpp"
#include "pin_colour.hpp"

void initialize()
{
	chassis.calibrate();
	// Set the chassis/raw telemetry pose before MCL begins field-wide initialization.
	// localization.resetPose(-48, -48, 0.0f);
	// localization.start();
	// pinColourDetector.initialize();

	elint.resetEncoders();
	// Runs the claw, elint, and turntable position controller.
	pros::Task elintTask([]
							{
		while (true) {
			claw.run();
			elint.run();
			pros::delay(40);
		} });
	// Optical sampling is read-only; it never commands the intake or elevator.
	// pros::Task pinColourTask([]
	// 						{
	// 	while (true) {
	// 		pinColourDetector.update();
	// 		pros::delay(20);
	// 	} });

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

}

void competition_initialize() {}

void autonomous()
{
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