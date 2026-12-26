#include "main.h"
#include "lemlib/api.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.h"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "lemlib/api.hpp"

#ifndef CONFIG_HPP
#define CONFIG_HPP

// -- Defined Ports -- //

//motor ports
#define lBPort -17
#define lMPort -18
#define lFPort -19

#define rBPort 12
#define rMPort 15
#define rFPort 16

#define rightElintPort 11
#define leftElintPort -20

#define middleRollerPort -6

#define clawPort -5
// Provisional turntable motor port
//sensor ports
#define imuPort 8
#define matchloadDistPort 16610 
#define elevatorRotationPort -2
#define leftDistPort 16610
#define rightDistPort 7 
#define frontDistPort 16610
#define backDistPort 3
#define sortDistPort 11
#define clawDistancePort 16610
#define wireExpanderPort 4
#define colourSortPort 13


#define verticalEncoderPort -14

//solenoids
#define pullPistonPort 'E'

#define wristPistonPort 'B' // port on the 3-wire expander

#define elintPtoPort 'H'

//drivetrain specs
#define driveTrackWidth 11.8125
#define driveWheelType lemlib::Omniwheel::NEW_275
#define driveRPM 450

// auton selection variable
inline int autonSelectionEnum;
inline int startingSide;

//global variables
inline int allianceColour;
inline bool enableMclCorrections = false;
inline bool isNeutralGoal = true;
inline bool matchloadMode = false;
inline bool isAutoReset = true;
inline bool isFastReset = false;
inline bool isAutonomous = false;
inline bool isAutonSkills = false;
inline bool isDropDownIntake = true;
inline bool isSkillsMacro = false;
inline bool matchloadJitter = false;
inline bool resetTime = false;
inline bool fastMatchload = false;
inline bool releasePto = false;
inline bool enableSort = true;
inline bool yellowSort = true; 

// global constants


const inline float FRONT_DIST_OFFSET = 5.5;
const inline float LEFT_DIST_OFFSET = 2.5;
const inline float RIGHT_DIST_OFFSET = 4.75;
const inline float BACK_DIST_OFFSET = 4.5;
const inline float BACK_DIST_LEFT_OFFSET = 2.5;
const inline float MM_TO_INCHES = 0.03937007874;
const inline float CENTIDEG_TO_INCHES = 0.00017889624;
const inline float DEG_TO_RAD = (M_PI / 180.0);

inline pros::Task* skillsTask = nullptr;

enum Object {
    NONE = 0,
    RED = 1,
    BLUE = 2,
    YELLOW = 3,
    DARK = 4,
    CLEAR = 5
};

// auton selector enum
enum Selection {
    SKILLS = 1,
    MATCH = 2,
    LEFT = 3,
    RIGHT = 4,
    SOLO_AWP = 5,
    NOTHING = 6,
    TEAMWORK_AWP = 7,
    ELIMS = 8,
    QUALS = 9
};

// -- Namespace Configurations -- //

namespace Buttons {
    constexpr auto R1 = pros::E_CONTROLLER_DIGITAL_R1;
    constexpr auto R2 = pros::E_CONTROLLER_DIGITAL_R2;
    constexpr auto L1 = pros::E_CONTROLLER_DIGITAL_L1;
    constexpr auto L2 = pros::E_CONTROLLER_DIGITAL_L2;
    constexpr auto A = pros::E_CONTROLLER_DIGITAL_A;
    constexpr auto B = pros::E_CONTROLLER_DIGITAL_B;
    constexpr auto Y = pros::E_CONTROLLER_DIGITAL_Y;
    constexpr auto X = pros::E_CONTROLLER_DIGITAL_X;
    constexpr auto UP = pros::E_CONTROLLER_DIGITAL_UP;
    constexpr auto DOWN = pros::E_CONTROLLER_DIGITAL_DOWN;
    constexpr auto LEFT = pros::E_CONTROLLER_DIGITAL_LEFT;
    constexpr auto RIGHT = pros::E_CONTROLLER_DIGITAL_RIGHT;
}

namespace MotorConfigs {
    constexpr auto BRAKE = pros::E_MOTOR_BRAKE_BRAKE;
    constexpr auto COAST = pros::E_MOTOR_BRAKE_COAST;
    constexpr auto HOLD = pros::E_MOTOR_BRAKE_HOLD;
    constexpr auto RED = pros::E_MOTOR_GEAR_RED;
    constexpr auto GREEN = pros::E_MOTOR_GEAR_GREEN;
    constexpr auto BLUE = pros::E_MOTOR_GEAR_BLUE;
    constexpr auto DEGREES = pros::E_MOTOR_ENCODER_DEGREES;
}



// controller
inline pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motors
inline pros::MotorGroup leftMotors({lBPort, lMPort, lFPort}, pros::v5::MotorGears::rpm_600);
inline pros::MotorGroup rightMotors({rBPort, rMPort, rFPort}, pros::v5::MotorGears::rpm_600);


inline pros::Motor rightElint(rightElintPort, pros::v5::MotorGears::rpm_600);
inline pros::Motor leftElint(leftElintPort, pros::v5::MotorGears::rpm_600);
inline pros::Motor clawMotor(clawPort, pros::v5::MotorGears::rpm_200);
inline pros::Motor middleRoller(middleRollerPort, pros::v5::MotorGears::rpm_200);

// pneumatics
inline pros::adi::DigitalOut pullPiston(pullPistonPort, HIGH);
inline pros::adi::DigitalOut wristPiston({wireExpanderPort, wristPistonPort}, LOW);
inline pros::adi::DigitalOut elintPtoOutput(elintPtoPort, LOW);



// Inertial Sensor on port
inline pros::Imu inertial_sensor(imuPort);
inline pros::AIVision aiVision(8);
inline pros::Distance matchloadSensor(matchloadDistPort);
inline pros::Distance leftDistSensor(leftDistPort);
inline pros::Distance rightDistSensor(rightDistPort);
inline pros::Distance frontDistSensor(frontDistPort);
inline pros::Distance backDistSensor(backDistPort);
inline pros::Distance sortDist(sortDistPort);
inline pros::Rotation elevatorRotation(elevatorRotationPort); 
inline pros::Distance clawDistanceSensor(clawDistancePort);
inline pros::Optical colourSort(colourSortPort);

inline pros::Rotation vertical_rotation(verticalEncoderPort); 
inline lemlib::TrackingWheel vertical_tracking_wheel(&vertical_rotation, 2.05, 0);

// drivetrain settings
inline lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              driveTrackWidth, 
                              driveWheelType, 
                              driveRPM, 
                              8 // chase power is 2. If we had traction wheels, it would have been 8
);

// Odometry sensors struct
inline lemlib::OdomSensors sensors{
	&vertical_tracking_wheel, 
	nullptr,			  
	nullptr, 
	nullptr,			  
	&inertial_sensor
};

// lateral motion controller
inline lemlib::ControllerSettings linearController(5.6, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            29, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            200, // large error range timeout, in milliseconds
                                            0 // maximum acceleration (slew)
);

// angular motion controller
inline lemlib::ControllerSettings angularController(2.5, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             16, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             5, // large error range, in degrees
                                             200, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// Creating chassis object
inline lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors);

#endif