#ifndef ELINT_CPP
#define ELINT_CPP

#include "globals.hpp"
#include "piston.cpp"
#include "claw.cpp"
#include "pros/rtos.hpp"
#include "other_functions.cpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace ElintConfig {
    constexpr double CENTIDEG_TO_INCHES = 3100.0;
    constexpr double INTAKE_ELEV = 10.3; //elev height when running intake stow
    constexpr double INTAKE_PICKUP_ELEV = 15.8; //elev height when running intake PICKUP
    constexpr double MATCHLOAD_ELEV = 3.65; // was 2.875
    constexpr double PIN_ISO_ELEV = 4.1;
    constexpr double PIN_PICKUP_ELEV = 0;
    constexpr double SCORE_VELO_THRESHOLD = 0.4; // idk random tuned number

    constexpr double PIN_0_ELEV = 5.5; 
    constexpr double PIN_1_ELEV = 11.8;
    constexpr double PIN_2_ELEV = 18.3;
    constexpr double PIN_3_ELEV = 24.8;
    constexpr double PIN_4_ELEV = 31.3;
    constexpr double PIN_5_ELEV = 37.8;
    constexpr double PIN_MAX_ELEV = 40.0;
    constexpr double PIN_HEIGHTS[] = {PIN_0_ELEV, PIN_1_ELEV, PIN_2_ELEV, PIN_3_ELEV, PIN_4_ELEV, PIN_5_ELEV};
    constexpr int NUM_PIN_LEVELS = 6;
    constexpr double ALLIANCE_OFFSET = 3.5;

    constexpr double GROUND_PICKUP_ELEV = 5.0;
    constexpr double GROUND_CLAMP_ELEV = -4.5;

    constexpr double ELEV_KP = 40.0;
    constexpr double ELEV_KI = 0.0;
    constexpr double ELEV_KD = 3.0;

    constexpr uint32_t WRIST_EXTEND_TIME_MS = 300;
    constexpr uint32_t WRIST_RETRACT_TIME_MS = 300;
    constexpr uint32_t CLAW_ACTIVATE_DELAY_MS = 300;
    constexpr uint32_t INTAKE_STOW_WRIST_DELAY_MS = 350;
    constexpr uint32_t PTO_SWITCH_DELAY_MS = 100;
    constexpr uint32_t CLAMP_LIFT_DELAY = 200;
    constexpr int SCORE_RESET_TRAVEL_CENTIDEG = 2500;

    constexpr int INTAKE_SPEED = 127; // values are flipped due to gearing
    constexpr int OUTTAKE_SPEED = -127;
}

enum class ElintState {
    IDLE,
    INTAKE,
    SORTINTAKE,
    OUTTAKE,

    MOVETO,
    INTAKEPICKUP,
    MATCHLOAD,
    SCORE,
    MANUAL,
    INTAKESTOW,
};

class Elint {
private:
    lemlib::PID liftPID{
        ElintConfig::ELEV_KP,
        ElintConfig::ELEV_KI,
        ElintConfig::ELEV_KD,
        0
    };

    ElintState currentState = ElintState::MOVETO;
    bool usingIntake = false;
    int phase = 0;
    bool stateComplete = false;
    bool intakeStowComplete = false;
    bool switchingPto = false;
    bool elevatorMoving = false;
    double ELEV_SETTLE_IN = .5;

    double liftTarget = 0.0;
    int manualSpeed = 0;

    int maxSpeed = 127;
    int odomPosition = 0;

    uint32_t ptoStartTime = 0;
    uint32_t wristLastChangeTime = 0;
    uint32_t scoreStartTime = 0;
    uint32_t intakePickupTime = 0;
    uint32_t intakeStowTime = 0;
    uint32_t clampSettledTime = 0;

    static double clampD(double value, double low, double high) {
        return std::clamp(value, low, high);
    }

    void stopMotors() {
        rightElint.move(0);
        leftElint.move(0);
    }

    void logMotorTelemetry() {
        constexpr uint32_t LOG_INTERVAL_MS = 200;
        static uint32_t lastLogTime = 0;
        const uint32_t now = pros::millis();
        if(now - lastLogTime < LOG_INTERVAL_MS) return;
        lastLogTime = now;
        std::cout<<"backDist: "<<backDistSensor.get_distance() * MM_TO_INCHES <<"\n";
    }

    void switchPto() {
        if(usingIntake) {
            elintPto.setState(true);
        } else {
            elintPto.setState(false);
        }

        if(pros::millis() - ptoStartTime < ElintConfig::PTO_SWITCH_DELAY_MS) {
            leftElint.move(30);
            rightElint.move(30);
        } else {
            switchingPto = false;
        }
    }

    uint32_t colourSortTimer = 0;

    void runIntake() {
        if(!enableSort) {
            rightElint.move(127); 
            leftElint.move(-127);
            middleRoller.move(127);
        } else {
            switch (phase) {
                case 0:
                    rightElint.move(127);
                    leftElint.move(-127);
                    middleRoller.move(15);

                    if(getObject() != Object::NONE) {
                        int object = getObject();
                        if(object == Object::YELLOW && yellowSort) {
                            phase = 10;
                            colourSortTimer = pros::millis();
                        } else if(object == Object::RED || object == Object::BLUE) {
                            phase = 1;
                            colourSortTimer = pros::millis();
                        }
                    }
                    break;
                case 1:
                    rightElint.move(127);
                    leftElint.move(127);
                    middleRoller.move(-127);
                    if(pros::millis() - colourSortTimer > 400) {
                        phase = 2;
                        colourSortTimer = pros::millis();
                    }
                    break;
                case 2:
                    rightElint.move(127);
                    leftElint.move(127);
                    middleRoller.move(127);
                    if(pros::millis() - colourSortTimer > 800) {
                        phase = 0;
                    }
                    break;
                case 10:
                    rightElint.move(127);
                    leftElint.move(-127);
                    middleRoller.move(127);
                    if(pros::millis() - colourSortTimer > 800) {
                        phase = 0;
                    }
                    break;
            }
        }
    }

    uint32_t intakeSortTimer = 0;
     void runIntakeSort() {
        switch (phase) {
            case 0:
                rightElint.move(127);
                leftElint.move(-127);
                middleRoller.move(-127);
                if (colourSort.get_proximity() > 100) {
                    phase = 1;
                    intakeSortTimer = pros::millis();
                }
                break;
            case 1:
                rightElint.move(127);
                leftElint.move(-127);
                middleRoller.move(-127); 
                if (pros::millis() - intakeSortTimer > 200) {
                    phase = 2;
                    intakeSortTimer = pros::millis();
                }
                break;
            case 2:
                rightElint.move(127);
                leftElint.move(127);
                middleRoller.move(127);

                if (pros::millis() - intakeSortTimer > 900) {
                    phase = 0;
                    intakeSortTimer = pros::millis();
                }
                break;
        }
    }

    void setWrist(bool extended) {
        if (wrist.getState() != extended) {
            wrist.setState(extended);
            wristLastChangeTime = pros::millis();
        }
    }

    bool isWristReady() const {
        const uint32_t requiredTime = wrist.getState()
            ? ElintConfig::WRIST_EXTEND_TIME_MS
            : ElintConfig::WRIST_RETRACT_TIME_MS;
        return pros::millis() - wristLastChangeTime >= requiredTime;
    }

    bool isLiftSettled() {
        return std::fabs(getPosition() - liftTarget) < ELEV_SETTLE_IN;
    }

    bool isSettled() {
        return isLiftSettled() && isWristReady();
    }

    bool usesDirectIntakePower() {
        if (currentState == ElintState::INTAKE ||
            currentState == ElintState::OUTTAKE) {
            return true;
        }
        return false;
    }

    void beginMotion() {
        liftPID.reset();
    }

    void runLift() {
        rightElint.set_brake_mode(MOTOR_BRAKE_COAST);
        leftElint.set_brake_mode(MOTOR_BRAKE_COAST);
        if (isSettled() && stateComplete) {
            stopMotors();
            return;
        }

        const double output = clampD(
            liftPID.update(liftTarget - getPosition()), -maxSpeed, maxSpeed);
        rightElint.move(output);
        leftElint.move(output);
    }

    void runManualLift() {
        rightElint.set_brake_mode(MOTOR_BRAKE_BRAKE);
        leftElint.set_brake_mode(MOTOR_BRAKE_BRAKE);
        rightElint.move(manualSpeed);
        leftElint.move(manualSpeed);
    }
 
    void runIntakeStow() {
        switch (phase) {
            case 0:
                liftTarget = ElintConfig::INTAKE_ELEV;
                claw.setState(ClawState::INTAKEGRAB);
                if (isLiftSettled() || pros::millis() - intakeStowTime > 1500) {
                    wrist.setState(false);
                    wristLastChangeTime = pros::millis();
                    phase = 1;
                }
                break;
            case 1:
                if (pros::millis() - wristLastChangeTime >=
                    ElintConfig::INTAKE_STOW_WRIST_DELAY_MS) {
                    wristLastChangeTime = pros::millis();
                    phase = 2;
                }
                break;
            case 2:
                maxSpeed = 36;
                liftTarget = 1;
                if (pros::millis() - wristLastChangeTime >= 300) {
                    stateComplete = true;
                    intakeStowComplete = true;
                }
                break;
        }
    }

    void runIntakePickup() {
        switch (phase) {
            case 0:
                middleRoller.move(127);
                claw.setState(ClawState::CLAMP);
                liftTarget = getPosition() + 1.2;
                if(pros::millis() - intakePickupTime > 220) {
                    phase = 1;
                    intakePickupTime = pros::millis();
                }
            case 1:
                middleRoller.move(127);
                liftTarget = ElintConfig::INTAKE_PICKUP_ELEV;
                if (isLiftSettled() || pros::millis() - intakePickupTime > 1500) {
                    phase = 2;
                    wrist.setState(true);
                }
                break;
            case 2:
                if (pros::millis() - wristLastChangeTime >=
                    ElintConfig::INTAKE_STOW_WRIST_DELAY_MS) {
                    stateComplete = true;
                    setState(ElintState::MOVETO);
                    middleRoller.move(0);
                    setLiftHeight(getPosition());
                }
                break;
        }
    }

    void runGrab() {

    }

    bool isAboveCurrentThreshold() {
        constexpr int CONTACT_CURRENT_MA = 1200;
        return std::max<int32_t>({0, rightElint.get_current_draw(), leftElint.get_current_draw()}) >
               CONTACT_CURRENT_MA;
    }

    bool isStalled() {
        constexpr double STALL_VELOCITY_RPM = 100.0;
        const double actualVelocity = std::max(
            {std::fabs(rightElint.get_actual_velocity()), std::fabs(leftElint.get_actual_velocity())});
        std::cout<<"Is Stalled";
        return actualVelocity < STALL_VELOCITY_RPM || isAboveCurrentThreshold();

    }

    void runScore() {
        switch (phase) {
            case 0:
                liftTarget = ElintConfig::MATCHLOAD_ELEV;
                claw.setState(ClawState::SCORE);
                maxSpeed = 80;
                if(pros::millis() - scoreStartTime >= 200 && isStalled()) {
                    maxSpeed = 0;
                    liftTarget = getPosition();
                    phase = 1;
                }
                break;
            case 1:
                claw.setState(ClawState::GROUND);
                if(vertical_rotation.get_position() - odomPosition > 2750) {
                    phase = 2;
                }
                break;
            case 2:
                claw.setState(ClawState::MATCHLOAD);
                setState(ElintState::MATCHLOAD);
                break;
        }
    }

    void runPinHeight() {
        if (isLiftSettled()) stateComplete = true;
    }

    double getPinElevation(int level) {
        if (level < 0 || level >= ElintConfig::NUM_PIN_LEVELS) {
            return ElintConfig::PIN_1_ELEV -
                   (isNeutralGoal ? 0.0 : ElintConfig::ALLIANCE_OFFSET);
        }
        return ElintConfig::PIN_HEIGHTS[level] -
               (isNeutralGoal ? 0.0 : ElintConfig::ALLIANCE_OFFSET);
    }

public:
    Elint() {
        rightElint.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        leftElint.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        elintPto.setState(false);
        wrist.setState(true);
        wristLastChangeTime = pros::millis();
    }

    ElintState getState() const {
        return currentState;
    }

    bool isStateComplete() const {
        return stateComplete;
    }

    bool isUsingIntake() const {
        return usingIntake;
    }

    void setMaxSpeed(int speed) {
        maxSpeed = speed;
    }

    void setLiftHeight(float height) {
        setState(ElintState::MOVETO);
        liftTarget = height;
    }

    void setManualSpeed(int speed) {
        manualSpeed = speed;
    }

    double getPosition() {
        return elevatorRotation.get_position() / ElintConfig::CENTIDEG_TO_INCHES;
    }

    void resetEncoders() {
        leftElint.tare_position();
        rightElint.tare_position();
        liftTarget = 0.0;
        liftPID.reset();
    }


    void setState(ElintState state) {
        if (state == ElintState::INTAKE && currentState != ElintState::INTAKE &&
            !intakeStowComplete) {
            state = ElintState::INTAKESTOW;
        }

        if (state == currentState) return;

        if (currentState == ElintState::SCORE) {
            rightElint.set_current_limit(2500);
            leftElint.set_current_limit(2500);
        }
        if (state == ElintState::SCORE) {
            rightElint.set_current_limit(1350);
            leftElint.set_current_limit(1350);
        }

        if(currentState == ElintState::INTAKEPICKUP  && state != ElintState::MOVETO) {
            return;
        }

        if(currentState == ElintState::INTAKESTOW && state != ElintState::INTAKE &&
           !(state == ElintState::IDLE && stateComplete)) {
            return;
        }

        const bool preservesIntakeStow =
            state == ElintState::INTAKESTOW ||
            state == ElintState::INTAKE ||
            state == ElintState::SORTINTAKE ||
            state == ElintState::OUTTAKE ||
            state == ElintState::IDLE;
        if (!preservesIntakeStow) {
            intakeStowComplete = false;
        }

        currentState = state;
        phase = 0;
        stateComplete = false;
        maxSpeed = 127;
        stopMotors();
        beginMotion();

        bool previouslyUsingIntake = usingIntake;
        usingIntake = currentState < ElintState::MOVETO;

        // PTO needs to be switched
        if(previouslyUsingIntake != usingIntake) {
            switchingPto = true;
            ptoStartTime = pros::millis();
        }

        if(currentState == ElintState::MATCHLOAD) {
            ELEV_SETTLE_IN = 0.1;
        } else {
            ELEV_SETTLE_IN = 0.5;
        }

        switch (currentState) {
            case ElintState::IDLE:
            case ElintState::SCORE:
                elevatorMoving = false;
                scoreStartTime = pros::millis();
                odomPosition = vertical_rotation.get_position();
                std::cout<<odomPosition;
                break;
            case ElintState::INTAKE:
                usingIntake = true;
                break;
            case ElintState::OUTTAKE:
                usingIntake = true;
                break;
            case ElintState::INTAKEPICKUP:
                claw.setState(ClawState::CLAMP);
                intakePickupTime = pros::millis();
                break;
            case ElintState::INTAKESTOW:
                intakeStowTime = pros::millis();
                break;
            case ElintState::MATCHLOAD:
                clampSettledTime = 0;
                break;
            case ElintState::MANUAL:
                wrist.setState(true);

                

        }
    }

    void run() {
        logMotorTelemetry();

        if(switchingPto) {
            switchPto();
            return;
        }

        switch (currentState) {
            case ElintState::IDLE:
                rightElint.move(0); 
                leftElint.move(0); 
                middleRoller.move(0);
                break;
            case ElintState::INTAKE:
                rightElint.move(127); // belt moves forwards
                leftElint.move(-127); // first roller forwards
                middleRoller.move(127); // middle roller forwards 
                break;
            case ElintState::SORTINTAKE:
                runIntakeSort();
                break;
            case ElintState::OUTTAKE:
                rightElint.move(-127); // belt moves backwards
                leftElint.move(127); // first roller backwards
                middleRoller.move(-127); // middle roller backwards
                break;
            case ElintState::INTAKESTOW:
                runIntakeStow();
                break;
            case ElintState::INTAKEPICKUP:
                runIntakePickup();
                break;
            case ElintState::SCORE:
                runScore();
                break;
            case ElintState::MATCHLOAD:
                if(claw.getState() == ClawState::CLAMP) {
                    if(claw.isSettled()) {
                        if(clampSettledTime == 0) {
                            clampSettledTime = pros::millis();
                        }
                        if(pros::millis() - clampSettledTime >= ElintConfig::CLAMP_LIFT_DELAY) {
                            setLiftHeight(ElintConfig::MATCHLOAD_ELEV + 1.6);
                        }
                    } else {
                        clampSettledTime = 0;
                    }
                } else {
                    clampSettledTime = 0;
                    setLiftHeight(ElintConfig::MATCHLOAD_ELEV); 
                }
                break;
        }
        if(!usingIntake) {
            if(currentState == ElintState::MANUAL) {
                runManualLift();
            } else {
                runLift();
            }
        }
    }
};

inline Elint elint;

#endif
