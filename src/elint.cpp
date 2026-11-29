#ifndef ELINT_CPP
#define ELINT_CPP

#include "globals.hpp"
#include "piston.cpp"
#include "claw.cpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>

namespace ElintConfig {
    constexpr bool WRIST_RETRACTED = false;
    constexpr bool WRIST_EXTENDED = true;

    constexpr double TICKS_PER_INCH = 83.0;
    constexpr double LIFT_MIN = -100.0;
    constexpr double LIFT_MAX = 100.0;
    constexpr double INTAKE_ELEV = 5.5;
    constexpr double SCORE_LIFT_DELTA_IN = 0.5;
    constexpr double RESET_ELEV = 7.0;
    constexpr double FAST_RESET_ELEV = 3.0;
    constexpr double RESET_ELEV_SEEK = -100.0;
    constexpr double LOAD_ELEV = 0.0;

    constexpr double PIN_0_ELEV = 0.5;
    constexpr double PIN_1_ELEV = 8.6;
    constexpr double PIN_2_ELEV = 15.6;
    constexpr double PIN_3_ELEV = 24.1;
    constexpr double PIN_4_ELEV = 32.6;
    constexpr double PIN_MAX_ELEV = 40.0;
    constexpr double PIN_HEIGHTS[] = {PIN_0_ELEV, PIN_1_ELEV, PIN_2_ELEV, PIN_3_ELEV, PIN_4_ELEV};
    constexpr int NUM_PIN_LEVELS = 5;
    constexpr double ALLIANCE_OFFSET = 3.5;

    constexpr double GROUND_PICKUP_ELEV = 5.0;
    constexpr double GROUND_CLAMP_ELEV = -4.5;

    constexpr double ELEV_KP = 45.0;
    constexpr double ELEV_KI = 0.0;
    constexpr double ELEV_KD = 0.0;
    constexpr double ELEV_SETTLE_IN = 1.0;

    constexpr uint32_t WRIST_EXTEND_TIME_MS = 300;
    constexpr uint32_t WRIST_RETRACT_TIME_MS = 300;
    constexpr uint32_t CLAW_ACTIVATE_DELAY_MS = 300;
    constexpr uint32_t PTO_SWITCH_DELAY_MS = 100;
    constexpr int SCORE_RESET_TRAVEL_CENTIDEG = 2500;

    constexpr int INTAKE_SPEED = 127; // values are flipped due to gearing
    constexpr int OUTTAKE_SPEED = -127;
}

enum class ElintState {
    IDLE,
    INTAKE,
    SORTINTAKE,
    OUTTAKE,
    PICKUP,

    MOVETO,
    MATCHLOAD,
    SCORE,
    MANUAL,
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
    ElintState lastState = ElintState::MOVETO;
    bool usingIntake = false;
    int phase = 0;
    bool stateComplete = false;
    bool switchingPto = false;
    bool raiseMatchload = false; // used to prevent cup drag from ground

    double liftTarget = 0.0;
    double tempLiftTarget = 0.0;
    int manualSpeed = 0;

    int maxSpeed = 127;
    int liftPower = 0;

    uint32_t ptoStartTime = 0;
    uint32_t motionStartTime = 0;
    uint32_t stallStartTime = 0;
    uint32_t wristLastChangeTime = 0;
    uint32_t globalStallStart = 0;
    bool globalStallActive = false;

    static double clampD(double value, double low, double high) {
        return std::clamp(value, low, high);
    }

    void stopMotors() {
        liftPower = 0;
        rightElint.move(0);
        leftElint.move(0);
    }

    void selectPto(bool intakeSelected) {
        if (elintPto.getState() == intakeSelected) return;
        stopMotors();
        elintPto.setState(intakeSelected);
        pros::delay(ElintConfig::PTO_SWITCH_DELAY_MS);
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

    void runIntake(int speed) {
        rightElint.set_brake_mode(MOTOR_BRAKE_COAST);
        leftElint.set_brake_mode(MOTOR_BRAKE_COAST);
        liftPower = 0;
        globalStallActive = false;
        selectPto(true);
        rightElint.move(speed);
        leftElint.move(-speed);
    }

    void runIntakeSort() {
        rightElint.set_brake_mode(MOTOR_BRAKE_COAST);
        leftElint.set_brake_mode(MOTOR_BRAKE_COAST);
        liftPower = 0;
        globalStallActive = false;
        selectPto(true);
        rightElint.move(127);
        leftElint.move(127);
    }

    double getAverageVelocity() {
        return (std::fabs(rightElint.get_actual_velocity()) +
                std::fabs(leftElint.get_actual_velocity())) / 2.0;
    }

    double getAverageCurrent() {
        return (std::abs(rightElint.get_current_draw()) +
                std::abs(leftElint.get_current_draw())) / 2.0;
    }

    void setWrist(bool extended) {
        if (wristPiston.getState() != extended) {
            wristPiston.setState(extended);
            wristLastChangeTime = pros::millis();
        }
    }

    bool isWristReady() const {
        const uint32_t requiredTime = wristPiston.getState()
            ? ElintConfig::WRIST_EXTEND_TIME_MS
            : ElintConfig::WRIST_RETRACT_TIME_MS;
        return pros::millis() - wristLastChangeTime >= requiredTime;
    }

    bool isLiftSettled() {
        return std::fabs(getPosition() - liftTarget) < ElintConfig::ELEV_SETTLE_IN;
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
        motionStartTime = pros::millis();
        stallStartTime = pros::millis();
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
        liftPower = static_cast<int>(output);
        selectPto(false);
        rightElint.move(output);
        leftElint.move(output);
    }

    void runManualLift() {
        rightElint.set_brake_mode(MOTOR_BRAKE_BRAKE);
        leftElint.set_brake_mode(MOTOR_BRAKE_BRAKE);
        selectPto(false);
        rightElint.move(manualSpeed);
        leftElint.move(manualSpeed);
    }

    void runIntakePickup() {
        switch (phase) {
            case 0:
                liftTarget = ElintConfig::INTAKE_ELEV;
                if (isLiftSettled()) phase = 1;
                break;
            case 1:
                setWrist(ElintConfig::WRIST_RETRACTED);
                if (isWristReady()) {
                    phase = 2;
                    stateComplete = true;
                    liftTarget = getPosition();
                }
                break;
            case 2:
                // claw.setState(ClawState::INTAKE_FULL);
                break;
        }
    }
    
    void runGrab() {

    }

    void runScore() {
        switch (phase) {
            case 0:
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
        wristPiston.setState(ElintConfig::WRIST_RETRACTED);
        wristLastChangeTime = pros::millis();
    }

    ElintState getState() const {
        return currentState;
    }

    bool isStateComplete() const {
        return stateComplete;
    }

    void setMaxSpeed(int speed) {
        maxSpeed = speed;
    }

    void setLiftHeight(float height) {
        liftTarget = height;
    }

    void setManualSpeed(int speed) {
        manualSpeed = speed;
    }

    double getPosition() {
        const double rightTicks = rightElint.get_position();
        const double leftTicks = leftElint.get_position();
        return (leftTicks + rightTicks) / 2.0 / ElintConfig::TICKS_PER_INCH;
    }

    void resetEncoders() {
        leftElint.tare_position();
        rightElint.tare_position();
        liftTarget = 0.0;
        liftPID.reset();
    }


    void setState(ElintState state) {
        if (state == currentState) return;

        lastState = currentState;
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

        switch (currentState) {
            case ElintState::IDLE:
            case ElintState::SCORE:
                tempLiftTarget = getPosition();
                break;
            case ElintState::INTAKE:
                usingIntake = true;
                break;
            case ElintState::OUTTAKE:
                usingIntake = true;
                break;
        }
    }

    void run() {

        if(switchingPto) {
            switchPto();
            return;
        }

        switch (currentState) {
            case ElintState::IDLE:
                break;
            case ElintState::INTAKE:
                runIntake(ElintConfig::INTAKE_SPEED);
                break;
            case ElintState::SORTINTAKE:
                runIntakeSort();
                break;
            case ElintState::OUTTAKE:
                runIntake(ElintConfig::OUTTAKE_SPEED);
                break;
            case ElintState::SCORE:
                runScore();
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
