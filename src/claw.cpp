#ifndef CLAW_CPP
#define CLAW_CPP

#include "globals.hpp"

namespace ClawConfig {
    constexpr double KP = 1.5;
    constexpr double KI = 0.0;
    constexpr double KD = 1;
    constexpr double SETTLEDEGS = 15;
}

enum class ClawState {
    MATCHLOAD,
    CLAMP,
    GROUND,
    INTAKEGRAB,
    SCORE
};

class Claw {
private:
    ClawState currentState = ClawState::CLAMP;
    lemlib::PID positionPID{
        ClawConfig::KP,
        ClawConfig::KI,
        ClawConfig::KD,
        0
    };
    double targetAngle = 0.0;
    bool positioning = false;

public:
    void setState(ClawState state) {
        currentState = state;
    }

    ClawState getState() const {
        return currentState;
    }

    void setTargetAngle(double degrees) {
        if (targetAngle != degrees) positionPID.reset();
        targetAngle = degrees;
        positioning = true;
    }

    void resetEncoders() {
        clawMotor.tare_position();
        positionPID.reset();
    }

    double getPosition() const {
        return (clawMotor.get_position() / 3);
    }

    bool isSettled() {
        if(currentState == ClawState::CLAMP && fabs(15 - getPosition()) < ClawConfig::SETTLEDEGS) {
            return true;
        }
        if(fabs(targetAngle - getPosition()) < ClawConfig::SETTLEDEGS) {
            return true;
        } else {
            return false;
        }
    }

    void run() {
        switch (currentState) {
            case ClawState::MATCHLOAD:
                setTargetAngle(36);
                break;
            case ClawState::CLAMP:
                setTargetAngle(-15);
                break;
            case ClawState::GROUND:
                setTargetAngle(70);
                break;
            case ClawState::INTAKEGRAB:
                setTargetAngle(37);
                break;
            case ClawState::SCORE:
                setTargetAngle(-10);
                break;
            case ClawState::SCORE:
                setTargetAngle(20);
                break;
        }

        double output = static_cast<double>(positionPID.update(targetAngle - getPosition()));
        clawMotor.move(output);
    }
};

inline Claw claw;

#endif