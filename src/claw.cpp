#ifndef CLAW_CPP
#define CLAW_CPP

#include "globals.hpp"

namespace ClawConfig {
    constexpr double KP = 0.3;
    constexpr double KI = 0.0;
    constexpr double KD = .7;
    constexpr double SETTLE_DEGREES = 5.0;
}

enum class ClawState {
    MATCHLOAD,
    GRAB,
    GROUND,
    INTAKEGRAB,
};

class Claw {
private:
    ClawState currentState = ClawState::MATCHLOAD;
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
        return clawMotor.get_position() * 2/3;
    }

    void run() {
        switch (currentState) {
            case ClawState::MATCHLOAD:
                setTargetAngle(120);
                break;
            case ClawState::GRAB:
                setTargetAngle(-90);
                break;
            case ClawState::GROUND:
                setTargetAngle(200);
                break;
        }

        double output = static_cast<double>(positionPID.update(targetAngle - getPosition()));
        clawMotor.move(output);
    }
};

inline Claw claw;

#endif