#ifndef controls_cpp
#define controls_cpp

#include "globals.hpp"
#include "other_functions.cpp"
#include "localization.hpp"
#include "elint.cpp"
#include "piston.cpp"
#include "pros/colors.hpp"
#include "pros/screen.h"
#include "pros/screen.hpp"
#include <cstring>


#include <algorithm>
#include <cmath>

constexpr double MAX_ELEVATOR_HEIGHT = 50.0;
constexpr double MIN_THROTTLE_CAP = 70.0;   // Maximum throttle when fully extended
constexpr double DECEL_PER_SECOND = 600.0;  // Deceleration after stick release
constexpr double LOW_SPEED_THRESHOLD = 50.0;
constexpr double SMALL_CHANGE = 3.0;
constexpr double DT = 0.02;

inline double approach(double target, double current, double maxChange) {
    if (target > current) {
        return std::min(target, current + maxChange);
    }
    return std::max(target, current - maxChange);
}

inline double shapeDriveThrottle(double requested, double elevatorHeight) {
    static double current = 0.0;

    // 0 = retracted, 1 = fully extended.
    const double heightAlpha = std::clamp(
        elevatorHeight / MAX_ELEVATOR_HEIGHT, 0.0, 1.0);

    // Only large outputs are limited; low-speed stick control is unchanged.
    const double throttleCap = 127.0 -
        heightAlpha * (127.0 - MIN_THROTTLE_CAP);

    requested = std::clamp(requested, -throttleCap, throttleCap);

    const bool slowingDown =
        (current > 0.0 && requested < current) ||
        (current < 0.0 && requested > current);

    if (std::abs(current) < LOW_SPEED_THRESHOLD ||
        std::abs(requested - current) < SMALL_CHANGE) {
        // Keep fine low-speed adjustments immediate.
        current = requested;
    } else if (slowingDown) {
        // Smooth braking and stick release, but allow direct acceleration.
        current = approach(
            requested, current, DECEL_PER_SECOND * DT);
    } else {
        current = requested;
    }

    return current;
}



inline void intakeControls() {
    const ElintState state = elint.getState();

    if(controller.get_digital(Buttons::L1) && controller.get_digital(Buttons::L2) && elint.getState() != ElintState::INTAKEPICKUP) {
        elint.setState(ElintState::SORTINTAKE);
    } else if (controller.get_digital(Buttons::L2)) {
        elint.setState(ElintState::OUTTAKE);
    } else if (controller.get_digital(Buttons::L1) && elint.getState() != ElintState::INTAKEPICKUP && elint.getPosition() < 20) {
        elint.setState(ElintState::INTAKE);

    } else if (state == ElintState::INTAKE || state == ElintState::OUTTAKE ||
               state == ElintState::SORTINTAKE ||
               (state == ElintState::INTAKESTOW && elint.isStateComplete())) {
        elint.setState(ElintState::IDLE);
    }
}
inline bool manualActive = false; // tracks if any manual button is held this cycle

inline void elintControls()
{
    const ElintState state = elint.getState();

    if (controller.get_digital_new_press(Buttons::R2)) {
        elint.setState(ElintState::SCORE);
    }

    if (controller.get_digital(Buttons::RIGHT) && !elintPto.getState()) {
        elint.setState(ElintState::MANUAL);
        elint.setManualSpeed(-127);
    } else if (controller.get_digital(Buttons::Y) && !elintPto.getState()) {
        elint.setState(ElintState::MANUAL);
        elint.setManualSpeed(127);
    } else {
        elint.setManualSpeed(0);
    }



    if (controller.get_digital_new_press(Buttons::R1)) {
        if (elint.isUsingIntake()) {
            claw.setState(ClawState::CLAMP);
            elint.setState(ElintState::INTAKEPICKUP);
        } else if (claw.getState() == ClawState::CLAMP) {
            claw.setState(ClawState::MATCHLOAD);
            if(elint.getPosition() < 8) {
                elint.setState(ElintState::MATCHLOAD);
            }
        } else {
            claw.setState(ClawState::CLAMP);
        }
    }
    if(controller.get_digital_new_press(Buttons::X)) {
        if(claw.getState() == ClawState::MATCHLOAD) {
            claw.setState(ClawState::GROUND);
        }
    }
    if(controller.get_digital_new_press(Buttons::X)) {
        if(claw.getState() == ClawState::MATCHLOAD) {
            claw.setState(ClawState::GROUND);
        }
    }
}

inline void activatePistons()
{
    if (controller.get_digital_new_press(Buttons::A))
    {
        pull.toggle();
    }
    if (controller.get_digital_new_press(Buttons::DOWN))
    {
        claw.setState(ClawState::ZERO);
    }
    if(controller.get_digital_new_press(Buttons::LEFT)) {
        wrist.toggle();
    }
}

inline bool toggleFlipActive = false;
inline bool toggleFlipColourSeen = false;


inline void drivetrainControls()
{
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    if (std::abs(leftY) < 20) leftY = 0;
    if (std::abs(rightX) < 20) rightX = 0;

    const double throttle = shapeDriveThrottle(
        leftY, elint.getPosition());

    chassis.arcade(throttle, rightX, false, 0.5);
}
inline void subsystemControls()
{
    // setToggle();
    if (!toggleFlipActive) {
        intakeControls();
    }
    elintControls();
    activatePistons();
}

/** Displays raw wheel/IMU odometry and the MCL estimate in LemLib units. */
inline void displayData()
{   
    lemlib::Pose pose = chassis.getPose();

    // pros::screen::print(TEXT_MEDIUM_CENTER, 0, "STATE");
    // pros::screen::print(TEXT_MEDIUM_CENTER, 1, "pos %.2i", sortDist.get_distance());
    pros::screen::print(TEXT_MEDIUM_CENTER, 2, "obj: %.2i", getObject());
    pros::screen::print(TEXT_MEDIUM_CENTER, 3, "sat: %.2i", colourSort.get_proximity());
    pros::screen::print(TEXT_MEDIUM_CENTER, 4, "sat: %.2f", colourSort.get_saturation());
    // pros::screen::print(TEXT_MEDIUM_CENTER, 3, "Theta: %.2f deg", controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
    // pros::screen::print(TEXT_MEDIUM_CENTER, 3, "pos %.2f", elevatorRotation.get_velocity() / 3);
    // pros::screen::print(TEXT_MEDIUM_CENTER, 5, "red: %.2f in", colourSort.get_rgb().red / colourSort.get_proximity());
    // pros::screen::print(TEXT_MEDIUM_CENTER, 6, "green: %.2f in", colourSort.get_rgb().green / colourSort.get_proximity());
    // pros::screen::print(TEXT_MEDIUM_CENTER, 7, "blue: %.2f deg", colourSort.get_rgb().blue / colourSort.get_proximity());
    pros::screen::print(TEXT_MEDIUM_CENTER, 5, "bright: %.2f ", colourSort.get_brightness() * 10000);
    pros::screen::print(TEXT_MEDIUM_CENTER, 6, "div bright: %.2f ", (colourSort.get_brightness() / colourSort.get_proximity()) * 10000);
    // pros::screen::print(TEXT_MEDIUM_CENTER, 5, "X: %.2f in", pose.x);
    // pros::screen::print(TEXT_MEDIUM_CENTER, 6, "Y: %.2f in", pose.y);
    // pros::screen::print(TEXT_MEDIUM_CENTER, 7, "Theta: %.2f deg", pose.theta);
}

class button
{
public:
    double x;
    double y;
    double x2;
    double y2;
    pros::Color colour;
    std::string text;
    const float characterToOffset = 8.75;
    int textOffset;
    bool pressed = false;
    button(double x, double y, double x2, double y2, pros::Color colour, const char *text) : x(x), y(y), x2(x2), y2(y2),
                                                                                             colour(colour), text(text)
    {

        pros::screen::set_pen(colour);
        pros::screen::fill_rect(x, y, x2, y2);
        pros::screen::set_pen(pros::Color::black);
        pros::screen::draw_rect(x, y, x2, y2);
        textOffset = std::strlen(text) * characterToOffset;
        pros::screen::set_pen(pros::Color::white);
        pros::screen::print(pros::E_TEXT_LARGE, (x + x2) / 2 - textOffset, (y + y2) / 2, text);
    }
    bool isPressed()
    {
        pros::screen_touch_status_s_t currentTouch = pros::screen::touch_status();

        // Check if touch is within button bounds and is a press
        if (currentTouch.touch_status == pros::E_TOUCH_PRESSED &&
            currentTouch.x >= x && currentTouch.x <= x2 &&
            currentTouch.y >= y && currentTouch.y <= y2)
        {
            return true;
        }
        return false;
    }
};

inline void clearScreen()
{
    pros::screen::set_pen(pros::Color::black);
    pros::screen::erase();
    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_LARGE_CENTER, 5, "Loading...");
    pros::screen::set_pen(pros::Color::black);
    pros::delay(300);
    pros::screen::erase();
}


inline void autonSelection() {
    button skillsButton(20, 15, 225, 220, pros::Color::fuchsia, "Skills");
    button matchButton(250, 15, 455, 220, pros::Color::alice_blue, "Match");
    //selecting between skills and match
    while(true) {
        if(skillsButton.isPressed()) {
            autonSelectionEnum = Selection::SKILLS;
            break;
        }
        if(matchButton.isPressed()) {
            autonSelectionEnum = Selection::MATCH;
            break;
        }
        pros::delay(20);
    }
    clearScreen();
    if(autonSelectionEnum == Selection::SKILLS) {
        button skillsScreen(0, 0, 480, 200, pros::Color::fuchsia, "Skills Selected!");
    }
    if(autonSelectionEnum == Selection::MATCH) {
        button redAllianceButton(20, 15, 225, 220, pros::Color::orange_red, "Red");
        button blueAllianceButton(250, 15, 455, 220, pros::Color::light_blue, "Blue");
        while(true) {
            if(redAllianceButton.isPressed()) {
                allianceColour = Object::RED;
                break;
            }
            if(blueAllianceButton.isPressed()) {
                allianceColour = Object::BLUE;
                break;
            }
            pros::delay(20);
        }
        clearScreen();

        button leftSideButton(20, 15, 225, 180, pros::Color::sky_blue, "Left");
        button rightSideButton(250, 15, 455, 180, pros::Color::sky_blue, "Right");
        if(allianceColour == Object::RED) {
            pros::screen::print(pros::E_TEXT_MEDIUM, 10, "Selected: Red");
        }
        if(allianceColour == Object::BLUE) {
            pros::screen::print(pros::E_TEXT_MEDIUM, 10, "Selected: Blue");
        }

        while(true) {
            if(leftSideButton.isPressed()) {
                startingSide = Selection::LEFT;
                break;
            }
            if(rightSideButton.isPressed()) {
                startingSide = Selection::RIGHT;
                break;
            }
            pros::delay(20);
        }
        clearScreen();

        button TAWPButton(0, 15, 120, 180, pros::Color::sky_blue, "TAWP");
        button ElimsButton(120, 15, 240, 180, pros::Color::sky_blue, "Elims");
        button CornerButton(240, 15, 360, 180, pros::Color::sky_blue, "wauls");
        button NothingButton(360, 15, 480, 180, pros::Color::sky_blue, "nottin");

        if(allianceColour == Object::RED) {
            if(startingSide == Selection::LEFT) {
                pros::screen::print(pros::E_TEXT_MEDIUM, 10, "Selected: Red, Left");
            }
            if(startingSide == Selection::RIGHT) {
                pros::screen::print(pros::E_TEXT_MEDIUM, 10, "Selected: Red, Right");
            }
        }
        if(allianceColour == Object::BLUE) {
            if(startingSide == Selection::LEFT) {
                pros::screen::print(pros::E_TEXT_MEDIUM, 10, "Selected: Blue, Left");
            }
            if(startingSide == Selection::RIGHT) {
                pros::screen::print(pros::E_TEXT_MEDIUM, 10, "Selected: Blue, Right");
            }
        }

        while(true) {
            if(TAWPButton.isPressed()) {
                autonSelectionEnum = Selection::TEAMWORK_AWP;
                break;
            }
            if(ElimsButton.isPressed()) {
                autonSelectionEnum = Selection::ELIMS;
                break;
            }
            if(CornerButton.isPressed()) {
                autonSelectionEnum = Selection::QUALS;
                break;
            }
            if(NothingButton.isPressed()) {
                autonSelectionEnum = Selection::NOTHING;
                break;
            }
            pros::delay(20);
        }
        clearScreen();

        if(allianceColour == Object::RED) {
            if(startingSide == Selection::LEFT) {
                if(autonSelectionEnum == Selection::TEAMWORK_AWP) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Red, Left, TAWP");
                }
                if(autonSelectionEnum == Selection::ELIMS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Red, Left, Elims");
                }
                if(autonSelectionEnum == Selection::QUALS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Red, Left, wauls");
                }
                if(autonSelectionEnum == Selection::NOTHING) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "nottin");
                }
            }
            if(startingSide == Selection::RIGHT) {
                if(autonSelectionEnum == Selection::TEAMWORK_AWP) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Red, Right, TAWP");
                }
                if(autonSelectionEnum == Selection::ELIMS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Red, Right, ELIMS");
                }
                if(autonSelectionEnum == Selection::QUALS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Red, Right, wauls");
                }
                if(autonSelectionEnum == Selection::NOTHING) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "nothing");
                }
            }
        }
        if(allianceColour == Object::BLUE) {
            if(startingSide == Selection::LEFT) {
                if(autonSelectionEnum == Selection::TEAMWORK_AWP) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Blue, Left, TAWP");
                }
                if(autonSelectionEnum == Selection::ELIMS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Blue, Left, ELIMS");
                }
                if(autonSelectionEnum == Selection::QUALS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Blue, left, wauls");
                }
                if(autonSelectionEnum == Selection::NOTHING) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "nothing");
                }
            }
            if(startingSide == Selection::RIGHT) {
                if(autonSelectionEnum == Selection::TEAMWORK_AWP) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Blue, Right, TAWP");
                }
                if(autonSelectionEnum == Selection::ELIMS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Blue, Right, ELIMS");
                }
                if(autonSelectionEnum == Selection::QUALS) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "Blue, Right, wauls");
                }
                if(autonSelectionEnum == Selection::NOTHING) {
                    button currentSelection(20, 15, 455, 180, pros::Color::fuchsia, "nothing");
                }
            }
        }
    }
}

#endif