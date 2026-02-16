#pragma once

#include "api.h"

class Intake{
public:
    pros::Motor bottom_motor;
    pros::Motor middle_motor;
    pros::Motor top_motor;

    Intake(
        int bottom_motor_port,
        int middle_motor_port,
        int top_motor_port
    );

    void fill();

    void long_goal();

    void mid_goal();

    void slow_mid_goal();

    void reverse();

    void stop();
};