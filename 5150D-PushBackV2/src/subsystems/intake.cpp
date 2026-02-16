#include "subsystems/intake.hpp"
#include <iostream>

Intake::Intake(
    int bottom_motor_port,
    int middle_motor_port,
    int top_motor_port
) : 
    bottom_motor(bottom_motor_port),
    middle_motor(middle_motor_port),
    top_motor(top_motor_port) 
{

};

void Intake::fill(){
    bottom_motor.move(127);
    middle_motor.move(127);
    top_motor.move(0);
}

void Intake::long_goal(){
    bottom_motor.move(127);
    middle_motor.move(127);
    top_motor.move(127);
}

void Intake::mid_goal(){
    bottom_motor.move(127);
    middle_motor.move(80);
    top_motor.move(-80);
}

void Intake::slow_mid_goal(){
    bottom_motor.move(127);
    middle_motor.move(80);
    top_motor.move(-60);
}

void Intake::reverse(){
    bottom_motor.move(-127);
    middle_motor.move(-127);
    top_motor.move(-127);
}

void Intake::stop(){
    bottom_motor.move(0);
    middle_motor.move(0);
    top_motor.move(0);
}