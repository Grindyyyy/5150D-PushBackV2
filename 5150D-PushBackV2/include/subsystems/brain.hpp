#pragma once
#include "liblvgl/lvgl.h"
#include "robot.hpp"


void initialize_brain_gui();
void print_coords(Robot& robot);
void print_specifications(Intake& intake, Robot& robot);
void update_battery();
int get_selected();
bool get_toggle_mids();