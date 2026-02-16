#include "liblvgl/core/lv_obj.h"
#include "liblvgl/core/lv_obj_style.h"
#include "liblvgl/misc/lv_area.h"
#include "liblvgl/misc/lv_style.h"
#include "liblvgl/misc/lv_txt.h"
#include "liblvgl/widgets/lv_label.h"
#include "pros/adi.hpp"
#include "pros/misc.hpp"
#include "pros/vision.hpp"
#include "pros/imu.hpp"
#include "liblvgl/lvgl.h"
#include <string>
#include <cmath>
#include "dlib/dlib.hpp"
#include "robot.hpp"

// -----------------------------
// Global variables
// -----------------------------
static lv_obj_t *menu;
static lv_obj_t *battery_label;
static lv_obj_t *battery_icon;
static lv_obj_t	*coords_x;
static lv_obj_t	*coords_y;
static lv_obj_t	*coords_theta;
static lv_obj_t *selected_auton_label;
static lv_obj_t *selected_mids_label;
static lv_obj_t *bottom_intake_label;
static lv_obj_t *middle_intake_label;
static lv_obj_t *top_intake_label;
static lv_obj_t *left_bottom_label;
static lv_obj_t *left_middle_label;
static lv_obj_t *left_top_label;
static lv_obj_t *right_bottom_label;
static lv_obj_t *right_middle_label;
static lv_obj_t *right_top_label;


// Buttons
static lv_obj_t *btn_left_4_ball;
static lv_obj_t *btn_right_4_ball;
static lv_obj_t *btn_right_sawp;
static lv_obj_t *btn_right_4_3_ball;
static lv_obj_t *btn_left_9_ball;
static lv_obj_t *btn_left_4_3_ball;
static lv_obj_t *btn_right_9_ball;
static lv_obj_t *btn_skills_easy;
static lv_obj_t *btn_skills_hard;
static lv_obj_t *btn_toggle_mids;

// Slider
static lv_obj_t *meter_slider;
static lv_obj_t *meter_label;

// Pages
static lv_obj_t *main_menu_page;
static lv_obj_t *left_page;
static lv_obj_t *right_page;
static lv_obj_t *skills_page;
static lv_obj_t *meter_page;

// Selection storage
static int selected_auton = 0;
static int selected_skill = 0;
static int meter_value = 0;
static bool toggle_mids = false;

// -----------------------------
// Styles
// -----------------------------

static lv_style_t style_btn_orange;
static lv_style_t style_btn_orange_pressed;
static lv_style_t style_btn_blue;
static lv_style_t style_btn_blue_pressed;
static lv_style_t style_btn_released;
static lv_style_t style_btn_pressed;
static lv_style_t style_btn_selected;
static lv_style_t style_battery;
static lv_style_t style_background;
static lv_style_t style_green;
static lv_style_t style_yellow;
static lv_style_t style_red;

static lv_style_t style_left_autos;
static lv_style_t style_right_autos;
static lv_style_t style_skills;
static lv_style_t style_meter;

void clear_specifications() {
	lv_obj_add_flag(bottom_intake_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(middle_intake_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(top_intake_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(left_bottom_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(left_middle_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(left_top_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(right_bottom_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(right_middle_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_add_flag(right_top_label, LV_OBJ_FLAG_HIDDEN);
}

void show_specifications() {
	lv_obj_clear_flag(bottom_intake_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(middle_intake_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(top_intake_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(left_bottom_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(left_middle_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(left_top_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(right_bottom_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(right_middle_label, LV_OBJ_FLAG_HIDDEN);
	lv_obj_clear_flag(right_top_label, LV_OBJ_FLAG_HIDDEN);
}

static void menu_page_changed_cb(lv_event_t *e) {
	lv_obj_t *current_page = lv_menu_get_cur_main_page(menu);
	if (current_page == main_menu_page) {
		show_specifications();
	} else {
		clear_specifications();
	}
}

static void main_menu_btn_cb(lv_event_t * e) {
    lv_obj_t *target_page = static_cast<lv_obj_t *>(lv_event_get_user_data(e));
    lv_menu_set_page(menu, target_page);
}


// -----------------------------
// Battery update
// -----------------------------
static void update_battery(lv_timer_t *timer) {
    int capacity = pros::battery::get_capacity();
    lv_label_set_text_fmt(battery_label, "%d%%", capacity);

    if (capacity > 75) lv_label_set_text(battery_icon, LV_SYMBOL_BATTERY_FULL);
    else if (capacity > 50) lv_label_set_text(battery_icon, LV_SYMBOL_BATTERY_3);
    else if (capacity > 25) lv_label_set_text(battery_icon, LV_SYMBOL_BATTERY_2);
    else lv_label_set_text(battery_icon, LV_SYMBOL_WARNING);
}

// -----------------------------
// Back button callback
// -----------------------------
static void back_to_main_cb(lv_event_t *e) {
    show_specifications();
    lv_menu_set_page(menu, main_menu_page);
}

// -----------------------------
// Button callbacks
// -----------------------------
static void auton_btn_cb(lv_event_t *e) {
	lv_obj_t *btn = lv_event_get_target(e);

	// Clear styles
	lv_obj_remove_style(btn_left_4_ball, &style_btn_selected, 0);
	lv_obj_remove_style(btn_left_9_ball, &style_btn_selected, 0);
	lv_obj_remove_style(btn_right_4_ball, &style_btn_selected, 0);
	lv_obj_remove_style(btn_right_9_ball, &style_btn_selected, 0);
	lv_obj_remove_style(btn_right_sawp, &style_btn_selected, 0);
	lv_obj_remove_style(btn_right_4_3_ball, &style_btn_selected, 0);
	lv_obj_remove_style(btn_left_4_3_ball, &style_btn_selected, 0);
	lv_obj_remove_style(btn_skills_easy, &style_btn_selected, 0);
	lv_obj_remove_style(btn_skills_hard, &style_btn_selected, 0);

	// Set selection
	if (btn == btn_left_4_ball) { selected_auton = 1; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Left 4 Ball"); }
	else if (btn == btn_left_9_ball) { selected_auton = 2; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Left 9 Ball"); }
	else if (btn == btn_right_4_ball) { selected_auton = 3; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Right 4 Ball"); }
	else if (btn == btn_right_9_ball) { selected_auton = 4; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Right 9 Ball"); }
	else if (btn == btn_right_sawp) { selected_auton = 7; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Right Sawp"); }
	else if (btn == btn_right_4_3_ball) { selected_auton = 8; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Right 4 3 Ball"); }
	else if (btn == btn_left_4_3_ball) { selected_auton = 9; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Left 4 3 Ball"); }
	else if (btn == btn_skills_easy) { selected_auton = 5; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Skills Easy"); }
	else if (btn == btn_skills_hard) { selected_auton = 6; lv_obj_add_style(btn, &style_btn_selected, 0); lv_label_set_text_fmt(selected_auton_label, "Selected Auton: Skills Hard"); }
}

static void btn_toggles_cb(lv_event_t *e) {
	lv_obj_t *btn = lv_event_get_target(e);

	if(btn == btn_toggle_mids){
		toggle_mids = !toggle_mids;
		if(toggle_mids){
			lv_obj_add_style(btn_toggle_mids, &style_btn_selected, 0); lv_label_set_text_fmt(selected_mids_label, "Slow Mid Goal Intake: Enabled");
		}
		else{
			lv_obj_remove_style(btn_toggle_mids, &style_btn_selected, 0); lv_label_set_text_fmt(selected_mids_label, "SlowMid Goal Intake: Disabled");
		}
	}

	
}

static void slider_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    meter_value = lv_slider_get_value(slider);
    lv_label_set_text_fmt(meter_label, "Freak Meter: %d%%", meter_value);
}

static char buf_x[32];
static char buf_y[32];
static char buf_theta[32];


void print_coords(Robot &robot) {
    dlib::Pose2d pose = robot.odom.get_position();

    // Multiply by 1000 to preserve 3 decimal places
    int x_int = (int)(pose.x * 1000);
    int y_int = (int)(pose.y * 1000);
    int t_int = (int)(pose.theta*180/3.14159265358 * 1000);

    snprintf(buf_x, sizeof(buf_x), "X: %d.%03d", x_int / 1000, abs(x_int % 1000));
    snprintf(buf_y, sizeof(buf_y), "Y: %d.%03d", y_int / 1000, abs(y_int % 1000));
    snprintf(buf_theta, sizeof(buf_theta), "H: %d.%03d", t_int / 1000, abs(t_int % 1000));

    if (coords_x) lv_label_set_text(coords_x, buf_x);
    if (coords_y) lv_label_set_text(coords_y, buf_y);
    if (coords_theta) lv_label_set_text(coords_theta, buf_theta);
}

static char buf_bottom_i[32];
static char buf_middle_i[32];
static char buf_top_i[32];
static char buf_left_bottom[32];
static char buf_left_middle[32];
static char buf_left_top[32];
static char buf_right_bottom[32];
static char buf_right_middle[32];
static char buf_right_top[32];

void print_specifications(Intake& intake, Robot& robot){
	// Use try-catch to handle potential communication timeouts
	int bottom_i_temp = 0, middle_i_temp = 0, top_i_temp = 0;
	int left_bottom_temp = 0, left_middle_temp = 0, left_top_temp = 0;
	int right_bottom_temp = 0, right_middle_temp = 0, right_top_temp = 0;
	
	try {
		bottom_i_temp = intake.bottom_motor.get_temperature()*10;
	} catch (...) {}
	try {
		middle_i_temp = intake.middle_motor.get_temperature()*10;
	} catch (...) {}
	try {
		top_i_temp = intake.top_motor.get_temperature()*10;
	} catch (...) {}
	try {
		left_bottom_temp = robot.chassis.left_motors.raw.get_temperature(0)*10;
	} catch (...) {}
	try {
		left_middle_temp = robot.chassis.left_motors.raw.get_temperature(1)*10;
	} catch (...) {}
	try {
		left_top_temp = robot.chassis.left_motors.raw.get_temperature(2)*10;
	} catch (...) {}
	try {
		right_bottom_temp = robot.chassis.right_motors.raw.get_temperature(0)*10;
	} catch (...) {}
	try {
		right_middle_temp = robot.chassis.right_motors.raw.get_temperature(1)*10;
	} catch (...) {}
	try {
		right_top_temp = robot.chassis.right_motors.raw.get_temperature(2)*10;
	} catch (...) {}

	if(bottom_i_temp/10 >= 35){
		if(bottom_i_temp/10 >= 45){
			lv_obj_remove_style_all(bottom_intake_label);
			lv_obj_add_style(bottom_intake_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(bottom_intake_label);
			lv_obj_add_style(bottom_intake_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(bottom_intake_label);
		lv_obj_add_style(bottom_intake_label, &style_green,0);
	}
	if(middle_i_temp/10 >= 35){
		if(middle_i_temp/10 >= 45){
			lv_obj_remove_style_all(middle_intake_label);
			lv_obj_add_style(middle_intake_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(middle_intake_label);
			lv_obj_add_style(middle_intake_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(middle_intake_label);
		lv_obj_add_style(middle_intake_label, &style_green,0);
	}
	if(top_i_temp/10 >= 35){
		if(top_i_temp/10 >= 45){
			lv_obj_remove_style_all(top_intake_label);
			lv_obj_add_style(top_intake_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(top_intake_label);
			lv_obj_add_style(top_intake_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(top_intake_label);
		lv_obj_add_style(top_intake_label, &style_green,0);
	}
	if(left_bottom_temp/10 >= 35){
		if(left_bottom_temp/10 >= 45){
			lv_obj_remove_style_all(left_bottom_label);
			lv_obj_add_style(left_bottom_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(left_bottom_label);
			lv_obj_add_style(left_bottom_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(left_bottom_label);
		lv_obj_add_style(left_bottom_label, &style_green,0);
	}
	if(left_middle_temp/10 >= 35){
		if(left_middle_temp/10 >= 45){
			lv_obj_remove_style_all(left_middle_label);
			lv_obj_add_style(left_middle_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(left_middle_label);
			lv_obj_add_style(left_middle_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(left_middle_label);
		lv_obj_add_style(left_middle_label, &style_green,0);
	}
	if(left_top_temp/10 >= 35){
		if(left_top_temp/10 >= 45){
			lv_obj_remove_style_all(left_top_label);
			lv_obj_add_style(left_top_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(left_top_label);
			lv_obj_add_style(left_top_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(left_top_label);
		lv_obj_add_style(left_top_label, &style_green,0);
	}
	if(right_bottom_temp/10 >= 35){
		if(right_bottom_temp/10 >= 45){
			lv_obj_remove_style_all(right_bottom_label);
			lv_obj_add_style(right_bottom_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(right_bottom_label);
			lv_obj_add_style(right_bottom_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(right_bottom_label);
		lv_obj_add_style(right_bottom_label, &style_green,0);
	}
	if(right_middle_temp/10 >= 35){
		if(right_middle_temp/10 >= 45){
			lv_obj_remove_style_all(right_middle_label);
			lv_obj_add_style(right_middle_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(right_middle_label);
			lv_obj_add_style(right_middle_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(right_middle_label);
		lv_obj_add_style(right_middle_label, &style_green,0);
	}
	if(right_top_temp/10 >= 35){
		if(right_top_temp/10 >= 45){
			lv_obj_remove_style_all(right_top_label);
			lv_obj_add_style(right_top_label, &style_red,0);
		}
		else{
			lv_obj_remove_style_all(right_top_label);
			lv_obj_add_style(right_top_label, &style_yellow,0);
		}
	}
	else{
		lv_obj_remove_style_all(right_top_label);
		lv_obj_add_style(right_top_label, &style_green,0);
	}

	snprintf(buf_bottom_i, sizeof(buf_bottom_i), "Intake Bottom: %d.%01d C", bottom_i_temp / 10, abs(bottom_i_temp % 10));
	snprintf(buf_middle_i, sizeof(buf_middle_i), "Intake Middle: %d.%01d C", middle_i_temp / 10, abs(middle_i_temp % 10));
	snprintf(buf_top_i, sizeof(buf_top_i), "Intake Top: %d.%01d C", top_i_temp / 10, abs(top_i_temp % 10));
	snprintf(buf_left_bottom, sizeof(buf_left_bottom), "Left Bottom Motor: %d.%01d C", left_bottom_temp / 10, abs(left_bottom_temp % 10));
	snprintf(buf_left_middle, sizeof(buf_left_middle), "Left Middle Motor: %d.%01d C", left_middle_temp / 10, abs(left_middle_temp % 10));
	snprintf(buf_left_top, sizeof(buf_left_top), "Left Top Motor: %d.%01d C", left_top_temp / 10, abs(left_top_temp % 10));
	snprintf(buf_right_bottom, sizeof(buf_right_bottom), "Right Bottom Motor: %d.%01d C", right_bottom_temp / 10, abs(right_bottom_temp % 10));
	snprintf(buf_right_middle, sizeof(buf_right_middle), "Right Middle Motor: %d.%01d C", right_middle_temp / 10, abs(right_middle_temp % 10));
	snprintf(buf_right_top, sizeof(buf_right_top), "Right Top Motor: %d.%01d C", right_top_temp / 10, abs(right_top_temp % 10));


	if (bottom_intake_label) lv_label_set_text(bottom_intake_label, buf_bottom_i);
	if (middle_intake_label) lv_label_set_text(middle_intake_label, buf_middle_i);
	if (top_intake_label) lv_label_set_text(top_intake_label, buf_top_i);
	if (left_bottom_label) lv_label_set_text(left_bottom_label, buf_left_bottom);
	if (left_middle_label) lv_label_set_text(left_middle_label, buf_left_middle);
	if (left_top_label) lv_label_set_text(left_top_label, buf_left_top);	
	if (right_bottom_label) lv_label_set_text(right_bottom_label, buf_right_bottom);
	if (right_middle_label) lv_label_set_text(right_middle_label, buf_right_middle);
	if (right_top_label) lv_label_set_text(right_top_label, buf_right_top);

	lv_obj_align(bottom_intake_label, LV_ALIGN_TOP_MID,25,20);
	lv_obj_align(middle_intake_label, LV_ALIGN_TOP_MID,25,40);
	lv_obj_align(top_intake_label, LV_ALIGN_TOP_MID,25,60);
	lv_obj_align(left_bottom_label, LV_ALIGN_TOP_MID,25,80);
	lv_obj_align(left_middle_label, LV_ALIGN_TOP_MID,25,100);
	lv_obj_align(left_top_label, LV_ALIGN_TOP_MID,25,120);
	lv_obj_align(right_bottom_label, LV_ALIGN_TOP_MID,25,140);
	lv_obj_align(right_middle_label, LV_ALIGN_TOP_MID,25,160);
	lv_obj_align(right_top_label, LV_ALIGN_TOP_MID,25,180);
}

int get_selected(){ 
	return selected_auton; 
}

bool get_toggle_mids(){
	return toggle_mids;
}


// -----------------------------
// Initialize GUI
// -----------------------------
void initialize_brain_gui() {
    // -----------------------------
    // Styles
    // -----------------------------
    lv_style_init(&style_btn_released);
    lv_style_set_bg_color(&style_btn_released, lv_palette_main(LV_PALETTE_BLUE));
    lv_style_set_text_color(&style_btn_released, lv_color_white());

    lv_style_init(&style_btn_pressed);
    lv_style_set_bg_color(&style_btn_pressed, lv_palette_main(LV_PALETTE_ORANGE));

    lv_style_init(&style_btn_selected);
    lv_style_set_bg_color(&style_btn_selected, lv_palette_main(LV_PALETTE_GREEN));

	lv_style_init(&style_btn_orange);
	lv_style_set_bg_color(&style_btn_orange, lv_palette_main(LV_PALETTE_ORANGE));
	lv_style_set_text_color(&style_btn_orange, lv_color_black());

	lv_style_init(&style_btn_orange_pressed);
	lv_style_set_bg_color(&style_btn_orange_pressed, lv_palette_darken(LV_PALETTE_ORANGE, 3));

	lv_style_init(&style_btn_blue);
	lv_style_set_bg_color(&style_btn_blue, lv_palette_main(LV_PALETTE_BLUE));
	lv_style_set_text_color(&style_btn_blue, lv_color_white());

	lv_style_init(&style_btn_blue_pressed);
	lv_style_set_bg_color(&style_btn_blue_pressed, lv_palette_darken(LV_PALETTE_BLUE, 3));

    lv_style_init(&style_background);
    lv_style_set_bg_color(&style_background, lv_color_make(2,18,41));

    lv_style_init(&style_battery);
    lv_style_set_text_color(&style_battery, lv_color_white());

	lv_style_init(&style_left_autos);
	lv_style_set_bg_color(&style_left_autos, lv_palette_main(LV_PALETTE_RED));
	lv_style_set_text_color(&style_left_autos, lv_color_black());

	lv_style_init(&style_right_autos);
	lv_style_set_bg_color(&style_right_autos, lv_palette_main(LV_PALETTE_BLUE));
	lv_style_set_text_color(&style_right_autos, lv_color_black());

	lv_style_init(&style_skills);
	lv_style_set_bg_color(&style_skills, lv_palette_main(LV_PALETTE_YELLOW));
	lv_style_set_text_color(&style_skills, lv_color_black());

	lv_style_init(&style_meter);
	lv_style_set_bg_color(&style_meter, lv_palette_main(LV_PALETTE_DEEP_PURPLE));
	lv_style_set_text_color(&style_meter, lv_color_white());

	lv_style_init(&style_green);
	lv_style_set_text_color(&style_green, lv_palette_main(LV_PALETTE_GREEN));
	lv_style_init(&style_yellow);
	lv_style_set_text_color(&style_yellow, lv_palette_main(LV_PALETTE_YELLOW));
	lv_style_init(&style_red);
	lv_style_set_text_color(&style_red, lv_palette_main(LV_PALETTE_RED));

    // -----------------------------
    // Menu
    // -----------------------------
    menu = lv_menu_create(lv_scr_act());
    lv_obj_set_size(menu, lv_disp_get_hor_res(NULL), lv_disp_get_ver_res(NULL));
    lv_obj_add_style(menu, &style_background, 0);
    lv_obj_add_event_cb(menu, menu_page_changed_cb, LV_EVENT_VALUE_CHANGED, nullptr);

    // -----------------------------
    // Battery display
    // -----------------------------
    battery_icon = lv_label_create(lv_layer_top());
    lv_obj_add_style(battery_icon, &style_battery, 0);
    lv_label_set_text(battery_icon, LV_SYMBOL_BATTERY_FULL);
    lv_obj_align(battery_icon, LV_ALIGN_TOP_RIGHT, -50, 5);

    battery_label = lv_label_create(lv_layer_top());
    lv_obj_add_style(battery_label, &style_battery, 0);
    lv_label_set_text(battery_label, "100%");
    lv_obj_align(battery_label, LV_ALIGN_TOP_RIGHT, -5, 5);

    lv_timer_create(update_battery, 1000, nullptr);

	// -----------------------------
	// Coordinates display
	// -----------------------------
	coords_x = lv_label_create(lv_layer_top());
	lv_obj_add_style(coords_x, &style_battery, 0);
	lv_label_set_text(coords_x, "X: 0.000");
	lv_obj_align(coords_x, LV_ALIGN_BOTTOM_RIGHT, -5, -40);
	coords_y = lv_label_create(lv_layer_top());
	lv_obj_add_style(coords_y, &style_battery, 0);
	lv_label_set_text(coords_y, "Y: 0.000");
	lv_obj_align(coords_y, LV_ALIGN_BOTTOM_RIGHT, -5, -25);
	coords_theta = lv_label_create(lv_layer_top());
	lv_obj_add_style(coords_theta, &style_battery, 0);
	lv_label_set_text(coords_theta, "H: 0.000");
	lv_obj_align(coords_theta, LV_ALIGN_BOTTOM_RIGHT, -5, -10);

	// -----------------------------
	// Motor temperatures
	// -----------------------------
	bottom_intake_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(bottom_intake_label, &style_battery, 0);
	lv_label_set_text(bottom_intake_label, "Intake Bottom: N/A");
	lv_obj_align(bottom_intake_label, LV_ALIGN_TOP_MID,25,20);
	middle_intake_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(middle_intake_label, &style_battery, 0);
	lv_label_set_text(middle_intake_label, "Intake Middle: N/A");
	lv_obj_align(middle_intake_label, LV_ALIGN_TOP_MID,25,40);
	top_intake_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(top_intake_label, &style_battery, 0);
	lv_label_set_text(top_intake_label, "Intake Top: N/A");
	lv_obj_align(top_intake_label, LV_ALIGN_TOP_MID,25,60);
	left_bottom_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(left_bottom_label, &style_battery, 0);
	lv_label_set_text(left_bottom_label, "Left Bottom: N/A");
	lv_obj_align(left_bottom_label, LV_ALIGN_TOP_MID,25,80);
	left_middle_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(left_middle_label, &style_battery, 0);
	lv_label_set_text(left_middle_label, "Left Middle: N/A");
	lv_obj_align(left_middle_label, LV_ALIGN_TOP_MID,25,100);
	left_top_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(left_top_label, &style_battery, 0);
	lv_label_set_text(left_top_label, "Left Top: N/A");
	lv_obj_align(left_top_label, LV_ALIGN_TOP_MID,25,120);
	right_bottom_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(right_bottom_label, &style_battery, 0);
	lv_label_set_text(right_bottom_label, "Right Bottom: N/A");
	lv_obj_align(right_bottom_label, LV_ALIGN_TOP_MID,25,140);
	right_middle_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(right_middle_label, &style_battery, 0);
	lv_label_set_text(right_middle_label, "Right Middle: N/A");
	lv_obj_align(right_middle_label, LV_ALIGN_TOP_MID,25,160);
	right_top_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(right_top_label, &style_battery, 0);
	lv_label_set_text(right_top_label, "Right Top: N/A");
	lv_obj_align(right_top_label, LV_ALIGN_TOP_MID,25,180);

    // -----------------------------
    // MAIN MENU
    // -----------------------------
    main_menu_page = lv_menu_page_create(menu, const_cast<char *>("Main Menu"));

    auto create_main_button = [&](lv_obj_t *parent, const char *txt, lv_event_cb_t cb, lv_obj_t *target_page, lv_style_t *style) {
        lv_obj_t *cont = lv_menu_cont_create(parent);
        lv_obj_t *btn = lv_btn_create(cont);
        lv_obj_set_size(btn, 120, 30);
        lv_obj_add_style(btn, &style_btn_released, 0);
        lv_obj_add_style(btn, style, 0);
		lv_obj_set_style_pad_all(btn, 0, 0);
        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text(lbl, txt);
        lv_obj_center(lbl);
		lv_obj_add_event_cb(btn, main_menu_btn_cb, LV_EVENT_CLICKED, target_page);
        return btn;
    };

    // -----------------------------
    // Sub-pages
    // -----------------------------
    left_page = lv_menu_page_create(menu, const_cast<char *>("Left Autons"));
    right_page = lv_menu_page_create(menu, const_cast<char *>("Right Autons"));
    skills_page = lv_menu_page_create(menu, const_cast<char *>("Skills"));
    meter_page = lv_menu_page_create(menu, const_cast<char *>("Meter"));

    // -----------------------------
    // Auton buttons
    // -----------------------------
    lv_obj_t *left_cont = lv_menu_cont_create(left_page);
    btn_left_4_ball = lv_btn_create(left_cont);
    lv_obj_add_style(btn_left_4_ball, &style_btn_orange, 0);
    lv_obj_set_size(btn_left_4_ball, 140, 50);
    lv_obj_align(btn_left_4_ball, LV_ALIGN_CENTER, 0, 60);
    lv_obj_add_event_cb(btn_left_4_ball, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
    lv_obj_t *lbl1 = lv_label_create(btn_left_4_ball);
    lv_label_set_text(lbl1, "Left 4 Ball Rush");

	btn_left_9_ball = lv_btn_create(left_cont);
    lv_obj_add_style(btn_left_9_ball, &style_btn_blue, 0);
    lv_obj_set_size(btn_left_9_ball, 140, 50);
    lv_obj_align(btn_left_9_ball, LV_ALIGN_CENTER, 0, 60);
    lv_obj_add_event_cb(btn_left_9_ball, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
    lv_obj_t *lbl3 = lv_label_create(btn_left_9_ball);
    lv_label_set_text(lbl3, "Left 7-2 Ball");

	lv_obj_t *right_cont = lv_menu_cont_create(right_page);
    btn_right_4_ball = lv_btn_create(right_cont);
    lv_obj_add_style(btn_right_4_ball, &style_btn_orange, 0);
    lv_obj_set_size(btn_right_4_ball, 140, 50);
    lv_obj_align(btn_right_4_ball, LV_ALIGN_CENTER, 0, 120);
    lv_obj_add_event_cb(btn_right_4_ball, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
    lv_obj_t *lbl2 = lv_label_create(btn_right_4_ball);
    lv_label_set_text(lbl2, "Right 4 Ball Rush");

    btn_right_9_ball = lv_btn_create(right_cont);
    lv_obj_add_style(btn_right_9_ball, &style_btn_blue, 0);
    lv_obj_set_size(btn_right_9_ball, 140, 50);
    lv_obj_align(btn_right_9_ball, LV_ALIGN_CENTER, 0, 120);
    lv_obj_add_event_cb(btn_right_9_ball, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
    lv_obj_t *lbl4 = lv_label_create(btn_right_9_ball);
    lv_label_set_text(lbl4, "Right 7-2 Ball");

	btn_left_4_3_ball = lv_btn_create(left_cont);
	lv_obj_add_style(btn_left_4_3_ball, &style_btn_orange, 0);
	lv_obj_set_size(btn_left_4_3_ball, 140, 50);
	lv_obj_align(btn_left_4_3_ball, LV_ALIGN_CENTER, 0, 120);
	lv_obj_add_event_cb(btn_left_4_3_ball, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
	lv_obj_t *lbl7 = lv_label_create(btn_left_4_3_ball);
	lv_label_set_text(lbl7, "Left 4-3 Ball");

	btn_right_sawp = lv_btn_create(right_cont);
	lv_obj_add_style(btn_right_sawp, &style_btn_orange, 0);
	lv_obj_set_size(btn_right_sawp, 140, 50);
	lv_obj_align(btn_right_sawp, LV_ALIGN_CENTER, 0, 60);
	lv_obj_add_event_cb(btn_right_sawp, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
	lv_obj_t *lbl8 = lv_label_create(btn_right_sawp);
	lv_label_set_text(lbl8, "Right SAWP");

	btn_right_4_3_ball = lv_btn_create(right_cont);
	lv_obj_add_style(btn_right_4_3_ball, &style_btn_blue, 0);
	lv_obj_set_size(btn_right_4_3_ball, 140, 50);
	lv_obj_align(btn_right_4_3_ball, LV_ALIGN_CENTER, 50, 180);
	lv_obj_add_event_cb(btn_right_4_3_ball, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
	lv_obj_t *lbl9 = lv_label_create(btn_right_4_3_ball);
	lv_label_set_text(lbl9, "Right 4-3 Ball");

    // -----------------------------
    // Skills buttons
    // -----------------------------
    lv_obj_t *skills_cont = lv_menu_cont_create(skills_page);
    btn_skills_easy = lv_btn_create(skills_cont);
    lv_obj_add_style(btn_skills_easy, &style_btn_orange, 0);
    lv_obj_set_size(btn_skills_easy, 140, 50);
    lv_obj_align(btn_skills_easy, LV_ALIGN_CENTER, 0, 60);
    lv_obj_add_event_cb(btn_skills_easy, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
    lv_obj_t *lbl5 = lv_label_create(btn_skills_easy);
    lv_label_set_text(lbl5, "74PT Skills");

    btn_skills_hard = lv_btn_create(skills_cont);
    lv_obj_add_style(btn_skills_hard, &style_btn_blue, 0);
    lv_obj_set_size(btn_skills_hard, 140, 50);
    lv_obj_align(btn_skills_hard, LV_ALIGN_CENTER, 0, 120);
    lv_obj_add_event_cb(btn_skills_hard, auton_btn_cb, LV_EVENT_PRESSED, nullptr);
    lv_obj_t *lbl6 = lv_label_create(btn_skills_hard);
    lv_label_set_text(lbl6, "83PT Skills");

	btn_toggle_mids = lv_btn_create(skills_cont);
	lv_obj_add_style(btn_toggle_mids, &style_btn_orange, 0);
	lv_obj_set_size(btn_toggle_mids, 140, 50);
	lv_obj_align(btn_toggle_mids, LV_ALIGN_CENTER, 0, 180);
	lv_obj_add_event_cb(btn_toggle_mids, btn_toggles_cb, LV_EVENT_PRESSED, nullptr);
	lv_obj_t *lbl10 = lv_label_create(btn_toggle_mids);
	lv_label_set_text(lbl10, "Toggle Mids");

	selected_auton_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(selected_auton_label, &style_battery, 0);
	lv_label_set_text_fmt(selected_auton_label, "Selected Auton: None");
	lv_obj_align(selected_auton_label, LV_ALIGN_BOTTOM_MID, 25, -10);

	selected_mids_label = lv_label_create(lv_layer_top());
	lv_obj_add_style(selected_mids_label, &style_battery, 0);
	lv_label_set_text_fmt(selected_mids_label, "Slow Mid Goal Intake: Disabled");
	lv_obj_align(selected_mids_label, LV_ALIGN_BOTTOM_MID, 25, -25);

    // -----------------------------
    // Meter slider
    // -----------------------------
    lv_obj_t *meter_cont = lv_menu_cont_create(meter_page);
    meter_slider = lv_slider_create(meter_cont);
    lv_obj_set_width(meter_slider, 200);
    lv_obj_align(meter_slider, LV_ALIGN_CENTER, 0, 20);
    lv_obj_add_event_cb(meter_slider, slider_cb, LV_EVENT_VALUE_CHANGED, nullptr);

    meter_label = lv_label_create(meter_cont);
    lv_label_set_text(meter_label, "Freak Meter: 0%");
    lv_obj_align_to(meter_label, meter_slider, LV_ALIGN_OUT_TOP_MID, 0, -5);

    // -----------------------------
    // Show main menu initially
    // -----------------------------
    lv_menu_set_page(menu, main_menu_page);

    // Create main menu buttons to navigate
    create_main_button(main_menu_page, "Left Autons", nullptr, left_page, &style_left_autos);
    create_main_button(main_menu_page, "Right Autons", nullptr, right_page, &style_right_autos);
    create_main_button(main_menu_page, "Skills", nullptr, skills_page, &style_skills);
    create_main_button(main_menu_page, "Freakiness", nullptr, meter_page, &style_meter);
}
