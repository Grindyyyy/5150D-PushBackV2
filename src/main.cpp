#include "main.h"
#include "dlib/controllers/error_derivative_settler.hpp"
#include "dlib/controllers/pid.hpp"
#include "dlib/dlib.hpp"
#include "dlib/kinematics/odometry.hpp"
#include "dlib/utilities/error_calculation.hpp"
#include "liblvgl/llemu.hpp"
#include "pros/optical.h"
#include "subsystems/brain.hpp"
#include "subsystems/intake.hpp"
#include "dlib/hardware/timer.hpp"
#include "pros/misc.h"
#include <atomic>
#include "robot.hpp"

pros::adi::DigitalOut loader_piston('G');
pros::adi::DigitalOut descore_piston('H');
pros::adi::DigitalOut hood_piston('F');

// Create a config for everything used in the Robot class
dlib::ChassisConfig chassis_config = dlib::ChassisConfig::from_drive_rpm(
	{{-11,12,-13}},	// left motors
	{{20,-19,18}},	// right motors
	pros::MotorGearset::blue,
	600,	// the drivebase rpm
	2.75	// the drivebase wheel diameter
);

dlib::Timer timer {};

dlib::ImuConfig imu_config {
	17,	// imu port
	1.00	// optional imu scaling constant
};

dlib::PidConfig move_pid_config {
	{
		42, 	// kp, porportional gain
		0, 	// ki, integral gain
		4 	// kd, derivative gain
	},
	8000
};

dlib::ErrorDerivativeSettler move_pid_settler {
	1/39.37,		// error threshold, the maximum error the pid can settle at
	1/39.37 // derivative threshold, the maximum instantaneous error over time the pid can settle at
};

dlib::PidConfig turn_pid_gains {
	{

		
		545,
		0,
		 45
	},
	8000
};

dlib::ErrorDerivativeSettler turn_pid_settler {
	2,		// error threshold, the maximum error the pid can settle at
	15	// derivative threshold, the maximum instantaneous error over time the pid can settle at
};

dlib::Feedforward linear_feedforward_config {
	{1.2704944117281925, 0.10346569280093287, 0.024363101167700225}
};

dlib::PidConfig linear_ffwd_pid_config {
	{
		500, 	// kp, porportional gain
		0, 	// ki, integral gain
		0 	// kd, derivative gain
	}
};

dlib::ErrorDerivativeSettler linear_ffwd_settler_config {
	.5,		// error threshold, the maximum error the pid can settle at
	1 // derivative threshold, the maximum instantaneous error over time the pid can settle at
};

dlib::Feedforward angular_feedforward_config {
	{ 1350.349046381387,13.345562640324767,2.530488462119801}
};

dlib::PidConfig angular_ffwd_pid_config {
	{
		50, 	// kp, porportional gain
		0, 	// ki, integral gains
		0 	// kd, derivative gain
	}
};

dlib::PidConfig swing_pid_config {
	{
		600, 	// kp, porportional gain
		0, 	// ki, integral gain
		40 	// kd, derivative gain
	},
	6000
};

dlib::ErrorDerivativeSettler swing_settler_config {
	2,		// error threshold, the maximum error the pid can settle at
	20 // derivative threshold, the maximum instantaneous error over time the pid can settle at
};

dlib::ErrorDerivativeSettler angular_ffwd_settler_config {
	1.5,		// error threshold, the maximum error the pid can settle at
	15 // derivative threshold, the maximum instantaneous error over time the pid can settle at
};


Intake intake = Intake(-14, -9, -10);

Robot robor = Robot(
	chassis_config,
	imu_config,
	move_pid_config,
	move_pid_settler,
	turn_pid_gains,
	turn_pid_settler,
	linear_feedforward_config,
	linear_ffwd_pid_config,
	linear_ffwd_settler_config,
	angular_feedforward_config,
	angular_ffwd_pid_config,
	angular_ffwd_settler_config,
	swing_pid_config,
	swing_settler_config
);

void on_center_button() {}

bool color_sorter_enabled = false;
bool is_jammed = false;
bool is_latch_override = false;

std::atomic<int> intake_state(0);

pros::Optical color_sensor (2);

void initialize() {

	robor.chassis.left_motors.raw.tare_position_all();
	robor.chassis.right_motors.raw.tare_position_all();

	robor.initialize();
	color_sensor.set_led_pwm(100);
	robor.start_odom();
	initialize_brain_gui();

	hood_piston.set_value(false);

	/*pros::Task color_sort_task ([&]() {
		while (true) {
			auto color = color_sensor.get_rgb();
			auto distance = pros::c::optical_get_proximity(2);
			if(color.blue > 275 && distance > 250){
				color_sorter_enabled = true;
				intake.mid_goal();
				pros::delay(600);
				intake.stop();
				color_sorter_enabled = false;
			}
			pros::delay(10);
		}
	});*/
	

	pros::Task print_stuff ([&]() {
		while(true){
			dlib::Pose2d pose = robor.odom.get_position();
			print_coords(robor);
			print_specifications(intake, robor);
		//	update_battery(); a
			pros::delay(100);  // Increased from 20ms to 100ms to reduce blocking I/O frequency
		}
	});

	

	pros::Task do_intake_control ([&]() {
		while(true){
			//std::cout << "Intake State: " << intake_state.load() << std::endl;
			if(intake_state.load() == 2 || intake_state.load() == 3){
				std::cout << "inside" << std::endl;
				if(std::abs(intake.bottom_motor.get_actual_velocity()) < 5 && intake.bottom_motor.get_torque() > 1){
					std::cout << "inside" << std::endl;
					is_jammed = true;
					intake.reverse();
					pros::delay(150);
					is_jammed = false;
				}
				if(std::abs(intake.middle_motor.get_actual_velocity()) < 5 && intake.middle_motor.get_torque() > .49){
					is_jammed = true;
					intake.reverse();
					pros::delay(150);
					is_jammed = false;
				}
				if(std::abs(intake.top_motor.get_actual_velocity()) < 5 && intake.top_motor.get_torque() > .49){
					is_jammed = true;
					intake.reverse();
					pros::delay(150);
					is_jammed = false;
				}
			}
			else if(intake_state.load() == 1){
				if(std::abs(intake.bottom_motor.get_actual_velocity()) < 5 && intake.bottom_motor.get_torque() > 1.7){
					is_jammed = true;
					intake.bottom_motor.move_voltage(-12000);
					pros::delay(150);
					is_jammed = false;
				}
			}
			
			pros::delay(20);
		}
	});

	// INTAKE STATES: //
	// 0 - STOP       //
	// 1 - FILL       //
	// 2 - LONG GOAL  //
	// 3 - MID GOAL   //
	// 4 - REVERSE    //
	// 5 - SLOW MID GOAL //

	pros::Task do_intake([&]() {
		while(true){
			if(!is_jammed && !is_latch_override){
				// read atomic var and act accordingly
				if(intake_state.load() == 0){
					hood_piston.set_value(true);
					intake.stop();
				}
				else if(intake_state.load() == 1){
					hood_piston.set_value(true);
					intake.fill();
				}
				else if(intake_state.load() == 2){
					hood_piston.set_value(false);
					pros::delay(100);
					intake.long_goal();
				}
				else if(intake_state.load() == 3){
					hood_piston.set_value(false);
					pros::delay(100);
					intake.mid_goal();
				}
				else if(intake_state.load() == 4){
					hood_piston.set_value(true);
					intake.reverse();
				}
				else if(intake_state.load() == 5){
					hood_piston.set_value(false);
					pros::delay(100);
					intake.slow_mid_goal();
				}
			}
			else if(!is_jammed){
				std::cout << "latch override active" << std::endl;
				// read atomic var and act accordingly
				if(intake_state.load() == 0){
					hood_piston.set_value(false);
					intake.stop();
				}
				else if(intake_state.load() == 1){
					hood_piston.set_value(false);
					intake.fill();
				}
				else if(intake_state.load() == 2){
					hood_piston.set_value(false);
					pros::delay(100);
					intake.long_goal();
				}
				else if(intake_state.load() == 3){
					hood_piston.set_value(false);
					pros::delay(100);
					intake.mid_goal();
				}
				else if(intake_state.load() == 4){
					hood_piston.set_value(false);
					intake.reverse();
				}
				else if(intake_state.load() == 5){
					hood_piston.set_value(false);
					pros::delay(100);
					intake.slow_mid_goal();
				}
			}
			
			pros::delay(20);
		}
	});

	

}

void disabled() {}

void competition_initialize() {

}



void reset_coordinates(double heading){
	// I'm SO EXCITED!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
	robor.odom.set_position({0,0,robor.imu.get_rotation() * (3.14159265358979323846/180.0)});
}



pros::Distance front_dist_sensor(16);

void do_park(){
	int stable_count = 0;
	int loader_count = 0;


	auto start_time = pros::millis();
	auto curr_time = pros::millis();
	auto elapsed_time = 0;

	while(true){
		curr_time = pros::millis();
		elapsed_time = curr_time-start_time;
		if(front_dist_sensor.get_distance() < 1700 && front_dist_sensor.get_distance() > 1560 && front_dist_sensor.get_confidence() > 0 && elapsed_time > 1400){
			std::cout << front_dist_sensor.get_distance() << std::endl;
			stable_count++;
		}
		else{
			if( front_dist_sensor.get_confidence() != 0){
				std::cout << "out" << front_dist_sensor.get_distance() << std::endl;
				stable_count = 0;
			}
		}
		if(stable_count >= 2){
			break;
		}
		if(elapsed_time > 2500){
			break;
		}

		intake_state.store(1);
		robor.chassis.move_voltage(-7000);

		pros::delay(20);
	}
	robor.chassis.move_voltage(2000);
	pros::delay(700);
	robor.chassis.brake();
}

void do_clear(){
	int stable_count = 0;
	int loader_count = 0;

	while(true){
		if(front_dist_sensor.get_distance() < 1000 && front_dist_sensor.get_distance() > 500 && front_dist_sensor.get_confidence() > 0){
			std::cout << front_dist_sensor.get_distance() << std::endl;
			stable_count++;
		}
		else{
			stable_count = 0;
		}
		if(stable_count > 3){
			break;
		}

		intake_state.store(1);
		robor.chassis.move_voltage(-6000);

		pros::delay(20);
	}
	robor.chassis.brake();
}

void skills(){
	descore_piston.set_value(true);
	/*robor.move_to_point(32,0,false,85);
	hood_piston.set_value(true);
	loader_piston.set_value(true);
	intake_state.store(1);
	robor.move_to_point(32.5,14,false,28,1000,3);
	robor.chassis.move_voltage(6000);
	pros::delay(2300);
	robor.chassis.brake();
	pros::delay(300);
	robor.move_with_pid(-10);
	robor.move_to_point(16.875,-8.941,true,85);
	robor.move_to_point(14.359,-81.302,true,60);
	robor.move_to_point(27.84,-82.687,true);
	robor.turn_to_point(29.014,-75.396,true);
	robor.move_boomerang(29.014,-75.396,100,1,true,1000,3);
	robor.chassis.move_voltage(-6000);
	intake_state.store(2);
	pros::delay(1000);
	robor.chassis.brake();
	pros::delay(1500);
	reset_coordinates(67);
	intake_state.store(1);
	robor.move_to_point(.452,-29.623,false,30,1000,3);
	robor.chassis.move_voltage(6000);
	pros::delay(2300);
	robor.chassis.brake();
	pros::delay(300);
	robor.turn_with_pid(270);
	robor.move_boomerang(0,-2,100,1,true,2000,3);
	robor.chassis.move_voltage(-6000);
	intake_state.store(2);
	pros::delay(1000);
	robor.chassis.brake();
	pros::delay(1500);
	reset_coordinates(67);*/

	intake_state.store(4);
	loader_piston.set_value(false);
	robor.move_with_pid(12);
	robor.move_to_point(-59.488,-9.131,false,60);
	robor.move_to_point(-97.27,-15.994,false,60);
	loader_piston.set_value(true);
	intake_state.store(1);
	robor.move_to_point(-97,-28,false,30,1000,1.5);
	robor.chassis.move_voltage(6000);
	pros::delay(2300);
	robor.chassis.brake();
	pros::delay(300);
	robor.move_with_pid(-12);
	robor.move_to_point(-80.116,-2.745,true);
	robor.move_to_point(-83.165,50.435,true,50);
	robor.move_to_point(-99.355,60.503,true);
	robor.turn_to_point(-99.088,45.703,true);
	robor.move_boomerang(-99.088,45.703,100,1,true,1500,3);
	robor.chassis.move_voltage(-6000);
	intake_state.store(2);
	pros::delay(1000);
	robor.chassis.right_motors.move_voltage(-8000);
	pros::delay(500);
	robor.chassis.brake();
	pros::delay(1500);
	reset_coordinates(67);
	intake_state.store(1);
	robor.move_to_point(.590,28.708,false,30,1000,1.5);
	robor.chassis.move_voltage(6000);
	pros::delay(2300);
	robor.chassis.brake();
	pros::delay(300);
	robor.turn_with_pid(90);
	robor.move_boomerang(-1,.328,100,1,true,3000,7);
	robor.chassis.move_voltage(-6000);
	intake_state.store(2);
	pros::delay(1000);
	robor.chassis.brake();
	pros::delay(1500);
	reset_coordinates(67);
	loader_piston.set_value(false);
	robor.move_with_pid(12);
	robor.move_to_point(17.263,33.405,true);
	robor.turn_with_pid(200);
	do_park();



	






}

void solo_awp(){
	intake_state.store(1);
	robor.chassis.move_voltage(6000);
	pros::delay(250);
	robor.chassis.brake();
	pros::delay(250);
	robor.move_to_point(-38.5,-2,true,90,10000,0,3);
	loader_piston.set_value(true);
	robor.move_to_point(-38.5,-12,false,25,2000,2);
	robor.chassis.move_voltage(6000);
	pros::delay(550);
	robor.move_boomerang(-40,17.24,85,2,true,3000,7);
	robor.chassis.move_voltage(-6500);

	intake_state.store(2);
	pros::delay(650);
	loader_piston.set_value(false);
	robor.chassis.brake();
	pros::delay(1050);
	
	reset_coordinates(67);
	
	robor.swing_to_point(26.27, -2,true,false,1200,4500);
	intake_state.store(1);
	robor.move_boomerang(42.52,-1,85,1,false,3000,6);
	
	robor.move_boomerang(72.78,-3.89,85,1,false,3000,5);
	loader_piston.set_value(true);
	robor.chassis.move_voltage(-1000);
	pros::delay(300);
	robor.move_to_point(59.75,7.69,true,85,1750,4,3,1500);
	robor.chassis.move_voltage(-1500);
	intake_state.store(3);
	pros::delay(700);
	robor.chassis.brake();
	intake_state.store(1);

	is_jammed = true;
	hood_piston.set_value(true);
	intake.middle_motor.move_voltage(-12000);
	intake.top_motor.move_voltage(-12000);
	pros::delay(300);
	is_jammed = false;
	intake_state.store(1);
	loader_piston.set_value(false);
	robor.move_to_point(91.7,-25.65,false,85,1000,0,5);
	robor.turn_to_point(93.39,-10.5,true,1000,3);
	robor.move_boomerang(93.39,-10.50,100,1.5,true,3000,6);
	intake_state.store(2);
	robor.chassis.move_voltage(-6000);
	pros::delay(800);
	robor.chassis.brake();

	





}

void sig_solo(){
	intake_state.store(1);
	robor.move_to_point(31.62,0,false,85,1500);
	loader_piston.set_value(true);
	robor.move_to_point(31.9,9.89,false,85,1000,3);
	robor.chassis.move_voltage(4500);
	pros::delay(500);
	robor.chassis.brake();
	robor.turn_to_point(33,-18.25,true);
	robor.chassis.move_voltage(-8500);
	pros::delay(600);
	intake_state.store(2);
	pros::delay(400);
	robor.chassis.brake();
	pros::delay(1500);
	loader_piston.set_value(false);
	reset_coordinates(67);
	robor.swing_to_point(-29.27,1,true,false,1250,3000);
	intake_state.store(1);
	robor.move_boomerang(-29.27,1,110,1,false,3000,5);
	robor.move_boomerang(-72.32,0,85,1,false,3000,5);
	robor.chassis.move_voltage(-1000);
	pros::delay(400);
	robor.move_to_point(-54.96,-7.76,true,85,1200);
	intake_state.store(3);
	pros::delay(1500);
	loader_piston.set_value(true);
	robor.move_to_point(-93.04,25.75,false,85,1500,3);
	robor.move_to_point(-92.56,36.56,false,85,1000,3);
	robor.chassis.move_voltage(4500);
	pros::delay(500);
	robor.chassis.brake();
	robor.turn_to_point(-93.74,8.96,true);
	robor.chassis.move_voltage(-8500);
	pros::delay(600);
	intake_state.store(2);
	pros::delay(400);
	robor.chassis.brake();
	pros::delay(1500);

}

void right_elim(){
	descore_piston.set_value(true);
	intake_state.store(1);
	robor.move_boomerang(26.93,7.93,50,2.5);
	
	robor.move_to_point(33,-0.53,false,50);
	intake_state.store(4);
	pros::delay(1300);
	intake_state.store(1);
	robor.move_to_point(1,34.88,true);
	loader_piston.set_value(true);
	robor.move_to_point(-15.81,31.38,false,25);
	robor.chassis.move_voltage(3500);
	pros::delay(500);
	robor.chassis.brake();
	robor.move_boomerang(15.47,33.43,127,1.5,true,2000,3.5,6000);
	robor.chassis.move_voltage(-6000);
	intake_state.store(2);
	reset_coordinates(67);
	pros::delay(2000);
	robor.chassis.brake();
	loader_piston.set_value(false);
	intake_state.store(1);
	robor.move_to_point(-10,0);
	
	robor.move_to_point(9.52,-9.31,true,85,3000,3,3);
	robor.turn_to_point(28.65,-4.93,true,1000,3);
	descore_piston.set_value(false);
	robor.move_boomerang(28.65,-4.93,100,1,true);
	//robor.move_to_point(31,15.11);*/
	


}


void left_elim(){
	descore_piston.set_value(true);
	intake_state.store(1);
	robor.move_with_pid(6);
	robor.move_to_point(26.93,-5.93,false,50);
	loader_piston.set_value(true);
	pros::delay(300);
	loader_piston.set_value(false);
	robor.move_to_point(33.21,2,true,50);
	robor.chassis.move_voltage(-2000);
	intake_state.store(3);
	pros::delay(2000);
	intake_state.store(1);
	robor.chassis.brake();
	intake_state.store(1);
	robor.move_to_point(1,-37.88,false);
	loader_piston.set_value(true);
	robor.move_to_point(-15.81,-33.38,false,25);
	robor.chassis.move_voltage(3500);
	pros::delay(700);
	robor.chassis.brake();
	robor.move_boomerang(15.47,-32.43,127,1.5,true);
	robor.chassis.move_voltage(-6000);
	intake_state.store(2);
	reset_coordinates(67);
	pros::delay(2000);
	robor.chassis.brake();
	loader_piston.set_value(false);
	robor.move_to_point(-10,0);
	descore_piston.set_value(false);
	robor.move_to_point(9.52,13.31,false);
	robor.move_to_point(30.65,8.79,false);
	


}

void skills_2(){
	descore_piston.set_value(true);
	intake_state.store(1);
	robor.move_feedforward(6,85,2);
	robor.move_to_point(28,-14.2,false,24);
	robor.move_to_point(37.950,3.147,true,85,1000,3);
	intake_state.store(3);
	robor.chassis.move_voltage(-2000);
	pros::delay(1750);
	intake_state.store(4);
	robor.chassis.brake();
	robor.move_to_point(28.559,-9.926,false,85,1000,0,3);
	
	
	robor.move_to_point(.322,64.219,false,60,2000);
	loader_piston.set_value(true);
	intake_state.store(1);
	robor.move_to_point(-8.7,60,false,25,2000,3);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	robor.chassis.move_voltage(-3000);
	pros::delay(300);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	pros::delay(300);
	robor.move_feedforward(-10,85,3);
	robor.move_to_point(25.538,32.052,true,85,2000);
	intake_state.store(0);
	robor.move_to_point(78.115,41.806,true,85,3000,3,3);
	robor.move_to_point(85.869,63.778,true,85,2000,3,3);
	robor.turn_to_point(75.110,64.192,true,1000,4);
	robor.move_boomerang(75.110,63.192,100,1.75,true,3000,6);
	robor.chassis.move_voltage(-8000);
	intake_state.store(2);
	pros::delay(800);
	robor.chassis.brake();
	pros::delay(1600);
	reset_coordinates(67);
	intake_state.store(1);
	robor.move_to_point(28.508,0,false,25,2000,3);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	robor.chassis.move_voltage(-3000);
	pros::delay(300);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	pros::delay(300);
	robor.move_boomerang(.788,0,100,1.5,true,3000,6);
	robor.chassis.move_voltage(-8000);
	intake_state.store(2);
	pros::delay(800);
	robor.chassis.brake();
	pros::delay(1600);
	intake_state.store(4);
	
	reset_coordinates(67);

	robor.move_to_point(9.389,0,false,85,1000,0,3);
	loader_piston.set_value(false);
	robor.move_to_point(19.250,-100.744,false,60,6000);
	loader_piston.set_value(true);
	intake_state.store(1);
	robor.move_to_point(32,-95.5,false,25,2000,3);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	robor.chassis.move_voltage(-3000);
	pros::delay(300);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	pros::delay(300);
	robor.move_feedforward(-10,85);
	robor.move_to_point(-7.802,-76.635,true,85,2000);
	robor.move_to_point(-70.57,-77.68,true,85,3000);
	robor.move_to_point(-70.1,-96.36,true);
	robor.turn_to_point(-55.1,-96.36,true,1000,4);
	robor.move_boomerang(-55.1,-96.36,100,2,true,3000,6);
	robor.chassis.move_voltage(-8000);
	intake_state.store(2);
	pros::delay(800);
	robor.chassis.brake();
	pros::delay(1600);
	reset_coordinates(67);
	intake_state.store(1);
	robor.move_to_point(-27.7,0,false,25,3000,3);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	robor.chassis.move_voltage(-3000);
	pros::delay(300);
	robor.chassis.move_voltage(4500);
	pros::delay(1000);
	pros::delay(300);
	robor.move_to_point(.788,0,true,85,2000,6,3);
	robor.chassis.move_voltage(-8000);
	intake_state.store(2);
	pros::delay(1500);
	robor.chassis.brake();
	pros::delay(1500);
	reset_coordinates(67);
	loader_piston.set_value(false);
	robor.move_feedforward(12,85,2);
	robor.move_to_point(-32.44,23.69,true,85,1000,0,3);
	robor.turn_to_point(-37.643,62.344,true,1000,3);
	do_park();
	pros::delay(500);
	do_park();


	




	


}

void big_ball(){
	intake_state.store(1);
	robor.move_to_point(5,0,false,85,1300,3);
	robor.move_to_point(34.81,-15.99,false,40,2000,6);
	pros::delay(300);
	robor.chassis.move_voltage(-1000);
	loader_piston.set_value(true);
	pros::delay(300);
	loader_piston.set_value(false);
	
	robor.move_to_point(40,-23.48,false,50,1300,2);
	loader_piston.set_value(true);
	pros::delay(300);
	robor.move_to_point(31.66,-2.6,true,85,1500,0,4);
	robor.move_to_point(36.61,4.09,true,85,1000,3);
	robor.chassis.brake();
	intake_state.store(3);
	robor.chassis.move_voltage(-1500);
	pros::delay(750);
	intake_state.store(1);
	is_jammed = true;
	intake.reverse();
	pros::delay(300);
	hood_piston.set_value(false);
	intake.middle_motor.move_voltage(12000);
	intake.top_motor.move_voltage(-12000);
	pros::delay(300);
	is_jammed = false;
	robor.move_to_point(.16,-31.71,false,85,1500,0,3);
	robor.move_to_point(-12.55,-32.44,false,30,1500,3);
	robor.chassis.move_voltage(4500);
	pros::delay(900);
	robor.turn_to_point(18.88,-35.79,true);
	robor.chassis.move_voltage(-8500);
	pros::delay(800);
	intake_state.store(2);
	pros::delay(600);
	robor.chassis.move_voltage(0);
	
}

void big_ball_right(){
	intake_state.store(1);
	robor.move_to_point(5,0,false,85,1300,3);
	robor.move_to_point(34.81,13.99,false,30,2000,6);
	pros::delay(300);
	robor.chassis.move_voltage(-1000);
	pros::delay(300);
	
	robor.move_to_point(40,23.48,false,50,1300,2,3);
	loader_piston.set_value(true);
	pros::delay(300);
	robor.move_to_point(27,2.6,true,85,1500,0,4);
	loader_piston.set_value(false);
	robor.move_to_point(34.61,-3,false,85,1000,3);
	robor.chassis.move_voltage(-1000);
	pros::delay(300);
	robor.chassis.brake();
	intake_state.store(4);
	pros::delay(1000);
	intake_state.store(1);
	robor.move_to_point(.16,35.71,true,85,1500,0,3);
	loader_piston.set_value(true);
	robor.move_to_point(-12.55,31.44,false,25,1500,3);
	robor.chassis.move_voltage(4500);
	pros::delay(900);
	robor.move_boomerang(18.88,32.79,85,2,true,3000,6);
	robor.chassis.move_voltage(-8500);
	intake_state.store(2);
	pros::delay(1000);
	robor.chassis.move_voltage(0);
}

void fourball_rush(){
	intake_state.store(1);
	robor.move_to_point(33,.14);
	loader_piston.set_value(true);
	robor.move_to_point(32,11,false,25,1000,1.5);
	robor.chassis.move_voltage(6000);
	pros::delay(600);
	robor.chassis.brake();
	robor.move_boomerang(32.79,-20.7,85,2,true,3000,10);
	robor.chassis.move_voltage(-8500);
	intake_state.store(2);
	pros::delay(600);
	robor.chassis.move_voltage(-1000);
	pros::delay(1500);
	reset_coordinates(67);
	intake_state.store(1);
	/*robor.move_to_point(-.3,12.48,false,85,1000,2,3);
	descore_piston.set_value(true);
	loader_piston.set_value(false);
	robor.move_to_point(-7.17,-1.95,true,85,2000,3,3);
	robor.turn_to_point(-4.13,-20.42,true,1000,3);
	descore_piston.set_value(false);
	robor.move_boomerang(-4.13,-22.42,85,1,true,1250);
	robor.chassis.turn_voltage(5000);
	pros::delay(500);
	robor.chassis.move_voltage(-1000);*/

}

double get_avg_motor_voltage(){
	double average = (robor.chassis.left_motors.raw.get_voltage(0)+robor.chassis.left_motors.raw.get_voltage(1)+robor.chassis.left_motors.raw.get_voltage(2)+robor.chassis.left_motors.raw.get_voltage(0)+robor.chassis.left_motors.raw.get_voltage(1)+robor.chassis.left_motors.raw.get_voltage(2))/6.0;
	return average;
}

void record_constant_voltages(){
	const int STEP_MV = 1000;        // step voltage
	const int MAX_MV = 12001; // max voltage
	const int RUN_TIME_MS = 3000;   // time per voltage
	const int BRAKE_TIME_MS = 1500; // time of brake

	for (int voltage = -MAX_MV; voltage <= MAX_MV; voltage += STEP_MV) {

		timer.reset();

		std::cout << "\n\n\n\n\n\ncurrent voltage: " << voltage << std::endl;

		double start_position = robor.imu.get_rotation();
		double last_position = robor.imu.get_rotation();

		while (timer.get_elapsed_time() < RUN_TIME_MS) {

			double current_position = robor.imu.get_rotation();
			double reset_current_position = current_position - start_position;
			double velocity = (current_position - last_position) / 0.01;

			double time = timer.get_elapsed_time() / 1000.0;

			robor.chassis.turn_voltage(-voltage);

			
			std::cout << time << "," << reset_current_position << ","  << velocity << "," << voltage << "," << get_avg_motor_voltage() <<  std::endl;

			last_position = current_position;
			pros::delay(10);
		}

		// brake for a bit between each voltage
		robor.chassis.brake();
		pros::delay(BRAKE_TIME_MS);
	}

	// brake at the end
	robor.chassis.brake();
}

void record_ramp_voltages(){

	int current_voltage = 0;

	auto start_time = pros::millis();

	while(current_voltage <= 12000){

		auto current_time = pros::millis();
		auto elapsed_time = current_time - start_time;

		current_voltage = elapsed_time * 2;


		double current_position = robor.chassis.forward_motor_displacement();
		double velocity = robor.chassis.forward_motor_velocity();


		robor.chassis.move_voltage(current_voltage);

		std::cout << elapsed_time << "," << velocity <<  std::endl;

		pros::delay(10);
	}

	// brake at the end
	robor.chassis.brake();

}

void meta_elim(){
	descore_piston.set_value(true);
	intake_state.store(1);
	robor.move_to_point(31,.14);
	loader_piston.set_value(true);
	robor.move_to_point(31,11,false,25,1000,3);
	robor.chassis.move_voltage(6000);
	pros::delay(600);
	robor.chassis.brake();
	robor.move_boomerang(33,-20.7,85,2,true,1000,6);
	robor.chassis.move_voltage(-8500);
	intake_state.store(2);
	pros::delay(300);
	robor.chassis.brake();
	pros::delay(1500);
	reset_coordinates(67);
	intake_state.store(1);
	loader_piston.set_value(false);
	robor.swing_to_point(-25, 4, true,false,1250,4500);
	robor.move_to_point(-25,4,false,60,1000,4);
	loader_piston.set_value(true);
	pros::delay(400);
	loader_piston.set_value(false);
	robor.move_to_point(-19.627,3.217,true);
	robor.move_to_point(-28.326,-6.879,false,50);
	intake_state.store(4);
	pros::delay(1500);
	robor.move_to_point(-5.862,14.553,true);
	descore_piston.set_value(false);
	robor.move_to_point(-5.211,-12.964,true,60);
	robor.turn_with_pid(315,10000);

	


}

void run_auton(){
	int selected = get_selected();

	switch(selected){
		case 1:
			fourball_rush();
			break;
		case 2:
			big_ball();
			break;
		case 3:
			fourball_rush();
			break;
		case 4:
			big_ball_right();
			break;
		case 5:
			skills();
			break;
		case 6:
			skills_2();
			break;
		case 7:
			solo_awp();
			break;
		case 8:
			meta_elim();
			break;
		case 9:
			left_elim();
			break;
		default:
			robor.chassis.brake();
			break;
	}
}

std::vector<dlib::Pose2d> test_path = {
	{0.373, 3.785, 120},
{1.461, 7.429, 120},
{3.243, 10.79, 120},
{5.544, 13.821, 120},
{8.232, 16.518, 120},
{11.173, 18.938, 120},
{14.282, 21.139, 120},
{17.505, 23.169, 120},
{20.804, 25.075, 120},
{24.152, 26.894, 120},
{27.526, 28.663, 120},
{30.911, 30.412, 120},
{34.291, 32.171, 120},
{37.648, 33.972, 120},
{40.965, 35.847, 120},
{44.215, 37.835, 120},
{47.363, 39.98, 120},
{50.361, 42.329, 120},
{53.137, 44.936, 120},
{55.569, 47.864, 120},
{57.523, 51.128, 120},
{58.83, 54.699, 120},
{59.413, 58.457, 120}
};




void autonomous() {
	//robor.imu.raw.set_rotation(270);
	//skills();
	solo_awp();
	std::cout << "timestamp,velocity" << std::endl;
}



bool loader_state = false;
bool descore_state = false;

double voltage = 0.0;



// INTAKE STATES: //
// 0 - STOP       //
// 1 - FILL       //frrfffrfrtgf
// 2 - LONG GOAL  //
// 3 - MID GOAL   //
// 4 - REVERSE    //

void opcontrol() {
	// Try arcade drive code!
	pros::Controller master = pros::Controller(pros::E_CONTROLLER_MASTER);

	//descore_piston.set_value(true);
	//descore_state = true;

	//sig_solo();

	while(true){
		// get power and turn
		
		double power = master.get_analog(ANALOG_LEFT_Y);
		double turn = master.get_analog(ANALOG_RIGHT_X)*.6;
		// arcade movement
		robor.chassis.arcade(power, -turn);
		//robor.chassis.turn_voltage(voltage);

		if(!color_sorter_enabled && !is_jammed){
			
			// pressed = store atomic var
			if(master.get_digital(DIGITAL_R2)){
				intake_state.store(1);
			}
			else if(master.get_digital(DIGITAL_R1)){
				intake_state.store(2);
			}
			else if(master.get_digital(DIGITAL_L1)){
				if(get_toggle_mids()){
					std::cout << "true" << std::endl;
					intake_state.store(5);
				}
				else{ intake_state.store(3); }
			}
			else if(master.get_digital(DIGITAL_L2)){
				intake_state.store(4);
			}
			else if(master.get_digital(DIGITAL_UP)){
				intake_state.store(5);
			}
			else{
				intake_state.store(0);
			}

			

		}

		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)){
			voltage += 100;
			
		}

		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)){
			loader_state = !loader_state;
			loader_piston.set_value(loader_state);
		}

		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)){
			descore_state = !descore_state;
			descore_piston.set_value(descore_state);
		}

		if(master.get_digital_new_press(DIGITAL_RIGHT)){
			is_latch_override = !is_latch_override;
		}

		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)){
			reset_coordinates(67);
		}



		pros::delay(20);
	}


}