#pragma once
#include "dlib/controllers/error_derivative_settler.hpp"
#include "dlib/dlib.hpp"
#include "subsystems/intake.hpp"
#include "dlib/utilities/error_calculation.hpp"


class Robot {
public:
	// Drivebase
	dlib::Chassis chassis;
	dlib::Imu imu;

	// Linear PID Controllers
	dlib::Pid move_pid;
	dlib::ErrorDerivativeSettler move_settler;

	// Angular PID Controllers
	dlib::Pid turn_pid;
    dlib::ErrorDerivativeSettler turn_settler;

    dlib::Feedforward linear_feedforward;
    dlib::Pid linear_ffwd_pid;
    dlib::ErrorDerivativeSettler linear_feedforward_settler;
	dlib::Feedforward angular_feedforward;
    dlib::Pid angular_ffwd_pid;
    dlib::ErrorDerivativeSettler angular_feedforward_settler;
    dlib::Pid swing_pid;
    dlib::ErrorDerivativeSettler swing_settler;

	// Feedforward Controllers
	
    
    

	// Odometry
	dlib::Odometry odom = dlib::Odometry();
	std::unique_ptr<pros::Task> odom_updater = nullptr;

	// ------------------------------------ //
	//         Robot Class Methods          //
	// ------------------------------------ //

	void initialize();

    // move controllers
    void move_with_pid(double displacement);

    void move_feedforward(double displacement, double max_velocity, double early_exit=0, double early_exit_voltage=0);
    void turn_feedforward(double heading, double max_velocity, double early_exit=0);
    
    // turn controllers
    void turn_with_pid(double heading, double timeout = 1000, double early_exit = 0);

    void turn_relative(double heading, double max_time = 1000);

    void turn_precise(double heading, double max_time = 1000);

    // primary movements
    void move_boomerang(double x, double y, double max_move, double kp_turn=1, bool reverse=false,double timeout = 3000, double early_exit = 0, double theta=0, double kp_move=3.5);
    void move_to_point(dlib::Vector2d point, bool reverse = false, double max_velocity = 85, int timeout = 1000, double move_early_exit=0,double turn_early_exit=0,double early_exit_voltage=0);
    void move_to_point(double x, double y, bool reverse = false,double max_velocity = 85, int timeout = 1000, double move_early_exit=0,double turn_early_exit=0,double early_exit_voltage=0);
    void turn_to_point(double x, double y, bool reverse = false, int timeout = 1000,double early_exit=0);
    void turn_to_point(dlib::Vector2d point, bool reverse = false, int timeout = 1000,double early_exit=0);
    void turn_with_precision(double x, double y, bool reverse = false, double max_time = 1000);
    void swing_to_point(double x, double y, bool side, bool reverse = false, int timeout = 1000, int offset_voltage = 0);

    std::vector<double> get_t_intersection(dlib::Vector2d start, dlib::Vector2d end, dlib::Vector2d robot, double L);
    void follow_path(std::vector<dlib::Pose2d> path, double L_min, double L_max, double k_gain);

    // odometry task
    void start_odom();	
};