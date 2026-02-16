#pragma once
#include "motor_group.hpp"
#include "pros/abstract_motor.hpp"
#include <initializer_list>

namespace dlib {

struct ChassisConfig {
    const MotorGroupConfig left_motors;
    const MotorGroupConfig right_motors;

    const pros::MotorGearset drive_gearset;
    const double gear_ratio;
    const double wheel_diameter;

    static ChassisConfig from_drive_rpm(
        MotorGroupConfig left_motors_config,
        MotorGroupConfig right_motors_config,
        pros::MotorGearset drive_gearset,
        double total_rpm,
        double wheel_diameter // METERS
    );

    static ChassisConfig from_gear_ratio(
        MotorGroupConfig left_motors_config,
        MotorGroupConfig right_motors_config,
        pros::MotorGearset drive_gearset,
        double gear_ratio,
        double wheel_diameter
    );

protected:
    ChassisConfig(
        MotorGroupConfig left_motors,
        MotorGroupConfig right_motors,
        pros::MotorGearset drive_gearset,
        double gear_ratio,
        double wheel_diameter
    );
};

class Chassis {
public:
    /**
     * @brief Initialize the chassis
     * 
     * @b Example
     * @code {.cpp}

     * // Construct a chassis config
     * dlib::ChassisConfig chassis_config({
	 *  {1, 2, 3},	// left motor ports
	 *  {4, 5, 6},	// right motor ports
	 *  450,	// the drivebase rpm
	 *  3.25	// the drivebase wheel diameter
	 * });
     * 
     * // Construct a chassis
	 * dlib::Chassis chassis(chassis_config);
     * 
     * // Initialize the chassis
     * chassis.initialize();
     * @endcode
    */
    void initialize();

    /**
     * @brief Move the Chassis with a joystick input
     * 
     * @param power the joystick input value
     *
     * @b Example
     * @code {.cpp}
     * // Construct a ChassisConfig
     * dlib::ChassisConfig chassis_config({
	 *  {1, 2, 3},	// left motor ports
	 *  {4, 5, 6},	// right motor ports
	 *  450,	// the drivebase rpm
	 *  3.25	// the drivebase wheel diameter
	 * });
     * 
     * // Construct a Chassis
	 * dlib::Chassis chassis(chassis_config);
     * 
     * // Move the chassis at max forward (127)
     * chassis.move(127);
     * @endcode
    */
    void move(int32_t power);

    /**
     * @brief Move the Chassis with a given voltage
     * 
     * @param voltage the voltage to send to the motors
     */
    void move_voltage(double voltage);
    
    /**
     * @brief Turn the Chassis with a joystick input
     *
     * @param power the joystick input value
     *
     * @b Example
     * @code {.cpp}
     * // Construct a Chassis config
     * dlib::ChassisConfig chassis_config({
	 *  {1, 2, 3},	// left motor ports
	 *  {4, 5, 6},	// right motor ports
	 *  450,	// the drivebase rpm
	 *  3.25	// the drivebase wheel diameter
	 * });
     * 
     * // Construct a chassis
	 * dlib::Chassis chassis(chassis_config);
     * 
     * // Turn the chassis at max forward (127)
     * chassis.turn(127);
     * @endcode
    */
    void turn(int32_t power);

    /**
     * @brief Turn the chassis with a given voltage
     * 
     * @param voltage the voltage to send to the motors
     */
    void turn_voltage(double voltage);
    
    /**
     * @brief Turn the Chassis
     * 
     * @b Example
     * @code {.cpp}
     * // Construct a ChassisConfig
     * dlib::ChassisConfig chassis_config({
	 *  {1, 2, 3},	// left motor ports
	 *  {4, 5, 6},	// right motor ports
	 *  450,	// the drivebase rpm
	 *  3.25	// the drivebase wheel diameter
	 * });
     * 
     * // Construct a Chassis
	 * dlib::Chassis Chassis(chassis_config);
     * 
     * // Create a controller
     * pros::Controller master = pros::Controller(pros::E_CONTROLLER_MASTER);
     * 
     * // Instantiate power & turn
     * double power = master.get_analog(ANALOG_LEFT_Y);
     * double turn = master.get_analog(ANALOG_RIGHT_X);
     * 
     * // Move the chassis given power & turn
     * chassis.arcade(power, turn);
     * @endcode
    */
    void arcade(int32_t power, int32_t turn);

    /**
     * @brief Brake the Chassis
     * 
     */
    void brake();
    
    /**
     * @brief Convert from motor revolutions to linear displacement for the Chassis
     * 
     * @param revolutions the number of motor revolutions
     * @return linear displacement
     */
    double revolutions_to_displacement(double revolutions) const;
    
    /**
     * @brief Convert from motor rpm to linear velocity for the Chassis
     * 
     * @param rpm 
     * @return linear velocity
     */
    double rpm_to_velocity(double rpm) const;
    
    /**
     * @brief Get the average linear displacement of the left side of the Chassis
     * 
     * @return the linear displacement of the left side of the Chassis
     */
    double left_motors_displacement() const;

    /**
     * @brief Get the average linear displacement of the right side of the Chassis
     * 
     * @return the linear displacement of the right side of the Chassis
     */
    double right_motors_displacement() const;

    /**
     * @brief Get the forward linear displacment of the Chassis
     * 
     * @return the forward linear displacement of the Chassis
     */
    double forward_motor_displacement() const;
    
    /**
     * @brief Get the linear velocity of the left side of the Chassis
     * 
     * @return the linear velocity of the left side of the Chassis
     */
    double left_motors_velocity() const;

    /**
     * @brief Get the linear velocity of the right side of the Chassis
     * 
     * @return the linear velocity of the right side of the Chassis
     */
    double right_motors_velocity() const;

    /**
     * @brief Get the forward linear velocity of the Chassis
     * 
     * @return the forward linear velocity of the Chassis
     */
    double forward_motor_velocity() const;

    Chassis(ChassisConfig config);

    dlib::MotorGroup left_motors;
    dlib::MotorGroup right_motors;
    
    const pros::MotorGearset drive_gearset;
    const double gear_ratio;
    const double wheel_diameter;
};

}