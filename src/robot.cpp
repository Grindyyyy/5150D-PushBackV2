#include "robot.hpp"

void Robot::initialize() {
    imu.initialize();
    chassis.initialize();
}

// Odom task
// update this in the case of a rot sensor / distance sensor for localization/odometry
void Robot::start_odom() {
    odom_updater = std::make_unique<pros::Task>([this]() {
        while (true) {
            odom.update(
                chassis.left_motors_displacement(), 
                chassis.right_motors_displacement(), 
                0,
                imu.get_rotation()
            );

            pros::delay(20);
        }
    });
}

// Use PID to do a relative movement
void Robot::move_with_pid(double displacement) {
    displacement /= 39.3701; // Conversion, default is meters (this converts to inches)
    auto start_displacement = chassis.forward_motor_displacement() / 39.3701;
    auto target_displacement = dlib::relative_target(start_displacement, displacement);
    
    move_pid.reset();
    move_settler.reset();

    auto start_time = pros::millis();
    auto elapsed_time = 0;
    auto current_time = pros::millis();

    while (!move_settler.is_settled(move_pid.get_error(), move_pid.get_derivative())) {
        auto error = dlib::linear_error(target_displacement, chassis.forward_motor_displacement()/39.3701);
        auto voltage = move_pid.update(error, 10);

        current_time=pros::millis();

        elapsed_time = current_time - start_time;

        std::cout << elapsed_time << "," << voltage << "," << chassis.forward_motor_displacement() << "," << chassis.forward_motor_velocity() << std::endl;
        

        chassis.move_voltage(voltage*1000);

        pros::delay(10);
    }
    chassis.brake();
}

void Robot::turn_with_pid(double heading, double timeout, double early_exit) {

    turn_pid.reset();
    turn_settler.reset();

    auto start_time = pros::millis();
    auto elapsed_time = 0;
    auto current_time = pros::millis();

    std::cout << "imu rotation: " << imu.get_rotation() << std::endl;

    bool early_exit_filled = false;

    while (!turn_settler.is_settled(turn_pid.get_error(), turn_pid.get_derivative())) {
        auto error = dlib::angular_error(heading, imu.get_rotation());
        auto voltage = turn_pid.update(error, 10);

        if(voltage >= 0){
            std::clamp(voltage,2300.0,12000.0);
        }
        else{
            std::clamp(voltage, -2300.0, -12000.0);
        }

        if(std::abs(error) < early_exit){
            early_exit_filled = true;
            break;
        }

        current_time=pros::millis();

        elapsed_time = current_time - start_time;
        if(elapsed_time > timeout){
            std::cout << "break from turn PID due to timeout" << std::endl;
            break;
        }

        //std::cout << "voltage : " << voltage << " error: " << error << " derivative " << turn_pid.get_derivative() << std::endl;
        
        chassis.turn_voltage(-voltage);

        pros::delay(10);
    }
    if(!early_exit_filled){
        chassis.turn_voltage(0);
        std::cout << "settle after " << elapsed_time << " ms" << std::endl;
    }
    else{
        std::cout << "early exit" << std::endl;
    }
    
}

void Robot::move_feedforward(double displacement, double max_velocity, double early_exit, double early_exit_voltage){
    auto start_displacement = chassis.forward_motor_displacement();
    dlib::TrapezoidProfile profile {
        105.921,
        105.921,
        max_velocity,
        displacement
    };


    auto elapsed_time = 0.0;
    auto current_time = pros::millis() / 1000.0;
    auto start_time = pros::millis() / 1000.0;

    bool early_exit_fill = false;


    while (true) {
        current_time = pros::millis() / 1000.0;
        elapsed_time = current_time - start_time;

        

        auto setpoint = profile.calculate((elapsed_time));

        auto current_position = chassis.forward_motor_displacement();
        auto target_position = dlib::relative_target(start_displacement, setpoint.position);

        auto elapsed_position = current_position - start_displacement; 

        auto error = dlib::linear_error(target_position, current_position);
        auto total_error = displacement - elapsed_position;

        auto pid_voltage = linear_ffwd_pid.update(error, 10);
        auto ff_voltage = linear_feedforward.calculate(setpoint.velocity, setpoint.acceleration);
        
        if(profile.stage(elapsed_time) == dlib::TrapezoidProfileStage::Decelerating){
            chassis.move_voltage(0);
        }

        if(profile.stage(elapsed_time) == dlib::TrapezoidProfileStage::Done){
            break;
        }

        if(profile.get_time()*1000 - elapsed_time < 125){
            break;
        }

        if(std::abs(total_error) < early_exit){
            std::cout << "early exit at error: " << total_error << std::endl;
            early_exit_fill=true;
            break;
        }

        // this is gonna have to get more complex :(
        if(std::abs(ff_voltage * 1000) < early_exit_voltage && std::abs(total_error) < early_exit * 2){
            std::cout << "early exit via voltage break at error: " << total_error << std::endl;
            early_exit_fill=true;
            break;
        }


        std::cout << elapsed_time << "," << setpoint.velocity << "," << chassis.forward_motor_velocity() << "," << setpoint.position << "," << chassis.forward_motor_displacement() << std::endl;
        
        chassis.move_voltage(ff_voltage*1000+pid_voltage);
        
        pros::delay(10);
    }
    std::cout <<chassis.forward_motor_displacement()*39.37 << "\n";
    
    if(!early_exit_fill){
        chassis.move_voltage(0);
        std::cout << "settled!" << std::endl;
    }
    else{
        std::cout << "early exit" << std::endl;
    }
    
}

void Robot::turn_feedforward(double heading, double max_velocity, double early_exit){
    auto start_heading = imu.get_rotation();
    dlib::TrapezoidProfile profile {
        855,
        855,
        max_velocity,
        heading
    };


    auto elapsed_time = 0.0;
    auto current_time = pros::millis() / 1000.0;
    auto start_time = pros::millis() / 1000.0;

    double last_heading = start_heading;

    while (true) {
        current_time = pros::millis() / 1000.0;
        elapsed_time = current_time - start_time;

        auto setpoint = profile.calculate(elapsed_time);
        auto delay_setpoint = profile.calculate(std::max(elapsed_time-.04,0.0));

        auto current_heading = imu.get_rotation();
        auto target_heading = dlib::relative_target(start_heading, setpoint.position);
        auto delay_target_heading = dlib::relative_target(start_heading,delay_setpoint.position);

        auto error = dlib::angular_error(delay_target_heading, current_heading);
        
        auto pid_voltage = angular_ffwd_pid.update(error, 10);
        auto ff_voltage = angular_feedforward.calculate(setpoint.velocity, setpoint.acceleration);
        
        if(profile.stage(elapsed_time) == dlib::TrapezoidProfileStage::Decelerating){
            chassis.turn_voltage(0);
        }

        if(profile.stage(elapsed_time) == dlib::TrapezoidProfileStage::Done){
            break;
        }

        double velocity = (current_heading - last_heading)/.01;

        std::cout << elapsed_time << "," << setpoint.velocity << "," << velocity << "," << setpoint.position << "," << imu.get_rotation() << std::endl;
        //std::cout << ff_voltage << "\n";

        chassis.turn_voltage(-ff_voltage-pid_voltage);

        last_heading = current_heading;
        
        pros::delay(10);
    }
    chassis.move_voltage(0);
}


void Robot::turn_to_point(dlib::Vector2d point, bool reverse, int timeout,double early_exit) {
    auto angle = odom.angle_to(point,reverse);
    std::cout << "turning to angle: " << angle << std::endl;
    turn_with_pid(angle,timeout,early_exit);
}

void Robot::turn_to_point(double x, double y, bool reverse, int timeout, double early_exit) {
    turn_to_point({x, y},reverse,timeout,early_exit);
}

void Robot::move_to_point(dlib::Vector2d point, bool reverse, double max_velocity, int timeout, double move_early_exit,double turn_early_exit,double early_exit_voltage) {
    turn_to_point(point,reverse,750,turn_early_exit);

    auto displacement = odom.displacement_to(point,reverse);
    move_feedforward(displacement, max_velocity,move_early_exit,early_exit_voltage);
}

void Robot::move_to_point(double x, double y, bool reverse,double max_velocity, int timeout, double move_early_exit,double turn_early_exit,double early_exit_voltage) {
    move_to_point({x,y},reverse,max_velocity,timeout,move_early_exit,turn_early_exit,early_exit_voltage);
}

void pure_pursuit(){}

void Robot::move_boomerang(double x, double y, double max_move, double kp_turn, bool reverse,double timeout, double early_exit, double theta, double kp_move){
    auto point = dlib::Vector2d(x,y);
    auto pose = dlib::Pose2d(odom.get_position());

    auto start_time = pros::millis();
    auto current_time = pros::millis();
    auto elapsed_time = 0;

    std::cout << "x & y:" << point.x << "," << point.y << std::endl;
    std::cout << "starting pose x & y:" << pose.x << "," << pose.y << std::endl;

    bool early_exit_filled =false;

    while(true){
        auto displacement = odom.displacement_to(point,reverse);
        auto heading = odom.angle_to(point,reverse);
        std::cout << "heading: " << heading << std::endl;
        auto angle = dlib::angular_error(heading, imu.get_rotation());

        current_time = pros::millis();

        elapsed_time = current_time - start_time;
        if(elapsed_time > timeout){
            std::cout << "break from boomerang due to timeout" << std::endl;
            break;
        }

        if(std::abs(displacement) < early_exit){
            early_exit_filled=true;
            break;
        }

        auto power = displacement * kp_move;
        auto turn = angle * kp_turn;

        std::cout << "displacment: " << displacement << " angle: " << angle << " power: " << power << " turn: " << turn << std::endl;

        auto left = power + turn;
        auto right = power - turn;

        left  = std::clamp(left,  -max_move, max_move);
        right = std::clamp(right, -max_move, max_move);


        chassis.left_motors.move(left);
        chassis.right_motors.move(right);

        if(std::abs(displacement) < 2){
            break;
        }
        pros::delay(20);
    }
    if(!early_exit_filled){
        std::cout << "settled" << std::endl;
        chassis.brake();
    }
    else{
        std::cout << "early exit settle" << std::endl;
    }
}

void Robot::swing_to_point(double x, double y, bool side, bool reverse, int timeout, int offset_voltage){

    auto start_time = pros::millis();
    auto current_time = pros::millis();
    auto elapsed_time = 0;

    swing_pid.reset();
    swing_settler.reset();

    auto point = dlib::Vector2d(x,y);

    auto heading = odom.angle_to(point,reverse);


    while(!swing_settler.is_settled(swing_pid.get_error(), swing_pid.get_derivative())){

        heading = odom.angle_to(point,reverse);

        current_time = pros::millis();
        elapsed_time = current_time - start_time;

        auto error = dlib::angular_error(heading, imu.get_rotation());
        if(side){
            auto error = dlib::angular_error(heading, imu.get_rotation());
        }
        else{
            auto error = dlib::angular_error(-heading, imu.get_rotation());
        }
       
        auto voltage = swing_pid.update(error, 20);

        elapsed_time = current_time - start_time;
        if(elapsed_time > timeout){
            std::cout << "break from swing PID due to timeout" << std::endl;
            break;
        }

        std::cout << "voltage : " << voltage << " error: " << error << " derivative " << swing_pid.get_derivative() << std::endl;
        
        if(side){
            chassis.left_motors.move_voltage(voltage);
            chassis.right_motors.move_voltage(-offset_voltage);
        }
        else{
            if(error > 0){
                chassis.left_motors.move_voltage(-offset_voltage);
                chassis.right_motors.move_voltage(-voltage);
            }
            else{
                chassis.left_motors.move_voltage(offset_voltage);
                chassis.right_motors.move_voltage(-voltage);
            }
            
        }



        pros::delay(20);
    }
    chassis.brake();
}

// Helper to find the intersection on a single segment
std::vector<double> Robot::get_t_intersection(dlib::Vector2d start, dlib::Vector2d end, dlib::Vector2d robot, double L) {
    std::vector<double> ts; // pmo

    dlib::Vector2d delta_pos = {end.x - start.x, end.y - start.y};
    dlib::Vector2d center_pos = {start.x - robot.x, start.y - robot.y};

    double a = delta_pos.x * delta_pos.x + delta_pos.y * delta_pos.y;
    if(a < 0.000000000000001) return ts; // dont crash
    double b = 2 * (center_pos.x * delta_pos.x + center_pos.y * delta_pos.y);
    double c = (center_pos.x * center_pos.x + center_pos.y * center_pos.y) - L * L;
    double discriminant = b * b - 4 * a * c;
    if (discriminant < 0) return ts;

    discriminant = sqrt(discriminant);
    double t1 = (-b - discriminant) / (2 * a);
    double t2 = (-b + discriminant) / (2 * a);

    if(t1 >= 0 && t1 <= 1) ts.push_back(t1);
    if(t2 >= 0 && t2 <= 1) ts.push_back(t2);
    return ts;
}

void Robot::follow_path(std::vector<dlib::Pose2d> path, double L_min, double L_max, double k_gain) {
    auto start_segment = 0;
        
    while(true){
        dlib::Pose2d pose = odom.get_position();

        double max_progress = start_segment;

        dlib::Vector2d lookahead = {0, 0};
        
        for(int i = start_segment; i < path.size() - 1; i++){
            auto ts = get_t_intersection({path[i].x,path[i].y}, {path[i+1].x,path[i+1].y}, {pose.x, pose.y}, L_max);
            for(double t : ts){
                double progression = i+t;
                if(max_progress < progression){
                    max_progress = progression;
                    lookahead = { path.at(i).x + t * (path.at(i+1).x - path.at(i).x),
                                    path.at(i).y + t * (path.at(i+1).y - path.at(i).y) };
                }
            }
            start_segment = i;
        }
        // super basic pid implementation
        auto power = odom.displacement_to(lookahead) * 1; // kp
        auto turn = odom.angle_to(lookahead) * 1; // kp


        // move shit
        chassis.left_motors.move(power-turn);
        chassis.right_motors.move(power+turn);
        pros::delay(10);
        
    }
}
