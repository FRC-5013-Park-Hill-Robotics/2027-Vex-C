#include "lemlib/api.hpp" // IWYU pragma: keep
#include "main.h"

// left motor group
pros::MotorGroup left_motor_group({1, 2}, pros::MotorGears::green);

// right motor group
pros::MotorGroup right_motor_group({-4, -10}, pros::MotorGears::green);

pros::MotorGroup lift_motor({-20, 11}, pros::MotorGears::green);
pros::Motor intake_rotation_motor(8, pros::MotorGears::green);
pros::Motor intake_motor(7, pros::MotorGears::green);
pros::Motor toggle_motor(19, pros::MotorGears::green);

lemlib::Drivetrain drivetrain(&left_motor_group,
                              &right_motor_group, // right motor group
                              11.982, // track width
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
                              250, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);

// imu
pros::Imu imu(3);
// horizontal tracking wheel encoder
pros::Rotation horizontal_encoder(5);
// vertical tracking wheel encoder
pros::Rotation vertical_encoder(6);

// horizontal tracking wheel
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, 5);
// vertical tracking wheel
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, 5);

// odometry settings
lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical tracking wheel 1, set to null
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// input curve for throttle input during driver control


// create the chassis
lemlib::Chassis chassis(drivetrain,
                        lateral_controller,
                        angular_controller,
                        sensors
);

pros::Controller controller(pros::E_CONTROLLER_MASTER);

void opcontrol() {
    // loop forever
    while (true) {
        // get left y and right y positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
        int rightTrigger1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        int rightTrigger2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        int leftTrigger1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        int leftTrigger2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
        int up = controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
        int down = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
        int left = controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);
        int right = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
        intake_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        lift_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        intake_rotation_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        toggle_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

        // move the robot
        chassis.tank(leftY, rightY);
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
        intake_motor.move(127);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
        intake_motor.move(-127);
    } else {
        intake_motor.brake();
    }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        lift_motor.move(150);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        lift_motor.move(-150);
    } else {
        lift_motor.brake();
    }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
        intake_rotation_motor.move(50);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
        intake_rotation_motor.move(-50);
    } else {
        intake_rotation_motor.brake();
    }    
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) {
        toggle_motor.move(127);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        toggle_motor.move(-127);
    } else {
        toggle_motor.brake();
    }
        // delay to save resources
        pros::delay(25);
    }
}

// initialize function. Runs on program startup
void initialize() {

}


/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {

} 


/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */


/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
    toggle_motor.move_relative(1500, 100);
    intake_rotation_motor.move_relative(1500, 100);
    intake_rotation_motor.brake();
    pros::delay(2000);
    chassis.moveToPoint(0, 10, 4000);
    chassis.moveToPoint(-10, 10, 4000);
    pros::delay(2000);
    intake_motor.move_relative(-100, 100);
    pros::delay(2000);
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
