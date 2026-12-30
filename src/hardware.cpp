#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.hpp"

// Initialize controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Initialize motor groups
pros::MotorGroup leftMotors({-11, -12, -13}, pros::MotorGearset::blue); // left motors grouped together at 600 rpm
pros::MotorGroup rightMotors({19, 20, 18}, pros::MotorGearset::blue); // right motors grouped together at 600 rpm
pros::MotorGroup cascadeMotors({1,-10}, pros::MotorGearset::green); // motors for cascade grouped together at 200 rpm
pros::Motor RatchetClaw(-17, pros::MotorGearset::green);

// Initialize 3 wire port
pros::adi::Button bumper(1);

// Initialize drivetrain settings 
lemlib::Drivetrain drivetrain( &leftMotors, // define the left motor group as the group we created above
                               &rightMotors, // define the right motor group as the other group we created above
                              14.015, // 14.015 inch track width, define the horizontal distance between wheels
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis, define the type of wheels used
                              400, // drivetrain rpm is 400, define how fast the motors go at max speed to account for gearing
                              8 // horizontal drift is 8 because we have central traction wheels
);

// Initialize Inertial Sensor on port 7
pros::Imu imu(7);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 9, not reversed
pros::Rotation horizontalsensor(9);
// vertical tracking wheel encoder. Rotation sensor, port 8, not reversed
pros::Rotation verticalsensor(8);
// horizontal tracking wheel. 2" diameter, 0.489" offset, back of the robot (positive)
lemlib::TrackingWheel horizontal_sensor(&horizontalsensor, lemlib::Omniwheel::NEW_2, 0.489);
// vertical tracking wheel. 2" diameter, 0" offset
lemlib::TrackingWheel vertical_sensor(&verticalsensor, lemlib::Omniwheel::NEW_2, 0);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical_sensor, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal_sensor, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// lateral motion controller
lemlib::ControllerSettings linearController(22, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            155, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            127 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(5.5, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             38, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);  

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        linearController, // lateral PID settings
                        angularController, // angular PID settings
                        sensors, // odometry sensors
                        &throttleCurve, // exponential throttle curve settings
                        &steerCurve // exponential throttle curve settings
);

// create variables for Macro 3 preset levels
    int LevelPreset = -1;
    int lastPrintedPreset = -2;