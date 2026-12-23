#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.h"


// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({-11, -12, -13}, pros::MotorGearset::blue); // left motors grouped together at 600 rpm
pros::MotorGroup rightMotors({19, 20, 18}, pros::MotorGearset::blue); // right motors grouped together at 600 rpm
pros::MotorGroup cascadeMotors({-1,10}, pros::MotorGearset::green); // motors for cascade grouped together at 200 rpm
pros::Motor RatchetClaw(-17, pros::MotorGearset::green);

// 3 wire port
pros::adi::DigitalOut claw(1);

// drivetrain settings 
lemlib::Drivetrain drivetrain( &leftMotors, // define the left motor group as the group we created above
                               &rightMotors, // define the right motor group as the other group we created above
                              14.015, // 14.015 inch track width, define the horizontal distance between wheels
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis, define the type of wheels used
                              400, // drivetrain rpm is 400, define how fast the motors go at max speed to account for gearing
                              8 // horizontal drift is 8 because we have central traction wheels
);

// Inertial Sensor on port 7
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



void cascadeMove(float inches) {
    cascadeMotors.move_relative (inches*360/4.0625, 200);
}
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	// changes the 5.5 watt motors from blue cartiges to green cartiges in the code. 
	// I had to do this because you can only make motor groups one cartidge, 
	// but you can change the cartridge of specific motors afterwards.
    pros::Motor(13).set_gearing(pros::MotorGears::green);
	pros::Motor(18).set_gearing(pros::MotorGears::green);

	pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // sets the cascade stopping mode to hold, which holds the cascade at the position it is in when stopped
    pros::Motor(1).set_brake_mode(pros::MotorBrake::hold);
    pros::Motor(10).set_brake_mode(pros::MotorBrake::hold);
    // reset pose
    chassis.setPose(0,0,0);
    
    //while (true) { // infinite loop
    //    // print measurements from the adi encoder
    //    pros::lcd::print(0, "horizontalsensor: %i", horizontalsensor.get_position());
    //    // print measurements from the rotation sensor
    //    pros::lcd::print(1, "verticalsensor: %i", verticalsensor.get_position());
    //    pros::delay(10); // delay to save resources. DO NOT REMOVE
    //}

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs
    
     // thread to for brain screen and position logging
     pros::Task screenTask([&]() {
         while (true) {
             // print robot location to the brain screen
             pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
             pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
             pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
             // log position telemetry
             lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
             // delay to save resources
             
             pros::delay(50);
        }
     });
}



/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(Path2_txt); // '.' replaced with "_" to make c++ happy

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
    // set position to x:0, y:0, heading:0
    cascadeMotors.move_relative(720, 200);
    // start
    chassis.setPose(0,0,0);
    // score
    chassis.moveToPose(6.997, 27.444, 33.131, 2000);
    // extra movement to force the robot onto the scoring thing
    chassis.waitUntilDone();
    chassis.tank(127, 127);
    pros::c::delay(300);
    chassis.tank(0, 0);
    pros::c::delay(500);
    cascadeMotors.move_relative(-720, 200);
    pros::c::delay(600);
    // open claw
    claw.set_value(1);
    pros::c::delay(1000);
    // Back out
    chassis.moveToPose(17.189, -1.528, -92.719, 2000, {.forwards = false});
    // Lower elevator
    cascadeMotors.move_relative(-360, 200);
    // Return
    chassis.moveToPose(-1.674, -2.117, -92.174, 2000);
    chassis.waitUntilDone();
    //close claw
    claw.set_value(0);
    pros::c::delay(500);
    cascadeMotors.move_relative(360, 200);
    chassis.moveToPose(17.189, -1.528, -92.719, 2000, {.forwards = false});
    cascadeMotors.move_relative(2000, 200);
    // score
    chassis.moveToPose(6.997, 27.444, 33.131, 2000);
    // extra movement to force the robot onto the scoring thing
    chassis.waitUntilDone();
    chassis.tank(127, 127);
    pros::c::delay(300);
    chassis.tank(0, 0);
    pros::c::delay(500);
    cascadeMotors.move_relative(-2000, 200);
    pros::c::delay(500);
    // open claw
    claw.set_value(1);
}

/**
 * Runs in driver control
 */
void opcontrol() {
    
    // initializing a boolean to let me create a flip flop function for the claw 
    // (pressing a button switches the boolean from true to false, and vice versa,
    // which opens and closes the claw)
    bool claw_state = true;
    // loop to continuously update motors
    while (true) {
        // get joystick positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // move the chassis with arcade drive
        chassis.arcade(leftY, rightX);
        // If statement for when the R1 button is pressed
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            cascadeMotors.move_voltage(12000); // spin the cascade forward at maximum voltage
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) { // If R1 isnt pressed but R2 is
            cascadeMotors.move_voltage(-12000); // spin the cascade backwards at maximum voltage
        }
        else { // stops the cascade when no buttons are pressed 
            cascadeMotors.brake();
        }
        // if L1 is pressed, spin the motor in the positive direction (intakes the claw)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1 )){
            // check if the other button is held down or not
            if(!controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
            RatchetClaw.move_voltage(12000);
            }
        }
        // when the button is released, brake the claw
        if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_L1 )){
            RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
            RatchetClaw.brake();
        }
        
        // if L2 is pressed, spin the motor in the negative direction (opens the claw)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2 )){
            RatchetClaw.move_voltage(-12000);
        }
        // when L2 is released, let the claw coast close
        if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_L2 )){
            RatchetClaw.set_brake_mode(pros::MotorBrake::coast);
            RatchetClaw.brake();
        }
        // delay to save resources
        pros::delay(10);

        
    }
}