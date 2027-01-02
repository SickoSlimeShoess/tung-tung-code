#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.hpp"
#include "pros/rtos.h"

#pragma region Hardware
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
// horizontal tracking wheel encoder. Rotation sensor, port 9, reversed
pros::Rotation horizontalsensor(9);
// vertical tracking wheel encoder. Rotation sensor, port 8, not reversed
pros::Rotation verticalsensor(8);
// horizontal tracking wheel. 2" diameter, 0.489" offset, back of the robot
lemlib::TrackingWheel horizontal_sensor(&horizontalsensor, 1.9700, -0.489);
// vertical tracking wheel. 2" diameter, 0" offset
lemlib::TrackingWheel vertical_sensor(&verticalsensor, 1.9657, 0);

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
   

#pragma region Autonomous Programs

void VexRight() {
        cascadeMotors.tare_position_all();
        cascadeMotors.move_absolute(1000, 200); //move cascade high enough to score in short goal
        pros::c::delay(300); //wait for a bit to let the cascade move
        chassis.tank(127, 127); //move robot forward
        pros::c::delay(190); //wait until the robot gets to the goal
        chassis.tank(0, 0); //stop robot
        pros::c::delay(100); //wait until the robot stabilizes
        cascadeMotors.move_absolute(400, 200); //lower the cascade so the pin is in the goal
        pros::c::delay(300); //wait until it is low enough
        RatchetClaw.move_voltage(-12000); //open the claw
        pros::c::delay(200); //wait for the pin to settle into the goal
        chassis.moveToPoint(11.08, -5.97, 1000, {.forwards = false}); //back the robot out
        RatchetClaw.set_brake_mode(pros::MotorBrake::coast); //set claw brake mode to coast to let it close
        RatchetClaw.brake();  //close the claw
        cascadeMotors.move_absolute(0, 200); // bring cascade to the bottom
        chassis.turnToHeading(39.21, 500, {}, false); // align itself with the toggle. wait until the turn is over before continuing
        chassis.tank(-80, -80); //move robot backwards to toggle
        pros::c::delay(400); //wait until the toggle has actually hit
        chassis.tank(127, 127); //move robot forward to reset the toggle mechanizm
        pros::c::delay(130); //wait until the robot has cleared the toggle
        chassis.tank(0, 0); //stop the robot
        chassis.tank(-80, -80); //move robot backwards to toggle
        pros::c::delay(400); //wait until the toggle has actually hit
        chassis.tank(0, 0); //stop the robot
        RatchetClaw.move_voltage(-12000); //open claw
        chassis.moveToPose(15.68, 30.35, -5.36, 2000, {}, false); // go to the upper yellow pin, wait until there
        RatchetClaw.move_voltage(12000); //intake claw
        pros::c::delay(200); //wait for the claw to close
        cascadeMotors.move_absolute(2000, 200); //move cascade high enough to score in tall goal
        chassis.turnToHeading(160, 1000, {}, false); // align itself with the toggle. wait until the turn is over before continuing
        RatchetClaw.set_brake_mode(pros::MotorBrake::hold); //set claw brake mode to hold to keep the pin in
        RatchetClaw.brake();  //stop the claw
        chassis.moveToPose(33.5, -5.84, 162.9, 1300, {}, false); // go to the upper yellow pin, wait until there
        cascadeMotors.move_absolute(1000, 200); //move cascade down so the cup is around the pin
        pros::c::delay(100); // wait until the cup is on the pin
        RatchetClaw.move_voltage(-12000); //open the claw
        pros::c::delay(100); //wait for the pin to settle into the goal
        RatchetClaw.set_brake_mode(pros::MotorBrake::coast); //set claw brake mode to coast to let it close
        RatchetClaw.brake();  //close the claw
        chassis.moveToPoint(19.89, 40.77, 5000, {.forwards = false}); //back the robot out
        pros::c::delay(100); //wait a bit to clear the pin and cup
        cascadeMotors.move_absolute(0, 200); //lower the cascade
        chassis.turnToHeading(260.27, 1000); // point towards second pin
        // copied from previous code
        RatchetClaw.move_voltage(-12000); //open claw
        chassis.moveToPose(-13.25, 37.61, 270.56, 1000, {}, false); // go to the lower yellow pin, wait until there
        RatchetClaw.move_voltage(12000); //intake claw
        pros::c::delay(200); //wait for the claw to close
        RatchetClaw.set_brake_mode(pros::MotorBrake::hold); //set claw brake mode to hold to keep the pin in
        RatchetClaw.brake();  //stop the claw
        cascadeMotors.move_absolute(2000, 200); // lift the claw high enough to score the cup
        pros::c::delay(500);
        chassis.moveToPoint(-6.39, 23.07, 1000, {}, false); //move to the goal, wait until there
        pros::c::delay(200);
        cascadeMotors.move_absolute(0, 200); // place the cup on the goal
        pros::c::delay(300);
        RatchetClaw.move_voltage(-12000); //open claw
        chassis.tank(-80, -80); //move robot backwards to distance from goal
        pros::c::delay(300);
        chassis.tank(0, 0); //move robot backwards to distance from goal
        RatchetClaw.set_brake_mode(pros::MotorBrake::coast); //set claw brake mode to coast to let it close
        RatchetClaw.brake();  //close the claw
    } 
void VexLeft() {
        cascadeMotors.tare_position_all();
        cascadeMotors.move_absolute(1000, 200); //move cascade high enough to score in short goal
        pros::c::delay(300); //wait for a bit to let the cascade move
        chassis.tank(127, 127); //move robot forward
        pros::c::delay(190); //wait until the robot gets to the goal
        chassis.tank(0, 0); //stop robot
        pros::c::delay(100); //wait until the robot stabilizes
        cascadeMotors.move_absolute(400, 200); //lower the cascade so the pin is in the goal
        pros::c::delay(300); //wait until it is low enough
        RatchetClaw.move_voltage(-12000); //open the claw
        pros::c::delay(200); //wait for the pin to settle into the goal
        chassis.moveToPoint(-11.08, -5.97, 1000, {.forwards = false}); //back the robot out
        RatchetClaw.set_brake_mode(pros::MotorBrake::coast); //set claw brake mode to coast to let it close
        RatchetClaw.brake();  //close the claw
        cascadeMotors.move_absolute(0, 200); // bring cascade to the bottom
        chassis.turnToHeading(-39.21, 500, {}, false); // align itself with the toggle. wait until the turn is over before continuing
        chassis.tank(-80, -80); //move robot backwards to toggle
        pros::c::delay(400); //wait until the toggle has actually hit
        chassis.tank(127, 127); //move robot forward to reset the toggle mechanizm
        pros::c::delay(150); //wait until the robot has cleared the toggle
        chassis.tank(0, 0); //stop the robot
        pros::c::delay(100);
        chassis.tank(-80, -80); //move robot backwards to toggle
        pros::c::delay(500); //wait until the toggle has actually hit
        chassis.tank(0, 0); //stop the robot
        RatchetClaw.move_voltage(-12000); //open claw
        chassis.moveToPose(-15.42, 30.5, 5.50, 2000, {}, false); // go to the upper yellow pin, wait until there
        RatchetClaw.move_voltage(12000); //intake claw
        pros::c::delay(200); //wait for the claw to close
        cascadeMotors.move_absolute(2000, 200); //move cascade high enough to score in tall goal
        chassis.turnToHeading(-160, 1000, {}, false); // align itself with the toggle. wait until the turn is over before continuing
        RatchetClaw.set_brake_mode(pros::MotorBrake::hold); //set claw brake mode to hold to keep the pin in
        RatchetClaw.brake();  //stop the claw
        chassis.moveToPose(-34.36, -5.6, -156.29, 1500, {}, false); // go to the tall goal, wait until there
        cascadeMotors.move_absolute(1000, 200); //move cascade high enough to score in tall goal
        pros::c::delay(100); // wait until the cup is on the pin
        RatchetClaw.move_voltage(-12000); //open the claw
        pros::c::delay(100); //wait for the pin to settle into the goal
        RatchetClaw.set_brake_mode(pros::MotorBrake::coast); //set claw brake mode to coast to let it close
        RatchetClaw.brake();  //close the claw
        chassis.moveToPoint(-19.89, 40.77, 5000, {.forwards = false}); //back the robot out
        pros::c::delay(100); //wait a bit to clear the pin and cup
        cascadeMotors.move_absolute(0, 200); //lower the cascade
        chassis.turnToHeading(-260.27, 1000); // point towards second pin
        // copied from previous code
        RatchetClaw.move_voltage(-12000); //open claw
        chassis.moveToPose(11.87, 35.93, -270.11, 1000, {}, false); // go to the lower yellow pin, wait until there
        RatchetClaw.move_voltage(12000); //intake claw
        pros::c::delay(400); //wait for the claw to close
        RatchetClaw.set_brake_mode(pros::MotorBrake::hold); //set claw brake mode to hold to keep the pin in
        RatchetClaw.brake();  //stop the claw
        cascadeMotors.move_absolute(2000, 200); // lift the claw high enough to score the cup
        pros::c::delay(500);
        chassis.moveToPoint(6.39, 23.07, 1000, {}, false); //move to the goal, wait until there
        pros::c::delay(200);
        cascadeMotors.move_absolute(0, 200); // place the cup on the goal
        pros::c::delay(300);
        RatchetClaw.move_voltage(-12000); //open claw
        chassis.tank(-80, -80); //move robot backwards to distance from goal
        pros::c::delay(300);
        chassis.tank(0, 0); //move robot backwards to distance from goal
        RatchetClaw.set_brake_mode(pros::MotorBrake::coast); //set claw brake mode to coast to let it close
        RatchetClaw.brake();  //close the claw
    }
void VexSkills() {

    chassis.setPose(0,0,40);
    cascadeMotors.tare_position_all();
    cascadeMotors.move_absolute(1600, 200); //move cascade high enough to score in tall goal
    pros::c::delay(600); //wait for a bit to let the cascade move
    chassis.moveToPoint(6.231, 6.631, 1000, {.minSpeed = 80}, false); //go to medium goal, wait until done. We set the minimum speed to 80 so it continues after reaching the point and engages the aligner
    cascadeMotors.move_absolute(400, 200); //move cascade down so cup is in pin 
    pros::c::delay(300); // wait until the cup is on the pin      
    RatchetClaw.move_voltage(-12000); //open the claw
    pros::c::delay(100); //wait for the pin to settle into the goal
    RatchetClaw.set_brake_mode(pros::MotorBrake::coast); //set claw brake mode to coast to let it close
    RatchetClaw.brake();  //close the claw    
    chassis.moveToPoint(2.398, 3.217, 1000, {.minSpeed = 127}); //back out to clear medium goal, keep moving after you get there
    cascadeMotors.move_absolute(0, 200); //bring the cascade down
    chassis.swingToHeading(165, lemlib::DriveSide::LEFT, 1500, { .direction = lemlib::AngularDirection::CW_CLOCKWISE, .minSpeed = 127});
    chassis.moveToPoint(-24.869, 16.619, 2000, {.forwards = false, .minSpeed = 127}); //back the robot up even more 
    chassis.moveToPose(-24.653, 20.578, 180, 2000, {.forwards = false}, false); //align itself with the 
    RatchetClaw.move_voltage(12000); //intake claw
    chassis.moveToPose(-23, -2, 178.599, 2000, {}, false); //go to the matchloader
    chassis.setPose(-24, -0.751, 177.706); //reset tracking wheels with match loader.
    cascadeMotors.move_absolute(2200, 200); //move cascade high enough to score in mid goal with pin
    chassis.moveToPoint(-24.216, 12, 1000, {.forwards = false,}, false); //back out, wait to continue
    RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
    RatchetClaw.brake();
    chassis.turnToHeading(90, 2000); //turn to goal
    chassis.moveToPose(4, 12.855, 87.73, 2000, {}, false); //go to the mid goal
    cascadeMotors.move_absolute(1000, 200); //put the cup around the pin
    pros::c::delay(200);
    RatchetClaw.move_voltage(-12000); //open claw
    pros::c::delay(100);
    RatchetClaw.set_brake_mode(pros::MotorBrake::coast);
    RatchetClaw.brake();
    chassis.moveToPoint(-24.216, 13.27, 1000, {.forwards = false});
    cascadeMotors.move_absolute(0, 200);
    chassis.turnToHeading(180, 2000, {}, false);

    RatchetClaw.move_voltage(12000); //intake claw
    chassis.moveToPose(-24.392, -2, 178.599, 2000, {}, false); //go to the matchloader
    chassis.setPose(-24.504, -0.751, 177.706); //reset tracking wheels with match loader.
    cascadeMotors.move_absolute(3400, 200); //move cascade high enough to score in mid goal with pin
    chassis.moveToPoint(-24.216, 13.27, 1000, {.forwards = false,}, false); //back out, wait to continue
    RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
    RatchetClaw.brake();
    chassis.turnToHeading(90, 2000, {}, false); //turn to goal
    pros::c::delay(200); //wait for the elevator to go up 
    chassis.moveToPose(4, 12.855, 87.73, 2000, {}, false); //go to the mid goal
    cascadeMotors.move_absolute(2000, 200); //put the cup around the pin
    pros::c::delay(300);
    RatchetClaw.move_voltage(-12000); //open claw
    pros::c::delay(100);
    RatchetClaw.set_brake_mode(pros::MotorBrake::coast);
    RatchetClaw.brake();
    chassis.moveToPoint(-24.216, 13.27, 1000, {.forwards = false});
    cascadeMotors.move_absolute(0, 200);
    chassis.turnToHeading(180, 2000);

    RatchetClaw.move_voltage(12000); //intake claw
    chassis.moveToPose(-24.392, -2, 178.599, 2000, {}, false); //go to the matchloader
    chassis.setPose(-24.504, -0.751, 177.706); //reset tracking wheels with match loader.
    cascadeMotors.move_absolute(4500, 200); //move cascade high enough to score in mid goal with pin
    chassis.moveToPoint(-24.216, 13.27, 1000, {.forwards = false,}, false); //back out, wait to continue
    RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
    RatchetClaw.brake();
    chassis.turnToHeading(90, 1000, {}, false); //turn to goal
    pros::c::delay(700); //wait for the elevator to go up 
    chassis.moveToPose(4, 12.855, 87.73, 2000, {}, false); //go to the mid goal
    cascadeMotors.move_absolute(3400, 200); //put the cup around the pin
    pros::c::delay(300);
    RatchetClaw.move_voltage(-12000); //open claw
    pros::c::delay(100);
    RatchetClaw.set_brake_mode(pros::MotorBrake::coast);
    RatchetClaw.brake();
    chassis.moveToPoint(-24.216, 13.27, 1000, {.forwards = false});
    cascadeMotors.move_absolute(0, 200);
    chassis.turnToHeading(180, 2000);

    RatchetClaw.move_voltage(12000); //intake claw
    chassis.moveToPose(-24.392, -2, 178.599, 2000, {}, false); //go to the matchloader
    pros::c::delay(100);
    chassis.setPose(-24.504, -0.751, 177.706); //reset tracking wheels with match loader.
    cascadeMotors.move_absolute(1600, 200); //move cascade high enough to score in mid goal with pin
    chassis.moveToPoint(-24.216, 13.27, 1000, {.forwards = false,}, false); //back out, wait to continue
    

    chassis.turnToHeading(70, 1000, {}, false);
    RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
    RatchetClaw.brake();
    chassis.moveToPose(32, 29, 90, 2000);
    chassis.turnToHeading(0, 1000, {}, false);
    chassis.tank(-100, -100);
    pros::c::delay(800);
    chassis.tank(0, 0);
    pros::c::delay(100);
    chassis.tank(-80, -80);
    pros::c::delay(300);
    chassis.tank(0, 0);
    pros::c::delay(100);
    chassis.tank(0, 0);
    pros::c::delay(100);
    chassis.tank(127,127);
    pros::c::delay(200);
    chassis.tank(0,0);
    pros::c::delay(500);
    chassis.tank(-80,-80);
    pros::c::delay(800);
    chassis.tank(0,0); 
}
 
void initialize() {
/**
 * Runs initialization code. This occurs as soon as the program is started.
 */

	// changes the 5.5 watt motors from blue cartiges to green cartiges in the code. 
	// I had to do this because you can only make motor groups one cartidge, 
	// but you can change the cartridge of specific motors afterwards.
    pros::Motor(13).set_gearing(pros::MotorGears::green);
	pros::Motor(18).set_gearing(pros::MotorGears::green);

    //reverse the horizontal sensor

	pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // sets the cascade stopping mode to hold, which holds the cascade at the position it is in when stopped
    pros::Motor(1).set_brake_mode(pros::MotorBrake::hold);
    pros::Motor(10).set_brake_mode(pros::MotorBrake::hold);
    // reset pose
    chassis.setPose(0,0,0);
    pros::c::delay(1000);
     // thread to for brain screen and position logging
     pros::Task screenTask([&]() {
         while (true) {
             // print robot location to the brain screen
             pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
             pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
             pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            pros::lcd::print(3, "X: %f", horizontal_sensor.getDistanceTraveled()); // x
            pros::lcd::print(4, "Temp 1: %f", pros::Motor(1).get_temperature()); 
            pros::lcd::print(5, "Temp 10: %f", pros::Motor(10).get_temperature()); 
            pros::lcd::print(6, "Temp 17: %f", pros::Motor(17).get_temperature()); 
             // log position telemetry
             lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
             
            if (LevelPreset != lastPrintedPreset) { //only update when the level preset changes
                if (LevelPreset == -1) {
                controller.print(0, 0, "Manual Elevator  ");
                }
                else {
                controller.print(0, 0, "Preset Level: %d   ", LevelPreset);
                }
                lastPrintedPreset = LevelPreset; //set the last printed preset to the preset that was just printed
            }
             // delay to save resources
             pros::delay(50);
        }
     });
}
void autonomous() {
/**
 * Runs during auto
 */
    VexSkills();
}
void opcontrol() {



    /**
 * Runs in driver control
 */
// 1. Kill any active LemLib chassis movements
    chassis.cancelAllMotions();
    chassis.tank(0, 0);

    // 2. Override leftover move_absolute / move_relative commands
    cascadeMotors.move_velocity(0); // or cascadeMotors.brake();
    RatchetClaw.move_velocity(0);   // or RatchetClaw.brake();
    // loop to continuously update motors
    while (true) {
        
        #pragma region "elevator reset and joysticks"
        //resets elevator position in the code when down
        if (bumper.get_value() == 1) {
            cascadeMotors.tare_position_all();
        }
        if (bumper.get_new_press()){
            LevelPreset = 0; //make the level preset 0 if it goes down to the bottom. New press still lets L1 and L2 change the varible value if the cascade is just sitting on the bumper switch.
            }
        // joystick movement
        // get joystick positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // move the chassis with arcade drive
        chassis.arcade(leftY, rightX);

       
        #pragma region "Macro 1"
        // when a is pressed: Macro 1
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)){
            //its a task so it doesnt stop the whole loop
            pros::Task homeElevator([&]() {
                cascadeMotors.move_voltage(-12000); //make the elevator go down
                LevelPreset = -1; //make the level preset -1 to put Macro 3 into manual mode
                while (bumper.get_value() == 0) {
                    pros::c::delay(10);
                    if ( controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1) or
                         controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2) or
                         controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) or
                         controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) or
                         controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) or
                         controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)){ //if any interfering buttors are pressed, it stops the task
                        return;
                    }}
                cascadeMotors.brake(); //after the bumper switch is pressed, stop the elevator
        
            });
        }
        
        #pragma region "Macro 2"
        // Macro 2
        // if L1 is pressed, spin the motor in the positive direction (intakes the claw)
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1 )){
            pros::Task intakeMacro([&]() { // make a task so it doesnt stop the whole code
                RatchetClaw.move_voltage(12000); //spin the claw inward
                cascadeMotors.move_voltage(-12000); //make the elevator go down
                LevelPreset = -1; //make the level preset -1 to put Macro 3 into manual mode
                while (bumper.get_value() == 0) {
                    pros::c::delay(10);
                    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) or 
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                           RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
                           RatchetClaw.brake();
                           return;
                        }
                    // if a button that interferes with the claw is pressed, stop the elevator but let the claw code from the interfering task take over
                   if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
                       cascadeMotors.brake();
                       return;
                        }
                    // if a button that interferes with both is pressed, let interfering task take over both
                    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                     return;
                    }
                }
                cascadeMotors.brake(); //stop the cascade after it reaches the bottom
                pros::c::delay(200); //wait to skip current spike when starting
                while (RatchetClaw.get_current_draw() < 800) { //wait until the current goes over 800
                   pros::c::delay(10);
                   // if a button that interferes with the elevator is pressed, stop the claw but let the elevator code from the interfering task take over
                   if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) or 
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                           RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
                           RatchetClaw.brake();
                           return;
                        }
                    // if a button that interferes with the claw is pressed, stop the elevator but let the claw code from the interfering task take over
                   if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
                       cascadeMotors.brake();
                       return;
                        }
                    // if a button that interferes with both is pressed, let interfering task take over both
                    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                     return;
                    }
                }
                pros::c::delay(800); // wait a bit so the pin and cup are fully in the claw
                RatchetClaw.set_brake_mode(pros::MotorBrake::hold); 
                RatchetClaw.brake(); // stop the claw
                cascadeMotors.move_absolute(360, 200); // go up a bit so the pin doesnt slide or get caught on the ground
            });
        }

        #pragma region "Macro 3"
        // Macro 3
        //when r1 is pressed
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) { 
            if (0 <= LevelPreset and LevelPreset <= 4) { //check if the number is between 0 and 4, this way it never goes over 5
            LevelPreset = LevelPreset+1; //increase number by 1
            }
            else if (LevelPreset == -1) {
                if (pros::Motor(1).get_position() < 1517) {
                    LevelPreset = 1;
                }
                else if (pros::Motor(1).get_position() < 2700) {
                    LevelPreset = 2;
                }
                else if (pros::Motor(1).get_position() < 3823) {
                    LevelPreset = 3;
                }
                else if (pros::Motor(1).get_position() < 4939) {
                    LevelPreset = 4;
                }
                else {
                    LevelPreset = 5;
                }
            }
           //move the cascade to the specific height based on the level preset 
           if (LevelPreset == 0) cascadeMotors.move_absolute(0, 200);
           else if (LevelPreset == 1) cascadeMotors.move_absolute(1517, 200);
           else if (LevelPreset == 2) cascadeMotors.move_absolute(2700, 200);
           else if (LevelPreset == 3) cascadeMotors.move_absolute(3823, 200);
           else if (LevelPreset == 4) cascadeMotors.move_absolute(4939, 200);
           else if (LevelPreset == 5) cascadeMotors.move_absolute(5500, 200); 
        }
        //when r2 is pressed
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
            if (1 <= LevelPreset and LevelPreset <= 5) { //check if the number is between 1 and 5, this way it never goes under 0
            LevelPreset = LevelPreset-1; //decrease number by 1
            }
            else if (LevelPreset == -1) {
                if (pros::Motor(1).get_position() > 4939) {
                    LevelPreset = 4;
                }
                else if (pros::Motor(1).get_position() > 3823) {
                    LevelPreset = 3;
                }
                else if (pros::Motor(1).get_position() > 2700) {
                    LevelPreset = 2;
                }
                else if (pros::Motor(1).get_position() > 1517) {
                    LevelPreset = 1;
                }
                else{
                    LevelPreset = 0;
                }
            }
           //move the cascade to the specific height based on the level preset 
           if (LevelPreset == 0) cascadeMotors.move_absolute(0, 200);
           else if (LevelPreset == 1) cascadeMotors.move_absolute(1517, 200);
           else if (LevelPreset == 2) cascadeMotors.move_absolute(2700, 200);
           else if (LevelPreset == 3) cascadeMotors.move_absolute(3823, 200);
           else if (LevelPreset == 4) cascadeMotors.move_absolute(4939, 200);
           else if (LevelPreset == 5) cascadeMotors.move_absolute(5500, 200); 
        }
        
        #pragma region "Macro 4"
        // Macro 4
        // if L2 is pressed
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2 )){
            //its a task so it doesnt stop the whole loop
            pros::Task ReleaseAndGoDown([&]() {
                RatchetClaw.move_voltage(-12000); //open the claw
                pros::c::delay(200); //wait for the pin to come out
                cascadeMotors.move_voltage(-12000); //make the elevator go down
                LevelPreset = -1; //make the level preset -1 to put Macro 3 into manual mode
                while (bumper.get_value() == 0) {
                    pros::c::delay(10);
                    // if a button that interferes with the elevator is pressed, stop the claw but let the elevator code from the interfering task take over
                   if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) or 
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                           RatchetClaw.set_brake_mode(pros::MotorBrake::coast);
                           RatchetClaw.brake();
                           return;
                        }
                    // if a button that interferes with the claw is pressed, stop the elevator but let the claw code from the interfering task take over
                   if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN) or
                       controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
                       cascadeMotors.brake();
                       return;
                        }
                    // if a button that interferes with both is pressed, let interfering task take over both
                    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
                     return;
                    }}
                cascadeMotors.brake(); //after the bumper switch is pressed, stop the elevator
                RatchetClaw.set_brake_mode(pros::MotorBrake::coast);
                RatchetClaw.brake();
        
            });
        }
        
        #pragma region "Macro 5"
        // Macro 5 and manual cascade movement
        // If statement for when the Y button is pressed
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            if (pros::Motor(1).get_position() > 5500) { //if the position is over 5500 (thats when it hits the upper hardstop)
                cascadeMotors.brake(); // stop the motors from going up. This way, it doesnt waste motor power
            }
            else {
                cascadeMotors.move_voltage(12000); // spin the cascade forward at maximum voltage
                LevelPreset = -1; //make the level preset -1 to put Macro 3 into manual mode
            }
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) { // if B is pressed
            if (bumper.get_value() == 1) { //if the elevator is on the bumper switch
            cascadeMotors.brake(); // stop the elevator from going down
            }
            else { //if its not on the bumper switch
            cascadeMotors.move_voltage(-12000); // spin the cascade backwards at maximum voltage
                LevelPreset = -1; //make the level preset -1 to put Macro 3 into manual mode
            }
        }
        if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_Y) or controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_B)) {
            cascadeMotors.brake();
        }
        
        #pragma region "Manual Claw Movement"
        //manual claw movement:
        // if down Arrow is pressed, spin the motor in the positive direction (intakes the claw)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
           // check if the other button is held down or not
          if (!controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
              RatchetClaw.move_voltage(12000);
          }
        }
        // when down Arrow is released, brake the claw
        if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_DOWN)) {
           RatchetClaw.set_brake_mode(pros::MotorBrake::hold);
           RatchetClaw.brake();
        }

        // if right Arrow is pressed, spin the motor in the negative direction (opens the claw)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
           RatchetClaw.move_voltage(-12000);
        }
        // when right Arrow is released, let the claw coast close
        if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
           RatchetClaw.set_brake_mode(pros::MotorBrake::coast);
          RatchetClaw.brake();
        }
        
        // delay to save resources
        pros::delay(10);
 }
    }
