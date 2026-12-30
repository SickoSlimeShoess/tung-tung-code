#include "auton_paths.cpp"
#include "main.h"

void initialize() {
/**
 * Runs initialization code. This occurs as soon as the program is started.
 */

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
    pros::c::delay(1000);
     // thread to for brain screen and position logging
     pros::Task screenTask([&]() {
         while (true) {
             // print robot location to the brain screen
             pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
             pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
             pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
             pros::lcd::print(3, "1: %f", pros::Motor(1).get_position()); // cascade location
             pros::lcd::print(4, "1: %f", pros::Motor(1).get_temperature());
             pros::lcd::print(5, "10: %f", pros::Motor(10).get_temperature());
             pros::lcd::print(6, "17: %f", pros::Motor(17).get_temperature());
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
    VexLeft();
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
