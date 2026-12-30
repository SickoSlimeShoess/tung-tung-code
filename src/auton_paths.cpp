#include "hardware.cpp"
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
        cascadeMotors.move_absolute(1000, 200); //move cascade high enough to score in tall goal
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
    
    }