#include "main.h"
#include "lemlib/api.hpp"
#include "pros/llemu.hpp"
#include <cmath>
// some like config stuff that will be useful trust
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup
    left_mg({-8, -7},
            pros::MotorGearset::blue); // Left: port 8 reversed, port 7 normal
pros::MotorGroup right_mg(
    {9, 10},
    pros::MotorGearset::blue); // Right: port 9 normal, port 10 reversed
lemlib::Drivetrain drivetrain(&left_mg, &right_mg, 13.5,
                              lemlib::Omniwheel::NEW_325, 100, 2);
pros::Imu imu(11);
pros::Rotation vertical_rotation_sensor(5);
pros::Rotation horizontal_rotation_sensor(6);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_rotation_sensor, lemlib::Omniwheel::NEW_2,
                                     -0.5);
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rotation_sensor, lemlib::Omniwheel::NEW_2,
                                     0);
lemlib::OdomSensors sensors(&vertical_tracking_wheel, nullptr, &horizontal_tracking_wheel, nullptr, &imu);
pros::Rotation ee_rotation_sensor(4); // the end effector needs the rotation sensor cause we need to see if it is 90 degrees or not
// lateral PID controller
lemlib::ControllerSettings
    lateral_controller(12,  // proportional gain (kP)
                       0.02,   // integral gain (kI)
                       25,   // derivative gain (kD)
                       3,   // anti windup
                       1,   // smfall error range, in inches
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in inches
                       500, // large error range timeout, in milliseconds
                       20   // maximum acceleration (slew)
    );

// angular motion controller 
lemlib::ControllerSettings
    angular_controller(2,   // proportional gain (kP)
                       0,   // integral gain (kI)
                       10,  // derivative gain (kD)
                       3,   // anti windup
                       1,   // small error range, in degrees
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in degrees
                       500, // large error range timeout, in milliseconds
                       0    // maximum acceleration (slew)
    );

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve
    throttle_curve(3,    // joystick deadband out of 127
                   10,   // minimum output where drivetrain will move out of 127
                   1.019 // expo curve gain
    );

// input curve for steer input during driver control
lemlib::ExpoDriveCurve
    steer_curve(3,    // joystick deadband out of 127
                10,   // minimum output where drivetrain will move out of 127
                1.019 // expo curve gain
    );

// create the chassis
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller,
                        sensors, &throttle_curve, &steer_curve);

pros::Distance left_distance_sensor();
pros::Distance top_distance_sensor(); 
// these 2 variables are distance sensor (we don't have 4 :( )
// rotational center of the robot, which is where we set pose
// the pneuneuneumatics
// none thus far
// none for the nationals bot
// the motors for cascade and intake
pros::Motor cascade_motor(15);  // motor for cascade
pros::Motor cascade_motor2(12); // motor for cascade
pros::Motor intake_motor(2);    // motor for intake (and for toggle)
pros::Motor claw_motor(1); // motor for claw
pros::Motor ee_motor(3); // motor for end effector
/**
 * A callback function for LLEMU's right and left button.
 * It is for changing the autonomous section
 */
int autonomous_selector = 0;
int cone_height = 100; // currently a dummy value, change with test
void on_right_button() {
  autonomous_selector++;
  if (autonomous_selector > 3) {
    autonomous_selector = 0;
  }
}

void on_left_button() {
  autonomous_selector--;
  if (autonomous_selector < 0) {
    autonomous_selector = 3;
  }
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */

void initialize() {
  pros::lcd::initialize();                     // initialize brain screen
  chassis.calibrate();                         // calibrate sensors
  pros::lcd::register_btn0_cb(on_left_button); // register left button callback
  pros::lcd::register_btn2_cb(
      on_right_button);              // register right button callback
  cascade_motor2.set_reversed(true); // reverse cascade motor 2
  cascade_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade_motor2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  cascade_motor.tare_position(); // reset cascade motor position
  cascade_motor2.tare_position(); // reset cascade motor 2 position

  intake_motor.set_gearing(pros::MotorGearset::blue);    // set intake

  cascade_motor.set_gearing(pros::MotorGearset::green);  // set cascade
  cascade_motor2.set_gearing(pros::MotorGearset::green); // set cascade

  claw_motor.set_gearing(pros::MotorGearset::green);  // set claw
  ee_motor.set_gearing(pros::MotorGearset::green); // set end effector
  ee_motor.set_reversed(true);
  ee_rotation_sensor.reset_position(); // reset the ee rotation sensor

  chassis.setPose(0, 0, 0); // set the pose of the robot to 0, 0, 0
  // the default rate is 50. however, if you need to change the rate, you
  // can do the following.
  // lemlib::bufferedStdout().setRate(...);
  // If you use bluetooth or a wired connection, you will want to have a rate of
  // 10ms

  // for more information on how the formatting for the loggers
  // works, refer to the fmtlib docs

  // thread to for brain screen and position logging
  pros::Task screenTask([&]() {
      while (true) {
          // print robot location to the brain screen
          pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
          pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
          pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); //
          pros::delay(500);
      }
  });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() { pros::lcd::set_text(0, "DISABLED: motor output off"); }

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
  pros::lcd::set_text(0, "AUTONOMOUS running");
  if (autonomous_selector == 0) {
    // run autonomous code when team goal is left
    /*
    game plan
    step 1: change toggle
    step 2: go to team goal, score the preload
    step 3: you know the cones that are stood up, on the line? go get them, score them on the team goal
    step 4: there's two cones on the line, score the other one
    step 5: go to the cone thats with 2 empty pins, get that one, score it on the team goal
    done ! ! !
    */

    //end effector should go more down to intake standing pins, will add that later

    intake_motor.move_relative(100,100); // change toggle (i have no clue if this will work :sob:)

    chassis.moveToPoint(0,23,100);
    chassis.waitUntilDone();
    chassis.turnToHeading(-90,100);
    chassis.waitUntilDone();
    ee_motor.move_relative(90,100); // open claw
    chassis.arcade(127,0);
    pros::delay(1000);
    chassis.arcade(0,0);
    if(std::abs(ee_rotation_sensor.get_position() - 90) > 3) {
      ee_motor.move_relative(90-ee_rotation_sensor.get_position(),100);
    }
    claw_motor.move(-127); // move to goal
    pros::delay(300);

    if(std::abs(chassis.getPose().x + 14.86) > 0.5){
      chassis.setPose(-14.86,23,-90);
    }

    chassis.moveToPoint(-5,23,100); // move back
    chassis.waitUntilDone();
    // add function in which end effector goes down to height of standing pins
    chassis.turnToPoint(-23.54,46.66,1000); // turn to cone
    chassis.waitUntilDone();
    chassis.moveToPoint(-20,43,1000);
    chassis.waitUntilDone();
    claw_motor.move(127); // intake cone
    pros::delay(300);
    chassis.moveToPoint(-23.54,46.66,1000); // move to cone location (after intaking cone)
    chassis.waitUntilDone();
    cascade_motor.move_relative(cone_height,100); // move cascade up to score cone
    cascade_motor2.move_relative(cone_height,100); // move cascade up to score cone
    chassis.turnToHeading(-180,1000); // turn to goal
    chassis.waitUntilDone();
    chassis.arcade(127,0);
    pros::delay(1000);
    chassis.arcade(0,0);
    claw_motor.move(-127); // move to goal
    pros::delay(300);
    if(std::abs(chassis.getPose().y + 31.5) > 0.5){
      chassis.setPose(-23.54,31.5,-180);
    }

    chassis.moveToPoint(-23.54,40,100); // move back
    chassis.waitUntilDone();
    // add function in which end effector goes down to height of standing pins
    chassis.turnToPoint(-47.1,23.11,1000); // turn to cone
    chassis.waitUntilDone();
    chassis.moveToPoint(-43.6,26.6,1000);
    chassis.waitUntilDone();
    claw_motor.move(127); // intake cone
    pros::delay(300);
    chassis.moveToPoint(-47.1,23.11,1000); // move to cone location (after intaking cone)
    chassis.waitUntilDone();
    cascade_motor.move_relative(cone_height*2,100); // move cascade up to score cone
    cascade_motor2.move_relative(cone_height*2,100); // move cascade up to score cone
    chassis.turnToHeading(90,1000); // turn to goal
    chassis.waitUntilDone();
    chassis.arcade(127,0);
    pros::delay(1000);
    chassis.arcade(0,0);
    claw_motor.move(-127); // move to goal
    pros::delay(300);
    if(std::abs(chassis.getPose().x + 31.84) > 0.5){
      chassis.setPose(-31.84,23.11,90);
    }

    chassis.moveToPoint(-45,23.11,1000); // move back
    chassis.waitUntilDone();
    // add function in which end effector goes down to height of standing pins
    chassis.moveToPose(-23.54,8.3,180,1000);
    chassis.waitUntilDone();
    claw_motor.move(127);
    pros::delay(300);
    cascade_motor.move_relative(cone_height*1.5,100); // move cascade up to score cone
    cascade_motor2.move_relative(cone_height*1.5,100); // move cascade up to score cone
    chassis.moveToPose(15.5,23.11,90,1000);
    chassis.waitUntilDone();
    claw_motor.move(-127); // score
    pros::delay(300);
    if(std::abs(chassis.getPose().x - 15.45) > 0.5){
      chassis.setPose(15.45,23.11,90);
    }

    
  } 
  else if (autonomous_selector == 1) {
    // run autonomous code when team goal is right
  } 
  else if (autonomous_selector == 2) {
    // run autonomous skills code
  } 
  else {
    // run manual skills code
    // uh why would you do anything in here its manual are we serious rn
  }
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
void opcontrol() {
  // Autonomous can leave asynchronous LemLib motions queued.
  chassis.cancelAllMotions();
  chassis.arcade(0, 0);

  const std::uint32_t driver_start = pros::millis();
  int screen_ticks = 0;
  while (true) {
    // Split arcade: left stick forward/backward, right stick steering.
    const int throttle = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    const int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    chassis.arcade(throttle, turn);


    // Hold R2 to intake; hold L2 to outtake.
    int intake_power = 0;
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      intake_power = 127;
    } 
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      intake_power = -127;
    }
    if (intake_power == 0) {
      intake_motor.brake();
    } 
    else {
      intake_motor.move(intake_power);
    } // intake also for toggle (toggle might not work counterclockwise though)

    //R1 to move up, L1 to move down
    int cascade_power = 0;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
      cascade_power++;
    } 
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
      cascade_power--;
    }
    if (cascade_power <= 0) {
      cascade_power = 0; // too small -> might move too low
    } 
    else if (cascade_power >= 6){
      cascade_power = 5; // too large -> might move too high (max 5 cones we can't stack more)
    }
    cascade_motor.move_absolute(cascade_power*cone_height, 100);
    cascade_motor2.move_absolute(cascade_power*cone_height, 100);


    int claw_power = 0;
    if(master.get_digital(pros::E_CONTROLLER_DIGITAL_X)){
      claw_power = 127;
    } 
    else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
      claw_power = -127;
    }
    if(claw_power == 0) {
      claw_motor.brake();
    } else {
      claw_motor.move(claw_power);
    }

    int ee_power = 0;
    if(master.get_digital(pros::E_CONTROLLER_DIGITAL_A)){
      ee_power = 127;
    } else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)){
      ee_power = -127;
    }
    if(ee_power == 0) {
      ee_motor.brake();
    } else {
      ee_motor.move(ee_power);
    }
    // Show that driver control is running and receiving joystick values.
    if (screen_ticks == 0) {
      pros::lcd::print(0, "Driver: controller %s",
                       master.is_connected() ? "connected" : "disconnected");
      pros::lcd::print(1, "LY: %4d RX: %4d", throttle, turn);
      pros::lcd::print(
          2, "Driver running: %lld s", (pros::millis() - driver_start));
    }
    screen_ticks = (screen_ticks + 1) % 10;
    pros::delay(20);
  }
}

/*
 * This is the tracking algorithm that tracks the robot
 * its basically odomentry
 * This should be used in conjunction with every autonomous and driver control
 * place basically speaking, you need multiple threads (yay.)
 */
// void tracking(){
//     //i don't think we need this
// }
