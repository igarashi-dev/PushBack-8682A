#include "main.h"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/device.hpp"
#include "pros/distance.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.h"
#include "pros/rtos.hpp"
#include "pros/vision.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <optional>
#include <sys/_intsup.h>

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({-10, 18, -19},
                            pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({12, -11, 1}, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)

pros::MotorGroup fintakeMotors({21},pros::MotorGearset::blue);

pros::Rotation rotation(15);

pros::Motor m(-13, pros::MotorGearset::rpm_200); // Rotation motor on port 11, green gearset

pros::Motor m2(16,pros::MotorGears::rpm_200);
//pros::MotorGroup TopM({3},pros::MotorGearset::green);
pros::MotorGroup fourBarMotors({-13,16},pros::MotorGearset::rpm_200);


pros::adi::DigitalOut tMeck('H');

pros::adi::DigitalOut arm('G');

pros::adi::DigitalOut arm2('F');

pros::Optical opticalSensor(7); // Optical sensor on port 12
// Inertial Sensor on port 10

pros::Imu imu(20);

pros::Distance leftRobot(3);


// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
pros::Rotation horizontalEnc(0);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(9);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, -3);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -.55);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              9.35, // 10 inch track width
                              lemlib::Omniwheel::NEW_275, // using new 4" omnis
                              450, // drivetrain rpm is 360
                              8 // horizontal drift is 2. If we had traction wheels, it would have been 8
);
//7.3, 6.75
// lateral motion controller
lemlib::ControllerSettings linearController(2.1, // proportional gain (kP)
                                            0.012, // integral gain (kI)
                                            3.1, // derivative gain (kD)
                                            0, // anti windup
                                            .5, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            1, // large error range, in inches
                                            550, // large error range timeout, in milliseconds
                                            25 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(1.2, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             6.7, // derivative gain (kD)
                                             0, // anti windup
                                             0.5, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             1, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             100 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            nullptr, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.01 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.01 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
 


void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate();
    rotation.reset();
    rotation.set_position(0);
     // calibrate sensors
  // initialize brain screen
   
    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs
double xValue=0.0;
double DistanceOffset=0.0;
double Distance=0.0;
    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            //xValue=((std::abs((leftRobot.get_distance()/25.4)*cos(std::abs(chassis.getPose().theta)))));
            //DistanceOffset= (std::abs(4.625*sin(std::abs(chassis.getPose().theta))));
            //Distance= xValue - DistanceOffset;
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            pros::lcd::print(3,"Angle: %d", rotation.get_position());
            pros::lcd::print(4,"Speed: %d", rotation.get_velocity());
            //pros::lcd::print(6,"Distance: %f",xValue );
            //controller.print(0,0,"Theta: %d", controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X));
            pros::lcd::print(5, "horizontal: %i", horizontalEnc.get_position());
            pros::lcd::print(6, "vertical: %i",verticalEnc.get_position());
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
ASSET(example_txt); // '.' replaced with "_" to make c++ happy
bool dC=false;
bool driftControllerRunning =false;

/*int driftController(){
         bool driftControllerRunning =true;

    double rV=0;
    double lV=0;
    while(dC==true){
     rV=rightMotors.get_voltage();
     lV=leftMotors.get_voltage();
     leftMotors.set_voltage_limit(rV-5000);
     pros::delay(10);

    }
  driftControllerRunning =false;
return 0;
}
void drift(bool dC) {
        pros::Task driftController(driftController);
    if (driftControllerRunning){
        driftController.remove(); // suspend the task if it is already running
        driftControllerRunning= false; // if the four bar lift is already running, do not start it again
    } // if the four bar lift is already running, do not start it again

}*/

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
 bool active;
  pros::Task redColorSort();
  bool isRedRuning;
  int color_sort_red1(){
    isRedRuning= true;
  while(true){
  if(opticalSensor.get_hue()>1&&opticalSensor.get_hue()<15){
   fintakeMotors.move(-127);
   pros::delay(1000);
   fintakeMotors.move(127);
    
  } 
}
   isRedRuning=false;
}
void RCL(){
 
    pros::Task redColorSort(color_sort_red1);
   

}
  pros::Task fourBarLiftTask();
 bool fourBarLiftRunning = false;
 double targetDeg = 0.0;
 double tol = 0.0; 
 double settleMs = 0.0; 
 int fourBarLiftfunction(){
fourBarLiftRunning = true;
 bool topGoal = false;
 bool middleGoal = false;

  const double kP   =.105;
  const double kD   = .38;
  const double kS   = 5.0;   
  const double maxV = 127.0; 
  const int    timeoutMs = 1500;
  
  m.set_brake_mode(pros::MotorBrake::hold); 
  m2.set_brake_mode(pros::MotorBrake::hold); 
  double prevErr = 0.0; 
  int stable = 0;
  int elapsed = 0; 
  int speedtime = 0;
  while (true) {
    double pos = rotation.get_position(); 
    double err = targetDeg - pos;
    double dErr = err-prevErr;
    double speed = rotation.get_velocity();
    prevErr = err;
   

    double out = kP * err+ kD * dErr; 
    if(speed<1050 && speedtime<=80)out*2;
   
    if (fabs(out) > 1.0) out += copysign(kS, out);
    if(err<1000){
        out= out * 0.5;
    }

    out = std::clamp(out, -maxV, maxV);

    m.move((int)std::round(out)); 
    m2.move((int)std::round(out)); 
     if (fabs(err) < tol) {
      stable += 10;
      if (stable >= settleMs) break;
    } else {
      stable = 0;
    }
    if (elapsed >= timeoutMs) break;
   

        pros::delay(10);
        elapsed+=10;
        speedtime+=10;
  }
  m.brake();
  m2.brake();
  fourBarLiftRunning = false;
    return 0;
}
void moveToAngleP(double target, double settle, double tols) {
        pros::Task fourBarLiftTask(fourBarLiftfunction);
targetDeg = target;
tol = tols;
settleMs = settle;
    if (fourBarLiftRunning==true){
        fourBarLiftTask.remove(); // suspend the task if it is already running
        fourBarLiftRunning= false; // if the four bar lift is already running, do not start it again
    } 

}
void topGoal(){
moveToAngleP(8800,75,55);
  
}
void downPos(){
         moveToAngleP(0,100,50);

}
void autonomous() {
        
        opticalSensor.set_led_pwm(100);
        
        //testing
        /*chassis.setPose(0,0,0);
        chassis.swingToHeading(90,DriveSide::LEFT,700,{.minSpeed=50,.earlyExitRange=0.5});        
        //chassis.turnToHeading(45, 700,{.minSpeed=30,.earlyExitRange=0.2});
        //chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        //chassis.moveToPose(0, 72,0, 3500,{.horizontalDrift=12,.minSpeed=80,.earlyExitRange=.5});
        //pros::delay(3000);
        //chassis.moveToPose(0, 10, 0, 3500,{.forwards=false,.horizontalDrift=8});*/

    //SAWP RED V2
    //
    //
    /*chassis.setPose(0,0,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(23.5, 29.25, 900,{.minSpeed=57,.earlyExitRange=1});
    chassis.turnToHeading(315, 600);
    chassis.moveToPoint(7, 34, 900,{.minSpeed=40,.earlyExitRange=1});
    fintakeMotors.move(60);
    pros::delay(200);
    moveToAngleP(920,75,55);
    pros::delay(550);
    fintakeMotors.move(-65);
    pros::delay(575);
    fintakeMotors.move(127);
    pros::delay(150);
    chassis.moveToPoint(11, 35, 650,{.forwards=false,.minSpeed=80,.earlyExitRange=1});
    chassis.turnToPoint(-26, 25, 600,{.minSpeed=20,.earlyExitRange=0.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(200);
    moveToAngleP(0, 100, 30);
    chassis.moveToPoint(-19.3, 23, 1000,{.minSpeed=60,.earlyExitRange=0.75});
    chassis.moveToPoint(-32, 26, 1000,{.minSpeed=60,.earlyExitRange=0.75});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(500);
    chassis.turnToHeading(55, 650);
    fintakeMotors.move(60);
    chassis.moveToPoint(-18.5, 37.3, 900,{.minSpeed=50,.earlyExitRange=1});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(200);
    moveToAngleP(5800,75,55);
    pros::delay(450);
    fintakeMotors.move(-65);
    pros::delay(600);
    fintakeMotors.move(127);
    pros::delay(200);
    chassis.moveToPoint(-29, 6, 1400,{.forwards=false});
    pros::delay(300);
    moveToAngleP(0,100,50);
    moveToAngleP(0, 100, 30);
    chassis.turnToHeading(270, 600);
    chassis.moveToPose(-45.75, -9,200, 2000,{.horizontalDrift=12,.minSpeed=60,.earlyExitRange=.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(1000);
    tMeck.set_value(true);
    pros::delay(200);
    chassis.moveToPoint(chassis.getPose().x, -12, 550,{.maxSpeed=80,.minSpeed=37,.earlyExitRange=.5});
    chassis.moveToPoint(chassis.getPose().x, -15.3, 500,{.maxSpeed=26,.minSpeed=22});
    chassis.moveToPoint(chassis.getPose().x-6.5, 2, 900,{.forwards=false,.minSpeed=50,.earlyExitRange=1});
    pros::delay(600);
    tMeck.set_value(false);
     if(opticalSensor.get_hue()>130&&opticalSensor.get_hue()<220){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    chassis.turnToHeading(355, 625);
    pros::delay(500);
    moveToAngleP(8750,75,55);
    pros::delay(300);
    chassis.moveToPoint(chassis.getPose().x, 40, 10000,{.maxSpeed=45});
    pros::delay(525);
    fintakeMotors.move(-127);*/






    //SAWP BLUE V2
    //
    //
    /*chassis.setPose(0,0,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(23.5, 29.25, 900,{.minSpeed=57,.earlyExitRange=1});
    chassis.turnToHeading(315, 600);
    chassis.moveToPoint(7, 34.2, 900,{.minSpeed=40,.earlyExitRange=1});
    fintakeMotors.move(60);
    pros::delay(200);
    moveToAngleP(920,75,55);
    m2.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    m.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(550);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    fintakeMotors.move(-65);
    pros::delay(575);
    fintakeMotors.move(127);
    pros::delay(150);
    chassis.moveToPoint(11, 35, 650,{.forwards=false,.minSpeed=80,.earlyExitRange=1});
    chassis.turnToPoint(-26, 25, 600,{.minSpeed=20,.earlyExitRange=0.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(200);
    moveToAngleP(0, 100, 30);
    chassis.moveToPoint(-19.3, 23, 1000,{.minSpeed=60,.earlyExitRange=0.75});
    chassis.moveToPoint(-32, 26, 1000,{.minSpeed=60,.earlyExitRange=0.75});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(500);
    chassis.turnToHeading(55, 650);
    fintakeMotors.move(60);
    chassis.moveToPoint(-18.5, 37.85, 900,{.minSpeed=50,.earlyExitRange=1});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(200);
    moveToAngleP(5800,75,55);
    pros::delay(450);
    fintakeMotors.move(-65);
    pros::delay(700);
    fintakeMotors.move(127);
    chassis.moveToPoint(-25.5, 7, 1400,{.forwards=false});
    pros::delay(300);
    moveToAngleP(0,100,50);
    moveToAngleP(0, 100, 30);
    chassis.turnToHeading(270, 625);
    chassis.moveToPose(-44.45, -12,185, 2000,{.horizontalDrift=12,.minSpeed=60,.earlyExitRange=.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(1000);
    tMeck.set_value(true);
    pros::delay(300);
    chassis.moveToPoint(chassis.getPose().x, -15.6, 950,{.maxSpeed=35,.minSpeed=30});
    chassis.moveToPoint(chassis.getPose().x-3, 2, 900,{.forwards=false,.minSpeed=60,.earlyExitRange=1});
    pros::delay(600);
    tMeck.set_value(false);
     if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<40){
     fintakeMotors.move(-127);
     pros::delay(280);
     fintakeMotors.move(127);
    }
    chassis.turnToHeading(354, 675,{.direction=AngularDirection::CCW_COUNTERCLOCKWISE,.minSpeed=40});
    pros::delay(500);
    moveToAngleP(8750,75,55);
    pros::delay(300);
    chassis.moveToPoint(chassis.getPose().x-.5, 40, 10000,{.maxSpeed=45});
    pros::delay(575);
    fintakeMotors.move(-127);*/





    //SAWP RED
    //
    //
     /*fintakeMotors.set_voltage_limit(12000);
     chassis.setPose(0,0,270);
     fintakeMotors.move(127);
     chassis.moveToPoint(-29, 0, 900,{.minSpeed=85,.earlyExitRange=1});
     chassis.turnToHeading(183, 600);
     tMeck.set_value(true); 
     pros::delay(200);
     moveToAngleP(-200,90,30);
     pros::delay(200);
     chassis.moveToPoint(chassis.getPose().x+.5, -8, 1350,{.minSpeed=60,.earlyExitRange=1});
     pros::delay(300);
     moveToAngleP(-50,90,30);
     chassis.moveToPoint(chassis.getPose().x, -13.1, 750,{.maxSpeed=33,.minSpeed=27});
     pros::delay(750);
     chassis.moveToPoint(chassis.getPose().x-3.4, 2, 1000,{.forwards=false,.minSpeed=65,.earlyExitRange=1.25});
     pros::delay(200);
     fintakeMotors.move(127);
     tMeck.set_value(false);
     chassis.turnToHeading(358, 800,{.direction= AngularDirection::CCW_COUNTERCLOCKWISE,.maxSpeed=90});
     pros::delay(400);
     moveToAngleP(8675,75,55);
     moveToAngleP(8675,75,55);
     pros::delay(200);
     chassis.moveToPoint(chassis.getPose().x-0.5, 15, 600,{.maxSpeed=47,.minSpeed=40});
     chassis.moveToPoint(chassis.getPose().x, 38,800);
     pros::delay(200);
     fintakeMotors.move(-127);
     chassis.moveToPoint(chassis.getPose().x, 38, 1100,{.minSpeed=80});
     chassis.setPose(-42,24,0,{});
     chassis.moveToPoint(chassis.getPose().x, 6.25, 950,{.forwards=false,.minSpeed=65,.earlyExitRange=1});
     pros::delay(300);
     fintakeMotors.move(127);
     moveToAngleP(0, 80, 25);
     chassis.turnToHeading(45, 550,{.minSpeed=40,.earlyExitRange=1});
     pros::delay(300);
     fintakeMotors.move(127);
     chassis.moveToPoint(-15, 31, 1000,{.maxSpeed=60,.minSpeed=10,.earlyExitRange=1});
     chassis.moveToPoint(5, 54, 1200,{.maxSpeed=40,.minSpeed=25,.earlyExitRange=1.5});
     pros::delay(350);
     moveToAngleP(5600,75,55);
     pros::delay(550);
     fintakeMotors.move(-75);
     pros::delay(1025);
     chassis.moveToPoint(-18,38, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
     fintakeMotors.move(127);
     pros::delay(250);
     moveToAngleP(0,100,50);
     chassis.moveToPoint(20, 20, 850,{.minSpeed=60,.earlyExitRange=1});
     chassis.moveToPoint(26, 34,900,{.minSpeed=60,.earlyExitRange=1});
     chassis.turnToHeading(300, 700,{.minSpeed=30,.earlyExitRange=1});
     chassis.moveToPoint(7.5, 49, 800,{.minSpeed=40,.earlyExitRange=1});
     pros::delay(400);
     moveToAngleP(920,75,55);
     fintakeMotors.move(-45);*/
      //Local SAWP BLUE
      //Local SAWP BLUE
      //
    /*fintakeMotors.set_voltage_limit(12000);
     chassis.setPose(0,0,270);
     fintakeMotors.move(127);
     chassis.moveToPoint(-27.8, 0, 900,{.minSpeed=90,.earlyExitRange=1});
     chassis.turnToHeading(180, 600);
     tMeck.set_value(true); 
     chassis.moveToPoint(chassis.getPose().x-9.5, -6, 1400,{.minSpeed=50,.earlyExitRange=1});
     pros::delay(200);
     moveToAngleP(0,90,30);

     chassis.moveToPoint(chassis.getPose().x, -15, 925,{.maxSpeed=50,.minSpeed=36});
     pros::delay(600);
     chassis.moveToPoint(chassis.getPose().x-3.35, 1, 1000,{.forwards=false,.minSpeed=65,.earlyExitRange=1});
     fintakeMotors.move(127);
     pros::delay(200);
     tMeck.set_value(false);
     chassis.turnToHeading(359, 800,{.direction= AngularDirection::CCW_COUNTERCLOCKWISE,.maxSpeed=90});
     pros::delay(400);
     moveToAngleP(8600,75,55);
     moveToAngleP(8600,75,55);
     pros::delay(200);
     chassis.moveToPoint(chassis.getPose().x-0.5, 15, 600,{.maxSpeed=50,.minSpeed=40});
     chassis.moveToPoint(chassis.getPose().x, 38,800);
     pros::delay(200);
     fintakeMotors.move(-127);
     chassis.moveToPoint(chassis.getPose().x, 38, 1100,{.minSpeed=80});
     chassis.setPose(-42,24,0,{});
     chassis.moveToPoint(chassis.getPose().x, -2, 950,{.forwards=false,.minSpeed=65,.earlyExitRange=1});
     pros::delay(300);
     fintakeMotors.move(127);
     moveToAngleP(0, 100, 50);
     chassis.turnToHeading(45, 550,{.minSpeed=40,.earlyExitRange=1});
     pros::delay(300);
     fintakeMotors.move(127);
     chassis.moveToPoint(-16.2, 29, 1000,{.maxSpeed=80,.minSpeed=10,.earlyExitRange=1});
     chassis.moveToPoint(-3.6, 41.4, 850,{.minSpeed=40,.earlyExitRange=1.5});
     pros::delay(350);
     moveToAngleP(5600,75,55);
     pros::delay(450);
     fintakeMotors.move(-80);
     pros::delay(1050);
      chassis.moveToPoint(-18,38, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
     fintakeMotors.move(127);
     pros::delay(250);
     moveToAngleP(0,100,50);
     chassis.moveToPoint(20, 20, 850,{.minSpeed=60,.earlyExitRange=1});
     chassis.moveToPoint(26, 30,900,{.minSpeed=60,.earlyExitRange=1});
     chassis.turnToHeading(320, 700,{.minSpeed=20,.earlyExitRange=1});
     chassis.moveToPoint(6.9, 45.5, 800,{.minSpeed=40,.earlyExitRange=1});
     pros::delay(400);
     moveToAngleP(920,75,55);
     fintakeMotors.move(-55);*/




    //BLUE LEFT AUTO 6-LONG GOAL 3 HIGH MID GOAL
    //BLUE LEFT AUTO 6-LONG GOAL 3 HIGH MID GOAL
    //
    /*fintakeMotors.set_voltage_limit(12000);
    chassis.setPose(0,-3,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(0, 4, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.moveToPoint(-19.5, 29, 950,{.minSpeed=25,.earlyExitRange=1});
    chassis.turnToHeading(53, 550);
    fintakeMotors.move(60);
    chassis.moveToPoint(3.5, 36.8, 950,{.minSpeed=40,.earlyExitRange=1});
    pros::delay(200);
    moveToAngleP(5700,75,55);
    pros::delay(450);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    fintakeMotors.move(-70);
    pros::delay(775);
    fintakeMotors.move(127);
    pros::delay(250);
    chassis.moveToPoint(-18, 21, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(300);
    moveToAngleP(0,100,50);
    moveToAngleP(0,100,50);
    pros::delay(300);
    chassis.turnToHeading(345, 600);
    chassis.moveToPoint(-34.5, 39, 1000,{.minSpeed=30,.earlyExitRange=0.5});
    pros::delay(1050);
    chassis.moveToPoint(-13.5, 0, 1000,{.forwards=false,.minSpeed=70,.earlyExitRange=1});
    chassis.turnToHeading(270, 600);
    chassis.moveToPose(-29.5, -9,200, 2000,{.horizontalDrift=12,.minSpeed=60,.earlyExitRange=.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(1050);
    tMeck.set_value(true);
    chassis.turnToHeading(178, 550);
    pros::delay(200);
    moveToAngleP(-100, 75, 30);
    moveToAngleP(-100, 75, 30);
    pros::delay(200);
    chassis.moveToPoint(chassis.getPose().x+.4, -13, 900,{.maxSpeed=80,.minSpeed=50,.earlyExitRange=1});
    pros::delay(200);
    chassis.moveToPoint( chassis.getPose().x,-21, 730,{.maxSpeed=26,.minSpeed=20}); //750 FOR 3 BLOCKS ONLY
    chassis.moveToPoint(chassis.getPose().x-0.5, 1, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(475);
    fintakeMotors.move(60);
    tMeck.set_value(false);
    pros::delay(250);
    if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
     if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    chassis.turnToHeading(3, 650,{.direction=AngularDirection::CW_CLOCKWISE});
    pros::delay(200);
     if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    pros::delay(350);
     if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    moveToAngleP(8750,75,55);
    pros::delay(200);
    chassis.moveToPoint(chassis.getPose().x, 50, 1500,{.maxSpeed=40});
    pros::delay(600);
    fintakeMotors.move(-127);*/
   

   //Blue Right auto 6-long goal 3 low goal
   //
   //
    /*fintakeMotors.set_voltage_limit(12000);
    chassis.setPose(0,-3,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(0, 4.5, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.moveToPoint(18, 30, 950,{.minSpeed=25,.earlyExitRange=1});
    chassis.turnToHeading(307, 550);
    fintakeMotors.move(60);
    fintakeMotors.move(60);
    chassis.moveToPoint(-2.5, 36.8, 950,{.minSpeed=40,.earlyExitRange=1});
    pros::delay(200);
    moveToAngleP(750,75,55);
    pros::delay(450);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    fintakeMotors.move(-55);
    pros::delay(775);
    fintakeMotors.move(127);
    pros::delay(250);
    chassis.moveToPoint(18, 21, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(300);
    moveToAngleP(0,100,50);
    moveToAngleP(0,100,50);
    pros::delay(300);
    chassis.turnToHeading(15, 500);
    chassis.moveToPoint(34.25, 40.8, 1000,{.minSpeed=30,.earlyExitRange=0.5});
    pros::delay(1050);
    chassis.moveToPoint(13, 0, 1000,{.forwards=false,.minSpeed=70,.earlyExitRange=1});
    chassis.turnToHeading(90, 600);
    chassis.moveToPose(29.9, -9,160, 2000,{.horizontalDrift=12,.minSpeed=60,.earlyExitRange=.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(1050);
    tMeck.set_value(true);
    chassis.turnToHeading(180, 300,{.earlyExitRange=.5});
    pros::delay(100);
    moveToAngleP(0, 75, 30);
    moveToAngleP(0, 75, 30);
    moveToAngleP(0, 75, 30);

    pros::delay(100);
    chassis.moveToPoint(chassis.getPose().x, -14, 900,{.maxSpeed=80,.minSpeed=45,.earlyExitRange=1});
    pros::delay(200);
    chassis.moveToPoint( chassis.getPose().x,-19, 680,{.maxSpeed=26,.minSpeed=20}); //750 FOR 3 BLOCKS ONLY
    chassis.moveToPoint(chassis.getPose().x-.5, 1, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(475);
    fintakeMotors.move(60);
    tMeck.set_value(false);
    pros::delay(250);
    if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
     if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    chassis.turnToHeading(0, 650,{.direction=AngularDirection::CCW_COUNTERCLOCKWISE});
    pros::delay(200);
     if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    pros::delay(300);
     if(opticalSensor.get_hue()>0&&opticalSensor.get_hue()<55){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    moveToAngleP(8750,75,50);
    pros::delay(300);
    chassis.moveToPoint(chassis.getPose().x, 50, 1500,{.maxSpeed=40});
    pros::delay(600);
    fintakeMotors.move(-127);*/
   
//Red left 9 block mid goal
//
//
    /*fintakeMotors.set_voltage_limit(12000);
    chassis.setPose(0,-3,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(0, 5, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.moveToPoint(-19, 29, 950,{.minSpeed=25,.earlyExitRange=1});  
    chassis.moveToPoint(-33.15, 36.5, 1000,{.minSpeed=50,.earlyExitRange=0.55});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(1150);  
    fintakeMotors.move(30);
    chassis.moveToPoint(0, 10, 900,{.forwards=false,.minSpeed=85,.earlyExitRange=0.5});
    moveToAngleP(820,75,55);
    chassis.moveToPoint(36, 15, 900,{.forwards=false,.minSpeed=75,.earlyExitRange=0.5});
    chassis.turnToPoint(26, 36, 550);
    chassis.moveToPoint(22, 34, 1000,{.minSpeed=50,.earlyExitRange=0.4});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(400);
    moveToAngleP(820,75,55);
    pros::delay(300);
    fintakeMotors.move(-60);
    pros::delay(1050);
    fintakeMotors.move(127);
    chassis.swingToHeading(245, DriveSide::RIGHT, 700);
    chassis.moveToPoint(-30.5, 5, 1500,{.minSpeed=60,.earlyExitRange=1});
    moveToAngleP(0,100,20);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.turnToHeading(178, 550);
    pros::delay(300);
    tMeck.set_value(true);
    pros::delay(200);
    moveToAngleP(-100,100,20);

    chassis.moveToPoint(chassis.getPose().x, -7.6, 700,{.maxSpeed=80,.minSpeed=45,.earlyExitRange=0.5});
    chassis.moveToPoint(chassis.getPose().x, -17.5, 730,{.maxSpeed=30,.minSpeed=25,.earlyExitRange=1});
    chassis.moveToPoint(chassis.getPose().x, -2, 1000,{.forwards=false,.minSpeed=70,.earlyExitRange=0.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(350);
    tMeck.set_value(false);
    chassis.turnToHeading(45, 550);
    chassis.moveToPoint(14, 38, 3000);
    pros::delay(300);
    moveToAngleP(5600,75,55);
    pros::delay(2200);
    fintakeMotors.move(-75);*/





    //Red Left All Middle Goal 6 block with clear
    //
    //
    /*fintakeMotors.set_voltage_limit(12000);
    chassis.setPose(0,-3,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(0, 5, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.moveToPoint(-20.5, 29, 950,{.minSpeed=25,.earlyExitRange=1});  
    chassis.moveToPoint(-29.5, 33.8, 1000,{.minSpeed=50,.earlyExitRange=1});
    pros::delay(1250); 
    chassis.moveToPoint(-2, 28, 900,{.forwards=false,.minSpeed=45,.earlyExitRange=1});
    fintakeMotors.move(60);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.turnToHeading(33, 650,{.minSpeed=40,.earlyExitRange=1});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(400);
    fintakeMotors.move(10);
    moveToAngleP(5700,75,55);
    pros::delay(450);
    chassis.moveToPoint(-0.5, 31.5, 900,{.maxSpeed=60,.minSpeed=34,.earlyExitRange=0.15});
    pros::delay(200);
    fintakeMotors.move(-70);
    pros::delay(685);
    fintakeMotors.move(127);
    pros::delay(250);
    chassis.swingToHeading(120,DriveSide::LEFT,700);
    pros::delay(300);
    fintakeMotors.move(10);
    moveToAngleP(0,100,50);
    moveToAngleP(0,100,50);
    fintakeMotors.move(60);
    chassis.moveToPoint(15, 25, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.moveToPoint(23, 30, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.turnToHeading(340, 700,{.minSpeed=30,.earlyExitRange=1});
    moveToAngleP(850,75,55);
    chassis.moveToPoint(8.2, 45.5, 800,{.minSpeed=30,.earlyExitRange=1});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(400);
    fintakeMotors.move(-65);
    pros::delay(890);
    fintakeMotors.move(127);
    pros::delay(150);
    chassis.swingToHeading(220, DriveSide::RIGHT, 700);
    chassis.moveToPoint(-37.7, 5, 1500,{.minSpeed=60,.earlyExitRange=1});
    moveToAngleP(0,100,20);
    moveToAngleP(0,100,20);
    chassis.turnToHeading(172.5, 650);
    pros::delay(300);
    tMeck.set_value(true);
    pros::delay(200);
    moveToAngleP(0,100,20);
    moveToAngleP(0,100,20);
    pros::delay(100);
    chassis.moveToPoint(chassis.getPose().x, -5, 500,{.maxSpeed=80,.minSpeed=50,.earlyExitRange=1});
    chassis.moveToPoint(chassis.getPose().x, -14.5, 1500,{.maxSpeed=30,.minSpeed=25,.earlyExitRange=1});
    chassis.moveToPoint(chassis.getPose().x, 0, 1000,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(200);
    tMeck.set_value(false);
    chassis.turnToHeading(270, 700);*/
    


    
    //chassis.moveToPoint(-18, 21, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});



    //Red Left Auto 6-LONG GOAL 3 HIGH MID GOAL
    //
    //
    /*fintakeMotors.set_voltage_limit(12000);
    chassis.setPose(0,-3,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(0, 4, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.moveToPoint(-19.5, 29, 950,{.minSpeed=25,.earlyExitRange=1});
    chassis.turnToHeading(53, 550);
    fintakeMotors.move(60);
    chassis.moveToPoint(3.5, 36.8, 950,{.minSpeed=40,.earlyExitRange=1});
    pros::delay(200);
    moveToAngleP(5700,75,55);
    pros::delay(450);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    fintakeMotors.move(-70);
    pros::delay(775);
    fintakeMotors.move(127);
    pros::delay(250);
    chassis.moveToPoint(-18, 21, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(300);
    moveToAngleP(0,100,50);
    moveToAngleP(0,100,50);
    pros::delay(300);
    chassis.turnToHeading(345, 600);
    chassis.moveToPoint(-34.5, 39, 1000,{.minSpeed=30,.earlyExitRange=0.5});
    pros::delay(1050);
    chassis.moveToPoint(-13.5, 0, 1000,{.forwards=false,.minSpeed=70,.earlyExitRange=1});
    chassis.turnToHeading(270, 600);
    chassis.moveToPose(-29.8, -9,200, 2000,{.horizontalDrift=12,.minSpeed=60,.earlyExitRange=.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(1050);
    tMeck.set_value(true);
    chassis.turnToHeading(178, 300);
    pros::delay(200);
    moveToAngleP(-100, 75, 30);
    moveToAngleP(-100, 75, 30);
    pros::delay(200);
    chassis.moveToPoint(chassis.getPose().x+.4, -14, 900,{.maxSpeed=80,.minSpeed=60,.earlyExitRange=1});
    pros::delay(200);
    chassis.moveToPoint( chassis.getPose().x,-19, 750,{.maxSpeed=26,.minSpeed=20}); //750 FOR 3 BLOCKS ONLY
    chassis.moveToPoint(chassis.getPose().x+.25, 3, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(475);
    fintakeMotors.move(60);
    tMeck.set_value(false);
    pros::delay(250);
    if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
     if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    chassis.turnToHeading(0, 650,{.direction=AngularDirection::CW_CLOCKWISE});
    pros::delay(200);
     if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    pros::delay(350);
     if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    moveToAngleP(8750,75,55);
    pros::delay(350);
    chassis.moveToPoint(chassis.getPose().x, 50, 1500,{.maxSpeed=40});
    pros::delay(600);
    fintakeMotors.move(-127);*/
    


    

    //RED RIGHT AUTO 6-LONG GOAL 3 LOW GOAL
    //
    //
    fintakeMotors.set_voltage_limit(12000);
    chassis.setPose(0,-3,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(0, 4.5, 900,{.minSpeed=60,.earlyExitRange=1});
    chassis.moveToPoint(18, 30, 950,{.minSpeed=25,.earlyExitRange=1});
    chassis.turnToHeading(307, 550);
    fintakeMotors.move(60);
    fintakeMotors.move(60);
    chassis.moveToPoint(-3.9, 36.6, 950,{.minSpeed=40,.earlyExitRange=1});
    pros::delay(200);
    moveToAngleP(700,75,55);
    pros::delay(450);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    fintakeMotors.move(-60);
    pros::delay(775);
    fintakeMotors.move(127);
    pros::delay(250);
    chassis.moveToPoint(18, 21, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(300);
    moveToAngleP(0,100,50);
    moveToAngleP(0,100,50);
    pros::delay(300);
    chassis.turnToHeading(15, 500);
    chassis.moveToPoint(34.25, 40.8, 1000,{.minSpeed=30,.earlyExitRange=0.5});
    pros::delay(1050);
    chassis.moveToPoint(13.2, 0, 1000,{.forwards=false,.minSpeed=70,.earlyExitRange=1});
    chassis.turnToHeading(90, 600);
    chassis.moveToPose(30.2, -9,160, 2000,{.horizontalDrift=12,.minSpeed=60,.earlyExitRange=.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::delay(1050);
    tMeck.set_value(true);
    chassis.turnToHeading(180, 300,{.earlyExitRange=.5});
    pros::delay(100);
    moveToAngleP(-100, 75, 30);
    moveToAngleP(-100, 75, 30);
    pros::delay(100);
    chassis.moveToPoint(chassis.getPose().x, -14, 900,{.maxSpeed=80,.minSpeed=45,.earlyExitRange=1});
    pros::delay(200);
    chassis.moveToPoint( chassis.getPose().x,-19, 750,{.maxSpeed=26,.minSpeed=20}); //750 FOR 3 BLOCKS ONLY
    chassis.moveToPoint(chassis.getPose().x-1, 1, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(475);
    fintakeMotors.move(60);
    tMeck.set_value(false);
    pros::delay(250);
    if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
     if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    chassis.turnToHeading(0, 650,{.direction=AngularDirection::CCW_COUNTERCLOCKWISE});
    pros::delay(200);
     if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    pros::delay(300);
     if(opticalSensor.get_hue()>120&&opticalSensor.get_hue()<225){
     fintakeMotors.move(-127);
     pros::delay(275);
     fintakeMotors.move(127);
    }
    moveToAngleP(8750,75,50);
    pros::delay(300);
    chassis.moveToPoint(chassis.getPose().x, 50, 1500,{.maxSpeed=35});
    pros::delay(650);
    fintakeMotors.move(-127);


     //RED LEFT AUTO 4-LONG GOAL 2 HIGH MID GOAL
     //RED LEFT AUTO 4-LONG GOAL 2 HIGH MID GOAL
     //
    /*fintakeMotors.set_voltage_limit(12000);
     chassis.setPose(0,0,270);
     fintakeMotors.move(127);
     chassis.moveToPoint(-41, 0, 900,{.minSpeed=70,.earlyExitRange=1});
     chassis.turnToHeading(180, 600);
     tMeck.set_value(true); 
     chassis.moveToPoint(chassis.getPose().x-3.5, -28, 960,{.maxSpeed=100,.minSpeed=60});
     chassis.moveToPoint(chassis.getPose().x, 5, 1100,{.forwards=false,.minSpeed=50,.earlyExitRange=1.25});
     fintakeMotors.move(127);
     tMeck.set_value(false);
     chassis.turnToHeading(358, 800,{.maxSpeed=90});
     pros::delay(200);
     moveToAngleP(8600,75,55);
     chassis.moveToPoint(chassis.getPose().x-0.5, 15, 600,{.maxSpeed=50,.minSpeed=40});
     chassis.moveToPoint(chassis.getPose().x, 38,800);
     pros::delay(200);
     fintakeMotors.move(-127);
     chassis.moveToPoint(chassis.getPose().x, 38, 1100,{.minSpeed=80});
     chassis.setPose(-42,24,0,{});
     chassis.moveToPoint(chassis.getPose().x, -8, 950,{.forwards=false});
     pros::delay(300);
     moveToAngleP(0,100,50);
     fintakeMotors.move(127);
     chassis.moveToPoint(-17.2, 26, 1000,{.maxSpeed=80,.minSpeed=10,.earlyExitRange=1});
     chassis.moveToPoint(-3, 39, 850,{.minSpeed=25,.earlyExitRange=1});
     pros::delay(350);
     moveToAngleP(5600,75,55);
     pros::delay(450);
     fintakeMotors.move(-100);
     pros::delay(1250);
     chassis.moveToPoint(-14, 30, 600,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
     chassis.turnToHeading(290, 700);
     pros::delay(500);
    moveToAngleP(0,100,50);
    fintakeMotors.move(127);
     chassis.moveToPoint(-28, 36, 800,{.minSpeed=60,.earlyExitRange=1});*/



    //RED 4-LONG GOAL 3 LOW GOAL
    //RED 4-LONG GOAL 3 LOW GOAL
    //
	 /*fintakeMotors.set_voltage_limit(12000);
     chassis.setPose(0,0,90);
     fintakeMotors.move(127);
      chassis.moveToPoint(41.5, 0, 900,{.minSpeed=70,.earlyExitRange=1});
     chassis.turnToHeading(180, 600);
     tMeck.set_value(true); 
     chassis.moveToPoint(chassis.getPose().x+3.25, -28, 975,{.maxSpeed=85,.minSpeed=60});
     chassis.moveToPoint(chassis.getPose().x-2, 5, 1100,{.forwards=false,.minSpeed=50,.earlyExitRange=1.25});
     fintakeMotors.move(127);
     tMeck.set_value(false);
     chassis.turnToHeading(2, 800,{.direction= AngularDirection::CCW_COUNTERCLOCKWISE,.maxSpeed=90});
     pros::delay(200);
     moveToAngleP(8400,75,50);
     chassis.moveToPoint(chassis.getPose().x-.5, 15, 600,{.maxSpeed=50,.minSpeed=40});
     chassis.moveToPoint(chassis.getPose().x, 38,800);
     pros::delay(200);
     fintakeMotors.move(-127);
     chassis.moveToPoint(chassis.getPose().x, 38, 1100,{.minSpeed=80});
     chassis.setPose(42,24,0,{});
     chassis.moveToPoint(chassis.getPose().x, -8, 950,{.forwards=false});
     pros::delay(300);
     moveToAngleP(0,100,50);
     fintakeMotors.move(127);
     chassis.moveToPoint(16.5, 26, 1000,{.maxSpeed=65,.minSpeed=5,.earlyExitRange=.5});
     chassis.moveToPoint(5.25, 39, 950,{.minSpeed=10,.earlyExitRange=.5});
     pros::delay(450);
     moveToAngleP(1000,75,55);
     pros::delay(450);
     fintakeMotors.move(-75);
     pros::delay(1250);
     chassis.moveToPoint(14, 30, 600,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
     chassis.turnToHeading(55, 700);
     pros::delay(500);
    moveToAngleP(0,100,50);
    fintakeMotors.move(127);
     chassis.moveToPoint(28, 36, 800,{.minSpeed=60,.earlyExitRange=1});*/



    //BLUE 4-LONG GOAL 3 LOW GOAL
    //BLUE 4-LONG GOAL 3 LOW GOAL
    //
     /*fintakeMotors.set_voltage_limit(12000);
     chassis.setPose(0,0,270);
     fintakeMotors.move(127);
     chassis.moveToPoint(-38.5, 0, 900,{.minSpeed=70,.earlyExitRange=1});

     chassis.turnToHeading(180, 600);
     tMeck.set_value(true); 
     chassis.moveToPoint(chassis.getPose().x-3.5, -28, 1075,{.maxSpeed=100,.minSpeed=40});
     pros::delay(850);
     moveToAngleP(150,40,20);
     chassis.moveToPoint(chassis.getPose().x-2, 5, 1000,{.forwards=false,.minSpeed=50,.earlyExitRange=1.25});
     fintakeMotors.move(127);
     tMeck.set_value(false);
     chassis.turnToHeading(359, 800,{.direction= AngularDirection::CCW_COUNTERCLOCKWISE,.maxSpeed=90});
     pros::delay(400);
     moveToAngleP(8850,75,55);
     chassis.moveToPoint(chassis.getPose().x-0.5, 15, 600,{.maxSpeed=50,.minSpeed=40});
     chassis.moveToPoint(chassis.getPose().x, 38,800);
     pros::delay(200);
     fintakeMotors.move(-127);
     chassis.moveToPoint(chassis.getPose().x, 38, 1100,{.minSpeed=80});
     chassis.setPose(-42,24,0,{});
     chassis.moveToPoint(chassis.getPose().x, -8, 950,{.forwards=false});
     pros::delay(300);
     moveToAngleP(0,100,50);
     fintakeMotors.move(127);
     chassis.moveToPoint(-16.5, 26, 1000,{.maxSpeed=80,.minSpeed=10,.earlyExitRange=1});
     chassis.moveToPoint(-4.5 , 37.5, 950,{.minSpeed=20,.earlyExitRange=1});
     pros::delay(350);
     moveToAngleP(920,75,55);
     pros::delay(450);
     fintakeMotors.move(-75);
     pros::delay(1250);
     chassis.moveToPoint(-14, 30, 600,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
     chassis.turnToHeading(55, 700);
     pros::delay(500);
    moveToAngleP(0,100,50);
    fintakeMotors.move(127);
     chassis.moveToPoint(-28, 36, 800,{.minSpeed=60,.earlyExitRange=1});*/



    //Blue Left 9-block
    //Blue Left 9-block
    //
    /*chassis.setPose(0,0,0);
    fintakeMotors.move(127);
    chassis.moveToPoint(0, 10, 800,{.minSpeed=80,.earlyExitRange=1});
    chassis.turnToHeading(315, 550,{.minSpeed=30,.earlyExitRange=1});
    chassis.moveToPoint(-14, 29.5, 1000,{.maxSpeed=100,.minSpeed=40,.earlyExitRange=1});
    chassis.turnToHeading(305,550,{.minSpeed=30,.earlyExitRange=1});
    chassis.moveToPoint(-35, 43, 900,{.minSpeed=40,.earlyExitRange=1});
    pros::delay(1050);
    chassis.moveToPoint(-15, 0, 1500,{.forwards=false,.minSpeed=90,.earlyExitRange=1});
    chassis.turnToHeading(270, 600,{.minSpeed=30,.earlyExitRange=1});
    chassis.moveToPoint(chassis.getPose().x-28.5, chassis.getPose().y+8, 900,{.minSpeed=50,.earlyExitRange=.5});
    chassis.turnToHeading(0, 600);
    pros::delay(400);
    moveToAngleP(8850,75,55);
    chassis.moveToPoint(chassis.getPose().x, 55, 1500,{.maxSpeed=55});
    pros::delay(900);
    fintakeMotors.move(-127);
    pros::delay(1500);
    chassis.setPose(-42,24,0,{});
    fintakeMotors.move(127);
    chassis.moveToPoint(chassis.getPose().x+1, 8, 950,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(400);
    moveToAngleP(0,100,50);
    chassis.turnToHeading(180, 750,{.direction=AngularDirection::CCW_COUNTERCLOCKWISE,.minSpeed=30,.earlyExitRange=1});
    pros::delay(550);
    tMeck.set_value(true); 
    pros::delay(200);
     chassis.moveToPoint(chassis.getPose().x, -11.5, 800,{.maxSpeed=100,.minSpeed=55,.earlyExitRange=1});
     pros::delay(900);
     moveToAngleP(100,35,20);
     pros::delay(500);
   chassis.moveToPoint(chassis.getPose().x-4.5, 0, 950,{.forwards=false,.minSpeed=50,.earlyExitRange=1});
    tMeck.set_value(false);
    chassis.turnToHeading(358, 700,{.direction= AngularDirection::CW_CLOCKWISE,.minSpeed=30,.earlyExitRange=1});
    pros::delay(350);
    moveToAngleP(8850,75,55);
    chassis.moveToPoint(chassis.getPose().x-1.5, 38,1000,{.maxSpeed=65});
    pros::delay(750);
    fintakeMotors.move(-127);*/




    //SKILLS
    //SKILLS
    //
   /*fintakeMotors.move(127);
   chassis.setPose(0,0,270);
   chassis.moveToPoint(15, 0, 1500,{.forwards=false});
   moveToAngleP(920,75,55);
   chassis.moveToPoint(-22,0, 1500,{.minSpeed=80,.earlyExitRange=1});
   chassis.moveToPoint(-10, 0, 1000,{.maxSpeed=40});*/

   

   //First 6 blocks scored

    /*chassis.setPose(0,0,90);
     fintakeMotors.move(127);
     chassis.moveToPoint(32.6, 0, 1000,{.minSpeed=70,.earlyExitRange=0.3});
     chassis.turnToHeading(182, 600);
     pros::delay(250);
    tMeck.set_value(true); 
    pros::delay(100);   
     moveToAngleP(-100,100,50);
     chassis.moveToPoint(chassis.getPose().x+0.2, -7.5, 900,{.maxSpeed=70,.minSpeed=50,.earlyExitRange=1});
    pros::delay(100);   
     moveToAngleP(-100,100,20);
    chassis.moveToPoint( chassis.getPose().x+0.5,-14.5, 1850,{.maxSpeed=25,.minSpeed=20});
    pros::delay(1400);
    pros::delay(400);
     chassis.moveToPoint(chassis.getPose().x+2, -5, 1000,{.forwards=false,.minSpeed=50,.earlyExitRange=.5});
     fintakeMotors.move(127);
     pros::delay(300);
     tMeck.set_value(false);
     chassis.turnToHeading(45, 700,{.maxSpeed=100});
     pros::delay(200);
     fintakeMotors.move(30);
     pros::delay(250);
     chassis.moveToPoint(47, 9, 1100,{.maxSpeed=80,.minSpeed=60,.earlyExitRange=0.5});
     chassis.turnToHeading(358, 650);
     chassis.moveToPose(chassis.getPose().x, 90, 358, 2000,{.minSpeed=50,.earlyExitRange=0.5});
     chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
     chassis.turnToHeading(270, 650);
     chassis.moveToPoint(42, chassis.getPose().y+4, 950,{.minSpeed=50,.earlyExitRange=0.5});
     chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
     chassis.turnToHeading(178, 700);
    pros::delay(400);
    fintakeMotors.move(30);
    moveToAngleP(8700,75,55);
     moveToAngleP(8700,75,55);
     chassis.moveToPoint(chassis.getPose().x+1, 60, 1500,{.maxSpeed=60,.minSpeed=30});
     pros::delay(500);
     fintakeMotors.move(-127);
    moveToAngleP(8700,75,55);

     pros::delay(1400);
     chassis.setPose(30,chassis.getPose().y,chassis.getPose().theta);
     pros::delay(1550);
     chassis.moveToPoint(chassis.getPose().x, 78, 800,{.forwards=false,.minSpeed=40,.earlyExitRange=0.5});
      pros::delay(400);
     moveToAngleP(0,100,50); 
     pros::delay(350);
     chassis.moveToPoint(chassis.getPose().x-3.25, 88, 800,{.forwards=false,.minSpeed=40,.earlyExitRange=0.5});
     pros::delay(400);
     moveToAngleP(0,100,50); 
     chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
     pros::delay(250);
     fintakeMotors.move(127);
     chassis.turnToHeading(353.5, 700);
     pros::delay(400);
     tMeck.set_value(true);
     pros::delay(200);
     moveToAngleP(-100,100,20);
    pros::delay(200);

     chassis.moveToPoint(chassis.getPose().x-0.75, 95, 1000,{.maxSpeed=70,.minSpeed=55,.earlyExitRange=0.5});
     chassis.moveToPoint(chassis.getPose().x, 103, 1700,{.maxSpeed=25,.minSpeed=20});
     pros::delay(1400);
    pros::delay(400);
     chassis.moveToPoint(chassis.getPose().x+3.9, 88, 1200,{.forwards=false,.minSpeed=30,.earlyExitRange=0.5});
     pros::delay(550);
     tMeck.set_value(false);
     chassis.turnToHeading(175, 600,{.direction=AngularDirection::CW_CLOCKWISE});
     fintakeMotors.move(75);
     pros::delay(400);
     fintakeMotors.move(30);

     moveToAngleP(8700,75,55);
    pros::delay(200);
     chassis.moveToPoint(chassis.getPose().x-0.75, 60, 1500,{.maxSpeed=60,.minSpeed=30});
     pros::delay(875);
     fintakeMotors.move(-127);
    moveToAngleP(8700,75,55);
     pros::delay(1450);
     pros::delay(1000);
     chassis.moveToPoint(chassis.getPose().x-0.75, 82, 950,{.forwards=false,.minSpeed=40,.earlyExitRange=0.5});
     pros::delay(300);
     moveToAngleP(0,75,55);
     chassis.turnToHeading(270, 650);
     fintakeMotors.move(127);
     chassis.moveToPose(-68.5, chassis.getPose().y, 270, 4500,{.horizontalDrift=10,.minSpeed=50,.earlyExitRange=0.25});
     chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
     chassis.turnToHeading(2, 650);
     pros::delay(400);
     tMeck.set_value(true);
     moveToAngleP(-80,100,50);
    pros::delay(200);
      chassis.moveToPoint(chassis.getPose().x-1.5, 92, 1000,{.maxSpeed=50,.minSpeed=30,.earlyExitRange=0.5});
     chassis.moveToPoint(chassis.getPose().x-1.5, 104, 2000,{.maxSpeed=25,.minSpeed=20});
     pros::delay(1400);
    pros::delay(400);
     chassis.moveToPoint(chassis.getPose().x, 88, 1200,{.forwards=false,.minSpeed=30,.earlyExitRange=0.5});
     pros::delay(550);
     fintakeMotors.move(60);
     tMeck.set_value(false);
     chassis.turnToHeading(225, 700);
     chassis.moveToPoint(-76, 70, 900,{.minSpeed=50,.earlyExitRange=0.5});
     chassis.turnToHeading(165, 700);
     chassis.moveToPose(-74.5, -9.5, 180, 3000,{.minSpeed=70,.earlyExitRange=0.5});
     chassis.turnToHeading(45, 700);
     chassis.moveToPoint(-64.7, chassis.getPose().y-3, 950,{.minSpeed=50,.earlyExitRange=0.5});
     chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
     chassis.turnToHeading(354, 700);
    pros::delay(400);
    moveToAngleP(8700,75,55);
    chassis.moveToPoint(chassis.getPose().x, 30, 1900,{.maxSpeed=45,.minSpeed=20});
    pros::delay(930);
    fintakeMotors.move(-127);
     moveToAngleP(8700,75,55);
pros::delay(1500);
chassis.setPose(-51,7,chassis.getPose().theta);
    pros::delay(1000);
    chassis.moveToPoint(chassis.getPose().x, -2,900, {.forwards=false,.minSpeed=30,.earlyExitRange=0.5});
    pros::delay(550);
    moveToAngleP(0,75,55);
    pros::delay(500);

    chassis.moveToPoint(chassis.getPose().x+7, -8, 900,{.forwards=false,.maxSpeed=60,.minSpeed=40});
    pros::delay(500);
    fintakeMotors.move(127);
     moveToAngleP(0,75,55);
     pros::delay(400);
     chassis.turnToHeading(168, 800);
     pros::delay(600);
     tMeck.set_value(true);
     pros::delay(100);
    moveToAngleP(-50,75,55);
     pros::delay(300);
     chassis.moveToPoint(chassis.getPose().x+2.4, -24, 900,{.minSpeed=30,.earlyExitRange=1});
     chassis.moveToPoint(chassis.getPose().x+1.5, -29, 2700,{.maxSpeed=25,.minSpeed=18});
     pros::delay(2400);
     chassis.moveToPoint(chassis.getPose().x-4.3, -3, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=0.5});
     pros::delay(550);
     tMeck.set_value(false);
     chassis.turnToHeading(355, 700,{.direction=AngularDirection::CW_CLOCKWISE});
     pros::delay(500);
     moveToAngleP(8700,75,55);
     pros::delay(400);
     chassis.moveToPoint(chassis.getPose().x-2.5, 30, 1300,{.maxSpeed=35,.minSpeed=25});
     pros::delay(800);
     fintakeMotors.move(-127);
     pros::delay(2000);
     chassis.moveToPoint(chassis.getPose().x, -10, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
     pros::delay(400);
    moveToAngleP(1200,75,55);
    pros::delay(400);
    chassis.turnToHeading(120, 750);
    chassis.moveToPoint(-9, -27.5, 900,{.minSpeed=45,.earlyExitRange=0.5});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.turnToHeading(90, 700);
    
    chassis.moveToPoint(8.6, -27, 2000,{.maxSpeed=100,.minSpeed=90,.earlyExitRange=0.5});
    pros::delay(1200); 
    moveToAngleP(5700,75,55);







     /*chassis.turnToHeading(180, 650);
     chassis.moveToPoint(chassis.getPose().x, 67, 1000);
     /*chassis.moveToPoint(20, 80, 1000,{.minSpeed=30,.earlyExitRange=0.5});
     chassis.turnToHeading(180, 650);
     chassis.moveToPoint(23, -20, 3000,{.minSpeed=60,.earlyExitRange=1});
     chassis.turnToHeading(260, 600);
    moveToAngleP(3000,75,55);
    chassis.moveToPoint(-8.5, -25, 2600,{.minSpeed=1,.earlyExitRange=2});
    chassis.moveToPoint(-10, chassis.getPose().y, 600,{.minSpeed=20,.earlyExitRange=1});*/
        
     /*moveToAngleP(8700,75,55);
     moveToAngleP(8700,75,55);
     pros::delay(200);
     chassis.moveToPoint(chassis.getPose().x, 15, 600,{.maxSpeed=60,.minSpeed=30});
     chassis.moveToPoint(chassis.getPose().x, 38,800);
     pros::delay(300);
     fintakeMotors.move(-127);
     chassis.moveToPoint(chassis.getPose().x, 38, 500,{.minSpeed=80});
     pros::delay(700);
     chassis.setPose(44.5,20,0);
     pros::delay(800);
    chassis.moveToPoint(chassis.getPose().x, 4, 950,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(400);
    moveToAngleP(0,100,50);


    //second 6 blocks scored plus long goal controll
    /*chassis.turnToHeading(330,625 );
    chassis.moveToPoint(29, 27.5, 900,{.minSpeed=40,.earlyExitRange=1});
    chassis.turnToHeading(0, 700);
    chassis.moveToPoint(chassis.getPose().x, 82, 2200,{.maxSpeed=80,.minSpeed=35,.earlyExitRange=1});
    pros::delay(1800);





    //xValue=(68.3-(std::abs((leftRobot.get_distance()/25.4)*cos(chassis.getPose().theta))));
    //chassis.setPose(xValue,chassis.getPose().y,chassis.getPose().theta);
    
    
    
    
    
    
    
    
    pros::delay(500);
    chassis.turnToHeading(90, 600);
    chassis.moveToPoint(49, chassis.getPose().y, 950);
    chassis.turnToHeading(358.5, 700);
    fintakeMotors.move(127);
    pros::delay(400);
    tMeck.set_value(true);
     chassis.moveToPoint(chassis.getPose().x, 105.5, 975,{.maxSpeed=70,.minSpeed=55,.earlyExitRange=1});
    pros::delay(100);
    moveToAngleP(0, 75, 30);
    chassis.moveToPoint( chassis.getPose().x+2,112, 2000,{.maxSpeed=25,.minSpeed=20});
     chassis.moveToPoint(chassis.getPose().x+3.55, 88, 1200,{.forwards=false,.minSpeed=30,.earlyExitRange=1});
     pros::delay(400);  
     tMeck.set_value(false);
     chassis.turnToHeading(179, 600);
     fintakeMotors.move(75);
     pros::delay(400);
     moveToAngleP(8700,75,55);
     pros::delay(200);
     chassis.moveToPoint(chassis.getPose().x, 60, 2400,{.maxSpeed=40,.minSpeed=20,.earlyExitRange=1});
     pros::delay(650);
     fintakeMotors.move(-127);
     pros::delay(1450);
     chassis.setPose(44.5,78.3,180);
     chassis.moveToPoint(chassis.getPose().x, 88, 950,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
     pros::delay(300);
     moveToAngleP(5700,75,55);
     pros::delay(450);
     chassis.turnToHeading(230, 650,{.minSpeed=30,.earlyExitRange=1});
     arm.set_value(true);
     chassis.moveToPoint(34, 73, 900,{.minSpeed=30,.earlyExitRange=1});
     chassis.turnToHeading(180, 600);
     chassis.moveToPoint(chassis.getPose().x-1.5, 66.5, 1000,{.minSpeed=25,.earlyExitRange=1});
    pros::delay(1000);
     moveToAngleP(8600,75,55);
    pros::delay(300);
    arm.set_value(false);
    pros::delay(400);
    chassis.turnToHeading(200, 750,{.maxSpeed=60});
    pros::delay(300);
    
    moveToAngleP(0,100,50);
   pros::delay(250);
   chassis.turnToHeading(150, 700);
    chassis.moveToPoint(chassis.getPose().x, 81, 1300,{.forwards=false,.minSpeed=60,.earlyExitRange=1});
    //chassis.turnToHeading(340, 650);
    //chassis.moveToPoint(30, 65, 900,{.minSpeed=30,.earlyExitRange=1});
    chassis.turnToHeading(180, 600);
    chassis.moveToPoint(32, -4, 2500,{.minSpeed=60,.earlyExitRange=1});
    chassis.turnToHeading(260, 700);
    moveToAngleP(5700, 100, 50);
    pros::delay(400);
    chassis.moveToPoint(0, -9, 1255,{.minSpeed=90,.earlyExitRange=2});


    //first 6 blocks scored on second long goal
    /*chassis.turnToHeading(275, 750);
    chassis.moveToPoint(-40.2, chassis.getPose().y, 2500,{.maxSpeed=100,.minSpeed=35,.earlyExitRange=1});
    chassis.turnToHeading(0, 700);
    pros::delay(450);
    tMeck.set_value(true);
    fintakeMotors.move(127);
    chassis.moveToPoint(chassis.getPose().x, 100, 900,{.maxSpeed=70,.minSpeed=55,.earlyExitRange=1});
    pros::delay(100);
    moveToAngleP(0, 75, 30);
    chassis.moveToPoint( chassis.getPose().x,105, 1400,{.maxSpeed=30,.minSpeed=20});
     chassis.moveToPoint(chassis.getPose().x-1.5, 90, 1200,{.forwards=false,.minSpeed=30,.earlyExitRange=1});
     pros::delay(400);
     tMeck.set_value(false);
     chassis.turnToHeading(183, 800);
     fintakeMotors.move(75);
     pros::delay(400);
     moveToAngleP(8700,75,55);
     pros::delay(300);
     chassis.moveToPoint(chassis.getPose().x-1.5, 60, 2300,{.maxSpeed=50,.minSpeed=30,.earlyExitRange=1});
     pros::delay(1300);
     fintakeMotors.move(-127);
     pros::delay(1300);
     chassis.setPose(-42,72,chassis.getPose().theta);
     chassis.moveToPoint(chassis.getPose().x, 94, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(300);
    moveToAngleP(0, 100, 50);

    //second 6 blocks scored on second long goal plus controll of long goal
    chassis.turnToHeading(160, 700,{.minSpeed=10,.earlyExitRange=1});
     chassis.moveToPoint(-33, 78, 900,{.minSpeed=30,.earlyExitRange=1});
    chassis.turnToHeading(180, 600);
    chassis.moveToPoint(-35, 7, 2500,{.minSpeed=60,.earlyExitRange=1});
    chassis.turnToHeading(270, 700);
    chassis.moveToPoint(-44, 3, 900,{.minSpeed=50,.earlyExitRange=1});
    chassis.turnToHeading(180, 600);
    pros::delay(400);
    tMeck.set_value(true);
    fintakeMotors.move(127);
    chassis.moveToPoint(chassis.getPose().x-1, -15, 2600,{.maxSpeed=50,.minSpeed=35,.earlyExitRange=1});
    pros::delay(200);
    moveToAngleP(0,100,50);
    pros::delay(1000);
    moveToAngleP(170, 70, 30);
    pros::delay(1150);
    chassis.moveToPoint(chassis.getPose().x-3, 6, 1200,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(250);
    tMeck.set_value(false);
    chassis.turnToHeading(0, 800);
    pros::delay(350);
     moveToAngleP(8600,75,55);
    pros::delay(550);
    chassis.moveToPoint(chassis.getPose().x-.5, 30, 2600,{.maxSpeed=45,.minSpeed=30,.earlyExitRange=1});
    pros::delay(1300);
    fintakeMotors.move(-127);
    pros::delay(1300);
    chassis.moveToPoint(chassis.getPose().x, -4, 900,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(300);
     moveToAngleP(0,75,55);
     pros::delay(450);
     chassis.turnToHeading(90, 650);
     moveToAngleP(950,100,50);
     pros::delay(300);
     chassis.moveToPoint(4, -4, 900,{.minSpeed=30,.earlyExitRange=1});
    

    


    

    

     


    
    
    
    
    
    
    
    
    /*fintakeMotors.set_voltage_limit(12000);
     chassis.setPose(0,0,90);
     fintakeMotors.move(127);
     chassis.moveToPoint(39, 0, 900,{.minSpeed=70,.earlyExitRange=1});
     chassis.turnToHeading(180, 600);
     tMeck.set_value(true); 
     chassis.moveToPoint(chassis.getPose().x+5.5, -13.5, 1200,{.maxSpeed=100,.minSpeed=40});
     pros::delay(750);
     moveToAngleP(100,40,20);
     chassis.moveToPoint(chassis.getPose().x+3.3, 5, 1000,{.forwards=false,.minSpeed=50,.earlyExitRange=.5});
     fintakeMotors.move(127);
     pros::delay(300);
     tMeck.set_value(false);
     chassis.turnToHeading(3, 800,{.direction= AngularDirection::CW_CLOCKWISE,.maxSpeed=100});
     pros::delay(300);
     moveToAngleP(8850,75,55);
     moveToAngleP(8850,75,55);
     pros::delay(300);
     chassis.moveToPoint(chassis.getPose().x+2.5, 15, 600,{.maxSpeed=50,.minSpeed=40});
     chassis.moveToPoint(chassis.getPose().x, 38,800);
     pros::delay(200);
     fintakeMotors.move(-127);
     chassis.moveToPoint(chassis.getPose().x, 38, 1100,{.minSpeed=80});
     chassis.setPose(42,24,0,{});
    chassis.moveToPoint(chassis.getPose().x+1, 8, 950,{.forwards=false,.minSpeed=40,.earlyExitRange=1});
    pros::delay(400);
    moveToAngleP(0,100,50);
    chassis.turnToHeading(180, 700);
    pros::delay(550);
    fintakeMotors.move(127);
    tMeck.set_value(true); 
    pros::delay(200);
    chassis.moveToPoint(chassis.getPose().x+1.3, -13.5, 1400,{.maxSpeed=100,.minSpeed=38});
    pros::delay(900);
    moveToAngleP(100,40,20);
    pros::delay(750);
    chassis.moveToPoint(chassis.getPose().x-4.5, 0, 950,{.forwards=false,.minSpeed=50,.earlyExitRange=1});
    pros::delay(400);
    tMeck.set_value(false);
    chassis.turnToHeading(341, 700);
    pros::delay(350);
    chassis.moveToPoint(chassis.getPose().x-8, 30, 800);
    moveToAngleP(5700,75,55);
    chassis.turnToHeading(0, 600);
    arm.set_value(true);
    chassis.moveToPoint(chassis.getPose().x, 49, 900);
    pros::delay(900);
    moveToAngleP(8850,75,55);
    pros::delay(300);
    arm.set_value(false);
    chassis.turnToHeading(350, 600);
     pros::delay(400);
     moveToAngleP(0, 100, 500);
     pros::delay(400);
     chassis.moveToPoint(chassis.getPose().x-1, 80, 1500,{.minSpeed=65,.earlyExitRange=1});
     chassis.moveToPoint(chassis.getPose().x+15.5, 95, 1000);
     chassis.turnToHeading(355, 650);
    fintakeMotors.move(127);
    pros::delay(400);
     tMeck.set_value(true);
     chassis.moveToPoint(chassis.getPose().x, 112, 1475,{.minSpeed=40,.earlyExitRange=1});
     pros::delay(800);
     moveToAngleP(140,40,20);
     pros::delay(700);
     chassis.moveToPoint(chassis.getPose().x, 101, 1000,{.forwards=false,.minSpeed=50,.earlyExitRange=1});
     tMeck.set_value(false);
     chassis.turnToHeading(225, 800);
     chassis.moveToPoint(chassis.getPose().x-21, 80.5, 900,{.minSpeed=30,.earlyExitRange=1});
     pros::delay(800);
     moveToAngleP(5700,75,55);
     chassis.moveToPoint(chassis.getPose().x-23, 60, 900);
     pros::delay(850);
     fintakeMotors.move(-75);*/

     
}

/**
 * Runs in driver control
 */

    
 
void opcontrol() {
       bool tMeckValue= false;
        bool armValue= false;
       m.set_brake_mode(pros::MotorBrake::hold); // helps hold position at the end
         m2.set_brake_mode(pros::MotorBrake::hold); // helps hold position
        m.brake();
        m2.brake();
    // controller
    // loop to continuously update motors
    while (true) {
        int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
        if ((leftX >= 50 || leftX <= 100) || (leftX >= -50 || leftX <= -100)) {
            leftX = leftX * 0.9;;
        }
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
        chassis.arcade(rightY, leftX,false);
       
        
        
        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            fintakeMotors.move(127);
        }
        else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
            if(rotation.get_position()<400){
            fintakeMotors.move(-127);
            }else if(rotation.get_position()>400&&rotation.get_position()<4000){
                fintakeMotors.move(-100);
            }else if(rotation.get_position()>4000){
                fintakeMotors.move(-127);
        }
    }
        else{
            fintakeMotors.move(60);
             
        }
        //SKILLS
        /*if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            if(rotation.get_position()<400){
            fintakeMotors.move(127);
            }else if(rotation.get_position()>400&&rotation.get_position()<8000){
                fintakeMotors.move(90);
            }else if(rotation.get_position()>8000){
                fintakeMotors.move(127);
            }
        }else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
            if(rotation.get_position()<400){
            fintakeMotors.move(-127);
            }else if(rotation.get_position()>400&&rotation.get_position()<8000){
                fintakeMotors.move(-70);
            }else if(rotation.get_position()>8000){
                fintakeMotors.move(-127);
        }
    }
        else{
            fintakeMotors.move(60);
             
        }*/
     
       if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
            moveToAngleP(0,100,50);
            
        }
       if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)){
                moveToAngleP(8700,75,50);
            }
         if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)){
                 moveToAngleP(5700,75,55);

                }
        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)){
                 moveToAngleP(920,75,55);

                }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)){
            
                tMeckValue = !tMeckValue; 
                tMeck.set_value(tMeckValue); 
               
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)){
             armValue = !armValue; 
            arm.set_value(armValue);
            arm2.set_value(armValue);

           /* if(dC==true){
                drift(dC);
            }
            else if(dC==false){
                drift(dC);
            }*/
        }
        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)&&controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)){
            fourBarMotors.move(-80);
            pros::delay(800);
            fourBarMotors.move(0);
            fourBarMotors.brake();
            rotation.set_position(0);
            fourBarMotors.move(0);
            fourBarMotors.brake();
        }
        
       /*if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
            TopM.move(127);
       }
       else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
            TopM.move(-127);
       }
       else{
        TopM.move(0);
       }*/
                // delay to save resources
        pros::delay(10);
    }
}
   /* if(topGoal==true){
                hood.set_value(true);
                BottomM.move(-127);
                TintakeMotors.set_reversed(false);
                BottomM.move_velocity(100);
                BottomM.move_voltage(-12000);
                

            }
            
            else if(middleGoal==true){
                BottomM.move(-127);
                TintakeMotors.set_reversed(true);
                BottomM.move_velocity(100);
                BottomM.move_voltage(-12000);
            }
            else if (topGoal==false && middleGoal==false){
                BottomM.move(0);
                BottomM.move_velocity(0);
                BottomM.move_voltage(0);
                hood.set_value(false);
                TintakeMotors.set_reversed(false);
            }*/