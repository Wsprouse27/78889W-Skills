#include "main.h"
#include "lemlib/api.hpp" 
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/adi.hpp"
#include "pros/ai_vision.hpp"
#include "pros/distance.hpp"
#include "pros/misc.h"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

///Device Configuration///
//Controller//
pros::Controller controller(pros::E_CONTROLLER_MASTER);

//Drivetrain Setup//
pros::MotorGroup leftMotors({-12, -17, 16},pros::MotorGearset::blue); 
pros::MotorGroup rightMotors({18, 19, -20}, pros::MotorGearset::blue); 
pros::Imu imu(-4);

//Intake Setup//
pros::Motor LowerIntake(-10);
pros::Motor UpperIntake(21);

//Pneumatic Devices//
pros::adi::DigitalOut Scraper('A');
pros::adi::DigitalOut Midscore('E');
pros::adi::DigitalOut DeScore('F');

//Light Controllers//
pros::adi::Motor BlueMotor('B');
pros::adi::Motor RedMotor('D');
pros::adi::DigitalIn LEDButton('C');

///Drivetrain Tuning///
//Drivetrain and Sensor Setup//
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              12.5, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, 
                              450, // drivetrain rpm is 
                              2// horizontal drifts 2. If we had traction wheels, it would have been 8
);

//Lateral Motion COntroller
lemlib::ControllerSettings linearController(10, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            5, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            2 // maximum acceleration (slew)
);

//Angular Motion Controller
lemlib::ControllerSettings angularController(1.15, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

//Sensors Setup for Odometry//
lemlib::OdomSensors sensors(nullptr, 
                            nullptr, 
                            nullptr, 
                            nullptr, 
                            &imu 
);

//Driver Control Tuning (Throttle)//
lemlib::ExpoDriveCurve throttleCurve(3, 
                                     10, 
                                     1.019 
);

//Driver Control Tuning (Steering)//
lemlib::ExpoDriveCurve steerCurve(3,
                                  10, 
                                  1.019 
);

///Final Initilazation for all Drivetrail Related Controlls///
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

//Color Function//
void ColorSet(){
    if (LEDButton.get_value()){
        BlueMotor.set_value(-127);
        RedMotor.set_value(0);
    } else {
        RedMotor.set_value(-127);
        BlueMotor.set_value(0);
    }
}

//Initialization Runs at start of Code
void initialize() {

    pros::lcd::initialize(); 
    chassis.calibrate(); 
    imu.reset();
    pros::delay(1000);
    pros::Task screenTask([&]() {
        while (true) {
            
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            pros::delay(50);
        }
    });
}



void disabled() {}


void competition_initialize() {}

//Autonomous Functions
void autonomous() {
    chassis.setPose(0,0,0);
    ColorSet();

    
	chassis.moveToPoint(0, 41, 3000, {.maxSpeed = 70});
	chassis.turnToHeading(90, 2000, {.minSpeed = 70});
	Scraper.set_value(true);
	LowerIntake.move(127);
	DeScore.set_value(true);
	chassis.moveToPoint(17, 44, 2000);
	pros::delay(3000);
	chassis.moveToPoint(0, 44, 2000, {.forwards = false});
	chassis.turnToHeading(135, 2000, {.minSpeed = 70});
	Scraper.set_value(false);
	chassis.moveToPoint(-10, 65, 2000, {.forwards = false});
	chassis.turnToHeading(90, 2000, {.minSpeed = 70});
	chassis.moveToPoint(-90, 65, 4000, {.forwards = false, .maxSpeed = 70});
	chassis.turnToHeading(175, 2000, {.minSpeed = 70});
	chassis.moveToPoint(-90, 55, 3000);
	chassis.turnToHeading(255, 3000, {.minSpeed = 70});
	chassis.moveToPoint(-65, 54, 3000, {.forwards = false});
	Scraper.set_value(true);
	pros::delay(1000);
	UpperIntake.move(127);
	pros::delay(4000);
	UpperIntake.move(0);
	chassis.moveToPoint(-110, 52, 3000, {.maxSpeed = 70});
	pros::delay(3000);
	chassis.moveToPoint(-65, 48, 3000, {.forwards = false});
	pros::delay(1000);
	UpperIntake.move(127);
	pros::delay(4000);
	UpperIntake.move(0);


    BlueMotor.set_value(0);
    RedMotor.set_value(0);

}


//Driver Control Function runs during Driver Control
void opcontrol() {
     
     ColorSet();
        
       while (true) {
        

        


        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        
        chassis.arcade(leftY, rightX);
        
		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)){
			LowerIntake.move(127);
		}else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
            LowerIntake.move(0);
            UpperIntake.move(0);
        }else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)){
			LowerIntake.move(-127);
            UpperIntake.move(-127);
		}else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
			LowerIntake.move(127);
            UpperIntake.move(127);
		}else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
			
		}else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)){
            Scraper.set_value(true);
        }else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)){
            Scraper.set_value(false);
        }else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)){
            Midscore.set_value(true);
            UpperIntake.move(60);
            LowerIntake.move(127);
        }else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
            Midscore.set_value(false);
        }else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)){
            LowerIntake.move(-127);
            UpperIntake.move(-127);
        }else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)){
            DeScore.set_value(false);
        }else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)){
            DeScore.set_value(true);
        }
        
        
        pros::delay(10);
    }
    
}