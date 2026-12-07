#include "pros/adi.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include <cmath>
#include "pros/rtos.hpp"
#include "robot_config.h"
#include "basic_functions.h"
#include "PID.h"
#include "main.h"
#include "odom.h"
#include "auton.h"
#include "arm.h"


#pragma region

void initialize()
{

    front_left_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    middle_left_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    back_left_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    front_right_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    middle_right_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    back_right_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    
    //leftintakem.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    pros::lcd::initialize(); // initialize brain screen
    imu.tare();     // calibrate sensors
    imu.set_data_rate(5);
    // print position to brain screen

    /*while (imu.is_calibrating()) {
    pros::delay(10);
    }*/

    /*front_left_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    middle_left_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    back_left_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    front_right_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    middle_right_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    back_right_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);*/

    // pros::c::screen_print(pros::E_TEXT_MEDIUM, 4, "encoder unit: %d", front_left_motor.get_encoder_units());
    arminit();                       // arm must be resting on its bottom stop


    pros::Task Walltask(imu_display_task);
    //pros::Task odomTask(odometry);
    pros::Task Armtask(armtask);
    pros::Task Intake(intake);

    //pros::Task mmidscore(midscore);




    //pros::Task Lowgoal(lowscore);
    top_color_sensor.set_led_pwm(100);
    //pros::Task GPS(GPStracking);

    // pros::lcd::clear();
    // pros::lcd::print(5, "IUESHIUSEFIHUWER");

    //master.clear();

    //jeminmech.set_value(true);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */

void disabled()
{
}

void competition_initialize()
{
}

/**

 */
void autonomous()
{   
    setintakespd(0);


    //auto_skills_108();

    //auto_skills_118();

    //front_right_5pin();

    //right_twostack_4pin();  //Secretly a 5 pin

    //auto_skills();

    imu.set_heading(90);
    jeminmecht();
    setarmtarget(50);
    moveForSec(-60, true, 0.19);
    moveForSec(75, true, 0.35);
    moveForSec(-50, true, 0.2);
    moveForSec(75, true, 0.35);
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            return;
    }
    //setintakespd(-50);
    pidmove(-12.3, 1, 3, 100, 1,100);
    setintakespd(0);
    pros::delay(100);
    setarmtarget(115);
    pidTurnAbs(180, 3, 0.7);
    pidGyro(17, 180, 1, 70, 2, 100, 1, 15);
    moveForSec(40, true, 0.45);
    setintakespd(-100);
    armmax = 2500;
    setarmtarget(0);
    moveForSec(30, false, 0.08);
    pros::delay(300);
    setintakespd(70);

    pidmove(-6, 0.5, 1);
    setintakespd(0);
    
    pidGyro(13, 133, 1.3, 40, 2, 100, 1, 20, 1);
    pros::delay(700);
    setintakespd(-100);
    //pidGyro(5, 120, 0.3, 40, 1, 100, 1, 100000, 2);
    moveright(50);
    pros::delay(1000);
    stop();

    pidGyro(-17, 133, 2, 40, 2, 100, 1, 30, 1);
    setarmtarget(164);
    pidGyro(21, 180, 1.3, 50, 2, 100, 1, 15);
    setintakespd(0);
    moveForSec(30, true, 0.3);

    moveForSec(30, false, 0.08);
    setarmtarget(0);
    pros::delay(300);
    setintakespd(70);
    pros::delay(150);


    pidmove(-13, 0.5, 1);

    pidTurnAbs(225, 1, 1);

    pidGyro(20, 225, 2, 60, 2, 100, 1, 1000000, 1, 9);
   
    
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
void opcontrol()
{
    
    //imu.set_heading(180);
    setintakespd(0);


    front_left_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    middle_left_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    back_left_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    front_right_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    middle_right_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    back_right_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

    const float Joystick_LowerDeadzone = 7;

    arm_motorL.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    arm_motorR.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    while (true)
    {
        //getwallpos(90);

        // get left y and right x positions
        int rightX = abs(master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)) < Joystick_LowerDeadzone ? 0: master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        int leftY = abs(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) < Joystick_LowerDeadzone ? 0: master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);

        // move the robot
        moveleft(leftY + 1 * rightX);
        moveright(leftY - 1 * rightX);

        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            jeminmechtoggle = !jeminmechtoggle;
            jeminmech.set_value(jeminmechtoggle);
        }

        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            jeminbacktoggle = !jeminbacktoggle;
            jeminback.set_value(jeminbacktoggle);
        }
        
        armdriver(master.get_digital(pros:: E_CONTROLLER_DIGITAL_L1), master.get_digital(pros::E_CONTROLLER_DIGITAL_L2));

       
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
        {
            setintakespd(-100);
        }
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
        {
            setintakespd(100);
        }
        else 
        {
            setintakespd(0);
        }
        

       /*if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            auto_skills_118();
        }*/

        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)){
             moveForSec(40, true, 0.25);
            setintakespd(-100);
            moveForSec(30, false, 0.08);
            armmax = 2500;
            setarmtarget(0);
            pros::delay(300);
            setintakespd(100);
            pros::delay(20);
            moveForSec(40, false, 0.1);
        }

        pros::c::delay(25);
    }
}
