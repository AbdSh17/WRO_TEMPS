/*
Code Descreption: 
part of WRO_car code for arduino, Specifically for Servo motor and Stering control

Code_Purpose:
decide to move the stering (srvo motor) left or right or keep still based on camera, IMU and other inputs

*/

#include "./servo_motor.h"
Servo steeringServo;

void servo_setup(int *old_angle)
{
  steeringServo.attach(SERVO_PIN); // pin 12
  steeringServo.write(START_ANGLE); // start from the center
  delay(1500);
  steeringServo.write(CENTER_RIGHT_ANGLE); // start from the center
  *old_angle = START_ANGLE;
  move_for_angle(old_angle, CENTER_RIGHT_ANGLE, 255);
  delay(400);
}

void set_servo_angle(int angle)
{
  steeringServo.write(angle); // write the given angle to the servo motor
}

void move_for_angle(int *angle, int next_angle, int speed)
{

  if (next_angle > 120 || next_angle < 0)
  {
    return;
  }

  int current_angle = *angle;
  set_speed(speed);
  // delay(TURNINNG_DELAY);

  if (current_angle < next_angle)
  {
    for (int i = current_angle; i <= next_angle; i++)
    {
      set_servo_angle(i);
      delay(SERVO_DELAY);
    }
  }

  else if (current_angle > next_angle)
  {
    for (int i = current_angle; i >= next_angle; i--)
    {
      set_servo_angle(i);
      delay(SERVO_DELAY);
    }
  }

  *angle = next_angle;

}

bool correct_forward(float turn_angle_deg, int *old_angle)
{
   
  if (turn_angle_deg < -1 * MAX_DEGREE) // if it turned Left
  {
    move_for_angle(old_angle, 90, FORWARD_SPEED);

    // if (*old_angle < CENTER_RIGHT_ANGLE - 20)
    // {
    //   move_for_angle(old_angle, CENTER_LEFT_ANGLE, FORWARD_SPEED);
    // }

    // else if (*old_angle > CENTER_RIGHT_ANGLE + 20)
    // {
    //   move_for_angle(old_angle, CENTER_RIGHT_ANGLE, FORWARD_SPEED);
    // }

    return true;
  }

  else if (turn_angle_deg > MAX_DEGREE) // if it turned Right
  {
    move_for_angle(old_angle, 40, FORWARD_SPEED);
    
    // if (*old_angle < CENTER_RIGHT_ANGLE - 20)
    // {
    //   move_for_angle(old_angle, CENTER_LEFT_ANGLE, FORWARD_SPEED);
    // }

    // else if (*old_angle > CENTER_RIGHT_ANGLE + 20)
    // {
    //   move_for_angle(old_angle, CENTER_RIGHT_ANGLE, FORWARD_SPEED);
    // }
    
    return true;
  }
  

  return false;
}

void turn_right()
{
  steeringServo.write(RIGHT_ANGLE);
}


void turn_left()
{
  steeringServo.write(LEFT_ANGLE);
}

void return_center()
{
  steeringServo.write(CENTER_ANGLE);
}