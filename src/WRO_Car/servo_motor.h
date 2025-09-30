/*
Code Descreption: 
part of WRO_car code for arduino, Specifically for Servo motor and Stering control

Code_Purpose:
decide to move the stering (srvo motor) left or right or keep still based on camera, IMU and other inputs

*/

#ifndef servo_motor_h
#define servo_motor_h

#include <Wire.h>
#include <Arduino.h>
#include <Servo.h>
#include "moving.h"

const int SERVO_PIN = 12;
const int CENTER_RIGHT_ANGLE = 51; // 50
const int CENTER_LEFT_ANGLE = 76; 
const int CENTER_ANGLE = 45;
const int LEFT_ANGLE = 0;
const int RIGHT_ANGLE = 90;
const int START_ANGLE = 120; // 120

const float MAX_DEGREE = 5;
const int CORRECT_CENTER_RIGHT = 60; 
const int CORRECTNESS_DEGREE = 3;
const int RE_CORRECT_RIGHT_ANGLE = 110;
const int RE_CORRECT_LEFT_ANGLE = 10;

const int LAP_TURN_ANGLE_LEFT = 20;
const int LAP_TURN_ANGLE_RIGHT = 100;


#define SERVO_DELAY 6
// #define TURNINNG_DELAY 600

void servo_setup(int *);
void set_servo_angle(int);
void turn_left();
void turn_right();
void return_center();
void move_for_angle(int *, int, int);
bool correct_forward(float turn_angle_deg, int *old_angle);

#endif