/*
Code Descreption: 
part of WRO_car code for arduino, specific for the motor and wheels movment

Code_Purpose:
move the car for any direction according to the main code observations

*/

#ifndef moving_h
#define moving_h

#include <Arduino.h>

const int motor_positive = 11, motor_negative = 10, ENA = 5;


const float wheelDiameter = 65.0f; // mm
const int pulsesPerRevolution = 390.05f; // PPR
const int FORWARD_SPEED = 255; // 200

const byte encoderPinA = 2; // encoder Channel A
const byte encoderPinB = 3; // encdoer chanel B

const int MAX_LAP_DISTANCE = 40;

void motor_setup();
void set_speed(int);
void move_back();
void move_forward();
void stop();
float get_distance();
void countEncoder();

#endif