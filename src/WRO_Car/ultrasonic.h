/*
Code Descreption: 
part of WRO_car code for arduino, Specifically for the ultrasonic sensors

Code_Purpose:
avoid any obstecle and know distances

*/

#ifndef ultrasonic_h
#define ultrasonic_h

#include <Arduino.h>

#define LEFT_US 2
#define RIGHT_US 0
#define FRONT_US 1


const int echo_pins [3] = {4, 7, 9}; // all echo pins for three ultrasonics
const int trig_pins [3] = {3, 6, 8}; // all trig pins for three ultrasonics
const int ULTRASONICS_NUMBERS = 3;

const int FRONT_OBJECT_DETECTION = 50;
const int RIGHT_OBJECT_DETECTION = 28;
const int LEFT_OBJECT_DETECTION = RIGHT_OBJECT_DETECTION;
const int MAX_TURN_DISTANCE = 50;

const int RIGHT_OBJECT_ANGLE = 110;
const int LEFT_OBJECT_ANGLE = 30;

const int OBJECT_DETECTION_SPEED = 230;
const int MAX_NO_WALL_COUNT = 2;

void ultrasonic_setup();
float get_ultrasonic_output(int trig, int echo);
int is_close_object(int distance);


#endif